"""Real MuJoCo backend with official R4-1 contacts, unchanged verified PD guards."""
from .bootstrap import *
from ._pd_source import VerifiedPD
from pathlib import Path
import xml.etree.ElementTree as ET
JOINTS=JOINT_NAMES
MODEL=ROOT/'models/r4-1/climb_robot_r4_1_torque20.xml'

def load_model(path):
    path=Path(path).resolve();root=ET.parse(path).getroot();compiler=root.find('compiler');md=compiler.get('meshdir','')
    if md.startswith('/mnt/'):md=md[5].upper()+':'+md[6:]
    md=Path(md)
    if not md.is_absolute():md=path.parent/md
    assets={n.get('file'):(md/n.get('file')).read_bytes() for n in root.findall('./asset/mesh')}
    compiler.set('meshdir','')
    return mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'),assets)

class JointMap:
    def __init__(self,m):
        ids=[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n) for n in JOINTS]
        assert min(ids)>=0 and len(set(ids))==16
        self.qids=np.array([m.jnt_qposadr[j] for j in ids]);self.vids=np.array([m.jnt_dofadr[j] for j in ids])
        matches=[[a for a in range(m.nu) if m.actuator_trnid[a,0]==j] for j in ids]
        assert all(len(x)==1 for x in matches)
        self.aids=np.array([x[0] for x in matches])
    def positions(self,q):
        q=np.asarray(q,dtype=float);assert q.shape==(16,) and np.all(np.isfinite(q));return q.copy()

class Backend(VerifiedPD):
    kind='MuJoCoBackend';is_hardware=False
    def __init__(self,lib=None,model_path=MODEL):
        self.lib=lib or PositionTrajectory();self.model_path=Path(model_path).resolve();self.model=load_model(self.model_path);self.model_loads=1
        m=self.model;assert (m.nq,m.nv,m.nu)==(23,22,16) and m.opt.timestep==.001 and mujoco.mj_version()==311
        self.data=mujoco.MjData(m);self.data_allocations=1;mapping=JointMap(m);self.mapping=mapping
        self.qids=mapping.qids;self.vids=mapping.vids;self.aids=mapping.aids
        id=lambda typ,name:mujoco.mj_name2id(m,typ,name)
        self.soles=[id(mujoco.mjtObj.mjOBJ_GEOM,l+'_sole_contact') for l in LEGS]
        self.sites=[id(mujoco.mjtObj.mjOBJ_SITE,l+'_sole') for l in LEGS]
        self.floor=id(mujoco.mjtObj.mjOBJ_GEOM,'floor');self.base=id(mujoco.mjtObj.mjOBJ_BODY,'base');self.home=id(mujoco.mjtObj.mjOBJ_KEY,'home')
        assert min(self.soles+self.sites+[self.floor,self.base,self.home])>=0
        assert np.all(m.actuator_ctrlrange[self.aids]==[-20,20]) and np.all(m.actuator_gear[self.aids,0]==1)
        self.initializations=0;self.lifetime_steps=0;self.reset()
        self.extra={};self.on_sample=None
        self.meshes=[[self.mesh('cad_'+l+'_link3_im6014_'+str(i)) for i in (1,2)] for l in LEGS]
        self.plates=[self.mesh('cad_'+l+'_foot_p_xp_01_1') for l in LEGS]
        self.cached_ground=np.zeros(4);self.cached_plate=np.zeros(4)
        self.plate_normals=[]
        for g,v in self.plates:
            mesh=m.geom_dataid[g];start=m.mesh_faceadr[mesh];tr=v[m.mesh_face[start:start+m.mesh_facenum[mesh]]]
            normals=np.cross(tr[:,1]-tr[:,0],tr[:,2]-tr[:,0]);n=normals[np.argmax(np.linalg.norm(normals,axis=1))];n/=np.linalg.norm(n)
            if (self.data.geom_xmat[g].reshape(3,3)@n)[2]<0:n=-n
            self.plate_normals.append(n)
        self.internal_contact_steps=0;self.internal_force_peak=0.;self.internal_min_distance=0.;self.internal_pairs={}
    def mesh(self,name):
        g=mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_GEOM,name);assert g>=0,name
        mesh=self.model.geom_dataid[g];a=self.model.mesh_vertadr[mesh];n=self.model.mesh_vertnum[mesh]
        return g,self.model.mesh_vert[a:a+n].copy()
    def mesh_bottom(self,item):
        g,v=item;return float(self.data.geom_xpos[g,2]+np.min(v@self.data.geom_xmat[g].reshape(3,3)[2]))
    def plate_tilts(self,d):
        return np.array([np.arccos(np.clip((d.geom_xmat[g].reshape(3,3)@n)[2],-1,1)) for (g,_),n in zip(self.plates,self.plate_normals)])
    def send_position_targets(self,q,t,sequence):super().send_position_targets(self.mapping.positions(q),t,sequence)
    def observe(self):
        # Official internal contacts are retained and measured, not assumed absent.
        # VerifiedPD keeps 5mm penetration, nonsole ground, body, support and PD guards.
        super().observe();m,d=self.model,self.data;internal=False
        for i,c in enumerate(d.contact):
            if self.floor in (c.geom1,c.geom2):continue
            internal=True;f=np.zeros(6);mujoco.mj_contactForce(m,d,i,f)
            self.internal_force_peak=max(self.internal_force_peak,float(f[0]));self.internal_min_distance=min(self.internal_min_distance,float(c.dist))
            names=tuple(mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_GEOM,int(g)) for g in (c.geom1,c.geom2))
            record=self.internal_pairs.setdefault('|'.join(names),dict(max_force_N=0.,min_dist_mm=0.,samples=0))
            record['max_force_N']=max(record['max_force_N'],float(f[0]));record['min_dist_mm']=min(record['min_dist_mm'],float(c.dist*1000));record['samples']+=1
        self.internal_contact_steps+=int(internal)
        if self.tick%10==0:
            self.cached_ground=np.array([min(self.mesh_bottom(x) for x in a) for a in self.meshes])
            self.cached_plate=np.array([self.mesh_bottom(x) for x in self.plates])
        assert min(self.cached_ground)>=-.001,'HARD_SAMPLED_J3_CAD_BELOW_GROUND_1MM'
        proxy_tilt=np.array([np.arccos(np.clip(d.geom_xmat[g,8],-1,1)) for g in self.soles])
        feet=np.array([d.site_xpos[s].copy() for s in self.sites]);velocity=[]
        for s in self.sites:
            v=np.zeros(6);mujoco.mj_objectVelocity(m,d,mujoco.mjtObj.mjOBJ_SITE,s,v,0);velocity.append(v[3:].copy())
        self.extra=dict(t=float(d.time),qpos=d.qpos.copy(),q=d.qpos[self.qids].copy(),dq=d.qvel[self.vids].copy(),
            ref=self.command.copy(),tau=self.last_tau.copy(),fz=self.fz.copy(),bottom=self.bottom.copy(),feet=feet,velocity=np.array(velocity),
            rpy=self.rpy.copy(),j3_ground=self.cached_ground.copy(),plate_ground=self.cached_plate.copy(),
            cad_plate_tilt=self.plate_tilts(d),proxy_tilt=proxy_tilt,internal_contacts=internal)
        if self.on_sample:self.on_sample(self.extra)
    def summary(self):
        result=super().summary();result.update(internal_contact_steps=self.internal_contact_steps,internal_force_peak_N=self.internal_force_peak,
            internal_min_distance_mm=self.internal_min_distance*1000,internal_pairs=self.internal_pairs,
            explicit_pairs=int(self.model.npair),active_proxy_geoms=sum(1 for g in range(self.model.ngeom) if (mujoco.mj_id2name(self.model,mujoco.mjtObj.mjOBJ_GEOM,g) or '').startswith('proxy_') and self.model.geom_contype[g]))
        return result
