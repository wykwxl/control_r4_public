from pathlib import Path
import sys,json,xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from demo.backend import *
def main():
    b=Backend();m=b.model;mapping=json.loads((ROOT/'config/joint_map.json').read_text(encoding='utf8'))
    assert np.array_equal(b.qids,mapping['qpos_indices']) and np.array_equal(b.vids,mapping['qvel_indices']) and np.array_equal(b.aids,mapping['actuator_indices'])
    assert m.npair==8 and b.summary()['active_proxy_geoms']==17
    assert abs(m.body_mass.sum()-13.641788)<1e-8 and np.all(m.actuator_ctrlrange[b.aids]==[-20,20]) and np.all(m.actuator_forcerange[b.aids]==[-31.7,31.7])
    root=ET.parse(MODEL).getroot();md=Path(root.find('compiler').get('meshdir',''));assert not md.is_absolute()
    for mesh in root.findall('./asset/mesh'):assert (MODEL.parent/md/mesh.get('file')).is_file()
    for k in range(20):
        if k%10==0:b.send_position_targets(b.lib.reference(k*.001),k*.001,k//10)
        b.step()
    out=ROOT/'runtime/tests/model_check.json';out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(dict(passed=True,nq=m.nq,nv=m.nv,nu=m.nu,mesh_assets=m.nmesh,official_collision_retained=True,mj_step_calls=b.tick),indent=2)+'\n',encoding='utf8')
    print('MODEL_CHECK_PASS',m.nmesh,'meshes; official contacts retained; steps',b.tick)
if __name__=='__main__':main()
