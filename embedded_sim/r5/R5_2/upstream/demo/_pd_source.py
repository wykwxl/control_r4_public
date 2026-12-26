"""Verified simulation PD methods retained verbatim; model loader supplied locally."""
from .bootstrap import np,mujoco
from dataclasses import dataclass
from typing import Optional
@dataclass
class Feedback:
    time_s:float
    positions:np.ndarray
    velocities:np.ndarray
    fault:Optional[str]=None
    communication_age_s:float=0.
    support_confirmed:Optional[bool]=None
    support_stable_s:float=0.
    roll_pitch_ok:bool=True
class VerifiedPD:

    def reset(self):
            m,d=self.model,self.data;mujoco.mj_resetDataKeyframe(m,d,self.home);mujoco.mj_forward(m,d);self.initializations+=1;self.tick=0
            self.command=self.lib.home.copy();self.internal=self.command.copy();self.older=self.command.copy();self.newer=self.command.copy();self.last_seq=-1;self.packet_calls=0;self.sat_time=np.zeros(16);self.fz=np.zeros(4);self.bottom=np.zeros(4);self.stable=0.;self.rpy=np.zeros(3);self.current_slip=np.zeros(4);self.slip_anchor=np.zeros((4,2));self.was_loaded=np.zeros(4,dtype=bool);self.qerr_peak=np.zeros(16);self.tau_peak=np.zeros(16);self.tau_sq=np.zeros(16);self.dq_peak=np.zeros(16);self.ddq_peak=np.zeros(16);self.qacc_sq=0.;self.max_loaded_xy=np.zeros(4);self.slip_bouts=0;self.slip_total_s=0.;self.slip_longest_s=0.;self.force_peak=np.zeros(4);self.rp_peak=np.zeros(2);self.min_bottom=0.;self.sat_samples=np.zeros(16,dtype=int);self.last_tau=np.zeros(16);self.support_loss=0.;self.max_support_loss=0.;self.max_internal_delta=0.;self.fault=None

    def send_position_targets(self,q,t,sequence):
            assert sequence==self.last_seq+1 and abs(t-self.tick*.001)<1e-8 and self.lib.valid(q),'NONATOMIC_COMMAND'
            self.command=q.copy();self.last_seq=sequence;self.packet_calls+=1

    def read_feedback(self):
            d=self.data;return Feedback(float(d.time),d.qpos[self.qids].copy(),d.qvel[self.vids].copy(),fault=self.fault,communication_age_s=0.,support_confirmed=bool(np.all(self.fz>=5)),support_stable_s=self.stable,roll_pitch_ok=bool(np.max(abs(self.rpy[:2]))<np.deg2rad(5)))

    def observe(self):
            m,d=self.model,self.data;self.fz.fill(0)
            for i in range(d.ncon):
                c=d.contact[i];force=np.zeros(6);mujoco.mj_contactForce(m,d,i,force)
                assert c.dist>=-.005,'HARD_CONTACT_PENETRATION_5MM'
                if self.floor in (c.geom1,c.geom2):
                    other=c.geom2 if c.geom1==self.floor else c.geom1
                    if other in self.soles:self.fz[self.soles.index(other)]+=force[0]
                    elif force[0]>1:raise RuntimeError('HARD_UNAUDITED_NONSOLE_CONTACT')
            mat=d.xmat[self.base].reshape(3,3);self.rpy[:]=[np.arctan2(mat[2,1],mat[2,2]),np.arcsin(np.clip(-mat[2,0],-1,1)),np.arctan2(mat[1,0],mat[0,0])]
            self.stable=self.stable+.001 if np.all(self.fz>=5) else 0.
            for i,g in enumerate(self.soles):
                self.bottom[i]=d.geom_xpos[g,2]-abs(d.geom_xmat[g].reshape(3,3)[2])@m.geom_size[g];loaded=self.fz[i]>=5
                if loaded and not self.was_loaded[i]:self.slip_anchor[i]=d.site_xpos[self.sites[i],:2]
                if loaded:self.max_loaded_xy[i]=max(self.max_loaded_xy[i],float(np.linalg.norm(d.site_xpos[self.sites[i],:2]-self.slip_anchor[i])))
                v=np.zeros(6);mujoco.mj_objectVelocity(m,d,mujoco.mjtObj.mjOBJ_SITE,self.sites[i],v,0)
                if loaded and np.linalg.norm(v[3:5])>.02:self.current_slip[i]+=.001
                else:
                    if self.current_slip[i]>=.05-1e-10:self.slip_bouts+=1;self.slip_total_s+=self.current_slip[i];self.slip_longest_s=max(self.slip_longest_s,self.current_slip[i])
                    self.current_slip[i]=0.
                self.was_loaded[i]=loaded
            self.min_bottom=min(self.min_bottom,float(np.min(self.bottom)));self.force_peak=np.maximum(self.force_peak,self.fz);self.rp_peak=np.maximum(self.rp_peak,abs(self.rpy[:2]))
            assert np.min(self.bottom)>=-.005,'HARD_SOLE_PENETRATION_5MM'
            assert d.qpos[2]>=.08 and np.max(abs(self.rpy[:2]))<=np.deg2rad(12),'HARD_SEVERE_BODY_STATE'
            # Same 50ms support-loss diagnostic, used conservatively to halt this interactive run.
            air=self.bottom>.003;bad=(air[0] and air[3] and not(self.fz[1]>=5 and self.fz[2]>=5)) or (air[1] and air[2] and not(self.fz[0]>=5 and self.fz[3]>=5))
            self.support_loss=self.support_loss+.001 if bad else 0.;self.max_support_loss=max(self.max_support_loss,self.support_loss);assert self.support_loss<.05,'HARD_SUPPORT_LOSS_50MS'

    def step(self):
            m,d=self.model,self.data;k=self.tick
            if k%10==0:self.older=self.newer.copy();self.newer=self.command.copy()
            internal=self.older+(k%10)/10*(self.newer-self.older);self.max_internal_delta=max(self.max_internal_delta,float(np.max(abs(internal-self.internal))));self.internal=internal
            q=d.qpos[self.qids];v=d.qvel[self.vids];raw=120*(internal-q)-2.5*v;tau=np.clip(raw,-20,20);sat=abs(raw)>20;self.sat_time=np.where(sat,self.sat_time+.001,0.);self.sat_samples+=sat
            assert self.lib.valid(internal) and np.all(np.isfinite(raw)),'HARD_NONFINITE_PD_OR_TARGET';assert np.max(self.sat_time)<.05,'HARD_SATURATION_50MS';assert self.lib.valid(q),'HARD_ACTUAL_LIMIT'
            self.qerr_peak=np.maximum(self.qerr_peak,abs(self.command-q));self.tau_peak=np.maximum(self.tau_peak,abs(tau));self.tau_sq+=tau*tau;self.dq_peak=np.maximum(self.dq_peak,abs(v));self.last_tau=tau.copy();d.ctrl[self.aids]=tau
            mujoco.mj_forward(m,d);self.observe();mujoco.mj_step(m,d);self.tick+=1;self.lifetime_steps+=1
            assert np.all(np.isfinite(d.qpos)) and np.all(np.isfinite(d.qvel)),'HARD_NONFINITE_STATE'
            assert not any(w.number for w in d.warning),'HARD_NUMERICAL_WARNING'
            acc=d.qacc[self.vids];self.ddq_peak=np.maximum(self.ddq_peak,abs(acc));self.qacc_sq+=float(acc@acc)

    def summary(self):
            active=self.current_slip[self.current_slip>=.05-1e-10];n=max(1,self.tick)
            return dict(sim_time_s=float(self.data.time),mj_step_calls=self.tick,lifetime_mj_steps=self.lifetime_steps,model_loads=self.model_loads,data_allocations=self.data_allocations,home_initializations=self.initializations,packets_100hz=self.packet_calls,q_error_peak_deg=(self.qerr_peak*180/np.pi).tolist(),tau_peak_Nm=self.tau_peak.tolist(),tau_RMS_Nm=np.sqrt(self.tau_sq/n).tolist(),dq_peak_deg_s=(self.dq_peak*180/np.pi).tolist(),ddq_peak_deg_s2=(self.ddq_peak*180/np.pi).tolist(),qacc_RMS_deg_s2=float(np.sqrt(self.qacc_sq/n/16)*180/np.pi),saturated_samples=self.sat_samples.tolist(),roll_pitch_peak_deg=(self.rp_peak*180/np.pi).tolist(),loaded_XY_peak_mm=(self.max_loaded_xy*1000).tolist(),slip_bouts=self.slip_bouts+len(active),slip_total_leg_ms=(self.slip_total_s+sum(active))*1000,slip_longest_ms=max(self.slip_longest_s,max(active,default=0))*1000,force_peak_N=self.force_peak.tolist(),sole_bottom_min_mm=self.min_bottom*1000,max_support_loss_ms=self.max_support_loss*1000,final_joint_speed_peak_deg_s=float(np.max(abs(self.data.qvel[self.vids]))*180/np.pi),max_internal_step_deg=self.max_internal_delta*180/np.pi)
