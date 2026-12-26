"""Mathematical class extracted from frozen V1; no dynamics imports."""
from pathlib import Path
import json
import numpy as np
SIDE=np.array([1,-1,1,-1]);DEG=180/np.pi
def original_channels():
    return json.loads((Path(__file__).resolve().parent/'data/original_channels.json').read_text(encoding='utf8'))

MODEL_SHA='95a1bd552ca3abbac767adb9bf4086977b307a5ec466361a9bc71396d3e09846'
def smooth(x):
    x=np.clip(x,0,1);return x*x*x*(10+x*(-15+6*x))

class _V1Trajectory:
    def __init__(self,config):
        self.config=config;self.channels=original_channels()['channels']
        self.prep=float(config.get('prep_s',0));self.scale=float(config.get('active_scale',1))
        self.active=3.5*self.scale;self.half=self.prep+self.active;self.period=2*self.half
        self.home=np.zeros(16);self.minimum=np.tile(np.deg2rad([-90,-70,-90,-90]),4);self.maximum=-self.minimum
        self.j4=np.zeros(4);self.meta={'model_sha256':MODEL_SHA}
    def valid(self,q):return bool(np.all(np.isfinite(q)) and np.all(q>=self.minimum) and np.all(q<=self.maximum))
    def original(self,t,derivatives=False):
        out=np.zeros((3,16))
        for c in self.channels:
            if t<c['begin']:continue
            axis=c['axis'];T=c['duration'];u=(t-c['begin'])/T;delta=c['goal']-c['start']
            if u>=1:out[:,axis]=[c['goal'],0,0];continue
            a=float(c['shaped']);w=1-u
            s=u**3*(10-15*u+6*u*u)+a*u**3*w**3
            ds=u*u*w*w*(30+3*a*(1-2*u))/T
            dds=6*u*w*(10*(1-2*u)+a*(1-5*u+5*u*u))/T**2
            out[:,axis]=[c['start']+delta*s,delta*ds,delta*dds]
        return out if derivatives else out[0]
    def phase(self,t):
        if t<3:return dict(half=-1,cycle=0,local=0,prep=True,swing=[0,3],support=[1,2])
        h=int(np.floor((t-3+1e-10)/self.half));u=max(0.,t-3-h*self.half)
        swing=[0,3] if h%2==0 else [1,2]
        return dict(half=h,cycle=h//2+1,local=u,prep=u<self.prep,swing=swing,support=[l for l in range(4) if l not in swing])
    def sample(self,t):
        if t<3:return self.home.copy()
        p=self.phase(t);h=p['half'];u=p['local'];a=np.clip((u-self.prep)/self.scale,0,3.5)
        template=3+3.5*h if h<2 else 10+3.5*(h%2)
        q=self.original(template+a)
        support_deg=float(self.config.get('support_deg',0))
        if support_deg:
            rise=float(smooth(u/max(self.prep,1e-9))) if self.prep else 1.
            for l in range(4):
                weight=rise if l in p['support'] else ((1-rise) if h>0 else 0)
                bias=np.deg2rad(support_deg)*SIDE[l]*weight
                q[4*l+1]+=bias
                # Static nominal-base leveling; never uses live contact force.
                if weight:
                    q[4*l+3]=-np.arctan2(np.sin(q[4*l+1])*np.cos(q[4*l+2]),np.cos(q[4*l+1]))
        if self.config.get('antifold',False) and u>=self.prep:
            gain=float(self.config.get('air_gain',.25));b=float(self.config.get('level_begin',1.6));e=float(self.config.get('level_end',2.55))
            blend=float(smooth((a-b)/(e-b)))
            for l in p['swing']:
                q2,q3=q[4*l+1:4*l+3]
                level=-np.arctan2(np.sin(q2)*np.cos(q3),np.cos(q2))
                q[4*l+3]=(1-blend)*(-gain*q2)+blend*level
        return q
    def knots(self,cycles=2):
        times={0.,3.,3+cycles*self.period}
        for h in range(cycles*2):
            hb=3+h*self.half
            for x in (0,self.prep,self.half):times.add(hb+x)
            for a in (1.0271739130434783,1.673913043478261,2.3206521739130435,3.3478260869565215,3.5,self.config.get('level_begin',1.6),self.config.get('level_end',2.55)):
                times.add(hb+self.prep+a*self.scale)
        return sorted(times)
    def preflight(self):
        ts=np.arange(0,3+2*self.period+.00001,.001);q=np.array([self.sample(t) for t in ts])
        assert np.all(np.isfinite(q)) and np.all(q>=self.minimum) and np.all(q<=self.maximum),'REFERENCE_LIMIT'
        assert np.max(abs(q[:,2::4]+.9*q[:,0::4]))<1e-12,'J3_COUPLING'
        v=np.gradient(q,.001,axis=0);a=np.gradient(v,.001,axis=0)
        e=1e-4;jumps=np.zeros(3)
        for t in self.knots():
            if t<=0:continue
            x=[self.sample(t+k*e) for k in (-3,-2,-1,0,1,2,3)]
            left_v=(3*x[3]-4*x[2]+x[1])/(2*e);right_v=(-3*x[3]+4*x[4]-x[5])/(2*e)
            left_a=(2*x[3]-5*x[2]+4*x[1]-x[0])/e**2;right_a=(2*x[3]-5*x[4]+4*x[5]-x[6])/e**2
            jumps=np.maximum(jumps,[np.max(abs(x[3]-(x[2]+x[4])/2)),np.max(abs(left_v-right_v)),np.max(abs(left_a-right_a))])
        assert jumps[0]<1e-7 and jumps[1]<1e-5 and jumps[2]<.02,('C2_NUMERICAL_CHECK',jumps)
        return dict(passed=True,period_s=self.period,numeric_C2_residual=jumps.tolist(),q_min_deg=(q.min(axis=0)*DEG).tolist(),q_max_deg=(q.max(axis=0)*DEG).tolist(),reference_vmax_deg_s=(abs(v).max(axis=0)*DEG).tolist(),reference_amax_deg_s2=(abs(a).max(axis=0)*DEG).tolist())
