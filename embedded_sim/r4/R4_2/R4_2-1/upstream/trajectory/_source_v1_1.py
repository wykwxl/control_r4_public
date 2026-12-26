"""V1.1 trajectory class body retained verbatim; parent import adapted."""
from ._source_v1 import _V1Trajectory,np,SIDE,DEG,smooth

class _V1_1Trajectory(_V1Trajectory):
    def sample(self,t):
        extra=float(self.config.get('support_rise_extra_s',0))
        if not extra or t<3:return super().sample(t)
        p=self.phase(t);u=p['local'];q=self.uncompensated(t);rise=float(smooth(u/(self.prep+extra)));fall=1-float(smooth(u/self.prep))
        for l in range(4):
            w=rise if l in p['support'] else (fall if p['half']>0 else 0.)
            q[4*l+1]+=np.deg2rad(self.config['support_deg'])*SIDE[l]*w
            if w:q[4*l+3]=-np.arctan2(np.sin(q[4*l+1])*np.cos(q[4*l+2]),np.cos(q[4*l+1]))
        if self.config.get('antifold') and u>=self.prep:
            a=(u-self.prep)/self.scale;blend=float(smooth((a-self.config['level_begin'])/(self.config['level_end']-self.config['level_begin'])))
            for l in p['swing']:
                q2,q3=q[4*l+1:4*l+3];level=-np.arctan2(np.sin(q2)*np.cos(q3),np.cos(q2))
                q[4*l+3]=(1-blend)*(-self.config['air_gain']*q2)+blend*level
        return q
    def knots(self,cycles=2):
        return sorted(set(super().knots(cycles))|{3+h*self.half+self.prep+float(self.config.get('support_rise_extra_s',0)) for h in range(2*cycles)})
    def uncompensated(self,t):
        if t<3:return self.home.copy()
        p=self.phase(t);a=np.clip((p['local']-self.prep)/self.scale,0,3.5)
        h=p['half'];return self.original((3+3.5*h if h<2 else 10+3.5*(h%2))+a)
