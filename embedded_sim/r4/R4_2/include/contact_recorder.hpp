#pragma once
// Passive observation after the original mj_forward and original log row.
// All engine pointers are const. No mj_step, forward, state setter or Jacobian call.
struct ContactRecorder {
 std::ofstream pose,contact;
 ContactRecorder(const fs::path& out,const mjModel* m,const Mapping& map):pose(out/"foot_pose_twist.csv"),contact(out/"contact_kinetics.csv"){
  ensure(m->geom_bodyid[map.floor]==0,"Diagnostic assumes fixed world floor");
  pose<<std::setprecision(17)<<"time_s,leg_index";
  for(const char* prefix:{"geom_p","site_p","omega","geom_v","site_v","base_p"})for(auto a:{"x","y","z"})pose<<','<<prefix<<'_'<<a;
  for(const char* prefix:{"R","base_R"})for(int i=0;i<9;++i)pose<<','<<prefix<<i;
  pose<<'\n';
  contact<<std::setprecision(17)<<"time_s,contact_index,leg_index,geom1,geom2,dim,efc_address,distance_m,px,py,pz,nx,ny,nz,t1x,t1y,t1z,t2x,t2y,t2z,Fn_N,Ft1_N,Ft2_N,Fn_world_x,Fn_world_y,Fn_world_z,Ft_world_x,Ft_world_y,Ft_world_z,vx,vy,vz,vn,vt1,vt2,vt_norm,local_x,local_y,local_z,friction1,friction2,friction_torsion,friction_roll1,friction_roll2,site_twist_residual_m_s\n";
 }
 void record(double t,const mjModel* m,const mjData* d,const Mapping& map){
  std::array<std::array<double,6>,4> vel{};std::array<double,4> residual{};
  for(int l=0;l<4;++l){int g=map.sole[l];mj_objectVelocity(m,d,mjOBJ_GEOM,g,vel[l].data(),0);double sv[6]{};mj_objectVelocity(m,d,mjOBJ_SITE,map.site[l],sv,0);
   const auto* p=d->geom_xpos+3*g;const auto* site=d->site_xpos+3*map.site[l];const auto& v=vel[l];double r[3]={site[0]-p[0],site[1]-p[1],site[2]-p[2]};double pred[3]={v[3]+v[1]*r[2]-v[2]*r[1],v[4]+v[2]*r[0]-v[0]*r[2],v[5]+v[0]*r[1]-v[1]*r[0]};
   for(int a=0;a<3;++a)residual[l]=std::max(residual[l],std::abs(pred[a]-sv[a+3]));
   ensure(residual[l]<1e-12,"Rigid point twist diagnostic crosscheck");
   pose<<t<<','<<l;for(auto x:{p[0],p[1],p[2],site[0],site[1],site[2],v[0],v[1],v[2],v[3],v[4],v[5],sv[3],sv[4],sv[5]})pose<<','<<x;
   for(int a=0;a<3;++a)pose<<','<<d->xpos[3*map.base+a];for(int a=0;a<9;++a)pose<<','<<d->geom_xmat[9*g+a];for(int a=0;a<9;++a)pose<<','<<d->xmat[9*map.base+a];pose<<'\n';
  }
  for(int c=0;c<d->ncon;++c){const auto& q=d->contact[c];int l=-1;
   for(int k=0;k<4;++k)if((q.geom1==map.floor&&q.geom2==map.sole[k])||(q.geom2==map.floor&&q.geom1==map.sole[k]))l=k;
   if(l<0)continue;
   double f[6]{};mj_contactForce(m,d,c,f);const int g=map.sole[l];const auto* center=d->geom_xpos+3*g;const auto* rot=d->geom_xmat+9*g;const auto& w=vel[l];double r[3]={q.pos[0]-center[0],q.pos[1]-center[1],q.pos[2]-center[2]};
   double v[3]={w[3]+w[1]*r[2]-w[2]*r[1],w[4]+w[2]*r[0]-w[0]*r[2],w[5]+w[0]*r[1]-w[1]*r[0]};double proj[3]{},local[3]{},fw[3]{},tw[3]{};
   const double sign=q.geom2==g?1:-1;
   for(int a=0;a<3;++a){for(int b=0;b<3;++b){proj[a]+=q.frame[3*a+b]*v[b];local[a]+=rot[3*b+a]*r[b];}fw[a]=sign*q.frame[a]*f[0];tw[a]=sign*(q.frame[3+a]*f[1]+q.frame[6+a]*f[2]);}
   contact<<t<<','<<c<<','<<l<<','<<q.geom1<<','<<q.geom2<<','<<q.dim<<','<<q.efc_address<<','<<q.dist;
   for(int a=0;a<3;++a)contact<<','<<q.pos[a];for(int a=0;a<9;++a)contact<<','<<q.frame[a];
   contact<<','<<f[0]<<','<<f[1]<<','<<f[2];for(double a:fw)contact<<','<<a;for(double a:tw)contact<<','<<a;for(double a:v)contact<<','<<a;
   contact<<','<<proj[0]<<','<<proj[1]<<','<<proj[2]<<','<<std::hypot(proj[1],proj[2]);for(double a:local)contact<<','<<a;for(double a:q.friction)contact<<','<<a;contact<<','<<residual[l]<<'\n';
  }
 }
};
