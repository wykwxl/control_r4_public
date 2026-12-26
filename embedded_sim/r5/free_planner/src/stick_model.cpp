// G20 continuous steering experiment. Only virtual feedback and MuJoCo.
// Keep the original V3 source identities untouched, as in online_segment_test.
#define main r5_free_program_main
#include "main.cpp"
#undef main
#include "pair_v3.hpp"
#include "r4_position/teleop.hpp"
#include <limits>
#ifdef R5_STEP_EXPORT
#include <mujoco/mjxmacro.h>
#include <cstring>
#include <functional>
#include <new>
#include <sys/resource.h>
#include <tuple>
#endif

namespace {
void checkModelStep(bool pass, const char* reason) {
  if (!pass) throw std::runtime_error(reason);
}

#ifdef R5_STEP_EXPORT
// Only the private forward preview opts in. Stop at a completed simulation
// frame, outside MuJoCo calls. Each response belongs to exactly one poll.
struct PreviewWithdrawn {};
#endif

struct StickModel {
  const bool pair;
  std::unique_ptr<r4::PairBank> branches;
  pairv3::Pose pose=pairv3::Home;
  r4::Config cfg;
  ServoSimulation sim;
  std::unique_ptr<ReferenceStream> stream;
  r4_mvp::TeleopPlanner diagonal;
  std::vector<r4::Reference> left, right;
  r4::Reference held;
  int steps=0, consecutive=0, lastLeg=-1;
  char last='-';
  std::size_t frame=0;
  double pairLoss=0;
  bool turnMidpoint=false;
  int arcPhase=-1;
#ifdef R5_STEP_EXPORT
  // Only the private planner target can export. No motor, socket or hardware
  // access. Publish a segment only after the full simulated gate has passed.
  std::vector<r4::Reference> rows;
  bool pollForwardPreview=false;
  void publish(const std::string& profile,char key) {
    checkModelStep(!rows.empty() && rows.size()<=1500,"invalid step size");
    std::ofstream file("step.part");
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file<<"STICK1 " R5_MODEL_SHA " "<<profile<<' '<<steps<<' '<<key<<' '<<rows.size()<<'\n'
        <<std::setprecision(17);
    for(const auto& r:rows) {
      file<<r.swing;
      for(double v:r.load) file<<' '<<v;
      for(double v:r.q) file<<' '<<v;
      for(double v:r.dq) file<<' '<<v;
      file<<'\n';
    }
    file.close();
    rows.clear();
    std::cout<<"@export "<<steps<<" "<<key<<std::endl;
  }
#endif

  static r4::Config parameters(bool pair) {
    auto config=servoConfig();
    if (pair) {
      config.version="R5_2-1";
      for(int j=1;j<16;j+=4) config.swingKp[j]=25;
      if(auto error=r4::turn30Mismatch(config)) throw std::runtime_error(error);
    }
    return config;
  }

  StickModel(bool isPair, const Options& o, bool v3)
      : pair(isPair), cfg(parameters(pair)), sim(o,cfg,"") {
    if(pair) {
      // The diagonal template starts at XML home, not the V3 low stance.
      auto& w=sim.world;
      mj_resetData(w.model.get(),w.data.get());
      mj_forward(w.model.get(),w.data.get());
      if (v3) branches=std::make_unique<r4::PairBank>(cfg);
      else {
        left=r4::trajectory(STICK_TURNS "left.csv",cfg,"R5_2-1");
        right=r4::trajectory(STICK_TURNS "right.csv",cfg,"R5_2-1");
        r4::r5BipedStagePlan(left,cfg,1,r4::R5BipedTiming::Turn30Left);
        r4::r5BipedStagePlan(right,cfg,1,r4::R5BipedTiming::Turn30Right);
      }
      held.phase="HOME_REFERENCE";
      for(int i=0;i<300;++i) consume(held,i==299);
    } else {
      stream=std::make_unique<ReferenceStream>(o);
      held=stream->sample;
      for(int i=0;;++i) {
        checkModelStep(i<1000,"startup timeout");
        const bool ready=stream->planner.controller.stage==Stage::OnlineIdle;
        consume(stream->sample,ready);
        if(ready) break;
        stream->advance();
      }
    }
  }

  void consume(const r4::Reference& ref, bool end, bool waiting=false) {
    const double cap=pair?100.:90.;
    for(int j=0;j<16;++j) {
      const auto& bot=sim.world.robot;
      int id=bot.leg[j/4].joint[j%4];
      checkModelStep(std::isfinite(ref.q[j]) && std::isfinite(ref.dq[j]) &&
          ref.q[j]>=bot.model->jnt_range[2*id]-1e-9 && ref.q[j]<=bot.model->jnt_range[2*id+1]+1e-9 &&
          std::abs(ref.dq[j])<=cap*kDeg+1e-7 && std::abs(ref.q[j]-held.q[j])<=cap*.01*kDeg+1e-7 &&
          ref.tau[j]==0,"nonfinite, angle, speed, jump or feedforward");
    }
    if(end) checkModelStep(r4::allSupport(ref.load) && r4::largestSpeed(ref.dq)<1e-8 &&
                            r4::maxError(ref.q,held.q)<1e-8,"moving landing boundary");
    bool ready=false;
    do {
      ready=sim.advance(ref,frame,end);
      if(pair) {
        int missing=-1;
        for(int i=0;i<4;++i)
          if(ref.load[i]>.99 && sim.world.robot.footContactForce(i)<=.1) missing=i;
        pairLoss=missing<0?0:pairLoss+.01;
        if(pairLoss>.15) {
          std::ostringstream why;
          why<<"diagonal planned support lost after "<<steps<<" landings, phase="
             <<(waiting?"STICK_DWELL":ref.phase)
             <<" tick_ms="<<sim.tick<<" loss_ms="<<pairLoss*1000
             <<" missing_now="<<shortLegName(missing)<<" forces_N(FL,FR,RL,RR)=";
          for(int i=0;i<4;++i) why<<(i?",":"")<<sim.world.robot.footContactForce(i);
          throw std::runtime_error(why.str());
        }
      }
    } while(!ready);
#ifdef R5_STEP_EXPORT
    if(!waiting) rows.push_back(ref);
#endif
    held=ref;
    ++frame;
    if(end) {
      for(int leg=0;leg<4;++leg)
        checkModelStep(sim.world.robot.footContactForce(leg)>.1,"not all four feet loaded after settling");
    }
  }

  void single(char key) {
    auto& c=stream->planner.controller;
    const auto mode=key=='w'?MotionMode::Forward:key=='s'?MotionMode::Backward:
                    key=='a'?MotionMode::Left:MotionMode::Right;
    // A single RR right-turn placement after the split forward stance
    // leaves an asymmetric support triangle. Ease only the first W out
    // of this arc. Keep the selected foot, anchors and all support gates.
    const bool exitRight = key=='w' && c.forwardPairToRightTurn() &&
        c.tele.step==1 && c.options.speed==ForwardSpeed::Optimized;
    const double normalSaving=c.options.forwardSwingSaving, normalStep=c.options.step;
    if(exitRight) {
      c.options.forwardSwingSaving=0.0;
      c.options.step=normalStep*0.85;
    }
    const int priorRequest=c.tele.requestedLeg;
    if(exitRight && 1>=0) {
      const int start=1;
      checkModelStep(priorRequest<0 && start<4 && c.options.admitsStart(mode,start)
                     && c.liftMargin(start)>=.01,"exit forward leg not ready");
      c.tele.requestedLeg=start;
    }
    int leg;
    if (c.options.footTeleop) {
#ifdef R5_STEP_EXPORT
      try {
        leg=c.selectStickLeg(mode);
      } catch(const std::runtime_error& e) {
        std::ostringstream why;
        why<<e.what()<<" gate="<<steps<<" key="<<key<<" min_m="<<c.minimumContactMargin
           <<" loss_s="<<c.maximumSupportLossTime<<" FL/FR/RL/RR_N=";
        for(int i=0;i<4;++i) why<<(i?"/":"")<<stream->planner.robot.footContactForce(i);
        throw std::runtime_error(why.str());
      }
#else
      leg=c.selectStickLeg(mode);
#endif
    } else {
      if(last!='-' && rejectsWideReversal(c.options.profile,c.options.mode,mode))
        throw std::runtime_error("wide right-to-left forbidden");
      leg=automaticOnlineStart(mode);
      if(last==key) {
        auto pos=std::find(kGaitOrder.begin(),kGaitOrder.end(),lastLeg);
        leg=kGaitOrder[(std::distance(kGaitOrder.begin(),pos)+1)%4];
      } else {
        checkModelStep(c.options.admitsStart(mode,leg),"disallowed start leg");
      }
      // Retain stance, targetAngles, foot anchors, trim, body pose and servo bias.
      // Consume only ONE lift. Never queue the remaining three or a 90-deg macro.
      if(last!=key || consecutive%4==0) c.options.enterMode(mode);
      c.setGaitStartLeg(leg);
    }
    if(exitRight) c.tele.requestedLeg=priorRequest;
    // The existing landing cleanup restores normalStep before the next choice.
    if(c.tele.firstBridgeSwing()) c.options.step=normalStep*0.85;
    // A right arc immediately after FR transferred out of a single RR turn.
    // Only committed landings count. Discard restores the counter with the pose.
    const int phaseAfter = exitRight && leg==1 ? 0 :
        (key=='d' && arcPhase>=0 && arcPhase<4 ? arcPhase+1 : -1);
    const bool arcTail = phaseAfter==4 && c.tele.step==3 && leg==2;
    if(arcTail) c.arcReserve=(5.0)*kDeg;
    if(phaseAfter>=4 && phaseAfter<=4) c.arcHeadingGain=2.05;
    const double savedPreview=c.options.handover.preview;
    if(phaseAfter>0 && phaseAfter<4) c.options.handover.preview=0.75;
    c.segmentHold(Stage::SegmentReady);
    c.minimumContactMargin=1e9;
    std::cout<<"@swing "<<shortLegName(leg)<<std::endl;
    int stationary=0;
    for(int i=0;;++i) {
      checkModelStep(i<1500,"landing timeout");
      stream->advance();
      validateNativeReference(stream->sample);
      if(swingMotion(c.stage)) checkModelStep(c.legIndex==leg,"unexpected swing");
      stationary=c.stage==Stage::SegmentLanded?stationary+1:0;
      consume(stream->sample,stationary==3);
      if(stationary==3) break;
#ifdef R5_STEP_EXPORT
      if(pollForwardPreview && rows.size()%8==0) {
        const auto stamp=std::to_string(steps+1)+" w "+std::to_string(rows.size());
        std::cout<<"@poll "<<stamp<<std::endl;
        std::string response;
        checkModelStep(static_cast<bool>(std::getline(std::cin,response)),"preview input closed");
        if(response=="withdraw "+stamp) throw PreviewWithdrawn{};
        checkModelStep(response=="keep "+stamp,"preview response mismatch");
      }
#endif
    }
    checkModelStep(c.completedCycles==steps+1 && c.confirmedLandings==steps+1 &&
        c.completedAnchorTransfers==steps+1 && c.maximumUnrelatedAnchorChange<=1e-12,
        "missing touchdown or displaced anchor");
    c.options.forwardSwingSaving=normalSaving;
    c.options.step=normalStep;
    checkModelStep(c.minimumContactMargin>0 && c.minimumContactMargin<1e9 &&
        c.maximumSupportLossTime<=.05,"three-foot support polygon");
    // Keep comparisons in native units. Show the first failing limit at the
    // boundary that rejected this swing, including the planner's running peak.
    auto limit=[&](const char* metric,double value,double bound,double unit=1.,bool minimum=false) {
      if(minimum ? value>=bound : value<=bound) return;
      std::ostringstream why;
      why<<"swing="<<steps+1<<" key="<<key<<" leg="<<shortLegName(leg)
         <<" "<<metric<<"="<<std::setprecision(10)<<value/unit
         <<(minimum?" min=":" max=")<<bound/unit;
      throw std::runtime_error(why.str());
    };
    limit("clearance_m",c.minimumSwingBottomPeak,.80*c.options.clearance,1.,true);
    limit("torque_saturations",c.torqueSaturationCount,0);
    limit("yaw_error_deg",c.maximumYawTrackingError,3*kDeg,kDeg);
    limit("roll_deg",c.maximumBaseRoll,3*kDeg,kDeg);
    limit("pitch_deg",c.maximumBasePitch,3*kDeg,kDeg);
    limit("landing_speed_m_s",c.maximumLandingTransitionSpeed,.15);
    limit("landing_accel_m_s2",c.maximumLandingTransitionAcceleration,3.);
    limit("landing_rate_deg_s",c.maximumLandingTransitionReferenceRate,120*kDeg,kDeg);
    limit("touchdown_tilt_deg",c.maximumTouchdownTilt,5*kDeg,kDeg);
    limit("ankle_error_deg",c.maximumSwingAnkleHoldError,v0_r4::swing_j4_adjustment+3*kDeg,kDeg);
    c.arcHeadingGain=0.;
    c.options.handover.preview=savedPreview;
    arcPhase=phaseAfter;
    c.arcReserve=0.;
    lastLeg=leg;
  }

  void pairedV3(char key) {
    const auto* b=branches->find(pose,static_cast<char>(std::toupper(static_cast<unsigned char>(key))));
    checkModelStep(b && b->rows.front().q==held.q && r4::largestSpeed(held.dq)<1e-8,
                   "unmatched V3 diagonal start");
    std::cout<<"@swing "<<(b->move.groupA?"A":"B")<<std::endl;
    for(std::size_t i=0;i<b->rows.size();++i) consume(b->rows[i],i+1==b->rows.size());
    pose=b->move.to;
  }

  // Offline comparison only. Advance the loaded plant at the same held
  // reference, without feeding fresh swings to the planner.
  void dwell(int ticks) {
    checkModelStep(ticks>0 && ticks<=6000 && steps>0 && r4::allSupport(held.load)
                   && r4::largestSpeed(held.dq)<1e-8,"invalid idle request");
    const auto fixed=held;
    const auto settledBias=sim.servo.bias;
    sim.servo.holdLiftBias=bool(branches);
    double minForce=std::numeric_limits<double>::infinity();
    for(int i=0;i<ticks;++i) {
      consume(fixed,false,true);
      for(int leg=0;leg<4;++leg) {
        const int j=4*leg+1;
        if(branches) checkModelStep(sim.servo.bias[j]==settledBias[j],"lift bias moved during dwell");
        minForce=std::min(minForce,sim.world.robot.footContactForce(leg));
      }
    }
    sim.servo.holdLiftBias=false;
    auto ready=r4::supportReadiness(held,replayFeedback(sim.world.robot,cfg),sim.servo,cfg);
    checkModelStep(ready.good(cfg) && sim.servo.restored(),"support changed during hold");
    for(int i=0;i<4;++i) checkModelStep(sim.world.robot.footContactForce(i)>.1,"unloaded foot during hold");
    std::cout<<"DWELL "<<steps<<' '<<ticks<<' '<<minForce<<std::endl;
  }

  void paired(char key) {
    const auto start=held.q;
    const bool turn=key=='a'||key=='d';
    // Both V2 turn directions share the extended midpoint. Reversing
    // there needs the return half of the new direction, not a new lift
    // from home to almost the same extended target.
    const bool second=turnMidpoint;
    const auto& source=key=='a'?left:right;
    const int offset=second?650:300;
    std::vector<r4::Reference> segment;
    std::string group;
    for(int i=0;i<=350;++i) {
      r4::Reference ref;
      if(turn) {
        // Keep V2's released lift/sweep/lower curve. Fade the previous
        // boundary offset to zero with zero velocity and acceleration at
        // both ends, ending before the final stationary support samples.
        ref=source[offset+std::min(i,349)];
        double u=std::min(1.,i/334.);
        const double h=1-r4::smooth(u), dh=-30*u*u*(1-u)*(1-u)/3.34;
        for(int j=0;j<16;++j) {
          const double delta=start[j]-source[offset].q[j];
          ref.q[j]+=h*delta;
          ref.dq[j]+=dh*delta;
        }
        group=((key=='a')!=second)?"B":"A";
      } else {
        const auto mode=key=='w'?r4_mvp::MotionMode::Forward:r4_mvp::MotionMode::Backward;
        const auto sample=diagonal.transition_sample(start,steps,i*.01,(frame+i)*.01,mode);
        const auto& p=sample.reference;
        ref.q=p.q_ref;
        ref.dq=p.dq_ref;
        ref.phase=p.phase;
        if(i<335) {
          checkModelStep(p.scheduled_group=="A_FL_RR"||p.scheduled_group=="B_FR_RL","unknown group");
          group=p.scheduled_group.substr(0,1);
          ref.load=group=="A"?r4::Loads{{0,1,1,0}}:r4::Loads{{1,0,0,1}};
        }
      }
      segment.push_back(ref);
    }
    checkModelStep(r4::maxError(start,segment.front().q)<1e-9 &&
                   r4::largestSpeed(segment.front().dq)<1e-8,"nonzero diagonal seam");
    std::cout<<"@swing "<<group<<std::endl;
    for(const auto& ref:segment) consume(ref,false);
    // The final transition sample has zero velocity. Check a second copy
    // at the same position before applying the native support gate.
    consume(segment.back(),true);
    turnMidpoint=turn && !second;
  }

  void step(char key) {
    const auto before=held.q;
    sim.pairLowPeak=0;
    sim.j5SwingPeak=0;
    if(branches) pairedV3(key);
    else if(pair) paired(key);
    else single(key);
    consecutive=(last==key)?consecutive+1:1;
    last=key;
    ++steps;
    const auto& w=sim.world;
    const auto* xyz=w.data->xpos+3*w.robot.baseBody;
    const auto* rot=w.data->xmat+9*w.robot.baseBody;
    std::cout<<"@landed "<<steps<<' '<<sim.tick<<' '<<xyz[0]<<' '<<xyz[1]<<' '
             <<std::atan2(rot[3],rot[0])/kDeg<<' '<<sim.maximumTorque<<' '
             <<r4::maxError(before,r4::Joints{})/kDeg<<' '<<r4::maxError(held.q,r4::Joints{})/kDeg
             <<' '<<r4::joined(held.q)<<' '<<sim.pairLowPeak<<' '<<sim.j5SwingPeak<<std::endl;
  }
};
#ifdef R5_STEP_EXPORT
// One undo point in the private, single-threaded exporter only. No saved
// permissions, real feedback or motor state. Never rewind a physical gate.
template<class... Fields>
std::function<void()> saveFields(Fields&... fields) {
  return [dest=std::tie(fields...),values=std::make_tuple(fields...)]() mutable {
    dest=values;
  };
}

// Both types have references into the same stable world/configuration.
// Reconstruct in place to preserve these bindings. Allocation failure during
// reconstruction must terminate this private process, never publish a step.
template<class T>
void restoreBound(T& dest,T& saved) noexcept {
  dest.~T();
  ::new (static_cast<void*>(&dest)) T(std::move(saved));
}

struct WorldImage {
  ReplayWorld& w;
  Controller controller;
  Data state,ik,gravity;
  // The next lift reads the contacts of the last integrated tick before
  // any forward solve. Preserve the occupied arena at this exact boundary.
  // This image belongs to one live mjData allocation, never to another world.
  mjData* const owner;
  void* const arena;
  const int contactCount, constraintCount;
  std::vector<unsigned char> occupied;
  std::array<double,4> footLoad{};
  std::function<void()> restoreRobot,restoreLayout;
  Data copy(const Data& source) {
    Data d(mj_makeData(w.model.get()),mj_deleteData);
    checkModelStep(d && mj_copyData(d.get(),w.model.get(),source.get()),"snapshot allocation");
    return d;
  }
  explicit WorldImage(ReplayWorld& world)
      :w(world),controller(w.controller),state(copy(w.data)),
       ik(copy(w.robot.ik)),gravity(copy(w.robot.gravity)),
       owner(w.data.get()),arena(owner->arena),contactCount(owner->ncon),constraintCount(owner->nefc) {
    checkModelStep(owner==w.robot.data && arena && !owner->pstack &&
                   owner->parena<=owner->narena,"invalid snapshot arena");
    occupied.resize(owner->parena);
    if(!occupied.empty()) std::memcpy(occupied.data(),arena,occupied.size());
    // Restore every arena view together, including the constraint islands.
    // Never retain pointers into the independent mj_copyData destination.
#define X(type, name, rows, cols) owner->name,
    restoreLayout=saveFields(MJDATA_ARENA_POINTERS owner->parena);
#undef X
    for(int i=0;i<4;++i) footLoad[i]=w.robot.footContactForce(i);
    auto& r=w.robot;
    restoreRobot=saveFields(r.lastIkPositionError,r.lastIkPositionErrorByLeg,
        r.desiredBaseX,r.desiredBaseY,r.desiredBaseZ,r.desiredBaseYaw,
        r.baseFeedback,r.attitudeFeedback,r.headingIntegral);
  }
  void restore() {
    auto* m=w.model.get();
    checkModelStep(w.data.get()==owner && w.robot.data==owner && owner->arena==arena &&
                   !owner->pstack && occupied.size()<=owner->narena,"snapshot owner changed");
    checkModelStep(mj_copyData(w.data.get(),m,state.get()) &&
                   mj_copyData(w.robot.ik.get(),m,ik.get()) &&
                   mj_copyData(w.robot.gravity.get(),m,gravity.get()),"snapshot restore");
    checkModelStep(owner->arena==arena && owner->narena>=occupied.size() &&
                   owner->ncon==contactCount && owner->nefc==constraintCount &&
                   !owner->pstack,"snapshot contact layout mismatch");
    if(!occupied.empty()) std::memcpy(arena,occupied.data(),occupied.size());
    restoreLayout();
    restoreRobot();
    restoreBound(w.controller,controller);
    for(int i=0;i<4;++i) {
      const double restored=w.robot.footContactForce(i);
      if(!std::isfinite(restored) || restored!=footLoad[i])
        throw std::runtime_error("snapshot foot load mismatch "+kLegs[i]+
            " expected="+std::to_string(footLoad[i])+" got="+std::to_string(restored));
    }
  }
};

struct LandingImage {
  StickModel& model;
  WorldImage plant;
  std::unique_ptr<WorldImage> planner;
  SimulationServo servo;
  std::function<void()> restoreStep,restoreSimulation,restoreStream;
  explicit LandingImage(StickModel& m)
      :model(m),plant(m.sim.world),servo(m.sim.servo) {
    auto& s=m.sim;
    checkModelStep(m.rows.empty() && !s.gate && !s.log.is_open(),"unsettled snapshot");
    restoreStep=saveFields(m.pose,m.held,m.steps,m.consecutive,m.lastLeg,m.last,m.frame,
                           m.pairLoss,m.turnMidpoint,m.arcPhase);
    restoreSimulation=saveFields(s.ref,s.tick,s.holdTicks,s.gate,s.holding,s.elapsed,s.stable,
        s.supportLoss,s.pairLowTicks,s.pairLowPeak,s.j5SwingPeak,s.maximumError,s.maximumTorque,
        s.maximumBias,s.maximumStanceDrift,s.stanceStart,s.lastSwing,s.maximumRoll,s.maximumPitch,
        s.maximumSupportLoss,s.measuredLift,s.targetLift,s.clearance);
    if(m.stream) {
      auto& r=*m.stream;
      planner=std::make_unique<WorldImage>(r.planner);
      restoreStream=saveFields(r.trim,r.sample,r.tick,r.finishTick,r.frontRightLiftAngle,
                               r.frontRightSamples);
    }
  }
  void restore() {
    plant.restore();
    restoreBound(model.sim.servo,servo);
    restoreSimulation();
    if(planner) { planner->restore(); restoreStream(); }
    restoreStep();
  }
};
#endif
} // namespace

int main(int argc,char** argv) {
  try {
    checkModelStep(argc==2,"select a V4 or V3 model profile");
    if(std::string(argv[1])=="--model-revision") {
      std::cout<<"stick-03 v4 pair-v3"<<std::endl;
      return 0;
    }
#ifdef R5_STEP_EXPORT
    // Only the speculative planning process yields CPU to ordinary work.
    // Never elevate priority or change the servo, monitor or system policy.
    errno=0;
    const int inheritedNice=::getpriority(PRIO_PROCESS,0);
    checkModelStep(!errno && (inheritedNice>=5 || ::setpriority(PRIO_PROCESS,0,5)==0),
                   "cannot lower stick planner priority");
#endif
    std::string profile=argv[1];
    const bool v4=profile.rfind("v4-",0)==0;
    if(v4) profile.erase(0,3);
    const bool pair=!v4 && (profile=="pair-v2" || profile=="pair-v3");
    Options o;
    o.onlineStdin=true;
    o.footTeleop=v4;
    o.profile=TurnProfile::Classic;
    if(!pair) {
      checkModelStep(profile=="15-standard"||profile=="30-standard"||
                     profile=="15-optimized"||profile=="30-optimized","unknown profile");
      o.profile=parseTurnProfile(profile.substr(0,2));
      if(profile.substr(3)=="optimized") {
        o.speed=ForwardSpeed::Optimized;
        o.forwardSwingSaving=v0_r4::forward_swing_time_saving;
        o.forwardTerminalHold=v0_r4::forward_terminal_feedback_hold;
      }
    }
    o.turnAngle=roundAngle(o.profile);
#ifdef R5_STEP_EXPORT
    checkModelStep(v4 || profile=="pair-v3","legacy model profiles cannot drive the exporter");
#endif
    StickModel model(pair,o,profile=="pair-v3");
#ifdef R5_STEP_EXPORT
    std::unique_ptr<LandingImage> undo;
    std::cout<<"@checkpoint 1"<<std::endl;
    model.publish(argv[1],'-');
#endif
    std::cout<<"@ready "<<model.sim.tick<<std::endl;
    std::string line;
    while(std::getline(std::cin,line)) {
#ifdef R5_STEP_EXPORT
      // Opt in per candidate. Ordinary exports and offline simulation keep
      // their fail-fast contract. Never restore a published trajectory here.
      const bool preview=line.rfind("preview ",0)==0;
      if(preview) {
        checkModelStep(v4 && model.steps>0 && model.last=='w' &&
                       line=="preview "+std::to_string(model.steps+1)+" w","stale forward preview");
        line="try "+line.substr(8);
      }
      const bool trial=line.rfind("try ",0)==0;
      if(trial) {
        checkModelStep(v4 && line=="try "+std::to_string(model.steps+1)+" "+line.back(),
                       "stale candidate");
        line=line.substr(line.size()-1);
      }
      if(line.rfind("discard ",0)==0) {
        checkModelStep(undo && line=="discard "+std::to_string(model.steps)+" "+model.last,
                       "stale discard");
        undo->restore();
        undo.reset();
        std::cout<<"@restored "<<model.steps<<" "<<model.last<<std::endl;
        continue;
      }
#else
      if(line.rfind("wait ",0)==0) {
        const auto value=line.substr(5);
        checkModelStep(!value.empty() && value.size()<=4 &&
            value.find_first_not_of("0123456789")==std::string::npos,"invalid wait ticks");
        model.dwell(std::stoi(value));
        continue;
      }
#endif
      checkModelStep(line.size()==1 && std::string("wsad").find(line[0])!=std::string::npos,"unknown intent");
#ifdef R5_STEP_EXPORT
      undo.reset();
      undo=std::make_unique<LandingImage>(model);
      model.pollForwardPreview=preview;
      try {
        model.step(line[0]);
        model.pollForwardPreview=false;
      } catch(const PreviewWithdrawn&) {
        checkModelStep(preview && line=="w","unexpected preview withdrawal");
        const auto count=model.rows.size();
        model.rows.clear();
        model.pollForwardPreview=false;
        undo->restore();
        undo.reset();
        std::cout<<"@withdrawn "<<model.steps+1<<" w "<<count<<" "<<model.last<<std::endl;
        continue;
      } catch(const std::runtime_error& error) {
        model.pollForwardPreview=false;
        if(!trial) throw;
        const std::string why=error.what();
        const auto& c=model.stream->planner.controller;
        const bool polygon=why=="three-foot support polygon";
        const bool touchdown=c.legIndex>=0 && c.legIndex<4 &&
                             why=="touchdown timeout: "+kLegs[c.legIndex];
        if((!polygon && !touchdown) || !std::isfinite(c.minimumContactMargin)
           || !std::isfinite(c.maximumSupportLossTime)) throw;
        const auto margin=c.minimumContactMargin, loss=c.maximumSupportLossTime;
        model.rows.clear();
        undo->restore();
        undo.reset();
        // Only this acknowledgement permits the coordinator to keep holding.
        std::cout<<"@rejected "<<model.steps+1<<" "<<line[0]<<" "<<model.last
                 <<" "<<(polygon?"support":"touchdown")<<" "<<margin<<" "<<loss<<std::endl;
        continue;
      }
      model.publish(argv[1],line[0]);
#else
      model.step(line[0]);
#endif
    }
    return 0;
  } catch(const std::exception& e) {
    std::cerr<<"stick model: "<<e.what()<<std::endl;
    std::cout<<"@fault "<<e.what()<<std::endl;
    return 1;
  }
}
