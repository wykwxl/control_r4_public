// MuJoCo only. Both the interactive viewer and the finite replay use this
// exact 100 Hz Servo / 1 kHz plant, with independent planner and motor state.
#pragma once

// In-memory parameters for the viewer and replay. Use model coordinates
// directly, with virtual feedback IDs and zero offsets, never serial I/O.
r4::Config servoConfig() {
  using namespace v0_r4::servo;
  r4::Config c;
  c.version="R5_1";
  c.ids=r4::defaultIds;
  c.sign.fill(1.);
  c.stanceKp.fill(stance_kp);
  c.stanceKd.fill(stance_kd);
  c.swingKd.fill(swing_kd);
  c.budget.fill(torque_budget);
  c.integralLimit=integral_limit;
  c.gateError=gate_error_degrees*r4::deg;
  for (int j=0;j<16;++j) {
    c.swingKp[j]=j%4==1?lift_kp:swing_kp;
  }
  return c;
}

// The production Servo owns the full learned support bias. Model only the
// V3 transient in this adapter. Inject it before the native budget check,
// then expose the effective bias to the renderer and readiness check.
class SimulationServo : public r4::Servo {
  const r4::Config& cfg;
  bool rotationRelief = false;
  r4::Joints relief{}, memory{};
  r4::Loads from{{1,1,1,1}}, target{{1,1,1,1}};
  double changed=0;
public:
  explicit SimulationServo(const r4::Config& c, bool v4=false):r4::Servo(c),cfg(c),rotationRelief(v4) {}
  // Pair V3 only, after a completed support gate. Keep the settled lift
  // bias while the plant, observations, PD and other integrators run.
  bool holdLiftBias=false;
  bool restored() const {
    return std::all_of(relief.begin(),relief.end(),[](double x){return std::abs(x)<1e-12;});
  }
  void simulate(const r4::Reference& ref,const r4::Replies& feedback,double dt,double time) {
    using namespace v0_r4::servo;
    auto applied=ref;
    if (ref.load!=target) { from=load; target=ref.load; changed=time; }
    const double w=r4::smooth((time-changed)/cfg.blend);
    const auto q=r4::modelPosition(feedback,cfg);
    r4::JointMask learn{};
    learn.fill(true);
    for(int j=0;j<16;++j) {
      if (j%4!=1 && !(rotationRelief && j%4==0)) continue;
      const int leg=j/4;
      // Use the base controller's per-axis integration mask to freeze the
      // learned value during bias restoration. Feedback itself is simulated.
      learn[j]=std::abs(relief[j])<=1e-12;
      const double error=ref.q[j]-q[j];
      const double weight=from[leg]+w*(target[leg]-from[leg]);
      const bool oppose=ref.swing==leg && ref.load[leg]<.999 &&
          ((memory[j]*error<0 && std::abs(error)>cfg.deadband) ||
           (j%4==0 && !learn[j]));
      const double desired=oppose?(1.-swing_bias_scale)*(1.-weight)*memory[j]:0.;
      const double step=swing_bias_slew*dt;
      if(ref.phase!="FAULT_HOLD")
        relief[j]+=std::clamp(desired-relief[j],-step,step);
      applied.tau[j]-=relief[j];
    }
    if(holdLiftBias)
      for(int j=1;j<16;j+=4) learn[j]=false;
    r4::Servo::update(applied,feedback,dt,time,1.,{},r4::fullRigidity(),&learn);
    memory=bias;
    for(int j=0;j<16;++j) {
      if (j%4!=1 && !(rotationRelief && j%4==0)) continue;
      bias[j]-=relief[j];
      if(holdLiftBias && j%4==1) integralState[j]="settled_lift_freeze";
      else if(!learn[j]) integralState[j]=ref.load[j/4]<.999?"swing_freeze":"bias_restore_freeze";
    }
  }
};


// Lowest sole-box corner above the model's z=0 ground, not joint angle or
// ankle height. Keep the weakest completed swing as well as the best peak:
// a large peak on an earlier round must not hide a later low-clearance step.
struct ReplayClearance {
  std::array<double,4> maximum{},minimumPeak{};
  std::array<int,4> swings{};
  int active=-1;
  double peak=0;
  void observe(int leg,double bottom=0) {
    if(leg!=active) {
      if(active>=0) {
        maximum[active]=std::max(maximum[active],peak);
        minimumPeak[active]=swings[active]?std::min(minimumPeak[active],peak):peak;
        ++swings[active];
      }
      active=leg;peak=0;
    }
    if(leg>=0)peak=std::max(peak,bottom);
  }
};

Model replayModel() {
  char error[1024]{};
  Model model(mj_loadXML(V0_R4_1_MODEL, nullptr, error, sizeof(error)), mj_deleteModel);
  if (!model) throw std::runtime_error(error);
  if (std::abs(model->opt.timestep-.001)>1e-12)
    throw std::runtime_error("replay requires 1 ms physics timestep");
  return model;
}
Data replayData(mjModel* model) {
  Data data(mj_makeData(model), mj_deleteData);
  if (!data) throw std::runtime_error("cannot allocate replay state");
  mj_forward(model,data.get());
  return data;
}
struct ReplayWorld {
  Model model=replayModel();
  Data data=replayData(model.get());
  Robot robot{model.get(),data.get()};
  Controller controller;
  explicit ReplayWorld(const Options& options):controller(robot,options) {}

  // Lowest corner of the sole collision box relative to the ground plane.
  double soleHeight(int leg) const {
    const int geom = robot.leg[leg].soleGeom;
    double bottom = data->geom_xpos[3*geom+2];
    for (int axis = 0; axis < 3; ++axis)
      bottom -= std::abs(data->geom_xmat[9*geom+6+axis])*model->geom_size[3*geom+axis];
    return bottom;
  }
};

// Ideal feedback in output-shaft units; serial latency, quantisation, driver
// internal dynamics and soft suction are NOT modelled by this experiment.
r4::Replies replayFeedback(const Robot& robot,const r4::Config& config) {
  r4::Replies feedback{};
  const Vec q=robot.jointAngles(robot.data),dq=robot.jointSpeeds(robot.data);
  for(int j=0;j<16;++j) {
    feedback[j].id=config.ids[j];feedback[j].mode=1;feedback[j].voltage=48;
    feedback[j].outputRad=config.zero[j]+config.sign[j]*q[j];
    feedback[j].speedRadS=config.sign[j]*dq[j];
    feedback[j].torqueNm=config.sign[j]*robot.data->ctrl[robot.leg[j/4].actuator[j%4]];
  }
  return feedback;
}

r4::Reference replayReference(const Controller& controller,const Vec& previous,double t) {
  r4::Reference ref;ref.t=t;ref.phase=stageName(controller.stage);
  const bool swing=swingMotion(controller.stage);
  ref.swing=swing?controller.legIndex:-1;
  for(int j=0;j<16;++j) {
    ref.q[j]=controller.targetAngles[j];
    ref.dq[j]=previous.size()?(controller.targetAngles[j]-previous[j])/.01:0;
    ref.tau[j]=0; // Same export contract: no simulation gravity feedforward.
  }
  if(swing)ref.load[controller.legIndex]=0;
  return ref;
}

// Shared by V3 30-degree replay and the dedicated checked staged export at the
// 100 Hz motor reference. It never reads the simulated body's pose or torque.
// A positive turn sweeps the planted feet back and sets the free foot ahead.
// Keep the offset through a grounded hold, including a live idle or a gate.
struct TurnTrim {
  std::array<double, 4> offset{}, start{};
  int leg = -1, sampleIndex = 0, consecutive = 0;
  double direction = 0, sweep = 0, peak = 0;

  void onLift(const Controller& c, int swing) {
    leg = swing;
    sampleIndex = 0;
    start = offset;
    const double next = c.turnDirection();
    if (next != direction) consecutive = 0;
    direction = next;
    if (direction) {
      // Fixed leg order gives different left and right startup residuals.
      const bool firstRound = consecutive++ < 4;
      const double degrees = c.options.footTeleop
          ? (direction > 0 ? (firstRound ? .95 : .40) : (firstRound ? .65 : .52))
          : (direction > 0 ? (firstRound ? 1.50 : .80) : (firstRound ? .75 : 1.10));
      sweep = direction * degrees * kDeg;
    } else {
      // Ease out yaw on the first forward exit. On subsequent translation
      // each foot returns to nominal only when it is unloaded.
      sweep = c.options.firstForwardAfterTurn
          ? (c.options.firstForwardAfterLeft ? -.50 : (c.options.footTeleop ? 0. : .50)) * kDeg : 0.;
    }
  }

  void apply(const Controller& c, r4::Reference& next, const r4::Reference& previous) {
    if (next.swing < 0) leg = -1;
    else {
      if (leg != next.swing) onLift(c, next.swing);
      const double progress = c.swingClock().progressAt(.01 * sampleIndex++);
      const double u = smooth((progress - v0_r4::swing_travel_start) /
          (v0_r4::swing_travel_end - v0_r4::swing_travel_start));
      for (int j = 0; j < 4; ++j) {
        const double goal = j == leg ? 1.5 * sweep : start[j] - sweep;
        const double bounded = std::clamp(goal, -4.5*kDeg, 4.5*kDeg);
        offset[j] = start[j] + u * (bounded - start[j]);
        peak = std::max(peak, std::abs(offset[j]));
      }
    }
    for (int j = 0; j < 4; ++j) {
      const int i = 4*j;
      next.q[i] += offset[j];
      const auto& robot = c.robot;
      const int joint = robot.leg[j].joint[0];
      if (!std::isfinite(next.q[i]) ||
          next.q[i] < robot.model->jnt_range[2*joint] + .5*kDeg - 1e-10 ||
          next.q[i] > robot.model->jnt_range[2*joint+1] - .5*kDeg + 1e-10)
        throw std::runtime_error("turn trim outside J1 planning range");
      next.dq[i] = (next.q[i] - previous.q[i]) / .01;
    }
  }
};

struct ReferenceStream {
  TurnTrim trim;
  ReplayWorld planner;
  r4::Reference sample;
  int tick = 0, finishTick = -1;

  double frontRightLiftAngle = 0;
  int frontRightSamples = 0;

  // After a mid-round reversal, FR may still carry the old footprint.
  // Unload before rotating J5. Rejoin the original trajectory before the
  // apex, without advancing this clock during a support gate.
  void blendFrontRight(const Controller& c, r4::Reference& next) {
    constexpr int frontRight = 1, rotation = 4 * frontRight;
    if (!c.tele.transition || next.swing != frontRight) return;
    if (sample.swing != frontRight) {
      frontRightLiftAngle = sample.q[rotation];
      frontRightSamples = 0;
    }
    // Proportional to cycle time for custom timings. At the standard
    // 2.95 s swing these knots are 0.40 s and 1.25 s after lift.
    const double elapsed = .01 * frontRightSamples++ * (v0_r4::servo_cycle_time / c.options.swingPeriod());
    constexpr double start = .40, end = 1.25;
    if (elapsed < end) {
      const double u = smooth((elapsed - start) / (end - start));
      next.q[rotation] += (frontRightLiftAngle - next.q[rotation]) * (1. - u);
    }
    // At the rejoin sample the previous position was still blended. Derive
    // velocity from the last issued sample for this entire swing.
    next.dq[rotation] = (next.q[rotation] - sample.q[rotation]) / .01;
  }

  explicit ReferenceStream(const Options& options) : planner(options),
      sample(replayReference(planner.controller, Vec{}, 0)) {}

  // Include the same one second hold at the end of finite commands.
  bool last() const { return finishTick >= 0 && tick + 10 > finishTick + 1000; }

  void advance() {
    auto& controller = planner.controller;
    const Vec previous = controller.targetAngles;
    for (int i = 0; i < 10; ++i) {
      ++tick;
      controller.update(.001);
      controller.applyTorque();  // Only the reference generator uses planner PD.
      mj_step(planner.model.get(), planner.data.get());
      controller.observe();
      if (controller.finished() && finishTick < 0) finishTick = tick;
    }
    auto next = replayReference(controller, previous, tick * .001);
    if (controller.options.wideTurnProfile()) trim.apply(controller, next, sample);
    if (controller.options.footTeleop) blendFrontRight(controller, next);
    sample = std::move(next);
    if (controller.segmentMaximumHoldBodyDrift > 1e-12 ||
        controller.segmentMaximumAnchorMutation > 1e-12)
      throw std::runtime_error("reference violated stationary-grounded contract");
  }
};

void validateNativeReference(const r4::Reference& ref) {
  for (double speed : ref.dq)
    if (!std::isfinite(speed) || std::abs(speed) > v0_r4::servo_reference_speed + 1e-7)
      throw std::runtime_error("replay resampling exceeded the unchanged reference speed limit");
}

struct ServoSimulation {
  const r4::Config& config;
  ReplayWorld world;
  SimulationServo servo;
  std::ofstream log;
  r4::Reference ref;
  int tick = 0, holdTicks = 0;
  bool gate = false, holding = false;
  double elapsed = 0, stable = 0, supportLoss = 0;
  int pairLowTicks=0, pairLowPeak=0;
  double j5SwingPeak=0;
  double maximumError = 0, maximumTorque = 0, maximumBias = 0;
  // Per-swing displacement diagnostic in the native plant, not planner IK.
  double maximumStanceDrift = 0;
  std::array<FootTarget, 4> stanceStart{};
  int lastSwing = -1;
  double maximumRoll = 0, maximumPitch = 0, maximumSupportLoss = 0;
  std::array<double,4> measuredLift{}, targetLift{};
  ReplayClearance clearance;

  ServoSimulation(const Options& options, const r4::Config& cfg, const std::string& logPath)
      : config(cfg), world(options), servo(config,options.footTeleop) {
    if (!config.supportGate || config.rate != 100)
      throw std::runtime_error("native simulation requires 100 Hz and support gates");
    if (!logPath.empty()) {
      if (std::filesystem::exists(logPath)) throw std::runtime_error("log already exists; choose a new path");
      log.open(logPath);
      if (!log) throw std::runtime_error("cannot open replay log");
      log << "time,source_index,phase,joint,q_ref_deg,q_deg,dq_ref_deg_s,dq_deg_s,kp,kd,bias_nm,predicted_nm,applied_nm,gate_hold\n";
    }
  }

  void physicsStep(std::size_t index) {
    const double time=tick*.001;
    if(gate)++holdTicks;
    if(tick%10==0) {
      if (ref.swing==1)
        j5SwingPeak=std::max(j5SwingPeak,std::abs(ref.q[4]-world.robot.jointAngles(world.data.get())[4])/kDeg);
      auto feedback=replayFeedback(world.robot,config);
      try {servo.simulate(ref,feedback,.01,time);}
      catch(const std::exception& e) {
        std::cerr<<"REPLAY_FAULT time="<<time<<" source_index="<<index<<" phase="<<ref.phase<<" reason="<<e.what()<<'\n';
        throw std::runtime_error("native servo simulation stopped");
      }
    }
    const Vec q=world.robot.jointAngles(world.data.get()),dq=world.robot.jointSpeeds(world.data.get());
    for(int j=0;j<16;++j) {
      // Emulate continuously running motor PD with the 100 Hz held command;
      // do NOT hold the total torque constant for 10 ms.
      const double torque=servo.kp[j]*(ref.q[j]-q[j])+servo.kd[j]*(ref.dq[j]-dq[j])+servo.wireTorque[j];
      if(!std::isfinite(torque)||std::abs(torque)>config.budget[j]) {
        std::cerr<<"REPLAY_FAULT time="<<time<<" source_index="<<index<<" joint="<<j+1
                 <<" reason=between_sample_torque_budget demand_nm="<<torque<<'\n';throw std::runtime_error("native servo simulation stopped");
      }
      const int actuator=world.robot.leg[j/4].actuator[j%4];
      if(torque<world.model->actuator_ctrlrange[2*actuator]||torque>world.model->actuator_ctrlrange[2*actuator+1])
        throw std::runtime_error("model actuator limit below replay demand");
      world.data->ctrl[actuator]=torque;
      maximumError=std::max(maximumError,std::abs(ref.q[j]-q[j])/kDeg);
      maximumTorque=std::max(maximumTorque,std::abs(torque));
      maximumBias=std::max(maximumBias,std::abs(servo.bias[j]));
      if(ref.swing>=0&&j==4*ref.swing+1) {
        measuredLift[ref.swing]=std::max(measuredLift[ref.swing],std::abs(q[j])/kDeg);
        targetLift[ref.swing]=std::max(targetLift[ref.swing],std::abs(ref.q[j])/kDeg);
      }
      if(log.is_open()&&tick%10==0)log<<time<<','<<index<<','<<ref.phase<<','<<j+1<<','<<ref.q[j]/kDeg<<','<<q[j]/kDeg
        <<','<<ref.dq[j]/kDeg<<','<<dq[j]/kDeg<<','<<servo.kp[j]<<','<<servo.kd[j]<<','<<servo.bias[j]
        <<','<<servo.predicted[j]<<','<<torque<<','<<gate<<'\n';
    }
    mj_step(world.model.get(),world.data.get());
    if(!finiteState(world.model.get(),world.data.get()))throw std::runtime_error("nonfinite replay state");
    if(tick%10==9) {
      for(int leg=0;leg<4;++leg)for(std::size_t part=1;part<world.robot.ankleGeoms[leg].size();++part) {
        mjContact contacts[mjMAXCONPAIR]{};
        const int count=mjCOLLISIONFUNC[mjGEOM_MESH][mjGEOM_MESH](world.model.get(),world.data.get(),contacts,
          world.robot.ankleGeoms[leg][0],world.robot.ankleGeoms[leg][part],0.);
        for(int c=0;c<count;++c)if(contacts[c].dist<-.0005)
          throw std::runtime_error("replay foot/ankle collision: "+kLegs[leg]);
      }
      if(ref.swing>=0) {
        const double bottom = world.soleHeight(ref.swing);
        if(bottom<v0_r4::minimum_visual_ground_clearance)
          throw std::runtime_error("replay swing sole penetrated ground: "+kLegs[ref.swing]);
        clearance.observe(ref.swing,bottom);
      } else clearance.observe(-1);
    }
    const double* rotation=world.data->xmat+9*world.robot.baseBody;
    const double roll=std::atan2(rotation[7],rotation[8]),pitch=std::asin(std::clamp(-rotation[6],-1.,1.));
    maximumRoll=std::max(maximumRoll,std::abs(roll)/kDeg);
    maximumPitch=std::max(maximumPitch,std::abs(pitch)/kDeg);
    if (config.version=="R5_2-1") {
      bool low=false;
      if (!r4::allSupport(ref.load))
        for (int leg=0;leg<4;++leg)
          if (ref.load[leg]>.99 && world.robot.footContactForce(leg)<1.) low=true;
      pairLowTicks=low?pairLowTicks+1:0;
      pairLowPeak=std::max(pairLowPeak,pairLowTicks);
    }
    int loaded=0;
    for(int leg=0;leg<4;++leg)if(leg!=ref.swing&&world.robot.footContactForce(leg)>.1)++loaded;
    supportLoss=ref.swing>=0&&loaded<3?supportLoss+.001:0;
    maximumSupportLoss=std::max(maximumSupportLoss,supportLoss);
    if(std::abs(roll)>12*kDeg||std::abs(pitch)>12*kDeg||world.data->xpos[3*world.robot.baseBody+2]<.08||supportLoss>.15) {
      std::cerr<<"REPLAY_FAULT time="<<time<<" source_index="<<index<<" phase="<<ref.phase
        <<" reason=physical_support_or_attitude roll_deg="<<roll/kDeg<<" pitch_deg="<<pitch/kDeg
        <<" support_loss_s="<<supportLoss<<" max_error_deg="<<maximumError<<" max_torque_nm="<<maximumTorque<<'\n';
      throw std::runtime_error("native servo simulation stopped");
    }
  }

  // Consume exactly 10 ms. The caller keeps the sample until the gate clears.
  bool advance(const r4::Reference& sample, std::size_t index, bool gateAfter) {
    holding = gate;
    if (gate) ref.dq.fill(0);
    else ref = sample;
    if (ref.swing >= 0 && lastSwing != ref.swing)
      stanceStart = world.robot.feet(world.data.get());
    lastSwing = ref.swing;
    for (int i = 0; i < 10; ++i, ++tick) physicsStep(index);
    if (ref.swing >= 0) {
      const auto feet = world.robot.feet(world.data.get());
      for (int j = 0; j < 4; ++j) if (j != ref.swing)
        maximumStanceDrift = std::max(maximumStanceDrift,
            (feet[j].position - stanceStart[j].position).head<2>().norm());
    }
    if (!gate) {
      gate = gateAfter;
      elapsed = stable = 0;
    } else {
      elapsed += .01;
      auto ready = r4::supportReadiness(ref, replayFeedback(world.robot,config), servo, config);
      if (!servo.restored()) ready.gainsReady=false;
      stable = ready.good(config) ? stable + .01 : 0;
      if (elapsed >= config.gateMin && stable >= config.gateDwell) {
        gate = false;
      } else if (elapsed >= config.gateTimeout) {
        std::cerr << "REPLAY_FAULT time=" << tick*.001 << " source_index=" << index
                  << " reason=gate_timeout/" << r4::supportReason(ready,config)
                  << " error_deg=" << ready.error/kDeg << " margin_nm=" << ready.minMargin << '\n';
        throw std::runtime_error("support readiness timed out");
      }
    }
    return !gate;
  }
};
