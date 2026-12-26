// 功能与用途：用真实控制器验证键盘入口复用分段单足轨迹及落地静止约束；不访问硬件。
#define main r5_planner_program_main
#include "../src/main.cpp"
#undef main

namespace {
void require(bool condition, const char *message) {
  if (!condition) throw std::runtime_error(message);
}
Model loadTestModel() {
  char error[1024]{};
  Model model(mj_loadXML(V0_R4_1_MODEL, nullptr, error, sizeof(error)), mj_deleteModel);
  require(bool(model), error);
  return model;
}
Data makeTestData(mjModel *model) {
  Data data(mj_makeData(model), mj_deleteData);
  require(bool(data), "MuJoCo data allocation failed");
  mj_forward(model, data.get());
  return data;
}
struct Simulation {
  Model model = loadTestModel();
  Data data = makeTestData(model.get());
  Robot robot{model.get(), data.get()};
  Controller controller;
  explicit Simulation(const Options &options) : controller(robot, options) {}
  void tick() {
    const Vec3 before(robot.desiredBaseX, robot.desiredBaseY, robot.desiredBaseYaw);
    controller.update(model->opt.timestep);
    const Vec3 after(robot.desiredBaseX, robot.desiredBaseY, robot.desiredBaseYaw);
    require(controller.stage != Stage::BodyShift && controller.stage != Stage::BodySettle &&
            controller.stage != Stage::RoundSettle, "online entered a grounded propulsion stage");
    if (!swingMotion(controller.stage))
      require((after-before).norm() < 1e-12, "body reference moved outside swing");
    controller.applyTorque();
    mj_step(model.get(), data.get());
    controller.observe();
  }
};
Options parseTest(std::vector<std::string> words) {
  std::vector<char*> args;
  for (auto& word : words) args.push_back(word.data());
  return parseOptions(static_cast<int>(args.size()), args.data());
}

void checkProfiles() {
  const auto fixed = parseTest({"sim","--check-gait","--command-script","forward",
                                "--turn-angle","10","--start-leg-script","FL",
                                "--export-free-reference","not-written.csv"});
  require(!fixed.servoProfile() && fixed.swingPeriod()==3.25 &&
          fixed.speedLimit()==v0_r4::max_reference_speed && fixed.forwardSwingSaving==0.,
          "old reference changed timing");
  for(const auto& profile:{"15","30"}) {
    for (const auto& speed : {"standard", "optimized"}) {
      for (const auto& start : {"FL", "FR", "RL", "RR"}) {
        for (const auto& rounds : {"2", "4"}) {
          const auto move = parseTest({"sim","--check-gait","--turn-profile",profile,"--keys","W",
              "--speed",speed,"--start-leg",start,"--motor-cycles",rounds,
              "--export-v3-reference","not-written.csv"});
          const bool fast = std::string(speed) == "optimized";
          for (int swing=0; swing<move.cycles; ++swing) {
            const bool adjusted = fast && std::string(start) == "FR" && swing == 12;
            require(move.swingSaving(swing,1) == (adjusted ? .06 : fast ? .08 : 0.),
                    "unexpected motor-only FR timing");
            require(move.swingSaving(swing,0) == (fast ? .08 : 0.),
                    "FR timing applied to a different leg");
          }
        }
      }
    }
    const auto turn=parseTest({"sim","--check-gait","--turn-profile",profile,"--keys","A","--speed","standard",
                               "--start-leg","FL","--export-v3-reference","not-written.csv"});
    require(turn.v3Reference && turn.commandScript.size()==(std::string(profile)=="15"?6u:3u)
            && turn.speedLimit()==v0_r4::servo_reference_speed, "V3 turn export timing");
  }
  const auto optimized=parseTest({"sim","--check-gait","--turn-profile","15","--speed","optimized",
                                  "--start-leg","FL","--keys","W","--export-v3-reference","not-written.csv"});
  require(optimized.v3Reference && optimized.speedLimit()==v0_r4::servo_reference_speed &&
          optimized.translationStep()==v0_r4::forward_step_length,"V3 forward export timing");
  const auto normal = parseTest({"sim","--replay","--keys","W"});
  auto fast = parseTest({"sim","--replay","--keys","W","--speed","optimized"});
  require(normal.profile==TurnProfile::Classic && normal.swingPeriod()==3.25 &&
          normal.translationStep()==.140 && normal.forwardSwingSaving==0.,
          "standard forward must remain default");
  require(fast.forwardTerminalHold && fast.translationStep()==.150 &&
          std::abs(fast.swingPeriod()*(1-fast.forwardSwingSaving)-2.714)<1e-12 &&
          std::abs(fast.speedLimit()/kDeg-88)<1e-10,"wrong optimized timing");
  fast.enterMode(MotionMode::Left);
  fast.enterMode(MotionMode::Forward);
  require(fast.translationStep()==.140 && !fast.forwardRefinementActive(),
          "after a turn, do not reapply the straight-line stride");
  const auto wide = parseTest({"sim","--replay","--turn-profile","30","--keys","AZDC"});
  require(wide.commandScript.size()==8 && std::abs(wide.turnAngle/kDeg-30)<1e-10,
          "wide turn expansion");
  require(expandKeys("ADZC",TurnProfile::Classic).size()==16,"15 degree turn expansion");
  for (const auto& args : std::vector<std::vector<std::string>>{
        {"sim","--replay","--turn-profile","30","--keys","ADZC"},
        {"sim","--replay","--keys","CZ","--turn-profile","30"},
        {"sim","--check-gait","--keys","DA","--turn-profile","30"},
        {"sim","--replay","--keys","A","--turn-profile","30","--start-leg","RR"},
        {"sim","--check-gait","--keys","A","--export-free-reference","forbidden.csv"},
        {"sim","--replay","--keys","W","--export-free-reference","forbidden.csv"},
        {"sim","--check-gait","--keys","W","--export-v3-reference","forbidden.csv"},
        {"sim","--check-gait","--keys","S","--turn-profile","15","--start-leg","RR","--speed","optimized","--export-v3-reference","forbidden.csv"},
        {"sim","--check-gait","--keys","A","--turn-profile","30","--start-leg","RL","--speed","standard","--export-v3-reference","forbidden.csv"},
        {"sim","--command-script","forward","--speed","optimized"},
        {"sim","--online-stdin","--turn-profile","30","--turn-angle","15"}}) {
    bool rejected=false;
    try {(void)parseTest(args);} catch(const std::exception&) {rejected=true;}
    require(rejected,"incompatible turn or export option accepted");
  }
}

void checkServo() {
  const auto config=servoConfig();
  SimulationServo sim(config);
  r4::Replies feedback{};
  r4::Reference sample;
  for(int j=0;j<16;++j) {
    require(config.stanceKp[j]==60 && config.stanceKd[j]==1.2 &&
            config.swingKp[j]==(j%4==1?30:20) && config.swingKd[j]==.4 &&
            config.budget[j]==20, "wrong simulated gains or budget");
    feedback[j].id=config.ids[j];
  }
  sample.q[1]=.02;
  for(int i=0;i<100;++i) sim.simulate(sample,feedback,.01,.01*i);
  const double learned=sim.bias[1];
  require(learned>0 && sim.restored(),"support memory missing");
  sample.swing=0; sample.load[0]=0;
  sample.q[1]=-.02;
  for(int i=100;i<180;++i) {
    double prior=sim.bias[1];
    sim.simulate(sample,feedback,.01,.01*i);
    require(std::abs(sim.bias[1]-prior)<=.030000001,"swing bias slew exceeded");
  }
  require(std::abs(sim.bias[1]-.1*learned)<1e-10 && !sim.restored() &&
          sim.kp[1]==30 && sim.kp[0]==20,"opposing bias attenuation");
  sample.swing=-1; sample.load[0]=1; sample.q[1]=0;
  for(int i=180;i<260;++i) sim.simulate(sample,feedback,.01,.01*i);
  require(sim.restored() && std::abs(sim.bias[1]-learned)<1e-10,
          "swing compensation altered the learned support memory");
  sample.q[1]=1;
  bool rejected=false;
  try {sim.simulate(sample,feedback,.01,2.6);} catch(const r4::SafetyFault&) {rejected=true;}
  require(rejected,"simulated torque budget not enforced");
}

void testLiveHold(const std::string& profile, const std::string& speed) {
  const std::string keys="WS";
  const auto cfg=servoConfig();
  KeyboardServo live(parseTest({"sim","--online-stdin","--turn-profile",profile,"--speed",speed}),cfg);
  auto& plant = live.plant;
  const auto& c = live.source.planner.controller;
  const auto& w = plant.world;
  const auto runTick = [&]() {
    const int before = plant.tick;
    require(!live.step() && plant.tick == before+10, "idle clock stalled or tick skipped");
    require(std::abs(w.data->time - plant.tick*.001) < 1e-7, "plant and servo clocks differ");
  };
  int swings = 0;
  for (char key : keys) {
    const auto [mode, rounds] = decodeKey(key,c.options.profile);
    constexpr int count=2500; // 25 simulated seconds before each command
    const int startTick = live.source.tick;
    const auto target = live.source.sample.q;
    r4::Joints firstBias{};
    double minForce = 1e9;
    for (int i=1; i<=count; ++i) {
      runTick();
      require(plant.ref.q == target && plant.ref.swing < 0, "idle reference moved");
      if (i == 300) firstBias = plant.servo.bias;
      if (i < 300) continue;
      std::array<double,4> force{};
      for (int l=0; l<4; ++l) {
        force[l] = w.robot.footContactForce(l);
        require(std::isfinite(force[l]) && force[l] >= v0_r4::touchdown_force_threshold,
                "stationary support lost before the next command");
        minForce = std::min(minForce,force[l]);
      }
      if (i == 300 || i == 1000 || i == 2000 || i == count)
        std::cout << "HOLD before=" << key << " elapsed=" << i*.01
                  << " forces_N_FL_FR_RL_RR=" << r4::joined(force)
                  << " J6_bias=" << plant.servo.bias[5] << " J14_bias=" << plant.servo.bias[13] << '\n';
    }
    require(c.stage == Stage::OnlineIdle && !plant.gate, "idle not ready");
    if (!swings) {
      require(live.source.tick == startTick + count*10, "startup reference clock stopped");
      require(r4::maxError(firstBias,plant.servo.bias) > .01, "compensation stopped learning in idle");
    }
    const int start = plant.tick;
    require(live.source.planner.controller.queueKey(key), "command rejected");
    swings += 4*rounds;
    while (c.stage != Stage::OnlineIdle || c.completedCycles < swings) {
      require(plant.tick-start < 60000*rounds, "timed out returning to idle");
      runTick();
    }
    require(c.completedCycles == swings && c.segmentMaximumHoldBodyDrift == 0,
            "wrong step count or grounded propulsion");
    if (!c.options.wideTurnProfile())
      require(c.settleTurnForHold == !translationMode(mode), "classic turn hold leaked");
    require(c.supportHeightWeight() == (translationMode(mode) ? 1. : v0_r4::turn_ik_height_weight), "terminal turn hold not scoped to this key");
    const auto* rot=w.data->xmat+9*w.robot.baseBody;
    std::cout << "LIVE key=" << key << " yaw_deg=" << std::atan2(rot[3],rot[0])/kDeg << " swings=" << swings << " idle_min_N=" << minForce
              << " max_loss_s=" << plant.maximumSupportLoss
              << " max_torque_nm=" << plant.maximumTorque << '\n';
  }
  std::cout << "PASS: continuous idle, native bias learning and subsequent motion\n";
}
}

int main(int argc, char** argv) {
  try {
    if (argc==4 && std::string(argv[1])=="--live-hold") {
      testLiveHold(argv[2],argv[3]);
      return 0;
    }
    require(argc==1,"unexpected test flags");
    checkProfiles();
    checkServo();
    {
      char program[]="test", flag[]="--hardware-trajectory", path[]="must-not-exist.csv";
      char* args[]={program,flag,path};
      bool refused=false;
      try{(void)parseOptions(3,args);}catch(const std::exception&){refused=true;}
      require(refused,"simulation-only planner accepted a hardware export path");
    }
    {
      char executable[]="test", scriptFlag[]="--command-script", script[]="forward,backward";
      char* args[]={executable,scriptFlag,script};
      const auto parsed=parseOptions(3,args);
      require(parsed.commandScript.size()==2,"script parser dropped a command");
      require(!parsed.startLegSpecified&&parsed.startLeg==0,"script lost automatic first leg");
      char firstFlag[]="--start-leg", unsafe[]="FL";
      char* bad[]={executable,scriptFlag,script,firstFlag,unsafe};
      bool refused=false;
      try{(void)parseOptions(5,bad);}catch(const std::exception&){refused=true;}
      require(refused,"script bypassed keyboard first-leg admission");
    }
    Options baselineOptions;
    baselineOptions.segmented = true;
    Options onlineOptions;
    onlineOptions.onlineStdin = true;
    onlineOptions.turnAngle = v0_r4::online_turn_substep;
    Simulation baseline(baselineOptions), online(onlineOptions);
    require(online.controller.queueOnlineCommand(MotionMode::Forward), "W rejected");
    // Same physics and reference samples, not merely the same final position.
    for (int tick=0; tick<60000 && !baseline.controller.finished(); ++tick) {
      baseline.tick();
      online.tick();
      require((baseline.controller.targetAngles-online.controller.targetAngles).norm() < 1e-12,
              "keyboard forward no longer matches segmented baseline");
      require(std::abs(baseline.robot.desiredBaseX-online.robot.desiredBaseX) < 1e-12 &&
              std::abs(baseline.robot.desiredBaseY-online.robot.desiredBaseY) < 1e-12 &&
              std::abs(baseline.robot.desiredBaseYaw-online.robot.desiredBaseYaw) < 1e-12,
              "keyboard changed baseline body trajectory");
    }
    require(baseline.controller.finished() && online.controller.stage == Stage::OnlineIdle &&
            online.controller.completedCycles == 4, "one command did not finish at a stationary boundary");
    const Vec held = online.controller.targetAngles;
    for (int tick=0; tick<1000; ++tick) online.tick();
    require((online.controller.targetAngles-held).norm() < 1e-12, "idle changed joint references");
    require(online.controller.segmentMaximumHoldBodyDrift < 1e-12, "grounded body reference drift");
    // Offline automatic command boundaries must select the same leg as S,
    // not silently retain FL from the preceding forward command.
    baseline.controller.options.commandScript={MotionMode::Forward,MotionMode::Backward};
    baseline.controller.continueAfterRoundBoundary();
    require(baseline.controller.options.mode==MotionMode::Backward&&baseline.controller.legIndex==3,
            "offline backward boundary differs from keyboard automatic RR start");

    // Exercise actual queue/boundary routing without pretending this validates
    // the dynamics of an entire 90-degree turn.
    for (auto mode : {MotionMode::Left, MotionMode::Right}) {
      online.controller.selectNextOnlineStartLeg(3);
      require(online.controller.queueOnlineCommand(mode), "turn command rejected");
      require(online.controller.stage == Stage::SegmentReady && online.controller.legIndex == 3,
              "selected first leg or segmented route lost");
      require(online.controller.onlineQueue.size() == 8, "90-degree command is not nine subrounds");
      require(std::abs(9*online.controller.options.turnAngle/kDeg-90) < 1e-12, "turn target is not 90 degrees");
      while (!online.controller.onlineQueue.empty()) {
        online.controller.completedCycles += 4;
        online.controller.continueAfterRoundBoundary();
        require(online.controller.stage == Stage::SegmentReady, "turn boundary entered grounded motion");
      }
      online.controller.continueAfterRoundBoundary();
      require(online.controller.stage == Stage::OnlineIdle, "turn did not return to hold");
    }
    require(online.controller.queueOnlineCommand(MotionMode::Backward), "S rejected");
    require(online.controller.stage == Stage::SegmentReady && online.controller.legIndex == 3,
            "backward did not use segmented RR start");
    online.controller.requestOnlineStop();
    online.controller.continueAfterRoundBoundary();
    require(online.controller.finished() && online.controller.onlineQueue.empty(), "Q did not stop at boundary");
    // The grounded no-forward correction contract must rotate with heading.
    // World-X-only freezing silently violates it after turning 90 degrees.
    online.controller.stage=Stage::OnlineIdle;
    for(double yaw : {90*kDeg,-90*kDeg,30*kDeg}) {
      online.robot.desiredBaseYaw=yaw;
      online.robot.baseFeedback=Vec3(.001,.002,0);
      const auto base=Eigen::Map<const Vec3>(online.data->xpos+3*online.robot.baseBody);
      online.robot.desiredBaseX=base.x()+.02;
      online.robot.desiredBaseY=base.y()+.01;
      const Vec2 before=rotate(online.robot.baseFeedback.head<2>(),-yaw);
      online.controller.updateReferenceIK(.001);
      const Vec2 after=rotate(online.robot.baseFeedback.head<2>(),-yaw);
      require(std::abs(after.x()-before.x())<1e-12,"grounded correction moved longitudinally after yaw");
      require(std::abs(after.y()-before.y())>1e-9,"grounded lateral stabilisation was disabled");
    }
    std::cout << "PASS: keyboard forward equals segmented baseline at every tick; holds, turn queue, leg selection and stop routing\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
