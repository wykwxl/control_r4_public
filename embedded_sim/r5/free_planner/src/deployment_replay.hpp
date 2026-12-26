// Offline keyboard replay uses the exact same options and reference stream
// as the viewer. No board configuration reader or hardware export path.
#pragma once
std::vector<r4::Reference> planReplay(const Options& options) {
  ReferenceStream source(options);
  auto& world = source.planner;
  std::vector<r4::Reference> refs{source.sample};
  while (!source.last() && source.tick < options.cycles*15000+10000) {
    source.advance();
    refs.push_back(source.sample);
  }
  if (!source.last()) throw std::runtime_error("reference planner did not finish");
  std::cout<<"REFERENCE_READY samples="<<refs.size()<<" grounded_body_drift="
           <<world.controller.segmentMaximumHoldBodyDrift
           <<" max_j1_trim_deg="<<source.trim.peak/kDeg
           <<" planner_contact_margin_m="<<world.controller.minimumContactMargin
           <<" planner_yaw_error_deg="<<world.controller.maximumYawTrackingError/kDeg
           <<" terminal_latches="<<world.controller.segmentTerminalLatches
           <<" terminal_revocations="<<world.controller.segmentTerminalRevocations<<'\n';
  return refs;
}

int runReplay(const Options& options,const r4::Config& config) {
  std::cout << "SERVO_REPLAY speed=" << options.speedName()
            << " turn_round_deg=" << options.turnAngle/kDeg
            << " first_step_m=" << options.translationStep()
            << " swing_kp=" << r4::joined(config.swingKp)
            << " hardware_io=false\n";
  const auto refs=planReplay(options);
  for (const auto& ref : refs) validateNativeReference(ref);
  const auto gates=r4::supportPlan(refs,config,"R5_1");
  double requestedYaw=0;
  for(auto mode:options.commandScript)
    requestedYaw+=(mode==MotionMode::Left ? 1 : mode==MotionMode::Right ? -1 : 0)*options.turnAngle;
  ServoSimulation sim(options, config, options.log);
  auto& world = sim.world;
  const Vec2 initialBase = Eigen::Map<const Vec3>(world.data->xpos + 3*world.robot.baseBody).head<2>();
  for (std::size_t i = 0; i < refs.size(); ++i) {
    while (!sim.advance(refs[i], i, gates.after[i] != 0)) {}
  }
  const double* rotation = world.data->xmat + 9*world.robot.baseBody;
  sim.clearance.observe(-1);
  std::cout<<"REPLAY_COMPLETE max_error_deg="<<sim.maximumError<<" max_torque_nm="<<sim.maximumTorque
    <<" max_bias_nm="<<sim.maximumBias<<" target_lift_deg="<<r4::joined(sim.targetLift)
    <<" measured_lift_deg="<<r4::joined(sim.measuredLift)
    <<" sole_peak_m="<<r4::joined(sim.clearance.maximum)
    <<" sole_min_swing_peak_m="<<r4::joined(sim.clearance.minimumPeak)
    <<" completed_swings="<<sim.clearance.swings[0]<<','<<sim.clearance.swings[1]<<','
    <<sim.clearance.swings[2]<<','<<sim.clearance.swings[3]
    <<" target_yaw_deg="<<requestedYaw/kDeg
    <<" final_yaw_deg="<<std::atan2(rotation[3],rotation[0])/kDeg
    <<" final_yaw_error_deg="<<angleDifference(requestedYaw,std::atan2(rotation[3],rotation[0]))/kDeg
    <<" max_roll_deg="<<sim.maximumRoll<<" max_pitch_deg="<<sim.maximumPitch
    <<" max_stance_drift_mm="<<sim.maximumStanceDrift*1000
    <<" max_support_loss_s="<<sim.maximumSupportLoss
    <<" replay_time_s="<<sim.tick*.001<<" hold_time_s="<<sim.holdTicks*.001
    <<std::setprecision(9)
    <<" base_dx_m="<<world.data->xpos[3*world.robot.baseBody]-initialBase.x()
    <<" base_dy_m="<<world.data->xpos[3*world.robot.baseBody+1]-initialBase.y()
    <<" average_world_x_m_s="<<(world.data->xpos[3*world.robot.baseBody]-initialBase.x())/(sim.tick*.001)
    <<" hardware_validated=false\n";
  return 0;
}
