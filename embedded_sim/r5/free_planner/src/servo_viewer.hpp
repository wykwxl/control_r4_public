// Keyboard control feeds a rolling reference to the same plant as the replay.
// No driver, serial port, valve or pressure service is created here.
#pragma once

struct KeyboardServo {
  ReferenceStream source;
  ServoSimulation plant;
  std::size_t index = 0;
  r4::Reference current;
  bool final = false;
  int idleSamples = 0;
  static constexpr int endHoldSamples = 100; // one second, as in finite replay

  KeyboardServo(const Options& options, const r4::Config& config)
      : source(options), plant(options, config, options.log) {}

  // Only one sample of lookahead is needed for the R5_1 unload boundary.
  // Never advance the planner, or lose a swing sample, while waiting for PD
  // gains, speed, tracking error and support torque margin to settle.
  bool step() {
    // Idle holds the target. Both dynamics and native load learning stay live.
    bool gateAfter = false;
    if (!plant.gate) {
      current = source.sample;
      validateNativeReference(current);
      final = source.last();
      if (final) {
        gateAfter = true;
      } else {
        source.advance();
        const auto& next = source.sample;
        gateAfter = next.swing >= 0 && current.swing != next.swing;
        if (gateAfter && r4::maxError(current.q, next.q) > plant.config.gateStep)
          throw std::runtime_error("too large a reference step before unloading");
        // Check completion once after a command, never during initial idle.
        if (source.planner.controller.completedCycles > 0 &&
            current.phase == "online_idle" && next.phase == "online_idle") {
          if (idleSamples < endHoldSamples && ++idleSamples == endHoldSamples)
            gateAfter = true;
        } else idleSamples = 0;
      }
      if (gateAfter && (!r4::allSupport(current.load) ||
                        r4::largestSpeed(current.dq) > plant.config.gateRefSpeed))
        throw std::runtime_error("expected a stationary all-support boundary");
    }
    if (!plant.advance(current, index, gateAfter)) return false;
    ++index;
    return final;
  }

  void draw(Viewer& viewer) const {
    const auto& c = source.planner.controller;
    const auto& w = plant.world;
    const auto& ref = plant.tick ? plant.ref : source.sample;
    const auto* rot = w.data->xmat + 9*w.robot.baseBody;
    const Vec angles = w.robot.jointAngles(w.data.get());
    const char* phase = plant.holding ? "Support check" :
        ref.phase == "online_idle" ? (c.completedCycles && idleSamples < endHoldSamples ?
                                     "Settling" : "Ready   /   live hold") :
        ref.phase == "R5_STAGE_READY" ? "Preparing" :
        ref.phase == "R5_STAGE_LANDING_SETTLE" ? "Landing settle" :
        ref.phase == "R5_STAGE_LANDED" ? "Landed" : ref.phase.c_str();
    std::ostringstream state;
    state << "R5_1  /  Servo SIM  /  " << c.options.turnAngle/kDeg << " deg per round   /   W " << c.options.speedName() << "\n"
          << (viewer.paused ? "PAUSED   " : "") << phase;
    if (ref.swing >= 0) state << "   " << shortLegName(ref.swing);
    if (plant.holding) state << "   " << std::fixed << std::setprecision(2) << plant.elapsed << " s";
    if (c.onlineStopRequested) state << "   Stopping";
    else if (ref.phase != "online_idle" && ref.phase != "startup" && ref.phase != "settle")
      state << "   " << modeName(c.options.mode);
    state << "\nQueued rounds   " << c.onlineQueue.size() << "     Next leg   "
          << (c.pendingOnlineStartLeg < 0 ? "auto" : shortLegName(c.pendingOnlineStartLeg))
          << "\nYaw   " << std::fixed << std::setprecision(1) << std::atan2(rot[3],rot[0])/kDeg
          << " deg     Time   " << plant.tick*.001 << " s";
    if (c.onlineNotice) state << "\n" << c.onlineNotice;
    const auto viewport = viewer.render(w.model.get(), w.data.get());
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, state.str().c_str(), nullptr, &viewer.context);
    mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport,
        "W / S   Move     A / D   90 deg    Z / C   30 deg    1-4   FL / FR / RL / RR\n"
        "Space   Pause     Q   Stop after round     Esc   Close", nullptr, &viewer.context);

    // Render the measured joints and clearance from the motor world.
    const auto number = [](double x, int digits) {
      std::ostringstream out;
      out << std::fixed << std::setprecision(digits) << x;
      return out.str();
    };
    const auto row = [&](int i, const std::array<std::string,7>& cells) {
      constexpr int widths[]{88, 92, 92, 115, 98, 96, 82};
      int left = viewport.width - 675;
      const bool active = i > 0 && ref.swing == i-1;
      for (int col = 0; col < 7; ++col) {
        const mjrRect cell{left, viewport.height-12-32*(i+1), widths[col], 32};
        mjr_label(cell, mjFONT_NORMAL, cells[col].c_str(),
                  .04f, active ? .39f : .10f, active ? .42f : .16f, .93f,
                  i ? 1.f : .60f, .96f, 1.f, &viewer.context);
        left += widths[col];
      }
    };
    row(0, {"Lift", "Ref deg", "Sim deg", "Kp / Kd", "Bias Nm", "Sole mm", "Fz N"});
    for (int leg = 0; leg < 4; ++leg) {
      const int j = 4*leg+1;
      row(leg+1, {std::string(shortLegName(leg)) + " J" + std::to_string(j+1),
                  number(ref.q[j]/kDeg,1), number(angles[j]/kDeg,1),
                  number(plant.tick ? plant.servo.kp[j] : plant.config.stanceKp[j],1)+" / "+
                  number(plant.tick ? plant.servo.kd[j] : plant.config.stanceKd[j],2),
                  number(plant.servo.bias[j],2), number(w.soleHeight(leg)*1000,1),
                  number(w.robot.footContactForce(leg),1)});
    }
    viewer.present();
  }
};

int runServoViewer(const Options& options) {
  if (options.model != V0_R4_1_MODEL)
    throw std::runtime_error("online native Servo simulation requires the bound R5 model");
  const auto config = servoConfig();
  KeyboardServo live(options, config);
  auto& controller = live.source.planner.controller;
  Viewer viewer(live.plant.world.model.get());
  glfwSetWindowSizeLimits(viewer.window, 1100, 640, GLFW_DONT_CARE, GLFW_DONT_CARE);
  viewer.camera.distance = 1.55;
  glfwSetWindowTitle(viewer.window, options.wideTurnProfile()
      ? "ClimbRobo R5_1 | Native Servo SIM | 30 deg/round | A/D 90 | Z/C 30"
      : "ClimbRobo R5_1 | Native Servo SIM | 15 deg/round | A/D 90 | Z/C 30");
  // Schedule rendering separately. VSync must not add a screen refresh
  // interval to each 10 ms motor command.
  glfwSwapInterval(0);
  std::cout << "ONLINE_READY turn_rounds=" << turnRounds(options.profile)
            << " turn_round_deg=" << options.turnAngle/kDeg
            << " display=native_servo speed=" << options.speedName()
            << " rate_hz=" << config.rate << " physics_hz=1000"
            << " swing_bias_scale=" << v0_r4::servo::swing_bias_scale
            << " swing_bias_slew_nm_s=" << v0_r4::servo::swing_bias_slew
            << " support_limit_nm=" << config.integralLimit
            << " grounded_body_reference=hold idle_clock=running no_hardware_io=true no_suction_model=true\n"
            << "NATIVE_PD stance_kp=" << r4::joined(config.stanceKp)
            << " stance_kd=" << r4::joined(config.stanceKd)
            << " swing_kp=" << r4::joined(config.swingKp)
            << " swing_kd=" << r4::joined(config.swingKd) << std::endl;
  double nextTick = glfwGetTime(), nextFrame = nextTick;
  while (!glfwWindowShouldClose(viewer.window)) {
    glfwPollEvents();
    processViewerKeys(viewer, controller);
    processOnlineInput(controller);
    if (glfwWindowShouldClose(viewer.window)) break;
    const double now = glfwGetTime();
    if (viewer.paused && !controller.onlineStopRequested) {
      live.draw(viewer);
      glfwWaitEventsTimeout(1./30);
      nextFrame = nextTick = glfwGetTime();
      continue;
    }
    viewer.paused = false;
    if (now < nextTick) {
      glfwWaitEventsTimeout(nextTick - now);
      continue;
    }
    if (live.step()) break;
    // A slow frame may delay the display but must never skip a physics step.
    nextTick = std::max(nextTick + .01, now - .05);
    if (now >= nextFrame) {
      live.draw(viewer);
      nextFrame = now + 1./30;
    }
  }
  std::cout << "ONLINE_CLOSED native_time_s=" << live.plant.tick*.001
            << " hold_time_s=" << live.plant.holdTicks*.001
            << " max_torque_nm=" << live.plant.maximumTorque
            << " max_bias_nm=" << live.plant.maximumBias
            << " measured_lift_deg=" << r4::joined(live.plant.measuredLift)
            << " grounded_body_drift=" << controller.segmentMaximumHoldBodyDrift << '\n';
  return 0;
}
