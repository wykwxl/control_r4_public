// 功能与用途：为单足规划加入释放前和落脚后的静止标记及锚点过渡，供实机逐段放行。
// Included inside Controller. Shared by forward export and keyboard planning;
// no pump/valve I/O and no body propulsion while grounded.
// Holds here are short export markers. The native motor session later waits
// indefinitely at their ends until a matching explicit continuation arrives.
static constexpr double segmentMarkerSeconds = .10;
static constexpr double segmentAnchorSeconds = .50;
static constexpr double segmentSettleTimeout = 2.50;
static constexpr double segmentResumeSeconds = .10;
double segmentReferenceStable = 0;
double segmentResumeElapsed = segmentResumeSeconds;
double segmentMaximumAnchorMutation = 0;
double segmentMaximumIKResidual = 0;
double segmentMaximumMeasuredSupportDrift = 0;
double segmentMaximumStopRate = 0;
double segmentMaximumHoldBodyDrift = 0;
struct SegmentPeak {
  double metres = 0.0;
  double timeSeconds = 0.0;
  MotionMode direction = MotionMode::Forward;
  Stage phase = Stage::Startup;
  int swingNumber = 0;
  int swingLeg = -1;
  int foot = -1;
};
SegmentPeak segmentSwingIkPeak;
SegmentPeak segmentSupportIkPeak;
SegmentPeak segmentSupportDriftPeak;
bool segmentAnchorCounted = false;
bool settleTurnForHold = false;
bool segmentTerminalFeedbackHeld = false;
double segmentTerminalStable = 0;
double startStable = 0;
int segmentTerminalLatches = 0;
int segmentTerminalRevocations = 0;
std::array<FootTarget, 4> segmentBodyAnchors{};
std::array<FootTarget, 4> segmentBodyMeasuredAnchors{};
Vec2 segmentHeldBody = Vec2::Zero();
double segmentHeldYaw = 0;

// At the end of a turn, lateral IK residuals can leave the four intended
// contact heights uneven. Prioritise height during the final anchor blend
// and release that priority smoothly on the next lift. XY stays anchored.
double supportHeightWeight() const {
  if (options.wideTurnProfile()) {
    // Preserve vertical contact priority through the first diagonal after
    // a wide left turn. Blend it out during the next unloaded lift.
    const double high = options.footTeleop ? 20. : v0_r4::turn_ik_height_weight;
    // Keep the loaded diagonal level when exiting a turn into reverse.
    // Only the support IK cost changes. The Servo gains stay fixed.
    if (!translationMode(options.mode) || options.handover.keepHeight) return high;
    if (options.firstForwardAfterLeft) {
      // At touchdown completedCycles already counts the current foot.
      const int step = (roundStep() + (swingMotion(stage) ? 0 : 3)) % 4;
      if (step < 2) return high;
      if (step == 2 && swingMotion(stage))
        return 1. + (high-1.)*(1.-smooth(swingProgress()/v0_r4::lift_fraction));
    }
    // Right turns and reverse exits use the same timing as the lateral blend.
    return 1. + (high-1.)*smooth(turnExitRemaining/v0_r4::keyboard_turn_exit_time);
  }
  constexpr double transferWeight = 2.0;
  const bool longTurn = options.footTeleop && tele.prioritizeHeight;
  if (longTurn && !settleTurnForHold) {
    const double blend = tele.step == 0 && swingMotion(stage)
        ? smooth(swingProgress()/v0_r4::lift_fraction) : 1.;
    return 1. + (transferWeight-1.)*blend;
  }
  if (!settleTurnForHold) return 1.0;
  constexpr double holdWeight = 10.0;
  double blend = 1.0;
  if (stage == Stage::SegmentLandingSettle) blend = smooth(phaseTime/segmentAnchorSeconds);
  else if (swingMotion(stage)) blend = 1.0-smooth(swingProgress()/v0_r4::lift_fraction);
  const double from = longTurn && stage == Stage::SegmentLandingSettle ? transferWeight : 1.;
  return from + (holdWeight-from)*blend;
}

bool terminalHoldEnabled() const {
  return options.forwardTerminalHold && options.forwardRefinementActive();
}
bool compactForward() const {
  // Restrict to the tested automatic FL order and default stride. An
  // explicitly selected other leg, or any prior turn, keeps the old timing.
  return terminalHoldEnabled() && !options.stepSpecified && startsFL();
}
bool forwardStartPending() const {
  if (!options.onlineStdin) return compactForward();
  // options.mode is a default until the first queued key is consumed.
  return !onlineQueue.empty() && onlineQueue.front().mode == MotionMode::Forward &&
         onlineQueue.front().startLeg == 0 && options.forwardTerminalHold &&
         options.forwardRefinementAllowed && !options.stepSpecified;
}
bool landingConfirmed(bool ready) const {
  return ready && segmentReferenceStable >= .10 &&
         (!compactForward() || segmentTerminalStable >= v0_r4::forward_confirm_time);
}
bool segmentTerminalReady() const {
  // These are SIMULATION observations, not invented hardware contact inputs.
  // Real motor position/speed/bias/headroom gates are still applied separately.
  const Vec q = robot.jointAngles(robot.data), dq = robot.jointSpeeds(robot.data);
  if (!q.allFinite() || !dq.allFinite() ||
      (q-targetAngles).cwiseAbs().maxCoeff() > 5*kDeg ||
      dq.cwiseAbs().maxCoeff() > 2*kDeg) return false;
  const double* rotation = robot.data->xmat + 9*robot.baseBody;
  if (!std::isfinite(rotation[6]) || !std::isfinite(rotation[7]) || !std::isfinite(rotation[8])) return false;
  const double roll = std::atan2(rotation[7], rotation[8]);
  const double pitch = std::asin(std::clamp(-rotation[6], -1., 1.));
  if (std::abs(roll) > 3*kDeg || std::abs(pitch) > 3*kDeg) return false;
  for (int s=0; s<4; ++s) {
    if (!(robot.footContactForce(s) >= v0_r4::touchdown_force_threshold)) return false;
    const double* sole = robot.data->geom_xmat + 9*robot.leg[s].soleGeom;
    if (!(sole[8] >= std::cos(5*kDeg))) return false;
  }
  return true;
}
void updateTerminalFeedbackHold(double dt, bool ready) {
  segmentTerminalStable = ready ? segmentTerminalStable + dt : 0;
  if (segmentTerminalFeedbackHeld && !ready) {
    segmentTerminalFeedbackHeld = false;
    segmentReferenceStable = 0;
    ++segmentTerminalRevocations;
  }
  // Provisional capture only. IK continues. Never advance from this flag
  // alone: both the pose and the reference must pass their full dwell.
  const double captureTime = compactForward() ? v0_r4::forward_capture_time : .10;
  if (!segmentTerminalFeedbackHeld && segmentTerminalStable >= captureTime) {
    segmentTerminalFeedbackHeld = true;
    ++segmentTerminalLatches;
  }
}

double segmentResumeScale(double dt) {
  // Frozen holds can leave an IK/feedback residual. Reopen the existing
  // reference speed cap smoothly instead of applying it fully in one tick.
  segmentResumeElapsed = std::min(segmentResumeSeconds, segmentResumeElapsed+dt);
  return smooth(segmentResumeElapsed/segmentResumeSeconds);
}
bool segmentHolding() const {
  return stage == Stage::SegmentReady || stage == Stage::SegmentLanded;
}
void segmentHold(Stage next) {
  stage = next; phaseTime = 0; reportedStage = false;
  segmentHeldBody = Vec2(robot.desiredBaseX, robot.desiredBaseY);
  segmentHeldYaw = robot.desiredBaseYaw;
}
void segmentLanding(const Vec3 &actualLanding) {
  // Complete the new foot's reference transfer while the body is held,
  // before the operator is allowed to establish suction and move the body.
  landingBlendLeg = legIndex;
  landingBlendStart = swingEnd;
  landingBlendEnd = swingEnd;
  landingBlendEnd.position = actualLanding;
  landingBlendEnd.position.z() = 0;
  segmentAnchorCounted = false;
  segmentTerminalFeedbackHeld = false;
  segmentTerminalStable = 0;
  ++completedCycles;
  if (options.footTeleop) ++tele.step;
  // Latch at touchdown so a key arriving during settling cannot step the IK cost.
  settleTurnForHold = options.footTeleop ? (!translationMode(options.mode) && roundStep() == 0) :
      options.servoProfile() && !translationMode(options.mode) && completedCycles % 4 == 0 &&
      ((options.onlineStdin && onlineQueue.empty()) ||
       (options.keyScript && completedCycles == options.cycles));
  if (completedCycles % 4 == 0) {
    const double progress = measuredProgress();
    minimumRoundAdvance = std::min(minimumRoundAdvance, progress-lastRoundProgress);
    lastRoundProgress = progress;
  }
  landingTransitionEnd = time + segmentSettleTimeout;
  segmentReferenceStable = 0;
  stage = Stage::SegmentLandingSettle; phaseTime = 0; reportedStage = false;
  segmentHeldBody = Vec2(robot.desiredBaseX, robot.desiredBaseY);
  segmentHeldYaw = robot.desiredBaseYaw;
}
void updateSegment(double dt) {
  phaseTime += dt;
  if (stage == Stage::SegmentLandingSettle) {
    const bool turn = options.wideTurnProfile() && !translationMode(options.mode);
    const double anchorTime = turn ? v0_r4::turn_anchor_seconds :
        (compactForward() ? v0_r4::forward_anchor_time : segmentAnchorSeconds);
    const double u = smooth(phaseTime/anchorTime);
    stance[legIndex].position = landingBlendStart.position +
        u*(landingBlendEnd.position-landingBlendStart.position);
    if (phaseTime >= anchorTime) {
      stance[legIndex] = landingBlendEnd;
      if (!segmentAnchorCounted) {
        if (options.onlineStdin || completedCycles < options.cycles) ++completedAnchorTransfers;
        segmentAnchorCounted = true;
      }
      const bool ready = !terminalHoldEnabled() || segmentTerminalReady();
      if (terminalHoldEnabled()) updateTerminalFeedbackHold(dt, ready);
      if (landingConfirmed(ready)) {
        landingBlendLeg = -1;
        segmentHold(Stage::SegmentLanded);
        return;
      }
    }
    if (phaseTime >= segmentSettleTimeout)
      throw std::runtime_error("segmented landing reference did not settle; no hold marker exported");
    updateReferenceIK(dt, !segmentTerminalFeedbackHeld);
  } else if (phaseTime >= (compactForward() ? v0_r4::forward_marker_time : segmentMarkerSeconds)) {
    if (stage == Stage::SegmentLanded && !options.onlineStdin && completedCycles >= options.cycles) {
      stage = Stage::Done; gaitFinishTime = time; reportedStage = false;
    } else if (stage == Stage::SegmentLanded && completedCycles % 4 == 0 &&
               (options.onlineStdin || !options.commandScript.empty())) {
      continueAfterRoundBoundary();
    } else {
      if (stage == Stage::SegmentLanded)
        legIndex = kGaitOrder[(gaitOrderOffset + completedCycles) % kGaitOrder.size()];
      landingBlendLeg = -1;
      segmentBodyAnchors = stance;
      segmentBodyMeasuredAnchors = robot.feet(robot.data);
      segmentResumeElapsed = 0;
      beginSegmentedSwingAdvance();
    }
  }
}
void recordSegmentPeak(SegmentPeak &peak, double metres, int foot) {
  if (std::isfinite(metres) && (peak.foot < 0 || metres > peak.metres))
    peak = {metres, time, options.mode, stage, completedCycles + 1, legIndex, foot};
}

void recordSwingIkPeaks() {
  for (int foot = 0; foot < 4; ++foot) {
    auto &peak = foot == legIndex ? segmentSwingIkPeak : segmentSupportIkPeak;
    recordSegmentPeak(peak, robot.lastIkPositionErrorByLeg[foot], foot);
  }
}

void recordSegment(const Vec &oldTarget, double dt) {
  if (!options.airborneBodyMotion()) return;
  const double rate = (targetAngles-oldTarget).cwiseAbs().maxCoeff()/dt;
  const bool settling = stage == Stage::SegmentLandingSettle;
  segmentReferenceStable = settling && rate <= .1*kDeg ? segmentReferenceStable+dt : 0;
  if (segmentHolding() || stage == Stage::OnlineIdle)
    segmentMaximumStopRate = std::max(segmentMaximumStopRate, rate);
  if (segmentHolding() || stage == Stage::OnlineIdle || stage == Stage::SegmentLandingSettle) {
    const Vec2 body(robot.desiredBaseX, robot.desiredBaseY);
    segmentMaximumHoldBodyDrift = std::max(segmentMaximumHoldBodyDrift,
        std::max((body-segmentHeldBody).norm(), std::abs(robot.desiredBaseYaw-segmentHeldYaw)));
    if (segmentMaximumHoldBodyDrift > 1e-12)
      throw std::runtime_error("grounded segment changed the held body reference");
  }
  if (swingMotion(stage)) {
    const auto measured=robot.feet(robot.data);
    for (int s = 0; s < 4; ++s) {
      if (s == legIndex) continue;
      segmentMaximumAnchorMutation = std::max(segmentMaximumAnchorMutation,
          (stance[s].position-segmentBodyAnchors[s].position).norm());
      const double drift = (measured[s].position-segmentBodyMeasuredAnchors[s].position).norm();
      segmentMaximumMeasuredSupportDrift = std::max(segmentMaximumMeasuredSupportDrift, drift);
      recordSegmentPeak(segmentSupportDriftPeak, drift, s);
    }
    segmentMaximumIKResidual = std::max(segmentMaximumIKResidual, robot.lastIkPositionError);
    if (segmentMaximumAnchorMutation > 1e-12)
      throw std::runtime_error("segmented body shift changed a sealed foot reference");
  }
}

void printSegmentPeak(const char *metric, const SegmentPeak &peak) const {
  if (peak.foot < 0) return;
  std::cout << "SEGMENT_PEAK metric=" << metric
            << " value_m=" << peak.metres
            << " direction=" << modeName(peak.direction)
            << " swing_number=" << peak.swingNumber
            << " swing_leg=" << shortLegName(peak.swingLeg)
            << " foot=" << shortLegName(peak.foot)
            << " phase=" << stageName(peak.phase)
            << " time_s=" << peak.timeSeconds << '\n';
}
