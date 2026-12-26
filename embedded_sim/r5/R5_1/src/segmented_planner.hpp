// 功能与用途：为单足规划加入准备、抬腿前和落脚后的静止标记及锚点过渡，供实机逐段放行。
// Included inside Controller. Opt-in forward segmentation; no pump/valve I/O.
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
bool segmentAnchorCounted = false;
std::array<FootTarget, 4> segmentBodyAnchors{};
std::array<FootTarget, 4> segmentBodyMeasuredAnchors{};
Vec2 segmentHeldBody = Vec2::Zero();
double segmentHeldYaw = 0;

double segmentResumeScale(double dt) {
  // Frozen holds can leave an IK/feedback residual. Reopen the existing
  // reference speed cap smoothly instead of applying it fully in one tick.
  segmentResumeElapsed = std::min(segmentResumeSeconds, segmentResumeElapsed+dt);
  return smooth(segmentResumeElapsed/segmentResumeSeconds);
}
bool segmentHolding() const {
  return stage == Stage::SegmentReady || stage == Stage::SegmentBeforeLift ||
         stage == Stage::SegmentLanded;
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
  ++completedCycles;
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
    const double u = smooth(phaseTime/segmentAnchorSeconds);
    stance[legIndex].position = landingBlendStart.position +
        u*(landingBlendEnd.position-landingBlendStart.position);
    if (phaseTime >= segmentAnchorSeconds) {
      stance[legIndex] = landingBlendEnd;
      if (!segmentAnchorCounted) {
        if (completedCycles < options.cycles) ++completedAnchorTransfers;
        segmentAnchorCounted = true;
      }
      if (segmentReferenceStable >= .10) {
        landingBlendLeg = -1;
        segmentHold(Stage::SegmentLanded);
        return;
      }
    }
    if (phaseTime >= segmentSettleTimeout)
      throw std::runtime_error("segmented landing reference did not settle; no hold marker exported");
    updateReferenceIK(dt);
  } else if (phaseTime >= segmentMarkerSeconds) {
    if (stage == Stage::SegmentBeforeLift) {
      segmentResumeElapsed = 0;
      beginSwing();
    }
    else if (stage == Stage::SegmentLanded && completedCycles >= options.cycles) {
      stage = Stage::Done; gaitFinishTime = time; reportedStage = false;
    } else {
      if (stage == Stage::SegmentLanded)
        legIndex = kGaitOrder[completedCycles % kGaitOrder.size()];
      landingBlendLeg = -1;
      segmentBodyAnchors = stance;
      segmentBodyMeasuredAnchors = robot.feet(robot.data);
      segmentResumeElapsed = 0;
      beginBodyShift();
    }
  }
}
void recordSegment(const Vec &oldTarget, double dt) {
  if (!options.segmented) return;
  const double rate = (targetAngles-oldTarget).cwiseAbs().maxCoeff()/dt;
  const bool settling = stage == Stage::BodySettle || stage == Stage::SegmentLandingSettle;
  segmentReferenceStable = settling && rate <= .1*kDeg ? segmentReferenceStable+dt : 0;
  if (segmentHolding()) {
    segmentMaximumStopRate = std::max(segmentMaximumStopRate, rate);
    const Vec2 body(robot.desiredBaseX, robot.desiredBaseY);
    segmentMaximumHoldBodyDrift = std::max(segmentMaximumHoldBodyDrift,
        std::max((body-segmentHeldBody).norm(), std::abs(robot.desiredBaseYaw-segmentHeldYaw)));
  }
  if (stage == Stage::BodyShift || stage == Stage::BodySettle) {
    const auto measured=robot.feet(robot.data);
    for (int s=0;s<4;++s)
    {
      segmentMaximumAnchorMutation = std::max(segmentMaximumAnchorMutation,
          (stance[s].position-segmentBodyAnchors[s].position).norm());
      segmentMaximumMeasuredSupportDrift = std::max(segmentMaximumMeasuredSupportDrift,
          (measured[s].position-segmentBodyMeasuredAnchors[s].position).norm());
    }
    segmentMaximumIKResidual = std::max(segmentMaximumIKResidual, robot.lastIkPositionError);
    if (segmentMaximumAnchorMutation > 1e-12)
      throw std::runtime_error("segmented body shift changed a sealed foot reference");
  }
}
