#pragma once
// Export only angles, their 100 Hz difference, and planned support. Unique
// ground markers keep this reference out of the existing fixed-chain entry.
class FreeReference {
  std::filesystem::path path_, temporary_;
  std::ofstream out_;
  Vec previous_;
  TurnTrim trim_;
  r4::Reference previousTrimmed_{};
  double previousTime_ = 0;
  int lastLanded_ = -1;
public:
  explicit FreeReference(const std::string &path) : path_(path) {
    if (path.empty()) return;
    temporary_ = path + ".partial";
    if (std::filesystem::exists(path_) || std::filesystem::exists(temporary_))
      throw std::runtime_error("free reference output already exists");
    out_.open(temporary_);
    if (!out_) throw std::runtime_error("cannot create free reference");
    out_ << "# im6014_r4_trajectory version=R5_1 schema=1 rate_hz=100 model_sha256=" R5_MODEL_SHA "\n";
    out_ << "t_s,phase,swing_leg";
    for (const char *suffix : {"_q_cmd_rad", "_dq_cmd_rad_s", "_tau_ff_nm"})
      for (const auto &leg : kLegs) for (int joint = 1; joint <= 4; ++joint)
        out_ << ',' << leg << "_j" << joint << suffix;
    for (const auto &leg : kLegs) out_ << ',' << leg << "_support";
    out_ << '\n' << std::setprecision(17);
  }

  ~FreeReference() {
    if (!temporary_.empty()) {
      out_.close();
      std::error_code ignored;
      std::filesystem::remove(temporary_, ignored);
    }
  }

  void sample(const Controller &controller, double time) {
    if (path_.empty()) return;
    const Stage stage = controller.stage;
    const bool swing = swingMotion(stage);
    const bool namedLeg = swing || stage == Stage::SegmentLandingSettle || stage == Stage::SegmentLanded;
    const char *phase = stageName(stage);
    int leg = namedLeg ? controller.legIndex : -1;
    if (stage == Stage::SegmentLanded) lastLanded_ = leg;
    if (stage == Stage::SegmentReady || stage == Stage::SegmentLanded) {
      // The next round's ready marker extends the previous stationary hold.
      if (controller.options.motorCycles > 1 && controller.completedCycles == 0)
        phase = controller.options.commandScript.front() == MotionMode::Forward
            ? "R5_STAGE_V3_W_READY" : "R5_STAGE_V3_S_READY";
      else if (controller.options.v3Reference)
        phase = controller.completedCycles == 0 ? "R5_STAGE_V3_READY" : "R5_STAGE_V3_LANDED";
      else
        phase = controller.completedCycles == 0 ? "R5_STAGE_FREE_READY" : "R5_STAGE_FREE_LANDED";
      leg = lastLanded_;
    }
    out_ << time << ',' << phase << ',' << leg;
    Vec angles = controller.targetAngles;
    // Apply the same 100 Hz turn trim as the V3 replay before deriving CSV speeds.
    if (controller.options.v3Reference && controller.options.wideTurnProfile() &&
        !translationMode(controller.options.mode)) {
      auto next = replayReference(controller, previous_, time);
      if (previous_.size()) trim_.apply(controller, next, previousTrimmed_);
      previousTrimmed_ = next;
      for (int j = 0; j < 16; j += 4) angles[j] = next.q[j];
    }
    for (int joint = 0; joint < 16; ++joint) out_ << ',' << angles[joint];
    for (int joint = 0; joint < 16; ++joint)
      out_ << ',' << (previous_.size() ? (angles[joint]-previous_[joint])/(time-previousTime_) : 0.0);
    for (int joint = 0; joint < 16; ++joint) out_ << ",0";
    for (int foot = 0; foot < 4; ++foot) out_ << ',' << (swing && foot == leg ? 0 : 1);
    out_ << '\n';
    previous_ = angles;
    previousTime_ = time;
    if (!out_) throw std::runtime_error("free reference write failed");
  }

  void commit() {
    if (path_.empty()) return;
    out_.close();
    if (!out_) throw std::runtime_error("free reference close failed");
    std::filesystem::rename(temporary_, path_);
    temporary_.clear();
  }
};
