// 功能与用途：将单足规划目标采样为100Hz位置、速度和计划支撑CSV，力矩前馈固定为零。
#pragma once

// Integration only: sample the upstream angle targets at 100 Hz. Never export
// simulation feedback torque, gravity compensation, body feedback or gains.
class HardwareExport {
  std::string path_, temporary_;
  std::ofstream out_;
  Vec previous_;
  double previousTime_ = 0;
public:
  explicit HardwareExport(const std::string &path):path_(path) {
    if (path.empty()) return;
    if (std::filesystem::exists(path))
      throw std::runtime_error("hardware trajectory exists; choose a new output");
    const auto parent = std::filesystem::path(path).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent);
    temporary_ = path + ".partial";
    if (std::filesystem::exists(temporary_))
      throw std::runtime_error("hardware trajectory partial file exists");
    out_.open(temporary_);
    if (!out_) throw std::runtime_error("cannot create hardware trajectory");
    out_ << "# im6014_r4_trajectory version=R5_1 schema=1 rate_hz=100 model_sha256=" R5_MODEL_SHA "\n";
    out_ << "t_s,phase,swing_leg";
    for (const char *suffix : {"_q_cmd_rad", "_dq_cmd_rad_s", "_tau_ff_nm"})
      for (const auto &leg : kLegs) for (int j=1;j<=4;++j)
        out_ << ',' << leg << "_j" << j << suffix;
    for (const auto &leg : kLegs) out_ << ',' << leg << "_support";
    out_ << '\n' << std::setprecision(17);
  }
  ~HardwareExport() {
    if (!temporary_.empty()) {
      out_.close(); std::error_code ignored;
      std::filesystem::remove(temporary_, ignored);
    }
  }
  void sample(const Controller &c, double t) {
    if (path_.empty()) return;
    const Vec &q = c.targetAngles;
    Vec dq = Vec::Zero(16);
    if (previous_.size()) dq = (q-previous_)/(t-previousTime_);
    const bool swing = c.stage == Stage::SwingLift || c.stage == Stage::SwingTravel ||
                       c.stage == Stage::SwingLower || c.stage == Stage::Touchdown;
    const bool namedLeg = swing || c.stage == Stage::SegmentBeforeLift ||
                          c.stage == Stage::SegmentLandingSettle || c.stage == Stage::SegmentLanded;
    out_ << t << ',' << stageName(c.stage) << ',' << (namedLeg ? c.legIndex : -1);
    for (int j=0;j<16;++j) out_ << ',' << q[j];
    for (int j=0;j<16;++j) out_ << ',' << dq[j];
    for (int j=0;j<16;++j) out_ << ",0";
    for (int l=0;l<4;++l) out_ << ',' << (swing && l==c.legIndex ? 0 : 1);
    out_ << '\n'; previous_=q; previousTime_=t;
    if (!out_) throw std::runtime_error("hardware trajectory write failed");
  }
  void commit() {
    if (path_.empty()) return;
    out_.close();
    if (!out_) throw std::runtime_error("hardware trajectory close failed");
    std::filesystem::rename(temporary_,path_); temporary_.clear();
    std::cout << "Hardware trajectory=" << path_ << " version=R5_1 axes=16 rate_hz=100\n";
  }
};
