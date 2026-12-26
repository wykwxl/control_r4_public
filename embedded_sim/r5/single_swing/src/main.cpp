// 功能与用途：运行R5_1模型与单足步态规划，执行仿真检查并按显式请求导出有限100Hz参考。
#include "v0_r4.hpp"

#include <Eigen/Dense>
#include <GLFW/glfw3.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mujoco/mujoco.h>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using Vec3 = Eigen::Vector3d;
using Vec2 = Eigen::Vector2d;
using Vec4 = Eigen::Vector4d;
using Vec = Eigen::VectorXd;
using Mat = Eigen::MatrixXd;
using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

const std::array<std::string, 4> kLegs{
    "front_left", "front_right", "rear_left", "rear_right"};

// Single-foot crawl: front-left, rear-right, front-right, rear-left.
const std::array<int, 4> kGaitOrder{0, 3, 1, 2};

enum class MotionMode { Forward, Left, Right };

const char *modeName(MotionMode mode) {
  switch (mode) {
  case MotionMode::Forward: return "forward";
  case MotionMode::Left: return "left";
  case MotionMode::Right: return "right";
  }
  return "unknown";
}

MotionMode parseMode(const std::string &text) {
  if (text == "forward") return MotionMode::Forward;
  if (text == "left") return MotionMode::Left;
  if (text == "right") return MotionMode::Right;
  throw std::runtime_error("--mode must be forward, left, or right");
}

Vec2 rotate(const Vec2 &vector, double angle) {
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  return Vec2(c * vector.x() - s * vector.y(),
              s * vector.x() + c * vector.y());
}

double angleDifference(double target, double current) {
  return std::remainder(target - current, 2.0 * kPi);
}

double smooth(double u) {
  u = std::clamp(u, 0.0, 1.0);
  return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
}

double triangleMargin(std::array<Vec2, 3> triangle, const Vec2 &point) {
  const Vec2 firstEdge = triangle[1] - triangle[0];
  const Vec2 secondEdge = triangle[2] - triangle[0];
  if (firstEdge.x() * secondEdge.y() - firstEdge.y() * secondEdge.x() < 0.0)
    std::swap(triangle[1], triangle[2]);
  double margin = 1e9;
  for (int i = 0; i < 3; ++i) {
    const Vec2 edge = triangle[(i + 1) % 3] - triangle[i];
    const double length = edge.norm();
    if (length < 1e-9)
      return -1e9;
    const Vec2 offset = point - triangle[i];
    margin = std::min(margin,
                      (edge.x() * offset.y() - edge.y() * offset.x()) /
                          length);
  }
  return margin;
}

double cross(const Vec2 &origin, const Vec2 &a, const Vec2 &b) {
  const Vec2 first = a - origin;
  const Vec2 second = b - origin;
  return first.x() * second.y() - first.y() * second.x();
}

std::vector<Vec2> convexHull(std::vector<Vec2> points) {
  if (points.size() < 2)
    return points;
  std::sort(points.begin(), points.end(), [](const Vec2 &a, const Vec2 &b) {
    if (a.x() != b.x())
      return a.x() < b.x();
    return a.y() < b.y();
  });
  std::vector<Vec2> hull;
  for (const Vec2 &point : points) {
    while (hull.size() >= 2 &&
           cross(hull[hull.size() - 2], hull.back(), point) <= 0.0)
      hull.pop_back();
    hull.push_back(point);
  }
  const std::size_t lowerSize = hull.size();
  for (auto it = points.rbegin() + 1; it != points.rend(); ++it) {
    while (hull.size() > lowerSize &&
           cross(hull[hull.size() - 2], hull.back(), *it) <= 0.0)
      hull.pop_back();
    hull.push_back(*it);
  }
  if (hull.size() > 1)
    hull.pop_back();
  return hull;
}

double polygonMargin(const std::vector<Vec2> &polygon, const Vec2 &point) {
  if (polygon.size() < 3)
    return -1e9;
  double margin = 1e9;
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const Vec2 edge = polygon[(i + 1) % polygon.size()] - polygon[i];
    const double length = edge.norm();
    const Vec2 offset = point - polygon[i];
    margin = std::min(margin,
                      (edge.x() * offset.y() - edge.y() * offset.x()) /
                          length);
  }
  return margin;
}

struct Options {
  bool headless = false;
  bool checkModel = false;
  bool checkGait = false;
  bool checkStatic = false;
  bool continuous = false;
  bool segmented = false;
  int cycles = 4;
  double step = v0_r4::step_length;
  double clearance = v0_r4::swing_clearance;
  double cycle = v0_r4::cycle_time;
  double startup = v0_r4::startup_time;
  double bodyDrop = v0_r4::body_drop;
  double turnAngle = v0_r4::turn_angle;
  double gravityGain = v0_r4::swing_gravity_gain;
  MotionMode mode = MotionMode::Forward;
  std::string model = V0_R4_1_MODEL;
  std::string log;
  std::string hardwareTrajectory; // R5_1 integration: finite 100 Hz export only.
};

void usage(const char *program) {
  std::cout
      << "Usage: " << program
      << " [--headless] [--check-model | --check-gait | --check-static] [options]\n"
      << "  --cycles N       number of sequential leg cycles (default 4)\n"
      << "  --continuous     walk until the viewer is closed or interrupted\n"
      << "  --mode MODE      forward, left, or right (default forward)\n"
      << "  --step M         nominal stride per four-leg round (default " << v0_r4::step_length << ")\n"
      << "  --turn-angle DEG heading change per four-leg round in left/right mode (default "
      << v0_r4::turn_angle / kDeg << ")\n"
      << "  --clearance M    IK swing height reference (default " << v0_r4::swing_clearance << ")\n"
      << "  --cycle S        swing time per leg (default " << v0_r4::cycle_time << ")\n"
      << "  --startup S      initial low-stance hold time (default 2.5)\n"
      << "  --body-drop M    initial body lowering (default " << v0_r4::body_drop << ")\n"
      << "  --model PATH     override the R4-1 MJCF path\n"
      << "  --hardware-trajectory PATH export finite R5_1 targets at 100 Hz (requires --check-gait)\n"
      << "  --log PATH       record a CSV at 50 Hz\n"
      << "  --gravity-gain G swing gravity feedforward gain, 0..1 (default 0.5; simulation only)\n"
      << "Viewer: Space pause, Esc close, left drag orbit, wheel zoom.\n"
      << "\nAngle control uses position PD plus bounded swing gravity feedforward; suction welds stay off.\n";
}

bool value(const std::string &arg, const char *name, std::string &out,
           int &index, int argc, char **argv) {
  if (arg != name)
    return false;
  if (++index >= argc)
    throw std::runtime_error(std::string(name) + " needs a value");
  out = argv[index];
  return true;
}

Options parseOptions(int argc, char **argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      usage(argv[0]);
      std::exit(0);
    }
    if (arg == "--segmented") {
      options.segmented = true;
    } else if (arg == "--headless") {
      options.headless = true;
    } else if (arg == "--continuous") {
      options.continuous = true;
    } else if (arg == "--check-model") {
      options.checkModel = true;
      options.headless = true;
    } else if (arg == "--check-gait" || arg == "--check") {
      options.checkGait = true;
      options.headless = true;
    } else if (arg == "--check-static") {
      options.checkStatic = true;
      options.headless = true;
    } else {
      std::string text;
      if (value(arg, "--model", text, i, argc, argv)) {
        options.model = text;
      } else if (value(arg, "--hardware-trajectory", text, i, argc, argv)) {
        options.hardwareTrajectory = text;
      } else if (value(arg, "--log", text, i, argc, argv)) {
        options.log = text;
      } else if (value(arg, "--mode", text, i, argc, argv)) {
        options.mode = parseMode(text);
      } else if (value(arg, "--step", text, i, argc, argv)) {
        options.step = std::stod(text);
      } else if (value(arg, "--gravity-gain", text, i, argc, argv)) {
        options.gravityGain = std::stod(text);
      } else if (value(arg, "--turn-angle", text, i, argc, argv)) {
        options.turnAngle = std::stod(text) * kDeg;
      } else if (value(arg, "--clearance", text, i, argc, argv)) {
        options.clearance = std::stod(text);
      } else if (value(arg, "--cycle", text, i, argc, argv)) {
        options.cycle = std::stod(text);
      } else if (value(arg, "--startup", text, i, argc, argv)) {
        options.startup = std::stod(text);
      } else if (value(arg, "--body-drop", text, i, argc, argv)) {
        options.bodyDrop = std::stod(text);
      } else if (value(arg, "--cycles", text, i, argc, argv)) {
        options.cycles = std::stoi(text);
      } else {
        throw std::runtime_error("Unknown option: " + arg);
      }
    }
  }
  if (options.segmented && (options.mode != MotionMode::Forward || options.continuous || options.checkModel || options.checkStatic))
    throw std::runtime_error("segmented mode is finite forward gait only");
  if (!options.hardwareTrajectory.empty() &&
      (!options.checkGait || options.checkStatic || options.checkModel || options.continuous ||
       options.model != V0_R4_1_MODEL))
    throw std::runtime_error("R5_1 export requires a finite check-gait with the bound R5 model");
  if (options.cycles < 1 || options.cycles > 1000000)
    throw std::runtime_error("--cycles must be in 1..1000000");
  if (!(options.gravityGain >= 0.0 && options.gravityGain <= 1.0))
    throw std::runtime_error("--gravity-gain must be in 0..1");
  if (options.continuous && (options.checkModel || options.checkStatic || options.checkGait))
    throw std::runtime_error("--continuous cannot be combined with finite checks");
  if (!(options.step >= 0.0 && options.step <= 0.20))
    throw std::runtime_error("--step must be in 0..0.20 m");
  if (!(options.turnAngle >= 1.0 * kDeg && options.turnAngle <= 30.0 * kDeg))
    throw std::runtime_error("--turn-angle must be in 1..30 degrees");
  if (!(options.clearance >= 0.02 && options.clearance <= 0.20))
    throw std::runtime_error("--clearance must be in 0.02..0.20 m");
  if (!(options.cycle >= 1.0 && options.cycle <= 20.0))
    throw std::runtime_error("--cycle must be in 1..20 s");
  if (!(options.startup >= 0.2 && options.startup <= 10.0))
    throw std::runtime_error("--startup must be in 0.2..10 s");
  if (!(options.bodyDrop >= 0.0 && options.bodyDrop <= 0.10))
    throw std::runtime_error("--body-drop must be in 0..0.10 m");
  return options;
}

struct FootTarget {
  Vec3 position = Vec3::Zero();
  double ankleHold = 0.0;
  double ankleAngle = 0.0;
};

struct Leg {
  std::array<int, 4> joint{};
  std::array<int, 4> qpos{};
  std::array<int, 4> dof{};
  std::array<int, 4> actuator{};
  int site = -1;
  int body = -1;
  int soleGeom = -1;
};

struct Robot {
  mjModel *model;
  mjData *data;
  std::array<Leg, 4> leg{};
  int baseFree = -1;
  int baseBody = -1;
  int floorGeom = -1;
  std::array<int, 4> weld{};
  std::array<std::array<int, 5>, 4> ankleGeoms{};
  Data ik;
  Data gravity;
  double lastIkPositionError = 0.0;
  std::array<double, 4> lastIkPositionErrorByLeg{};
  double desiredBaseX = 0.0;
  double desiredBaseY = 0.0;
  double desiredBaseZ = 0.0;
  double desiredBaseYaw = 0.0;
  Vec3 baseFeedback = Vec3::Zero();
  Vec3 attitudeFeedback = Vec3::Zero();
  double headingIntegral = 0.0;

  int id(int type, const std::string &name) const {
    const int result = mj_name2id(model, type, name.c_str());
    if (result < 0)
      throw std::runtime_error("Missing R4-1 model object: " + name);
    return result;
  }

  Robot(mjModel *m, mjData *d)
      : model(m), data(d), ik(mj_makeData(m), mj_deleteData),
        gravity(mj_makeData(m), mj_deleteData) {
    if (!ik || !gravity)
      throw std::runtime_error("Unable to allocate MuJoCo IK state");
    if (model->nq != 23 || model->nv != 22 || model->nu != 16)
      throw std::runtime_error("V0-R4-1 expects nq=23, nv=22, nu=16");
    baseFree = id(mjOBJ_JOINT, "base_free");
    baseBody = id(mjOBJ_BODY, "base");
    floorGeom = id(mjOBJ_GEOM, "floor");
    for (int s = 0; s < 4; ++s) {
      const std::string prefix = kLegs[s];
      leg[s].site = id(mjOBJ_SITE, prefix + "_sole");
      leg[s].body = id(mjOBJ_BODY, prefix + "_foot");
      leg[s].soleGeom = id(mjOBJ_GEOM, prefix + "_sole_contact");
      for (int j = 0; j < 4; ++j) {
        const std::string jointName = prefix + "_j" + std::to_string(j + 1);
        const int joint = id(mjOBJ_JOINT, jointName);
        leg[s].joint[j] = joint;
        leg[s].qpos[j] = model->jnt_qposadr[joint];
        leg[s].dof[j] = model->jnt_dofadr[joint];
        leg[s].actuator[j] = id(mjOBJ_ACTUATOR, jointName + "_drive");
        if (model->jnt_type[joint] != mjJNT_HINGE)
          throw std::runtime_error(jointName + " is not a hinge joint");
      }
      weld[s] = id(mjOBJ_EQUALITY, prefix + "_suction_weld");
      ankleGeoms[s] = {
          id(mjOBJ_GEOM, "cad_" + prefix + "_foot_p_xp_01_1"),
          id(mjOBJ_GEOM, "cad_" + prefix + "_link3_im6014_1"),
          id(mjOBJ_GEOM, "cad_" + prefix + "_link3_" +
             (s % 2 == 0 ? "mirror_p_lg_07_1" : "p_lg_07_1")),
          id(mjOBJ_GEOM, "cad_" + prefix + "_link2_p_lg_06_1"),
          id(mjOBJ_GEOM, "cad_" + prefix + "_link1_im6014_1")};
      // This controller is intentionally contact/friction based.  It never
      // uses the ideal suction equality, even if a model is edited later.
      data->eq_active[weld[s]] = 0;
    }
  }

  void disableSuction() const {
    for (int equality : weld)
      data->eq_active[equality] = 0;
  }

  bool ankleClear(const mjData *state, int s, double margin) const {
    for (std::size_t j = 1; j < ankleGeoms[s].size(); ++j) {
      const int a = ankleGeoms[s][0], b = ankleGeoms[s][j];
      const Vec3 separation = Eigen::Map<const Vec3>(state->geom_xpos + 3 * a) -
                               Eigen::Map<const Vec3>(state->geom_xpos + 3 * b);
      const double bound = model->geom_rbound[a] + model->geom_rbound[b] + margin;
      // Conservative broad phase: only disjoint enclosing spheres skip the
      // exact CAD test; the collision pairs and clearance margin are unchanged.
      if (separation.squaredNorm() > bound * bound) continue;
      mjContact contacts[mjMAXCONPAIR]{};
      const int count = mjCOLLISIONFUNC[mjGEOM_MESH][mjGEOM_MESH](
          model, state, contacts, ankleGeoms[s][0], ankleGeoms[s][j], margin);
      for (int c = 0; c < count; ++c)
        if (contacts[c].dist < margin) return false;
    }
    return true;
  }

  Vec jointAngles(const mjData *state) const {
    Vec q(16);
    for (int s = 0; s < 4; ++s)
      for (int j = 0; j < 4; ++j)
        q[4 * s + j] = state->qpos[leg[s].qpos[j]];
    return q;
  }

  Vec jointSpeeds(const mjData *state) const {
    Vec dq(16);
    for (int s = 0; s < 4; ++s)
      for (int j = 0; j < 4; ++j)
        dq[4 * s + j] = state->qvel[leg[s].dof[j]];
    return dq;
  }

  std::array<FootTarget, 4> feet(const mjData *state) const {
    std::array<FootTarget, 4> result;
    for (int s = 0; s < 4; ++s)
      result[s].position = Eigen::Map<const Vec3>(state->site_xpos + 3 * leg[s].site);
    return result;
  }

  double footContactForce(int side) const {
    double normalForce = 0.0;
    for (int contactIndex = 0; contactIndex < data->ncon; ++contactIndex) {
      const mjContact &contact = data->contact[contactIndex];
      if (!((contact.geom1 == leg[side].soleGeom && contact.geom2 == floorGeom) ||
            (contact.geom2 == leg[side].soleGeom && contact.geom1 == floorGeom)))
        continue;
      mjtNum force[6]{};
      mj_contactForce(model, data, contactIndex, force);
      normalForce += std::max(0.0, static_cast<double>(force[0]));
    }
    return normalForce;
  }

  void copyBaseQpos(mjData *state, const mjData *source) const {
    for (int i = 0; i < model->nq; ++i)
      state->qpos[i] = source->qpos[i];
    for (int i = 0; i < model->nv; ++i)
      state->qvel[i] = 0.0;
  }

  Vec3 targetPosition(const FootTarget &target, int s, const mjData *state) const {
    Vec3 position = target.position;
    const int geom = leg[s].soleGeom;
    const double *rotation = state->geom_xmat + 9 * geom;
    double bottom = state->geom_xpos[3 * geom + 2];
    for (int axis = 0; axis < 3; ++axis)
      bottom -= std::abs(rotation[6 + axis]) * model->geom_size[3 * geom + axis];
    // With a tilted foot, clearance is measured at its lowest edge.
    position.z() += target.ankleHold * std::max(0.0,
        double(state->site_xpos[3 * leg[s].site + 2]) - bottom);
    return position;
  }

  Vec solveIK(const std::array<FootTarget, 4> &targets, const Vec &seed,
              double baseHeight) {
    copyBaseQpos(ik.get(), data);
    const int baseQpos = model->jnt_qposadr[baseFree];
    // Use a fixed body reference for the IK problem.  If this were copied
    // from the drifting simulated body, the solver would simply follow the
    // drift and give the contact model no restoring position error.
    ik->qpos[baseQpos] = desiredBaseX + baseFeedback.x();
    ik->qpos[baseQpos + 1] = desiredBaseY + baseFeedback.y();
    ik->qpos[baseQpos + 2] = baseHeight + baseFeedback.z();
    ik->qpos[baseQpos + 3] = std::cos(0.5 * desiredBaseYaw);
    ik->qpos[baseQpos + 4] = 0.0;
    ik->qpos[baseQpos + 5] = 0.0;
    ik->qpos[baseQpos + 6] = std::sin(0.5 * desiredBaseYaw);
    mju_quatIntegrate(ik->qpos + baseQpos + 3, attitudeFeedback.data(), 1.0);
    for (int s = 0; s < 4; ++s)
      for (int j = 0; j < 4; ++j)
        ik->qpos[leg[s].qpos[j]] = seed[4 * s + j];

    constexpr double positionWeight = v0_r4::ik_position_weight;
    // Four joints cannot independently set XYZ and both sole-normal angles.
    // Prefer X/Z and a flat sole; Y is a soft stance-width preference.
    constexpr double postureWeight = v0_r4::posture_weight;
    const double posture[4] = {v0_r4::preferred_j1, v0_r4::preferred_j2,
                               v0_r4::preferred_j3, v0_r4::preferred_j4};
    // The model dimensions are checked in Robot's constructor. Keep Jacobian
    // scratch on the stack rather than allocating twice per leg/iteration.
    Eigen::Matrix<double, 3, 22, Eigen::RowMajor> fullJp, fullJr;
    for (int iteration = 0; iteration < 35; ++iteration) {
      mj_kinematics(model, ik.get());
      mj_comPos(model, ik.get());
      double maximumError = 0.0;
      double maximumUpdate = 0.0;
      for (int s = 0; s < 4; ++s) {
        const double soleNormalWeight = v0_r4::ik_normal_weight *
            std::pow(1.0 - targets[s].ankleHold, 3);
        const Vec3 current = Eigen::Map<const Vec3>(
            ik->site_xpos + 3 * leg[s].site);
        const Vec3 error = targetPosition(targets[s], s, ik.get()) - current;
        maximumError = std::max(maximumError, error.norm());
        mj_jacSite(model, ik.get(), fullJp.data(), fullJr.data(), leg[s].site);
        Eigen::Matrix<double, 3, 4> Jp;
        Eigen::Matrix<double, 3, 4> Jr;
        for (int j = 0; j < 4; ++j) {
          Jp.col(j) = fullJp.col(leg[s].dof[j]);
          Jr.col(j) = fullJr.col(leg[s].dof[j]);
        }
        const double *footRotation = ik->geom_xmat + 9 * leg[s].soleGeom;
        const Vec3 normal(footRotation[2], footRotation[5], footRotation[8]);
        const Vec3 rotationError = normal.cross(Vec3::UnitZ());
        Eigen::Matrix3d positionWeights = Eigen::Matrix3d::Identity();
        positionWeights(1, 1) = v0_r4::ik_lateral_weight *
            std::pow(1.0 - targets[s].ankleHold, 3);

        const Eigen::Matrix<double, 2, 4> soleNormalJacobian = Jr.topRows<2>();
        Eigen::Matrix4d H =
            positionWeight * positionWeight * Jp.transpose() * positionWeights * Jp +
            soleNormalWeight * soleNormalWeight *
                soleNormalJacobian.transpose() * soleNormalJacobian;
        H += (v0_r4::ik_damping + postureWeight) * Eigen::Matrix4d::Identity();
        Eigen::Vector4d b =
            positionWeight * positionWeight * Jp.transpose() * positionWeights * error +
            soleNormalWeight * soleNormalWeight * soleNormalJacobian.transpose() *
                rotationError.head<2>();
        for (int j = 0; j < 4; ++j)
          b[j] += postureWeight * (((s % 2 == 1) ? -posture[j] : posture[j]) - ik->qpos[leg[s].qpos[j]]);
        // Bounded ankle adjustment toward level, with geometric rejection
        // below; keep the airborne posture away from a deeply folded foot.
        const double ankleWeight = v0_r4::ik_swing_j4_weight * targets[s].ankleHold;
        // R4-1 uses motor-centred local Z axes and rotated foot bodies.
        // Maximise world-Z of the actual sole normal about the world J4 axis.
        const Vec3 ankleAxis = Eigen::Map<const Vec3>(
            ik->xaxis + 3 * leg[s].joint[3]);
        const double a = normal.z() - ankleAxis.z() * ankleAxis.dot(normal);
        const double bNormal = ankleAxis.cross(normal).z();
        const double levelAngle = ik->qpos[leg[s].qpos[3]] +
            (std::hypot(a, bNormal) > 1e-12 ? std::atan2(bNormal, a) : 0.0);
        const double ankleTarget = targets[s].ankleAngle + std::clamp(
            levelAngle - targets[s].ankleAngle,
            -v0_r4::swing_j4_adjustment, v0_r4::swing_j4_adjustment);
        H(3, 3) += ankleWeight * ankleWeight;
        b[3] += ankleWeight * ankleWeight *
            (ankleTarget - ik->qpos[leg[s].qpos[3]]);
        Vec4 delta = H.ldlt().solve(b);
        const double scale = std::min(1.0, v0_r4::ik_max_step /
                                                std::max(1e-9, delta.cwiseAbs().maxCoeff()));
        for (int j = 0; j < 4; ++j) {
          const int joint = leg[s].joint[j];
          const double low = model->jnt_range[2 * joint] + 0.5 * kDeg;
          const double high = model->jnt_range[2 * joint + 1] - 0.5 * kDeg;
          double &angle = ik->qpos[leg[s].qpos[j]];
          const double next = std::clamp(angle + scale * delta[j], low, high);
          maximumUpdate = std::max(maximumUpdate, std::abs(next - angle));
          angle = next;
        }
      }
      // Weighted IK can converge with a nonzero positional residual. Testing
      // residual alone forced 35 iterations even at a stationary solution.
      if (maximumError < 1e-6 || maximumUpdate < 1e-7)
        break;
      lastIkPositionError = maximumError;
    }
    mj_kinematics(model, ik.get());
    // Validate the converged candidate, not every intermediate Newton iterate.
    for (int s = 0; s < 4; ++s) {
      if (ankleClear(ik.get(), s, v0_r4::collision_margin)) continue;
      const Vec4 candidate = jointAngles(ik.get()).segment<4>(4 * s);
      const Vec4 before = seed.segment<4>(4 * s);
      double fraction = 1.0;
      for (int attempt = 0; attempt < 8; ++attempt) {
        fraction *= 0.5;
        for (int j = 0; j < 4; ++j)
          ik->qpos[leg[s].qpos[j]] = before[j] + fraction * (candidate[j] - before[j]);
        mj_kinematics(model, ik.get());
        if (ankleClear(ik.get(), s, v0_r4::collision_margin)) break;
      }
      if (!ankleClear(ik.get(), s, v0_r4::collision_margin)) {
        for (int j = 0; j < 4; ++j) ik->qpos[leg[s].qpos[j]] = before[j];
        mj_kinematics(model, ik.get());
        if (!ankleClear(ik.get(), s, 0.0))
          throw std::runtime_error("IK seed has an intersecting foot assembly");
      }
    }
    mj_comPos(model, ik.get());
    lastIkPositionError = 0.0;
    for (int s = 0; s < 4; ++s) {
      const Vec3 current = Eigen::Map<const Vec3>(
          ik->site_xpos + 3 * leg[s].site);
      lastIkPositionErrorByLeg[s] =
          (targetPosition(targets[s], s, ik.get()) - current).norm();
      lastIkPositionError = std::max(lastIkPositionError,
                                     lastIkPositionErrorByLeg[s]);
    }
    Vec result(16);
    for (int s = 0; s < 4; ++s)
      for (int j = 0; j < 4; ++j)
        result[4 * s + j] = ik->qpos[leg[s].qpos[j]];
    return result;
  }
};

enum class Stage {
  Startup,
  Settle,
  BodyShift,
  BodySettle,
  SwingLift,
  SwingTravel,
  SwingLower,
  Touchdown,
  SegmentReady,
  SegmentLandingSettle,
  SegmentLanded,
  Done
};

const char *stageName(Stage stage) {
  switch (stage) {
  case Stage::Startup: return "startup";
  case Stage::Settle: return "settle";
  case Stage::BodyShift: return "body_shift";
  case Stage::BodySettle: return "body_settle";
  case Stage::SwingLift: return "lift";
  case Stage::SwingTravel: return "travel";
  case Stage::SwingLower: return "lower";
  case Stage::Touchdown: return "touchdown";
  case Stage::SegmentReady: return "R5_STAGE_READY";
  case Stage::SegmentLandingSettle: return "R5_STAGE_LANDING_SETTLE";
  case Stage::SegmentLanded: return "R5_STAGE_LANDED";
  case Stage::Done: return "done";
  }
  return "unknown";
}

bool swingMotion(Stage stage) {
  return stage == Stage::SwingLift || stage == Stage::SwingTravel ||
         stage == Stage::SwingLower || stage == Stage::Touchdown;
}

class Controller {
public:
  struct Pose2 {
    Vec2 position = Vec2::Zero();
    double yaw = 0.0;
  };

  Robot &robot;
  Options options;
  Stage stage = Stage::Startup;
  double time = 0.0;
  int legIndex = 0;
  int completedCycles = 0;
  Vec initialAngles;
  Vec lowAngles;
  Vec targetAngles;
  Vec previousTarget;
  std::array<FootTarget, 4> stance{};
  FootTarget landingBlendStart;
  FootTarget landingBlendEnd;
  int landingBlendLeg = -1;
  int completedAnchorTransfers = 0;
  std::array<Vec3, 4> nominalFootOffsets{};
  FootTarget swingStart;
  FootTarget swingEnd;
  double phaseTime = 0.0;
  double maximumClearance = 0.0;
  double maximumMeasuredClearance = 0.0;
  double maximumLiftClearance = 0.0;
  double maximumTravelClearance = 0.0;
  double maximumLowerClearance = 0.0;
  double maximumJointError = 0.0;
  double maximumReferenceError = 0.0;
  double minimumBaseHeight = 1e9;
  double maximumBaseTilt = 0.0;
  double maximumTorque = 0.0;
  double maximumTorqueSeen = 0.0;
  double minimumSupportForce = 1e9;
  double maximumFootTargetError = 0.0;
  double maximumLandingPositionError = 0.0;
  double maximumLandingHeightError = 0.0;
  std::array<double, 4> landingPositionError{};
  std::array<double, 4> landingHeightError{};
  std::array<double, 4> landingIkResidual{};
  std::array<double, 4> landingContactForce{};
  double touchdownContactTime = 0.0;
  double swingPeak = 0.0;
  double swingBottomPeak = 0.0;
  double minimumSwingPeak = 1e9;
  double minimumSwingBottomPeak = 1e9;
  double swingMinimumBottom = 1e9;
  double minimumSwingMinimumBottom = 1e9;
  double maximumAnklePenetration = 0.0;
  double swingAnkleAngle = 0.0;
  Vec2 swingBaseReferencePosition = Vec2::Zero();
  Vec2 swingBaseMeasuredPosition = Vec2::Zero();
  double swingBaseReferenceYaw = 0.0;
  double swingBaseMeasuredYaw = 0.0;
  double maximumSwingReferenceDrift = 0.0;
  double maximumSwingBaseExcursion = 0.0;
  double maximumSwingYawReferenceDrift = 0.0;
  double maximumSwingBaseYawExcursion = 0.0;
  double maximumSwingAnkleHoldError = 0.0;
  double maximumTouchdownTilt = 0.0;
  double maximumFirstContactTilt = 0.0;
  double airborneTime = 0.0;
  int measuredTouchdowns = 0;
  std::array<double, 4> swingJointSquaredError{};
  int swingTrackingSamples = 0;
  Vec gravityTorque = Vec::Zero(16);
  double maximumGravityTorque = 0.0;
  double gaitStartTime = -1.0;
  double gaitFinishTime = -1.0;
  double simultaneousJ1Time = 0.0;
  std::array<FootTarget, 4> measuredSupportAtLift{};
  double maximumStanceFootExcursion = 0.0;
  double roundTransitionEnd = -1.0;
  double landingTransitionEnd = -1.0;
  double maximumLandingTransitionSpeed = 0.0;
  double maximumLandingTransitionAcceleration = 0.0;
  double maximumLandingTransitionReferenceRate = 0.0;
  double maximumUnrelatedAnchorChange = 0.0;
  double maximumTransitionSpeed = 0.0;
  double maximumTransitionAcceleration = 0.0;
  double maximumTransitionReferenceRate = 0.0;
  double previousForwardSpeed = 0.0;
  int observationSteps = 0;
  double lastRoundProgress = 0.0;
  double minimumRoundAdvance = 1e9;
  double maximumLateralDrift = 0.0;
  double maximumBaseDisplacement = 0.0;
  double minimumContactMargin = 1e9;
  double supportLossTime = 0.0;
  double maximumSupportLossTime = 0.0;
  int confirmedLandings = 0;
  double supportBaseHeight = 0.0;
  Vec2 initialBasePosition = Vec2::Zero();
  Vec2 initialMeasuredBasePosition = Vec2::Zero();
  Vec2 baseToComOffset = Vec2::Zero();
  Vec2 bodyShiftStart = Vec2::Zero();
  Vec2 bodyShiftTarget = Vec2::Zero();
  Vec2 bodyShiftNominalTarget = Vec2::Zero();
  double bodyShiftStartYaw = 0.0;
  double bodyShiftTargetYaw = 0.0;
  double initialBaseYaw = 0.0;
  double previousMeasuredYaw = 0.0;
  double measuredYawUnwrapped = 0.0;
  double maximumYawTrackingError = 0.0;
  double minimumSupportCenterMargin = 1e9;
  double minimumSupportPolygonMargin = 1e9;
  double maximumComSupportOffset = 0.0;
  double maximumBaseTrackingError = 0.0;
  double maximumBodyShift = 0.0;
  double minimumPlannedSupportMargin = 1e9;
  double maximumBaseRoll = 0.0;
  double maximumBasePitch = 0.0;
  double maximumBaseYaw = 0.0;
  int torqueSaturationCount = 0;
  bool reportedStage = false;

  void updateReferenceIK(double dt) {
        const Vec3 base = Eigen::Map<const Vec3>(robot.data->xpos + 3 * robot.baseBody);
        const Vec3 reference(robot.desiredBaseX, robot.desiredBaseY, supportBaseHeight);
        const Vec3 correction = (reference - base) * v0_r4::base_feedback_gain;
        for (int j = 0; j < 3; ++j) {
          if (j == 0 && stage != Stage::BodyShift &&
              stage != Stage::BodySettle && !swingMotion(stage))
            continue;
          robot.baseFeedback[j] += dt / v0_r4::feedback_time_constant *
              (std::clamp(correction[j], -v0_r4::base_feedback_limit, v0_r4::base_feedback_limit) - robot.baseFeedback[j]);
        }
        const mjtNum desiredOrientation[4]{
            std::cos(0.5 * robot.desiredBaseYaw), 0, 0,
            std::sin(0.5 * robot.desiredBaseYaw)};
        Vec3 rotationError;
        mju_subQuat(rotationError.data(), desiredOrientation,
                    robot.data->xquat + 4 * robot.baseBody);
        robot.headingIntegral = std::clamp(
            robot.headingIntegral + v0_r4::heading_integral_gain * rotationError.z() * dt,
            -v0_r4::heading_integral_limit, v0_r4::heading_integral_limit);
        for (int j = 0; j < 3; ++j)
          robot.attitudeFeedback[j] += dt / v0_r4::feedback_time_constant *
              (std::clamp(v0_r4::attitude_feedback_gain * rotationError[j] + (j == 2 ? robot.headingIntegral : 0.0),
                          -v0_r4::attitude_feedback_limit, v0_r4::attitude_feedback_limit) - robot.attitudeFeedback[j]);
        const Vec candidate = robot.solveIK(
            desiredFeet(), targetAngles, supportBaseHeight);
        slewTarget(candidate, dt);
  }

#include "segmented_planner.hpp"

  Controller(Robot &r, const Options &o) : robot(r), options(o) {
    initialAngles = robot.jointAngles(robot.data);
    targetAngles = initialAngles;
    previousTarget = targetAngles;
    const auto initialFeet = robot.feet(robot.data);
    const int baseQpos = robot.model->jnt_qposadr[robot.baseFree];
    const double initialBaseQposZ = robot.data->qpos[baseQpos + 2];
    // The freejoint translation is world-space. Initialize the low stance
    // once; all subsequent motion is produced by the angle servos.
    const double lowBaseZ = initialBaseQposZ - options.bodyDrop;
    robot.desiredBaseX = robot.data->qpos[baseQpos];
    robot.desiredBaseY = robot.data->qpos[baseQpos + 1];
    robot.desiredBaseZ = lowBaseZ;
    supportBaseHeight = lowBaseZ;
    // Install a statically valid low-COM initial configuration: lower the
    // free base and solve all four leg angles while keeping each sole at its
    // original ground point.  Angle servos take over from this configuration.
    auto lowFeet = initialFeet;
    for (int s = 0; s < 4; ++s) {
      lowFeet[s].position.y() += (s % 2 == 0 ? 1.0 : -1.0) *
          v0_r4::initial_stance_widening * options.bodyDrop / 0.040;
    }
    lowAngles = robot.solveIK(lowFeet, initialAngles, lowBaseZ);
    robot.data->qpos[robot.model->jnt_qposadr[robot.baseFree] + 2] = lowBaseZ;
    for (int s = 0; s < 4; ++s)
      for (int j = 0; j < 4; ++j)
        robot.data->qpos[robot.leg[s].qpos[j]] = lowAngles[4 * s + j];
    mju_zero(robot.data->qvel, robot.model->nv);
    mj_forward(robot.model, robot.data);
    if (robot.lastIkPositionError > 0.005)
      throw std::runtime_error("R4-1 startup foot IK residual exceeds 5 mm");
    initialAngles = lowAngles;
    targetAngles = lowAngles;
    previousTarget = lowAngles;
    const auto initializedFeet = robot.feet(robot.data);
    for (int s = 0; s < 4; ++s)
      stance[s] = initializedFeet[s];
    for (auto &foot : stance)
      foot.position.z() = std::max(0.0, foot.position.z());
    initialBasePosition = Vec2(robot.desiredBaseX, robot.desiredBaseY);
    initialMeasuredBasePosition = initialBasePosition;
    const double *initialRotation = robot.data->xmat + 9 * robot.baseBody;
    initialBaseYaw = std::atan2(initialRotation[3], initialRotation[0]);
    previousMeasuredYaw = initialBaseYaw;
    measuredYawUnwrapped = initialBaseYaw;
    robot.desiredBaseYaw = initialBaseYaw;
    for (int s = 0; s < 4; ++s) {
      const Vec2 offset = rotate(
          stance[s].position.head<2>() - initialBasePosition,
          -initialBaseYaw);
      nominalFootOffsets[s] = Vec3(offset.x(), offset.y(),
                                   stance[s].position.z());
    }
    const Vec3 initialCom = Eigen::Map<const Vec3>(
        robot.data->subtree_com + 3 * robot.baseBody);
    baseToComOffset = rotate(initialCom.head<2>() - initialBasePosition,
                             -initialBaseYaw);
    bodyShiftStart = initialBasePosition;
    bodyShiftTarget = initialBasePosition;
    bodyShiftNominalTarget = initialBasePosition;
    bodyShiftStartYaw = initialBaseYaw;
    bodyShiftTargetYaw = initialBaseYaw;
    legIndex = kGaitOrder[0];
  }

  bool finished() const { return stage == Stage::Done; }

  void announceStage() {
    if (!reportedStage) {
      std::cout << "stage=" << stageName(stage) << " leg=" << legIndex + 1
                << " time_s=" << std::fixed << std::setprecision(3) << time << '\n';
      reportedStage = true;
    }
  }

  Vec interpolated(const Vec &a, const Vec &b, double u) const {
    const double s = smooth(u);
    return a + s * (b - a);
  }

  double turnDirection() const {
    if (options.mode == MotionMode::Left) return 1.0;
    if (options.mode == MotionMode::Right) return -1.0;
    return 0.0;
  }

  Pose2 advancePose(const Pose2 &start, double legIntervals) const {
    Pose2 result = start;
    if (options.mode == MotionMode::Forward) {
      result.position += rotate(
          Vec2(0.25 * options.step * legIntervals, 0.0), start.yaw);
    } else {
      result.yaw += turnDirection() * 0.25 * options.turnAngle * legIntervals;
    }
    return result;
  }

  double measuredProgress() const {
    if (options.mode == MotionMode::Forward) {
      return rotate(Vec2(robot.data->xpos[3 * robot.baseBody],
                         robot.data->xpos[3 * robot.baseBody + 1]) -
                        initialMeasuredBasePosition,
                    -initialBaseYaw).x();
    }
    return turnDirection() * (measuredYawUnwrapped - initialBaseYaw);
  }

  std::array<Vec2, 3> supportTriangle() const {
    std::array<Vec2, 3> triangle{};
    int index = 0;
    for (int s = 0; s < 4; ++s) {
      if (s != legIndex)
        triangle[index++] = stance[s].position.head<2>();
    }
    return triangle;
  }

  Vec2 supportSafeBaseTarget(const Vec2 &nominalBase, double yaw) const {
    const auto triangle = supportTriangle();
    const Vec2 nominalCom = nominalBase + rotate(baseToComOffset, yaw);
    Vec2 desiredCom = nominalCom;
    if (triangleMargin(triangle, nominalCom) <
        v0_r4::support_center_margin) {
      const Vec2 supportCenter =
          (triangle[0] + triangle[1] + triangle[2]) / 3.0;
      double low = 0.0;
      double high = 1.0;
      for (int iteration = 0; iteration < 48; ++iteration) {
        const double alpha = 0.5 * (low + high);
        const Vec2 candidate = nominalCom + alpha * (supportCenter - nominalCom);
        if (triangleMargin(triangle, candidate) >=
            v0_r4::support_center_margin)
          high = alpha;
        else
          low = alpha;
      }
      desiredCom = nominalCom + high * (supportCenter - nominalCom);
    }
    const Vec2 shift = desiredCom - nominalCom;
    return nominalBase + Vec2(
        std::clamp(shift.x(), -v0_r4::max_body_support_shift_x, v0_r4::max_body_support_shift_x),
        std::clamp(shift.y(), -v0_r4::max_body_support_shift_y, v0_r4::max_body_support_shift_y));
  }

  void prepareStepTargets() {
    if (gaitStartTime < 0.0) gaitStartTime = time;
    // Keep all three support targets fixed in world coordinates.  Reading
    // the currently simulated foot here would turn base drift into a new
    // reference and make the next IK problem progressively less reachable.
    swingStart = stance[legIndex];
    swingStart.position.z() = 0.0;
    swingEnd = swingStart;
    bodyShiftStart = Vec2(robot.desiredBaseX, robot.desiredBaseY);
    bodyShiftStartYaw = robot.desiredBaseYaw;
    // Plan the same quarter-step body endpoint and swing-foot landing point.
    // The ordinary gait reaches the body endpoint before lift.  The segmented
    // suction gait reaches it only after the selected cup has vented and the
    // selected foot is airborne.
    Pose2 target = advancePose({bodyShiftStart, bodyShiftStartYaw}, 1.0);
    bodyShiftNominalTarget = target.position;
    bodyShiftTargetYaw = target.yaw;
    bodyShiftTarget = supportSafeBaseTarget(target.position, target.yaw);
    maximumBodyShift = std::max(
        maximumBodyShift,
        (bodyShiftTarget - bodyShiftNominalTarget).norm());
    target.position = bodyShiftTarget;
    // Place the swing foot 1.5 leg intervals ahead of the body.  For forward
    // motion this reproduces the original 0.375-stride look-ahead; for turns
    // it rotates the nominal foot offset about the body centre.
    const Pose2 landingPose = advancePose(target, 1.5);
    const Vec2 landingOffset = rotate(
        nominalFootOffsets[legIndex].head<2>(), landingPose.yaw);
    swingEnd.position.x() = landingPose.position.x() + landingOffset.x();
    swingEnd.position.y() = landingPose.position.y() + landingOffset.y();
    minimumPlannedSupportMargin = std::min(
        minimumPlannedSupportMargin,
        triangleMargin(supportTriangle(),
                       bodyShiftTarget + rotate(baseToComOffset,
                                                bodyShiftTargetYaw)));
  }

  void beginBodyShift() {
    prepareStepTargets();
    phaseTime = 0.0;
    stage = Stage::BodyShift;
    reportedStage = false;
  }

  void beginSegmentedSwingAdvance() {
    prepareStepTargets();
    beginSwing();
  }

  void beginSwing() {
    airborneTime = 0.0;
    for (int s = 0; s < 4; ++s)
      if (s != legIndex && robot.footContactForce(s) < 1.0)
        throw std::runtime_error("support foot is not loaded before lift: " + kLegs[s]);
    swingPeak = 0.0;
    swingAnkleAngle = targetAngles[4 * legIndex + 3];
    swingBaseReferencePosition = Vec2(robot.desiredBaseX, robot.desiredBaseY);
    swingBaseMeasuredPosition = Vec2(robot.data->xpos[3 * robot.baseBody],
                                     robot.data->xpos[3 * robot.baseBody + 1]);
    swingBaseReferenceYaw = robot.desiredBaseYaw;
    swingBaseMeasuredYaw = measuredYawUnwrapped;
    measuredSupportAtLift = robot.feet(robot.data);
    swingBottomPeak = 0.0;
    swingMinimumBottom = 1e9;
    phaseTime = 0.0;
    stage = Stage::SwingLift;
    reportedStage = false;
  }

  void updateSwingBodyReference() {
    if (!options.segmented || !swingMotion(stage)) return;
    const double lift = options.cycle * v0_r4::lift_fraction;
    const double travel = options.cycle * v0_r4::travel_fraction;
    const double elapsed = phaseTime +
        (stage == Stage::SwingLift ? 0.0 :
         stage == Stage::SwingTravel ? lift :
         stage == Stage::SwingLower ? lift + travel : options.cycle);
    const double cycleProgress = std::clamp(elapsed / options.cycle, 0.0, 1.0);
    // First establish vertical clearance.  Move the body only while the cup
    // is released and the foot is in its airborne horizontal-transfer window.
    const double u = smooth((cycleProgress - v0_r4::swing_travel_start) /
                            (v0_r4::swing_travel_end -
                             v0_r4::swing_travel_start));
    const Vec2 target = bodyShiftStart + u * (bodyShiftTarget - bodyShiftStart);
    robot.desiredBaseX = target.x();
    robot.desiredBaseY = target.y();
    robot.desiredBaseYaw = bodyShiftStartYaw +
        u * (bodyShiftTargetYaw - bodyShiftStartYaw);
  }

  void completeSwing() {
    const double *rotation = robot.data->geom_xmat + 9 * robot.leg[legIndex].soleGeom;
    maximumTouchdownTilt = std::max(maximumTouchdownTilt,
        std::acos(std::clamp(rotation[8], -1.0, 1.0)));
    ++confirmedLandings;
    minimumSwingPeak = std::min(minimumSwingPeak, swingPeak);
    minimumSwingBottomPeak = std::min(minimumSwingBottomPeak, swingBottomPeak);
    minimumSwingMinimumBottom =
        std::min(minimumSwingMinimumBottom, swingMinimumBottom);
    const Vec3 actualLanding = robot.feet(robot.data)[legIndex].position;
    maximumLandingPositionError = std::max(
        maximumLandingPositionError,
        (actualLanding - swingEnd.position).norm());
    maximumLandingHeightError = std::max(
        maximumLandingHeightError,
        std::abs(actualLanding.z() - swingEnd.position.z()));
    landingPositionError[legIndex] =
        (actualLanding - swingEnd.position).norm();
    landingHeightError[legIndex] =
        std::abs(actualLanding.z() - swingEnd.position.z());
    landingIkResidual[legIndex] = robot.lastIkPositionErrorByLeg[legIndex];
    landingContactForce[legIndex] = robot.footContactForce(legIndex);
    std::cout << "landing leg=" << kLegs[legIndex] << " base_x="
              << robot.data->xpos[3 * robot.baseBody] << " y="
              << robot.data->xpos[3 * robot.baseBody+1] << " residual="
              << landingIkResidual[legIndex] << '\n';
    stance[legIndex] = swingEnd;
    if (options.segmented) { segmentLanding(actualLanding); return; }
    if (options.continuous || completedCycles + 1 < options.cycles) {
      landingBlendLeg = legIndex;
      landingBlendStart = swingEnd;
      landingBlendEnd.position = actualLanding;
      landingBlendEnd.position.z() = 0.0;
      landingTransitionEnd = time + v0_r4::body_shift_time +
          v0_r4::body_shift_settle_time;
    }
    ++completedCycles;
    if (completedCycles % 4 == 0) {
      const double x = robot.data->xpos[3 * robot.baseBody];
      const double progress = measuredProgress();
      minimumRoundAdvance = std::min(minimumRoundAdvance,
                                     progress - lastRoundProgress);
      std::cout << "round=" << completedCycles / 4
                << (options.mode == MotionMode::Forward ? " advance_m=" : " turn_deg=")
                << (options.mode == MotionMode::Forward
                        ? progress - lastRoundProgress
                        : (progress - lastRoundProgress) / kDeg)
                << " base_x=" << x << " heading_deg="
                << (measuredYawUnwrapped - initialBaseYaw) / kDeg
                << " min_swing_peak=" << minimumSwingPeak << '\n';
      lastRoundProgress = progress;
      if (options.continuous || completedCycles < options.cycles)
        roundTransitionEnd = time + 1.2;
    }
    if (!options.continuous && completedCycles >= options.cycles) {
      // Keep the last reached angle target.  Jumping immediately back to
      // the startup posture would create an artificial end-of-test step.
      stage = Stage::Done;
      gaitFinishTime = time;
      reportedStage = false;
    } else {
      legIndex = kGaitOrder[completedCycles % kGaitOrder.size()];
      beginBodyShift();
    }
  }

  std::vector<Vec2> projectedSolePolygon() const {
    std::vector<Vec2> corners;
    corners.reserve(12);
    for (int s = 0; s < 4; ++s) {
      if (s == legIndex)
        continue;
      const int geom = robot.leg[s].soleGeom;
      const double *center3 = robot.data->geom_xpos + 3 * geom;
      const double *rotation = robot.data->geom_xmat + 9 * geom;
      const Vec2 center(center3[0], center3[1]);
      const Vec2 halfX(rotation[0] * robot.model->geom_size[3 * geom],
                       rotation[3] * robot.model->geom_size[3 * geom]);
      const Vec2 halfY(rotation[1] * robot.model->geom_size[3 * geom + 1],
                       rotation[4] * robot.model->geom_size[3 * geom + 1]);
      corners.push_back(center + halfX + halfY);
      corners.push_back(center + halfX - halfY);
      corners.push_back(center - halfX + halfY);
      corners.push_back(center - halfX - halfY);
    }
    return convexHull(std::move(corners));
  }

  std::array<FootTarget, 4> desiredFeet() {
    auto desired = stance;
    const double lift = options.cycle * v0_r4::lift_fraction;
    const double travel = options.cycle * v0_r4::travel_fraction;
    if (stage == Stage::SwingLift || stage == Stage::SwingTravel || stage == Stage::SwingLower) {
      const double elapsed = phaseTime + (stage == Stage::SwingLift ? 0.0 :
          stage == Stage::SwingTravel ? lift : lift + travel);
      const double u = std::clamp(elapsed / options.cycle, 0.0, 1.0);
      desired[legIndex].ankleHold = smooth(std::min(u, 1.0 - u) /
          v0_r4::swing_j4_blend_fraction);
      desired[legIndex].ankleAngle = swingAnkleAngle;
      // Lift before horizontal travel; both curves have zero endpoint
      // velocity and acceleration. Horizontal travel continues at the apex.
      desired[legIndex].position = swingStart.position +
          smooth((u - v0_r4::swing_travel_start) /
                 (v0_r4::swing_travel_end - v0_r4::swing_travel_start)) *
          (swingEnd.position - swingStart.position);
      desired[legIndex].position.z() += options.clearance *
          smooth(u <= 0.5 ? 2.0 * u : 2.0 * (1.0 - u));
      const double height = desired[legIndex].position.z();
      desired[legIndex].position.head<2>() -=
          (legIndex % 2 == 0 ? 1.0 : -1.0) *
          v0_r4::swing_lateral_retraction * height *
          rotate(Vec2::UnitY(), robot.desiredBaseYaw);
    } else if (stage == Stage::Touchdown) {
      desired[legIndex] = swingEnd;
    }
    maximumClearance = std::max(
        maximumClearance,
        desired[legIndex].position.z() - swingStart.position.z());
    return desired;
  }

  void slewTarget(const Vec &candidate, double dt) {
    const double maximumDelta = v0_r4::max_reference_speed * dt *
        (options.segmented ? segmentResumeScale(dt) : 1.0);
    for (int i = 0; i < targetAngles.size(); ++i)
      targetAngles[i] += std::clamp(candidate[i] - targetAngles[i],
                                    -maximumDelta, maximumDelta);
  }

  void update(double dt) {
    const Vec oldTarget = targetAngles;
    const auto oldStance = stance;
    const int previousLeg = legIndex;
    const int previousLandings = completedCycles;
    const int previousBlendLeg = landingBlendLeg;
    time += dt;
    if (stage == Stage::Startup) {
      targetAngles = interpolated(initialAngles, lowAngles,
                                  time / std::max(1e-6, options.startup));
      if (time >= options.startup) {
        targetAngles = lowAngles;
        stage = Stage::Settle;
        phaseTime = 0.0;
        reportedStage = false;
      }
    } else if (stage == Stage::Settle) {
      targetAngles = lowAngles;
      phaseTime += dt;
      if (phaseTime >= v0_r4::settle_time) {
        if (options.segmented) segmentHold(Stage::SegmentReady);
        else beginBodyShift();
      }
    } else if (options.segmented && (segmentHolding() || stage == Stage::SegmentLandingSettle)) {
      updateSegment(dt);
    } else if (stage != Stage::Done) {
      phaseTime += dt;
      const double lift = options.cycle * v0_r4::lift_fraction;
      const double travel = options.cycle * v0_r4::travel_fraction;
      const double lower = options.cycle * v0_r4::lower_fraction;
      if (stage == Stage::BodyShift) {
        const double u = smooth(phaseTime / v0_r4::body_shift_time);
        if (landingBlendLeg >= 0) {
          // Only the newly landed foot acquires a measured world anchor.
          // The other three references remain fixed, including the next swing.
          stance[landingBlendLeg].position = landingBlendStart.position +
              u * (landingBlendEnd.position - landingBlendStart.position);
          if (phaseTime >= v0_r4::body_shift_time) {
            landingBlendLeg = -1;
            ++completedAnchorTransfers;
          }
        }
        const Vec2 baseTarget = bodyShiftStart + u * (bodyShiftTarget - bodyShiftStart);
        robot.desiredBaseX = baseTarget.x();
        robot.desiredBaseY = baseTarget.y();
        robot.desiredBaseYaw = bodyShiftStartYaw +
            u * (bodyShiftTargetYaw - bodyShiftStartYaw);
        if (phaseTime >= v0_r4::body_shift_time) {
          robot.desiredBaseX = bodyShiftTarget.x();
          robot.desiredBaseY = bodyShiftTarget.y();
          robot.desiredBaseYaw = bodyShiftTargetYaw;
          phaseTime = 0.0;
          stage = Stage::BodySettle;
          reportedStage = false;
        }
      } else if (stage == Stage::BodySettle &&
                 phaseTime >= v0_r4::body_shift_settle_time) {
        beginSwing();
      } else if (stage == Stage::SwingLift && phaseTime >= lift) {
        phaseTime = 0.0;
        stage = Stage::SwingTravel;
        reportedStage = false;
      } else if (stage == Stage::SwingTravel && phaseTime >= travel) {
        phaseTime = 0.0;
        stage = Stage::SwingLower;
        reportedStage = false;
      } else if (stage == Stage::SwingLower && phaseTime >= lower) {
        phaseTime = 0.0;
        touchdownContactTime = 0.0;
        stage = Stage::Touchdown;
        reportedStage = false;
      } else if (stage == Stage::Touchdown) {
        const double contactForce = robot.footContactForce(legIndex);
        if (contactForce >= v0_r4::touchdown_force_threshold)
          touchdownContactTime += dt;
        else
          touchdownContactTime = 0.0;
        const bool settled =
            phaseTime >= v0_r4::touchdown_min_time &&
            touchdownContactTime >= v0_r4::touchdown_confirm_time;
        if (settled)
          completeSwing();
        else if (phaseTime >= v0_r4::touchdown_max_time)
          throw std::runtime_error("touchdown timeout: " + kLegs[legIndex]);
      }
      if (stage != Stage::Done && !segmentHolding()) {
        updateSwingBodyReference();
        updateReferenceIK(dt);
      }
    }
    recordSegment(oldTarget, dt);
    announceStage();
    for (int s = 0; s < 4; ++s) {
      if (s == previousBlendLeg ||
          (completedCycles != previousLandings && s == previousLeg)) continue;
      maximumUnrelatedAnchorChange = std::max(maximumUnrelatedAnchorChange,
          (stance[s].position - oldStance[s].position).norm());
    }
    if (time <= landingTransitionEnd)
      maximumLandingTransitionReferenceRate = std::max(maximumLandingTransitionReferenceRate,
          (targetAngles - oldTarget).cwiseAbs().maxCoeff() / dt);
    if (time <= roundTransitionEnd)
      maximumTransitionReferenceRate = std::max(maximumTransitionReferenceRate,
          (targetAngles - oldTarget).cwiseAbs().maxCoeff() / dt);
  }

  void applyTorque() {
    const Vec q = robot.jointAngles(robot.data);
    const Vec dq = robot.jointSpeeds(robot.data);
    robot.disableSuction();
    // Gravity only: zero velocities before RNE, so no Coriolis/contact force
    // is mistaken for gravity. Only the swing leg receives feedforward.
    const double authority = desiredFeet()[legIndex].ankleHold;
    if (options.gravityGain * authority > 0.0) {
      // Dedicated scratch needs only current position and zero velocity, not
      // a copy of contacts, constraint matrices or the physics solver state.
      mju_copy(robot.gravity->qpos, robot.data->qpos, robot.model->nq);
      mju_zero(robot.gravity->qvel, robot.model->nv);
      mj_kinematics(robot.model, robot.gravity.get());
      mj_comPos(robot.model, robot.gravity.get());
      mj_comVel(robot.model, robot.gravity.get());
      mj_rne(robot.model, robot.gravity.get(), 0, robot.gravity->qfrc_bias);
    }
    maximumTorque = 0.0;
    for (int s = 0; s < 4; ++s) {
      for (int j = 0; j < 4; ++j) {
        const int k = 4 * s + j;
        const int actuator = robot.leg[s].actuator[j];
        double torque = v0_r4::joint_kp * (targetAngles[k] - q[k]) -
                        v0_r4::joint_kd * dq[k];
        const double desiredGravity = s == legIndex ? std::clamp(
            options.gravityGain * authority * robot.gravity->qfrc_bias[robot.leg[s].dof[j]],
            -v0_r4::gravity_torque_limit, v0_r4::gravity_torque_limit) : 0.0;
        const double maxChange = v0_r4::gravity_torque_rate * robot.model->opt.timestep;
        gravityTorque[k] += std::clamp(desiredGravity - gravityTorque[k], -maxChange, maxChange);
        torque += gravityTorque[k];
        maximumGravityTorque = std::max(maximumGravityTorque, std::abs(gravityTorque[k]));
        const double low = robot.model->actuator_ctrlrange[2 * actuator];
        const double high = robot.model->actuator_ctrlrange[2 * actuator + 1];
        if (torque < low || torque > high)
          ++torqueSaturationCount;
        torque = std::clamp(torque, low, high);
        robot.data->ctrl[actuator] = torque;
        maximumTorque = std::max(maximumTorque, std::abs(torque));
        maximumTorqueSeen = std::max(maximumTorqueSeen, std::abs(torque));
        maximumJointError =
            std::max(maximumJointError, std::abs(targetAngles[k] - q[k]));
        maximumReferenceError = std::max(
            maximumReferenceError, std::abs(targetAngles[k] - previousTarget[k]));
      }
    }
    previousTarget = targetAngles;
  }

  void observe() {
    if (stage == Stage::SwingLift || stage == Stage::SwingTravel ||
        stage == Stage::SwingLower || stage == Stage::Touchdown) {
      if (robot.footContactForce(legIndex) < 1.0) {
        airborneTime += robot.model->opt.timestep;
      } else {
        if (airborneTime >= 0.04) {
          const double *r = robot.data->geom_xmat + 9 * robot.leg[legIndex].soleGeom;
          maximumFirstContactTilt = std::max(maximumFirstContactTilt,
              std::acos(std::clamp(r[8], -1.0, 1.0)));
          ++measuredTouchdowns;
        }
        airborneTime = 0.0;
      }
      if (airborneTime >= 0.04) {
        for (int j = 0; j < 4; ++j) {
          const double error = targetAngles[4 * legIndex + j] -
              robot.data->qpos[robot.leg[legIndex].qpos[j]];
          swingJointSquaredError[j] += error * error;
        }
        ++swingTrackingSamples;
      }
    }
    const double *baseRotation = robot.data->xmat + 9 * robot.baseBody;
    const double rawYaw = std::atan2(baseRotation[3], baseRotation[0]);
    measuredYawUnwrapped += angleDifference(rawYaw, previousMeasuredYaw);
    previousMeasuredYaw = rawYaw;
    const double vx = robot.data->qvel[robot.model->jnt_dofadr[robot.baseFree]];
    if (time <= landingTransitionEnd) {
      maximumLandingTransitionSpeed = std::max(maximumLandingTransitionSpeed, std::abs(vx));
      maximumLandingTransitionAcceleration = std::max(maximumLandingTransitionAcceleration,
          std::abs(vx - previousForwardSpeed) / robot.model->opt.timestep);
    }
    if (time <= roundTransitionEnd) {
      maximumTransitionSpeed = std::max(maximumTransitionSpeed, std::abs(vx));
      maximumTransitionAcceleration = std::max(maximumTransitionAcceleration,
          std::abs(vx - previousForwardSpeed) / robot.model->opt.timestep);
    }
    previousForwardSpeed = vx;
    if (gaitStartTime >= 0.0 && !finished()) {
      int moving = 0;
      for (int s = 0; s < 4; ++s)
        if (std::abs(robot.data->qvel[robot.leg[s].dof[0]]) > 0.5 * kDeg) ++moving;
      if (moving == 4) simultaneousJ1Time += robot.model->opt.timestep;
    }
    // Query the actual CAD convex meshes, including pairs excluded by the
    // assembly filter. This catches folded-foot collisions on model overrides.
    if (++observationSteps % 10 == 0) {
      for (int s = 0; s < 4; ++s) {
        for (std::size_t j = 1; j < robot.ankleGeoms[s].size(); ++j) {
          mjContact contacts[mjMAXCONPAIR]{};
          const int count = mjCOLLISIONFUNC[mjGEOM_MESH][mjGEOM_MESH](
              robot.model, robot.data, contacts,
              robot.ankleGeoms[s][0], robot.ankleGeoms[s][j], 0.0);
          for (int c = 0; c < count; ++c) {
            maximumAnklePenetration = std::max(maximumAnklePenetration, -double(contacts[c].dist));
            if (contacts[c].dist < -0.0005)
              throw std::runtime_error("foot disk intersects ankle assembly: " + kLegs[s] +
                  " part=" + std::to_string(j) + " depth=" + std::to_string(contacts[c].dist) +
                  " ankle_deg=" + std::to_string(robot.data->qpos[robot.leg[s].qpos[3]] / kDeg));
          }
        }
      }
    }
    const auto actualFeet = robot.feet(robot.data);
    if (stage == Stage::SwingLift || stage == Stage::SwingTravel ||
        stage == Stage::SwingLower || stage == Stage::Touchdown) {
      const Vec2 referencePosition(robot.desiredBaseX, robot.desiredBaseY);
      const Vec2 measuredPosition(robot.data->xpos[3 * robot.baseBody],
                                  robot.data->xpos[3 * robot.baseBody + 1]);
      maximumSwingReferenceDrift = std::max(
          maximumSwingReferenceDrift,
          (referencePosition - swingBaseReferencePosition).norm());
      maximumSwingBaseExcursion = std::max(
          maximumSwingBaseExcursion,
          (measuredPosition - swingBaseMeasuredPosition).norm());
      maximumSwingYawReferenceDrift = std::max(
          maximumSwingYawReferenceDrift,
          std::abs(angleDifference(robot.desiredBaseYaw,
                                   swingBaseReferenceYaw)));
      maximumSwingBaseYawExcursion = std::max(
          maximumSwingBaseYawExcursion,
          std::abs(measuredYawUnwrapped - swingBaseMeasuredYaw));
      if (desiredFeet()[legIndex].ankleHold > 0.999)
        maximumSwingAnkleHoldError = std::max(maximumSwingAnkleHoldError,
            std::abs(robot.data->qpos[robot.leg[legIndex].qpos[3]] - swingAnkleAngle));
      const double clearance =
          actualFeet[legIndex].position.z() - swingStart.position.z();
      swingPeak = std::max(swingPeak, clearance);
      const int geom = robot.leg[legIndex].soleGeom;
      const double *rot = robot.data->geom_xmat + 9 * geom;
      double bottom = robot.data->geom_xpos[3 * geom + 2];
      for (int axis = 0; axis < 3; ++axis)
        bottom -= std::abs(rot[6 + axis]) * robot.model->geom_size[3 * geom + axis];
      swingBottomPeak = std::max(swingBottomPeak, bottom);
      swingMinimumBottom = std::min(swingMinimumBottom, bottom);
      if (bottom < v0_r4::minimum_visual_ground_clearance)
        throw std::runtime_error("swing sole penetrated the visual ground plane: " +
                                 kLegs[legIndex]);
      maximumMeasuredClearance = std::max(maximumMeasuredClearance, clearance);
      if (stage == Stage::SwingLift)
        maximumLiftClearance = std::max(maximumLiftClearance, clearance);
      else if (stage == Stage::SwingTravel)
        maximumTravelClearance = std::max(maximumTravelClearance, clearance);
      else if (stage == Stage::SwingLower)
        maximumLowerClearance = std::max(maximumLowerClearance, clearance);
    }
    const Vec3 basePosition = Eigen::Map<const Vec3>(
        robot.data->xpos + 3 * robot.baseBody);
    minimumBaseHeight = std::min(minimumBaseHeight, basePosition.z());
    maximumLateralDrift = std::max(maximumLateralDrift,
        std::abs(rotate(basePosition.head<2>() - initialMeasuredBasePosition,
                        -initialBaseYaw).y()));
    maximumBaseDisplacement = std::max(
        maximumBaseDisplacement,
        (basePosition.head<2>() - initialMeasuredBasePosition).norm());
    const double *quat = robot.data->xquat + 4 * robot.baseBody;
    const double tilt = 2.0 * std::acos(std::clamp(std::abs(quat[0]), 0.0, 1.0));
    maximumBaseTilt = std::max(maximumBaseTilt, tilt);
    const double roll = std::atan2(baseRotation[7], baseRotation[8]);
    const double pitch = std::asin(std::clamp(-baseRotation[6], -1.0, 1.0));
    const double yaw = rawYaw;
    maximumBaseRoll = std::max(maximumBaseRoll, std::abs(roll));
    maximumBasePitch = std::max(maximumBasePitch, std::abs(pitch));
    maximumBaseYaw = std::max(maximumBaseYaw,
                              std::abs(measuredYawUnwrapped - initialBaseYaw));
    maximumYawTrackingError = std::max(
        maximumYawTrackingError,
        std::abs(angleDifference(robot.desiredBaseYaw, yaw)));
    const Vec2 desiredBase(robot.desiredBaseX, robot.desiredBaseY);
    maximumBaseTrackingError = std::max(
        maximumBaseTrackingError,
        (basePosition.head<2>() - desiredBase).norm());
    if (stage == Stage::SwingLift || stage == Stage::SwingTravel ||
        stage == Stage::SwingLower || stage == Stage::Touchdown) {
      std::array<Vec2, 3> actualSupport{};
      int supportIndex = 0;
      for (int s = 0; s < 4; ++s) {
        if (s != legIndex) {
          actualSupport[supportIndex++] = actualFeet[s].position.head<2>();
          maximumStanceFootExcursion = std::max(maximumStanceFootExcursion,
              (actualFeet[s].position - measuredSupportAtLift[s].position).head<2>().norm());
        }
      }
      const Vec2 actualCom = Eigen::Map<const Vec3>(
          robot.data->subtree_com + 3 * robot.baseBody).head<2>();
      minimumSupportCenterMargin = std::min(
          minimumSupportCenterMargin,
          triangleMargin(actualSupport, actualCom));
      minimumSupportPolygonMargin = std::min(
          minimumSupportPolygonMargin,
          polygonMargin(projectedSolePolygon(), actualCom));
      std::vector<Vec2> contactPoints;
      std::array<bool, 4> supported{};
      for (int i = 0; i < robot.data->ncon; ++i) {
        const mjContact &c = robot.data->contact[i];
        for (int s = 0; s < 4; ++s) {
          if (s == legIndex) continue;
          if (!((c.geom1 == robot.floorGeom && c.geom2 == robot.leg[s].soleGeom) ||
                (c.geom2 == robot.floorGeom && c.geom1 == robot.leg[s].soleGeom))) continue;
          mjtNum f[6]{};
          mj_contactForce(robot.model, robot.data, i, f);
          if (f[0] > 0.1) {
            contactPoints.emplace_back(c.pos[0], c.pos[1]);
            supported[s] = true;
          }
        }
      }
      if (contactPoints.size() >= 3) {
        const auto hull = convexHull(contactPoints);
        if (hull.size() >= 3)
          minimumContactMargin = std::min(minimumContactMargin, polygonMargin(hull, actualCom));
      }
      if (std::count(supported.begin(), supported.end(), true) < 3)
        supportLossTime += robot.model->opt.timestep;
      else supportLossTime = 0.0;
      maximumSupportLossTime = std::max(maximumSupportLossTime, supportLossTime);
      const Vec2 supportCenter =
          (actualSupport[0] + actualSupport[1] + actualSupport[2]) / 3.0;
      maximumComSupportOffset = std::max(
          maximumComSupportOffset, (actualCom - supportCenter).norm());
    }
    double totalSupportForce = 0.0;
    for (int contactIndex = 0; contactIndex < robot.data->ncon; ++contactIndex) {
      mjtNum force[6]{};
      mj_contactForce(robot.model, robot.data, contactIndex, force);
      if (force[0] > 0.0)
        totalSupportForce += force[0];
    }
    minimumSupportForce = std::min(minimumSupportForce, totalSupportForce);
    const auto requestedFeet = desiredFeet();
    for (int s = 0; s < 4; ++s)
      maximumFootTargetError = std::max(
          maximumFootTargetError,
          (actualFeet[s].position - robot.targetPosition(requestedFeet[s], s, robot.data)).norm());
    for (int weld : robot.weld)
      if (robot.data->eq_active[weld])
        throw std::runtime_error("unexpected active suction weld");
    if (std::abs(roll) > 12.0 * kDeg || std::abs(pitch) > 12.0 * kDeg ||
        basePosition.z() < 0.08 || maximumSupportLossTime > 0.15)
      throw std::runtime_error("crawl stability guard: time=" + std::to_string(time) +
          " roll=" + std::to_string(roll / kDeg) + " pitch=" + std::to_string(pitch / kDeg) +
          " base_z=" + std::to_string(basePosition.z()) +
          " support_loss_s=" + std::to_string(maximumSupportLossTime));
  }
};

#include "hardware_export.hpp"

struct Viewer {
  GLFWwindow *window = nullptr;
  mjvCamera camera;
  mjvOption option;
  mjvScene scene;
  mjrContext context;
  bool paused = false;
  double cursorX = 0.0;
  double cursorY = 0.0;

  Viewer(const mjModel *model) {
    if (!glfwInit())
      throw std::runtime_error("GLFW initialization failed");
    window = glfwCreateWindow(1280, 800, "ClimbRobo V0-R4-1 angle control", nullptr, nullptr);
    if (!window)
      throw std::runtime_error("GLFW window creation failed");
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    glfwSetWindowUserPointer(window, this);
    glfwSetKeyCallback(window, [](GLFWwindow *w, int key, int, int action, int) {
      if (action != GLFW_PRESS) return;
      auto &v = *static_cast<Viewer *>(glfwGetWindowUserPointer(w));
      if (key == GLFW_KEY_SPACE) v.paused = !v.paused;
      if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(w, GLFW_TRUE);
    });
    glfwSetScrollCallback(window, [](GLFWwindow *w, double, double y) {
      auto &v = *static_cast<Viewer *>(glfwGetWindowUserPointer(w));
      v.camera.distance = std::clamp(v.camera.distance * std::exp(-0.1 * y), 0.3, 5.0);
    });
    glfwSetCursorPosCallback(window, [](GLFWwindow *w, double x, double y) {
      auto &v = *static_cast<Viewer *>(glfwGetWindowUserPointer(w));
      if (glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
        v.camera.azimuth -= 0.3 * (x - v.cursorX);
        v.camera.elevation = std::clamp(v.camera.elevation - 0.3 * (y - v.cursorY), -89.0, -5.0);
      }
      v.cursorX = x;
      v.cursorY = y;
    });
    mjv_defaultCamera(&camera);
    mjv_defaultOption(&option);
    mjv_defaultScene(&scene);
    mjr_defaultContext(&context);
    mjv_makeScene(model, &scene, 2000);
    mjr_makeContext(model, &context, mjFONTSCALE_150);
    camera.azimuth = 135.0;
    camera.elevation = -25.0;
    camera.distance = 1.75;
    camera.lookat[0] = 0.0;
    camera.lookat[1] = 0.0;
    camera.lookat[2] = 0.08;
  }
  ~Viewer() {
    mjv_freeScene(&scene);
    mjr_freeContext(&context);
    if (window)
      glfwDestroyWindow(window);
    glfwTerminate();
  }
  void draw(const mjModel *model, mjData *data) {
    const int base = mj_name2id(model, mjOBJ_BODY, "base");
    std::copy_n(data->xpos + 3 * base, 3, camera.lookat);
    mjrRect viewport{0, 0, 0, 0};
    glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
    mjv_updateScene(model, data, &option, nullptr, &camera, mjCAT_ALL, &scene);
    mjr_render(viewport, &scene, &context);
    glfwSwapBuffers(window);
    glfwPollEvents();
  }
};

bool finiteState(const mjModel *model, const mjData *data) {
  for (int i = 0; i < model->nq; ++i)
    if (!std::isfinite(data->qpos[i]))
      return false;
  for (int i = 0; i < model->nv; ++i)
    if (!std::isfinite(data->qvel[i]))
      return false;
  return true;
}

int run(const Options &options) {
  char error[1024]{};
  Model model(mj_loadXML(options.model.c_str(), nullptr, error, sizeof(error)),
              mj_deleteModel);
  if (!model)
    throw std::runtime_error(std::string("MuJoCo XML load failed: ") + error);
  Data data(mj_makeData(model.get()), mj_deleteData);
  if (!data)
    throw std::runtime_error("MuJoCo data allocation failed");
  mj_forward(model.get(), data.get());
  Robot robot(model.get(), data.get());
  mj_forward(model.get(), data.get());
  Controller controller(robot, options);

  if (options.checkModel) {
    for (int i = 0; i < 100; ++i) {
      controller.applyTorque();
      mj_step(model.get(), data.get());
    }
    if (!finiteState(model.get(), data.get()))
      throw std::runtime_error("non-finite state during model check");
    std::cout << "PASS: R4-1 angle controller model load, no-suction mode, "
              << "nq=" << model->nq << " nv=" << model->nv
              << " nu=" << model->nu << '\n';
    std::cout << "startup_base_z="
              << data->xpos[3 * robot.baseBody + 2]
              << " startup_foot_z=";
    for (int s = 0; s < 4; ++s)
      std::cout << (s ? "," : "") << data->site_xpos[3 * robot.leg[s].site + 2];
    std::cout << " startup_joint_deg=";
    const Vec startupQ = robot.jointAngles(data.get());
    for (int i = 0; i < startupQ.size(); ++i)
      std::cout << (i ? "," : "") << startupQ[i] / kDeg;
    std::cout << "\nstartup_joint_bias_nm=";
    for (int s = 0; s < 4; ++s)
      for (int j = 0; j < 4; ++j)
        std::cout << ((s || j) ? "," : "")
                  << data->qfrc_bias[robot.leg[s].dof[j]];
    std::cout << '\n';
    return 0;
  }

  if (options.checkStatic) {
    for (int i = 0; i < 3000; ++i) {
      controller.applyTorque();
      mj_step(model.get(), data.get());
      controller.observe();
    }
    if (!finiteState(model.get(), data.get()))
      throw std::runtime_error("non-finite state during static check");
    const double *base = data->xpos + 3 * robot.baseBody;
    if (controller.maximumBaseRoll > 2.0 * kDeg ||
        controller.maximumBasePitch > 2.0 * kDeg ||
        controller.maximumLateralDrift > 0.01 ||
        std::abs(base[0] - controller.initialBasePosition.x()) > 0.01 ||
        std::abs(base[2] - controller.supportBaseHeight) > 0.01 ||
        controller.torqueSaturationCount != 0)
      throw std::runtime_error("low-stance hold is unstable");
    std::cout << "PASS: R4-1 static angle hold; sim_time_s=" << data->time
              << " base_world_xyz=" << base[0] << "," << base[1] << ","
              << base[2] << " max_base_tilt_deg="
              << controller.maximumBaseTilt / kDeg
              << " max_joint_error_deg="
              << controller.maximumJointError / kDeg
              << " max_abs_torque_nm=" << controller.maximumTorqueSeen
              << " suction_welds=0\n";
    return 0;
  }

  if (!options.hardwareTrajectory.empty() && std::abs(model->opt.timestep - .001) > 1e-12)
    throw std::runtime_error("R5_1 export requires the delivered 1 kHz physics/control timestep");
  HardwareExport hardware(options.hardwareTrajectory);
  hardware.sample(controller, 0.0);
  std::unique_ptr<Viewer> viewer;
  if (!options.headless)
    viewer = std::make_unique<Viewer>(model.get());

  const double bodyPhaseTime = options.segmented ? 0.0 :
      v0_r4::body_shift_time + v0_r4::body_shift_settle_time;
  const double maxTime = options.startup + v0_r4::settle_time +
                         options.cycles *
                             (options.cycle + bodyPhaseTime +
                              v0_r4::touchdown_max_time) +
                         1.0 + (options.segmented ? options.cycles *
                           (2*Controller::segmentSettleTimeout+2*Controller::segmentMarkerSeconds)+Controller::segmentMarkerSeconds : 0.0);
  double nextDraw = 0.0;
  double doneTime = -1.0;
  double wallOrigin = viewer ? glfwGetTime() : 0.0;
  int steps = 0;
  std::ofstream log;
  if (!options.log.empty()) {
    log.open(options.log);
    if (!log) throw std::runtime_error("Cannot open CSV: " + options.log);
    log << "time,stage,leg,base_x,base_y,base_z,ref_x,ref_y,ref_yaw,roll,pitch,yaw,com_x,com_y";
    for (const auto &name : kLegs)
      log << ',' << name << "_x," << name << "_y," << name << "_z," << name << "_fz";
    for (const auto &name : kLegs)
      log << ',' << name << "_j1_deg," << name << "_j1_target_deg," << name << "_j1_speed_deg_s";
    for (const auto &name : kLegs)
      log << ',' << name << "_j2_deg," << name << "_j3_deg," << name << "_j4_deg,"
          << name << "_j4_target_deg," << name << "_sole_tilt_deg";
    log << '\n';
  }
  while (options.continuous || data->time < maxTime) {
    if (viewer && glfwWindowShouldClose(viewer->window)) break;
    if (viewer && viewer->paused) {
      viewer->draw(model.get(), data.get());
      std::this_thread::sleep_for(std::chrono::milliseconds(16));
      wallOrigin = glfwGetTime() - data->time;
      continue;
    }
    // Update the angle reference at the physics rate.  The R4-1 model has a
    // light distal chain and a floating base; holding a high-gain torque for
    // five 1 ms steps causes avoidable contact-induced drift.
    controller.update(model->opt.timestep);
    controller.applyTorque();
    mj_step(model.get(), data.get());
    controller.observe();
    if (controller.finished() && doneTime < 0.0) doneTime = data->time;
    if (doneTime >= 0.0 && data->time - doneTime >= 1.0) break;
    ++steps;
    if (steps % 10 == 0) hardware.sample(controller, steps * .001);
    if (log && steps % 20 == 0) {
      const auto feet = robot.feet(data.get());
      const double *base = data->xpos + 3 * robot.baseBody;
      const double *rot = data->xmat + 9 * robot.baseBody;
      log << std::setprecision(8) << data->time << ',' << stageName(controller.stage) << ',' << controller.legIndex
          << ',' << base[0] << ',' << base[1] << ',' << base[2]
          << ',' << robot.desiredBaseX << ',' << robot.desiredBaseY
          << ',' << robot.desiredBaseYaw / kDeg
          << ',' << std::atan2(rot[7], rot[8]) / kDeg
          << ',' << std::asin(std::clamp(-rot[6], -1.0, 1.0)) / kDeg
          << ',' << std::atan2(rot[3], rot[0]) / kDeg
          << ',' << data->subtree_com[3 * robot.baseBody] << ',' << data->subtree_com[3 * robot.baseBody+1];
      for (int s = 0; s < 4; ++s)
        log << ',' << feet[s].position.x() << ',' << feet[s].position.y() << ',' << feet[s].position.z() << ',' << robot.footContactForce(s);
      for (int s = 0; s < 4; ++s)
        log << ',' << data->qpos[robot.leg[s].qpos[0]] / kDeg
            << ',' << controller.targetAngles[4*s] / kDeg
            << ',' << data->qvel[robot.leg[s].dof[0]] / kDeg;
      for (int s = 0; s < 4; ++s)
        log << ',' << data->qpos[robot.leg[s].qpos[1]] / kDeg
            << ',' << data->qpos[robot.leg[s].qpos[2]] / kDeg
            << ',' << data->qpos[robot.leg[s].qpos[3]] / kDeg
            << ',' << controller.targetAngles[4*s+3] / kDeg
            << ',' << std::acos(std::clamp(data->geom_xmat[9 * robot.leg[s].soleGeom + 8], -1.0, 1.0)) / kDeg;
      log << '\n';
    }
    if (!finiteState(model.get(), data.get()))
      throw std::runtime_error("non-finite state during R4-1 gait");
    if (viewer && data->time >= nextDraw) {
      const double delay = wallOrigin + data->time - glfwGetTime();
      if (delay > 0.0)
        std::this_thread::sleep_for(std::chrono::duration<double>(delay));
      viewer->draw(model.get(), data.get());
      nextDraw += 1.0 / 60.0;
      if (glfwWindowShouldClose(viewer->window))
        break;
    }
  }

  std::cout << "METRICS: R4-1 angle gait; mode=" << modeName(options.mode)
            << " steps=" << steps
            << " sim_time_s=" << std::fixed << std::setprecision(3)
            << data->time << " completed_cycles=" << controller.completedCycles
            << " max_requested_clearance_m=" << controller.maximumClearance
            << " max_measured_clearance_m=" << controller.maximumMeasuredClearance
            << " max_lift_clearance_m=" << controller.maximumLiftClearance
            << " max_travel_clearance_m=" << controller.maximumTravelClearance
            << " max_lower_clearance_m=" << controller.maximumLowerClearance
            << " min_base_height_m=" << controller.minimumBaseHeight
            << " min_support_force_n=" << controller.minimumSupportForce
            << " max_base_tilt_deg=" << controller.maximumBaseTilt / kDeg
            << " max_base_roll_deg=" << controller.maximumBaseRoll / kDeg
            << " max_base_pitch_deg=" << controller.maximumBasePitch / kDeg
            << " max_base_yaw_deg=" << controller.maximumBaseYaw / kDeg
            << " max_yaw_tracking_error_deg="
            << controller.maximumYawTrackingError / kDeg
            << " min_support_center_triangle_margin_m="
            << controller.minimumSupportCenterMargin
            << " min_projected_sole_polygon_margin_m="
            << controller.minimumSupportPolygonMargin
            << " min_planned_center_margin_m="
            << controller.minimumPlannedSupportMargin
            << " max_com_support_offset_m="
            << controller.maximumComSupportOffset
            << " max_body_shift_m=" << controller.maximumBodyShift
            << " max_base_xy_tracking_error_m="
            << controller.maximumBaseTrackingError
            << " max_joint_error_deg=" << controller.maximumJointError / kDeg
            << " max_reference_step_deg=" << controller.maximumReferenceError / kDeg
            << " max_foot_target_error_m=" << controller.maximumFootTargetError
            << " max_landing_position_error_m="
            << controller.maximumLandingPositionError
            << " max_landing_height_error_m="
            << controller.maximumLandingHeightError
            << " max_abs_torque_nm=" << controller.maximumTorqueSeen
            << " torque_saturation_events=" << controller.torqueSaturationCount
            << " min_round_advance_m=" << controller.minimumRoundAdvance
            << " min_swing_peak_m=" << controller.minimumSwingPeak
            << " min_swing_bottom_peak_m=" << controller.minimumSwingBottomPeak
            << " min_swing_ground_clearance_m="
            << controller.minimumSwingMinimumBottom
            << " max_ankle_mesh_penetration_m=" << controller.maximumAnklePenetration
            << " max_swing_xy_reference_drift_m=" << controller.maximumSwingReferenceDrift
            << " max_swing_body_xy_excursion_m=" << controller.maximumSwingBaseExcursion
            << " max_swing_yaw_reference_drift_deg="
            << controller.maximumSwingYawReferenceDrift / kDeg
            << " max_swing_body_yaw_excursion_deg="
            << controller.maximumSwingBaseYawExcursion / kDeg
            << " max_swing_j4_adjustment_deg=" << controller.maximumSwingAnkleHoldError / kDeg
            << " confirmed_touchdown_tilt_max_deg=" << controller.maximumTouchdownTilt / kDeg
            << " first_contact_tilt_max_deg=" << controller.maximumFirstContactTilt / kDeg
            << " measured_touchdowns=" << controller.measuredTouchdowns
            << " max_gravity_feedforward_nm=" << controller.maximumGravityTorque
            << " simultaneous_j1_motion_s=" << controller.simultaneousJ1Time
            << " gait_duration_s=" << (controller.gaitFinishTime >= 0.0 ? controller.gaitFinishTime : data->time) - controller.gaitStartTime
            << " max_stance_foot_excursion_m=" << controller.maximumStanceFootExcursion
            << " completed_anchor_transfers=" << controller.completedAnchorTransfers
            << " max_unrelated_anchor_change_m=" << controller.maximumUnrelatedAnchorChange
            << " max_landing_transition_vx_m_s=" << controller.maximumLandingTransitionSpeed
            << " max_landing_transition_ax_m_s2=" << controller.maximumLandingTransitionAcceleration
            << " max_landing_transition_qref_deg_s=" << controller.maximumLandingTransitionReferenceRate / kDeg
            << " max_round_transition_vx_m_s=" << controller.maximumTransitionSpeed
            << " max_round_transition_ax_m_s2=" << controller.maximumTransitionAcceleration
            << " max_round_transition_qref_deg_s=" << controller.maximumTransitionReferenceRate / kDeg
            << std::setprecision(6)
            << " mean_forward_speed_m_s="
            << (data->xpos[3 * robot.baseBody] - controller.initialMeasuredBasePosition.x()) / data->time
            << std::setprecision(3)
            << " max_lateral_drift_m=" << controller.maximumLateralDrift
            << " max_base_displacement_m=" << controller.maximumBaseDisplacement
            << " min_actual_contact_margin_m=" << controller.minimumContactMargin
            << " max_support_loss_s=" << controller.maximumSupportLossTime
            << " final_base_world_xyz="
            << data->xpos[3 * robot.baseBody] << ","
            << data->xpos[3 * robot.baseBody + 1] << ","
            << data->xpos[3 * robot.baseBody + 2]
            << " desired_base_xy=" << robot.desiredBaseX << ","
            << robot.desiredBaseY << " desired_base_yaw_deg="
            << robot.desiredBaseYaw / kDeg << " measured_turn_deg="
            << (controller.measuredYawUnwrapped - controller.initialBaseYaw) / kDeg
            << " suction_welds=0\n";
  std::cout << "landing_position_error_by_leg_m=";
  for (int s = 0; s < 4; ++s)
    std::cout << (s ? "," : "") << controller.landingPositionError[s];
  std::cout << " landing_height_error_by_leg_m=";
  for (int s = 0; s < 4; ++s)
    std::cout << (s ? "," : "") << controller.landingHeightError[s];
  std::cout << " landing_ik_residual_by_leg_m=";
  for (int s = 0; s < 4; ++s)
    std::cout << (s ? "," : "") << controller.landingIkResidual[s];
  std::cout << " landing_contact_force_by_leg_n=";
  for (int s = 0; s < 4; ++s)
    std::cout << (s ? "," : "") << controller.landingContactForce[s];
  std::cout << '\n';
  std::cout << "swing_joint_tracking_rms_deg=";
  for (int j = 0; j < 4; ++j)
    std::cout << (j ? "," : "") << std::sqrt(
        controller.swingJointSquaredError[j] /
        std::max(1, controller.swingTrackingSamples)) / kDeg;
  std::cout << '\n';
  if (options.checkGait && controller.completedCycles != options.cycles)
    throw std::runtime_error("gait did not complete the requested cycles");
  if (options.checkGait && options.clearance >= 0.09 &&
      controller.minimumSwingBottomPeak < 0.80 * options.clearance)
    throw std::runtime_error(
        "a swing sole did not reach 80 percent of requested clearance");
  if (options.checkGait && controller.torqueSaturationCount != 0)
    throw std::runtime_error("joint torque saturated during the crawl gait");
  if (options.checkGait && !options.segmented &&
      (controller.maximumSwingReferenceDrift > 1e-12 ||
       controller.maximumSwingYawReferenceDrift > 1e-12))
    throw std::runtime_error("body pose reference changed while a foot was swinging");
  if (options.checkGait && !options.segmented &&
      controller.maximumSwingBaseExcursion > v0_r4::max_swing_body_excursion)
    throw std::runtime_error("measured body XY excursion exceeded the swing hold limit");
  if (options.checkGait && controller.maximumSwingBaseYawExcursion > 2.0 * kDeg)
    throw std::runtime_error("measured body yaw excursion exceeded the swing hold limit");
  if (options.checkGait && controller.maximumSwingAnkleHoldError >
      v0_r4::swing_j4_adjustment + 3.0 * kDeg)
    throw std::runtime_error("swing ankle exceeded its adjustment envelope");
  if (options.checkGait && controller.maximumTouchdownTilt > 5.0 * kDeg)
    throw std::runtime_error("confirmed touchdown sole tilt exceeded 5 degrees");
  if (options.checkGait &&
      (controller.completedAnchorTransfers != options.cycles - 1 ||
       controller.maximumUnrelatedAnchorChange > 1e-12))
    throw std::runtime_error("per-foot anchor transfer changed unrelated support references");
  if (options.checkGait && controller.completedCycles > 1 &&
      (controller.maximumLandingTransitionSpeed > 0.15 ||
       controller.maximumLandingTransitionAcceleration > 3.0 ||
       controller.maximumLandingTransitionReferenceRate > 120.0 * kDeg))
    throw std::runtime_error("landing transition exceeded smooth-transfer limits");
  if (options.checkGait && controller.completedCycles > 4 &&
      (controller.maximumTransitionSpeed > 0.15 ||
       controller.maximumTransitionAcceleration > 3.0 ||
       controller.maximumTransitionReferenceRate > 120.0 * kDeg))
    throw std::runtime_error("round transition exceeded smooth-transfer limits");
  if (options.checkGait &&
      (controller.maximumBaseRoll > 3.0 * kDeg ||
       controller.maximumBasePitch > 3.0 * kDeg))
    throw std::runtime_error("base roll or pitch exceeded crawl limits");
  if (options.checkGait && options.mode == MotionMode::Forward &&
      (controller.maximumBaseYaw > 5.0 * kDeg ||
       controller.maximumLateralDrift > 0.03))
    throw std::runtime_error("forward crawl heading or lateral drift exceeded limits");
  if (options.checkGait && options.mode != MotionMode::Forward &&
      (controller.maximumYawTrackingError > 3.0 * kDeg ||
       controller.maximumBaseDisplacement > 0.03))
    throw std::runtime_error("turn heading tracking or position hold exceeded limits");
  if (options.checkGait && (controller.minimumContactMargin <= 0.0 ||
                           controller.minimumContactMargin == 1e9 ||
                           controller.maximumSupportLossTime > 0.05))
    throw std::runtime_error(
        "COM or support contact failed the loaded three-foot polygon check");
  if (options.checkGait && controller.confirmedLandings != options.cycles)
    throw std::runtime_error(
        "a swing foot did not establish ordinary ground contact");
  if (options.checkGait && options.cycles >= 4) {
    const double command = options.mode == MotionMode::Forward
                               ? options.step
                               : options.turnAngle;
    const double progress = controller.measuredProgress();
    if (controller.minimumRoundAdvance < 0.70 * command ||
        progress < 0.70 * (options.cycles / 4) * command)
      throw std::runtime_error(options.mode == MotionMode::Forward
                                   ? "insufficient actual forward progress"
                                   : "insufficient actual turn progress");
  }
  if (options.checkGait)
    std::cout << "PASS: " << modeName(options.mode)
              << " crawl, per-swing clearance, loaded support, attitude and touchdown checks\n";
  else
    std::cout << (controller.finished() ? "DONE" : "STOPPED") << ": R4-1 angle gait\n";
  if (options.segmented) {
    std::cout << std::setprecision(12) << "SEGMENT_AUDIT max_body_ik_residual_m=" << controller.segmentMaximumIKResidual
              << " measured_support_drift_m=" << controller.segmentMaximumMeasuredSupportDrift
              << " anchor_mutation_m=" << controller.segmentMaximumAnchorMutation
              << " hold_body_reference_drift=" << controller.segmentMaximumHoldBodyDrift
              << " max_stationary_reference_rate_rad_s=" << controller.segmentMaximumStopRate << "\n";
    if (controller.segmentMaximumStopRate > .11*kDeg || controller.segmentMaximumHoldBodyDrift > 1e-12 ||
        controller.segmentMaximumAnchorMutation > 1e-12)
      throw std::runtime_error("segmented stationary/anchor reference contract failed");
  }
  hardware.commit(); // Publish only after the original finite-gait checks pass.
  return 0;
}

} // namespace

int main(int argc, char **argv) {
  try {
    if (argc == 2 && std::string(argv[1]) == "--export-identity") {
      std::cout << "{\"version\":\"R5_1\",\"model_sha256\":\"" R5_MODEL_SHA
                   "\",\"source_sha256\":\"" R5_1_SOURCE_SHA "\",\"rate_hz\":100}\n";
      return 0;
    }
    const Options options = parseOptions(argc, argv);
    return run(options);
  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
