#include "r4_position/teleop.hpp"

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

constexpr double kPositionKp = 120.0;
constexpr double kVelocityKd = 2.5;
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

struct Options {
  std::string model = R41_TELEOP_MODEL;
  bool headless = false;
  bool checkTurn = false;
  bool checkBackward = false;
  double seconds = 0.0;
  double turnDegrees = 90.0;
  r4_mvp::MotionMode initialMode = r4_mvp::MotionMode::Hold;
};

r4_mvp::MotionMode parseMode(const std::string &text) {
  if (text == "hold") return r4_mvp::MotionMode::Hold;
  if (text == "forward") return r4_mvp::MotionMode::Forward;
  if (text == "backward") return r4_mvp::MotionMode::Backward;
  if (text == "left") return r4_mvp::MotionMode::TurnLeft;
  if (text == "right") return r4_mvp::MotionMode::TurnRight;
  throw std::runtime_error(
      "--mode must be hold, forward, backward, left, or right");
}

Options parseOptions(int argc, char **argv) {
  Options result;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      std::cout
          << "MuJoCo keyboard visualization (simulation only)\n"
          << "Usage: " << argv[0]
          << " [--model XML] [--headless --seconds N --mode MODE]"
             " [--turn-degrees DEG] [--check-turn | --check-backward]\n"
          << "Window keys: W forward, S/X backward, A turn left DEG, "
             "D turn right DEG, Space hold, "
             "P pause, R reset, Q/Esc quit.\n"
          << "MODE: hold, forward, backward, left, or right.\n";
      std::exit(0);
    }
    auto value = [&](const char *name) -> std::string {
      if (++i >= argc)
        throw std::runtime_error(std::string(name) + " needs a value");
      return argv[i];
    };
    if (arg == "--headless") {
      result.headless = true;
    } else if (arg == "--check-turn") {
      result.checkTurn = true;
      result.headless = true;
    } else if (arg == "--check-backward") {
      result.checkBackward = true;
      result.headless = true;
    } else if (arg == "--model") {
      result.model = value("--model");
    } else if (arg == "--seconds") {
      result.seconds = std::stod(value("--seconds"));
    } else if (arg == "--turn-degrees") {
      result.turnDegrees = std::stod(value("--turn-degrees"));
    } else if (arg == "--mode") {
      result.initialMode = parseMode(value("--mode"));
    } else {
      throw std::runtime_error("unknown option: " + arg);
    }
  }
  if (!std::isfinite(result.seconds) || result.seconds < 0.0 ||
      result.seconds > 3600.0)
    throw std::runtime_error("--seconds must be in 0..3600");
  if (result.headless && result.seconds == 0.0)
    throw std::runtime_error("--headless requires --seconds N");
  if (!std::isfinite(result.turnDegrees) || result.turnDegrees < 5.0 ||
      result.turnDegrees > 180.0)
    throw std::runtime_error("--turn-degrees must be in 5..180");
  if (result.checkTurn && result.initialMode != r4_mvp::MotionMode::TurnLeft &&
      result.initialMode != r4_mvp::MotionMode::TurnRight)
    throw std::runtime_error("--check-turn requires --mode left or right");
  if (result.checkBackward &&
      result.initialMode != r4_mvp::MotionMode::Backward)
    throw std::runtime_error("--check-backward requires --mode backward");
  return result;
}

struct Robot {
  mjModel *model;
  mjData *data;
  std::array<int, r4_mvp::axes> qpos{};
  std::array<int, r4_mvp::axes> dof{};
  std::array<int, r4_mvp::axes> actuator{};
  std::array<int, 4> weld{};
  int baseBody = -1;
  r4_mvp::Axes target{};
  double maximumTorque = 0.0;
  double maximumTorqueSeen = 0.0;
  std::uint64_t saturationCount = 0;
  std::uint64_t controlSamples = 0;
  std::array<std::uint64_t, 4> saturationByJoint{};
  std::array<std::uint64_t, 4> samplesByJoint{};
  std::array<double, 4> squaredErrorByJoint{};
  double squaredTrackingError = 0.0;
  double maximumTrackingError = 0.0;

  int id(int type, const std::string &name) const {
    const int result = mj_name2id(model, type, name.c_str());
    if (result < 0)
      throw std::runtime_error("missing model object: " + name);
    return result;
  }

  Robot(mjModel *m, mjData *d) : model(m), data(d) {
    if (model->nq != 23 || model->nv != 22 || model->nu != 16)
      throw std::runtime_error("R4-1 visualization expects nq=23 nv=22 nu=16");
    const int revision = id(mjOBJ_NUMERIC, "r4_1_model_revision");
    if (model->numeric_data[model->numeric_adr[revision]] < 4.0)
      throw std::runtime_error(
          "R4-1 controller requires model revision 4 or newer");
    baseBody = id(mjOBJ_BODY, "base");
    for (std::size_t axis = 0; axis < r4_mvp::axes; ++axis) {
      const std::string &name = r4_mvp::logical_joints()[axis].name;
      const int joint = id(mjOBJ_JOINT, name);
      qpos[axis] = model->jnt_qposadr[joint];
      dof[axis] = model->jnt_dofadr[joint];
      actuator[axis] = id(mjOBJ_ACTUATOR, name + "_drive");
    }
    const char *legs[] = {"front_left", "front_right", "rear_left",
                          "rear_right"};
    for (int leg = 0; leg < 4; ++leg)
      weld[leg] = id(mjOBJ_EQUALITY,
                     std::string(legs[leg]) + "_suction_weld");
  }

  void applyTorque() {
    maximumTorque = 0.0;
    for (int equality : weld)
      data->eq_active[equality] = 0;
    for (std::size_t axis = 0; axis < r4_mvp::axes; ++axis) {
      const int motor = actuator[axis];
      const double error = target[axis] - data->qpos[qpos[axis]];
      double torque =
          kPositionKp * error - kVelocityKd * data->qvel[dof[axis]];
      const double low = model->actuator_ctrlrange[2 * motor];
      const double high = model->actuator_ctrlrange[2 * motor + 1];
      if (torque < low || torque > high) {
        ++saturationCount;
        ++saturationByJoint[axis % 4];
      }
      torque = std::clamp(torque, low, high);
      data->ctrl[motor] = torque;
      maximumTorque = std::max(maximumTorque, std::abs(torque));
      maximumTorqueSeen = std::max(maximumTorqueSeen, std::abs(torque));
      squaredTrackingError += error * error;
      squaredErrorByJoint[axis % 4] += error * error;
      maximumTrackingError = std::max(maximumTrackingError, std::abs(error));
      ++controlSamples;
      ++samplesByJoint[axis % 4];
    }
  }
};

struct TeleopState {
  r4_mvp::TeleopPlanner planner;
  r4_mvp::MotionMode active = r4_mvp::MotionMode::Hold;
  r4_mvp::MotionMode queued = r4_mvp::MotionMode::Hold;
  std::uint64_t halfIndex = 0;
  std::uint64_t phaseTick = 0;
  std::uint64_t referenceTick = 0;
  std::uint64_t halfTicks = 0;
  r4_mvp::Axes held{};
  r4_mvp::MotionMode lastMoving = r4_mvp::MotionMode::Hold;
  bool recentering = false;
  double turnIntensity = 1.0;

  TeleopState() {
    held = planner.boundary(0);
    halfTicks = std::uint64_t(
        std::llround(planner.half_period_s() / planner.command_interval_s()));
  }

  void reset(r4_mvp::MotionMode mode = r4_mvp::MotionMode::Hold) {
    active = queued = mode;
    halfIndex = phaseTick = referenceTick = 0;
    held = planner.boundary(0);
    lastMoving = mode;
    recentering = false;
    turnIntensity = 1.0;
  }

  static bool moving(r4_mvp::MotionMode mode) {
    return mode != r4_mvp::MotionMode::Hold;
  }

  static bool requiresHomeTransition(r4_mvp::MotionMode from,
                                     r4_mvp::MotionMode to) {
    if (!moving(from) || !moving(to))
      return false;
    const bool changesDirection =
        (from == r4_mvp::MotionMode::Backward) !=
        (to == r4_mvp::MotionMode::Backward);
    return changesDirection;
  }

  r4_mvp::Axes updateReference() {
    if (!recentering && active == r4_mvp::MotionMode::Hold &&
        queued != r4_mvp::MotionMode::Hold) {
      if (requiresHomeTransition(lastMoving, queued)) {
        recentering = true;
      } else {
        active = queued;
        lastMoving = active;
      }
      phaseTick = 0;
    }
    const double logical = double(referenceTick) * planner.command_interval_s();
    r4_mvp::ReferenceSample result;
    result.time_s = logical;
    result.q_ref = held;
    result.valid = result.q_valid = result.dq_valid = result.ddq_valid = true;
    result.phase = "TELEOP_HOLD";
    if (recentering) {
      const double phase = double(phaseTick) * planner.command_interval_s();
      result = planner.transition_to_home(held, phase, logical).reference;
      if (++phaseTick >= halfTicks) {
        held = {};
        halfIndex = phaseTick = 0;
        recentering = false;
        active = queued;
        if (moving(active))
          lastMoving = active;
      }
    } else if (active != r4_mvp::MotionMode::Hold) {
      const double phase = double(phaseTick) * planner.command_interval_s();
      result = planner.transition_sample(held, halfIndex, phase, logical,
                                         active, turnIntensity).reference;
      if (++phaseTick >= halfTicks) {
        held = planner.transition_sample(held, halfIndex,
                                         planner.half_period_s(), logical,
                                         active, turnIntensity).reference.q_ref;
        ++halfIndex;
        phaseTick = 0;
        const r4_mvp::MotionMode completed = active;
        lastMoving = completed;
        if (requiresHomeTransition(completed, queued)) {
          active = r4_mvp::MotionMode::Hold;
          recentering = true;
        } else {
          active = queued;
          if (moving(active))
            lastMoving = active;
        }
      }
    }
    ++referenceTick;
    return result.q_ref;
  }
};

double bodyYaw(const Robot &robot) {
  const double *rotation = robot.data->xmat + 9 * robot.baseBody;
  return std::atan2(rotation[3], rotation[0]);
}

struct HeadingGoal {
  static constexpr double kBoundaryToleranceDeg = 2.0;
  static constexpr double kLeftNominalTerminalHalfDeg = 14.23;
  static constexpr double kRightNominalTerminalHalfDeg = 8.27;
  static constexpr double kLeftTerminalIntensityGain = -0.35;

  double magnitudeDeg = 90.0;
  r4_mvp::MotionMode direction = r4_mvp::MotionMode::Hold;
  bool pending = false;
  bool active = false;
  bool completed = false;
  double startYaw = 0.0;
  double targetYaw = 0.0;
  std::uint64_t startHalf = 0;
  std::uint64_t adjustedHalf = std::uint64_t(-1);

  explicit HeadingGoal(double degrees) : magnitudeDeg(degrees) {}

  double sign() const {
    return direction == r4_mvp::MotionMode::TurnLeft ? 1.0 : -1.0;
  }

  double signedChangeDeg(double yaw) const {
    return std::remainder(yaw - startYaw, 2.0 * kPi) * kRadToDeg;
  }

  double progressDeg(double yaw) const {
    return sign() * signedChangeDeg(yaw);
  }

  void request(r4_mvp::MotionMode mode, TeleopState &teleop) {
    if (mode != r4_mvp::MotionMode::TurnLeft &&
        mode != r4_mvp::MotionMode::TurnRight)
      throw std::invalid_argument("heading goal requires a turn mode");
    direction = mode;
    pending = true;
    active = completed = false;
    adjustedHalf = std::uint64_t(-1);
    teleop.turnIntensity = 1.0;
    teleop.queued = mode;
  }

  void cancel() {
    direction = r4_mvp::MotionMode::Hold;
    pending = active = completed = false;
  }

  void update(double yaw, TeleopState &teleop) {
    if (pending && teleop.active == direction) {
      startYaw = yaw;
      targetYaw = std::remainder(
          startYaw + sign() * magnitudeDeg / kRadToDeg, 2.0 * kPi);
      startHalf = teleop.halfIndex;
      pending = false;
      active = true;
    }
    if (!active)
      return;
    const bool stationaryBoundary =
        teleop.phaseTick == 0 && teleop.halfIndex > startHalf;
    if (stationaryBoundary && teleop.halfIndex != adjustedHalf) {
      adjustedHalf = teleop.halfIndex;
      const double progress = progressDeg(yaw);
      if (progress >= magnitudeDeg - kBoundaryToleranceDeg) {
        teleop.active = teleop.queued = r4_mvp::MotionMode::Hold;
        teleop.turnIntensity = 1.0;
        active = false;
        completed = true;
      } else {
        const double nominal =
            direction == r4_mvp::MotionMode::TurnLeft
                ? kLeftNominalTerminalHalfDeg
                : kRightNominalTerminalHalfDeg;
        const double remaining = magnitudeDeg - progress;
        const double terminalGain =
            direction == r4_mvp::MotionMode::TurnLeft
                ? kLeftTerminalIntensityGain
                : 1.0;
        teleop.turnIntensity =
            remaining < 1.1 * nominal
                ? std::clamp(terminalGain * remaining / nominal, -0.5, 1.0)
                : 1.0;
      }
    }
  }

  const char *stateName() const {
    if (pending) return "pending";
    if (active) return "turning";
    if (completed) return "complete";
    return "none";
  }
};

struct Viewer {
  GLFWwindow *window = nullptr;
  mjvCamera camera;
  mjvOption option;
  mjvScene scene;
  mjrContext context;
  TeleopState *teleop = nullptr;
  Robot *robot = nullptr;
  HeadingGoal *heading = nullptr;
  bool paused = false;
  bool resetRequested = false;
  double cursorX = 0.0;
  double cursorY = 0.0;

  Viewer(const mjModel *model, TeleopState *state, Robot *controlled,
         HeadingGoal *goal)
      : teleop(state), robot(controlled), heading(goal) {
    if (!glfwInit())
      throw std::runtime_error("GLFW initialization failed");
    window = glfwCreateWindow(1280, 800, "R4-1 keyboard control", nullptr,
                              nullptr);
    if (!window)
      throw std::runtime_error("GLFW window creation failed");
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    glfwSetWindowUserPointer(window, this);
    glfwSetKeyCallback(window, [](GLFWwindow *w, int key, int, int action,
                                  int) {
      if (action != GLFW_PRESS)
        return;
      auto &viewer = *static_cast<Viewer *>(glfwGetWindowUserPointer(w));
      if (key == GLFW_KEY_W) {
        viewer.heading->cancel();
        viewer.teleop->queued = r4_mvp::MotionMode::Forward;
      }
      if (key == GLFW_KEY_S || key == GLFW_KEY_X) {
        viewer.heading->cancel();
        viewer.teleop->queued = r4_mvp::MotionMode::Backward;
      }
      if (key == GLFW_KEY_A)
        viewer.heading->request(r4_mvp::MotionMode::TurnLeft,
                                *viewer.teleop);
      if (key == GLFW_KEY_D)
        viewer.heading->request(r4_mvp::MotionMode::TurnRight,
                                *viewer.teleop);
      if (key == GLFW_KEY_SPACE) {
        viewer.heading->cancel();
        viewer.teleop->queued = r4_mvp::MotionMode::Hold;
      }
      if (key == GLFW_KEY_P)
        viewer.paused = !viewer.paused;
      if (key == GLFW_KEY_R) {
        viewer.heading->cancel();
        viewer.resetRequested = true;
      }
      if (key == GLFW_KEY_Q || key == GLFW_KEY_ESCAPE)
        glfwSetWindowShouldClose(w, GLFW_TRUE);
    });
    glfwSetScrollCallback(window, [](GLFWwindow *w, double, double y) {
      auto &viewer = *static_cast<Viewer *>(glfwGetWindowUserPointer(w));
      viewer.camera.distance = std::clamp(
          viewer.camera.distance * std::exp(-0.1 * y), 0.3, 5.0);
    });
    glfwSetCursorPosCallback(window, [](GLFWwindow *w, double x, double y) {
      auto &viewer = *static_cast<Viewer *>(glfwGetWindowUserPointer(w));
      if (glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
        viewer.camera.azimuth -= 0.3 * (x - viewer.cursorX);
        viewer.camera.elevation = std::clamp(
            viewer.camera.elevation - 0.3 * (y - viewer.cursorY), -89.0,
            -5.0);
      }
      viewer.cursorX = x;
      viewer.cursorY = y;
    });
    mjv_defaultCamera(&camera);
    mjv_defaultOption(&option);
    mjv_defaultScene(&scene);
    mjr_defaultContext(&context);
    mjv_makeScene(model, &scene, 2000);
    mjr_makeContext(model, &context, mjFONTSCALE_150);
    camera.azimuth = 135.0;
    camera.elevation = -28.0;
    camera.distance = 1.8;
    camera.lookat[2] = 0.10;
  }

  ~Viewer() {
    mjv_freeScene(&scene);
    mjr_freeContext(&context);
    if (window)
      glfwDestroyWindow(window);
    glfwTerminate();
  }

  void draw(const mjModel *model, mjData *data) {
    std::copy_n(data->xpos + 3 * robot->baseBody, 3, camera.lookat);
    mjrRect viewport{0, 0, 0, 0};
    glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
    mjv_updateScene(model, data, &option, nullptr, &camera, mjCAT_ALL,
                    &scene);
    mjr_render(viewport, &scene, &context);
    std::ostringstream status;
    status << "active: "
           << (teleop->recentering ? "recenter" :
               r4_mvp::motion_mode_name(teleop->active))
           << "   queued: " << r4_mvp::motion_mode_name(teleop->queued)
           << "   half: " << teleop->halfIndex << "   phase: "
           << std::fixed << std::setprecision(2)
           << teleop->phaseTick * teleop->planner.command_interval_s()
           << " s\nturn: " << heading->stateName();
    if (heading->pending || heading->active || heading->completed) {
      const double yaw = bodyYaw(*robot);
      status << "   target: " << std::setprecision(1)
             << heading->sign() * heading->magnitudeDeg << " deg"
             << "   changed: " << heading->signedChangeDeg(yaw) << " deg"
             << "   remaining: "
             << std::max(0.0, heading->magnitudeDeg -
                                  heading->progressDeg(yaw))
             << " deg";
    }
    status << "\nW forward | S/X backward | A left " << heading->magnitudeDeg
           << " deg | D right " << heading->magnitudeDeg
           << " deg | Space hold | P pause | "
              "R reset | Q/Esc quit\nSIMULATION ONLY - suction off - no motor transport";
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, status.str().c_str(),
                nullptr, &context);
    glfwSwapBuffers(window);
    glfwPollEvents();
  }
};

bool finiteState(const mjModel *model, const mjData *data) {
  for (int i = 0; i < model->nq; ++i)
    if (!std::isfinite(data->qpos[i])) return false;
  for (int i = 0; i < model->nv; ++i)
    if (!std::isfinite(data->qvel[i])) return false;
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
  const int initialBaseBody =
      mj_name2id(model.get(), mjOBJ_BODY, "base");
  if (initialBaseBody < 0)
    throw std::runtime_error("missing model object: base");
  const double *initialRotation = data->xmat + 9 * initialBaseBody;
  const double initialYaw = std::atan2(initialRotation[3], initialRotation[0]);
  const double initialBaseX = data->xpos[3 * initialBaseBody];

  Robot robot(model.get(), data.get());
  TeleopState teleop;
  teleop.reset(options.initialMode);
  HeadingGoal heading(options.turnDegrees);
  if (options.initialMode == r4_mvp::MotionMode::TurnLeft ||
      options.initialMode == r4_mvp::MotionMode::TurnRight)
    heading.request(options.initialMode, teleop);
  heading.update(initialYaw, teleop);
  robot.target = teleop.held;
  std::unique_ptr<Viewer> viewer;
  if (!options.headless)
    viewer = std::make_unique<Viewer>(model.get(), &teleop, &robot, &heading);

  const int physicsPerReference = int(std::llround(
      teleop.planner.command_interval_s() / model->opt.timestep));
  if (physicsPerReference < 1 ||
      std::abs(physicsPerReference * model->opt.timestep -
               teleop.planner.command_interval_s()) > 1e-12)
    throw std::runtime_error("physics timestep does not divide the 100 Hz reference");

  mjtNum pacingTime = data->time;
  auto pacingWall = std::chrono::steady_clock::now();
  std::uint64_t physicsStep = 0;
  double nextDraw = 0.0;
  while (options.seconds == 0.0 || data->time < options.seconds) {
    if (viewer && glfwWindowShouldClose(viewer->window))
      break;
    if (viewer && viewer->resetRequested) {
      mj_resetData(model.get(), data.get());
      mj_forward(model.get(), data.get());
      teleop.reset();
      heading.cancel();
      robot.target = teleop.held;
      physicsStep = 0;
      nextDraw = 0.0;
      pacingTime = data->time;
      pacingWall = std::chrono::steady_clock::now();
      viewer->resetRequested = false;
    }
    if (viewer && viewer->paused) {
      viewer->draw(model.get(), data.get());
      std::this_thread::sleep_for(std::chrono::milliseconds(16));
      continue;
    }
    if (physicsStep % std::uint64_t(physicsPerReference) == 0)
      robot.target = teleop.updateReference();
    robot.applyTorque();
    mj_step(model.get(), data.get());
    ++physicsStep;
    heading.update(bodyYaw(robot), teleop);
    if (!finiteState(model.get(), data.get()))
      throw std::runtime_error("non-finite MuJoCo state");

    if (viewer && data->time >= nextDraw) {
      const auto wanted = pacingWall + std::chrono::duration_cast<
          std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(data->time - pacingTime));
      std::this_thread::sleep_until(wanted);
      viewer->draw(model.get(), data.get());
      nextDraw += 1.0 / 60.0;
    }
  }

  const double *base = data->xpos + 3 * robot.baseBody;
  const double *rotation = data->xmat + 9 * robot.baseBody;
  const double yaw = std::atan2(rotation[3], rotation[0]);
  const double yawChange = std::remainder(yaw - initialYaw, 2.0 * kPi);
  if (options.checkTurn) {
    const double direction = options.initialMode ==
                                     r4_mvp::MotionMode::TurnLeft
                                 ? 1.0
                                 : -1.0;
    const double errorDeg =
        std::abs(direction * yawChange * kRadToDeg - options.turnDegrees);
    if (!heading.completed || teleop.active != r4_mvp::MotionMode::Hold ||
        errorDeg > 2.0)
      throw std::runtime_error("turn target check failed: expected automatic "
                               "hold within 2 degrees of the requested yaw");
  }
  if (options.checkBackward && base[0] - initialBaseX > -0.25)
    throw std::runtime_error(
        "backward dynamics check failed: base did not move at least 0.25 m "
        "in negative X");
  std::cout << "SIMULATION_DONE mode=" << r4_mvp::motion_mode_name(teleop.active)
            << " queued=" << r4_mvp::motion_mode_name(teleop.queued)
            << " sim_time_s=" << data->time
            << " base_xyz=" << base[0] << ',' << base[1] << ',' << base[2]
            << " base_dx=" << base[0] - initialBaseX
            << " yaw_deg=" << yaw * 57.29577951308232
            << " yaw_change_deg=" << yawChange * 57.29577951308232
            << " turn_goal_deg="
            << (options.initialMode == r4_mvp::MotionMode::TurnRight
                    ? -options.turnDegrees
                    : options.initialMode == r4_mvp::MotionMode::TurnLeft
                          ? options.turnDegrees
                          : 0.0)
            << " turn_goal_state=" << heading.stateName()
            << " max_torque_nm=" << robot.maximumTorqueSeen
            << " saturation_events=" << robot.saturationCount
            << " saturation_rate_pct="
            << (robot.controlSamples == 0
                    ? 0.0
                    : 100.0 * double(robot.saturationCount) /
                          double(robot.controlSamples))
            << " tracking_rms_rad="
            << (robot.controlSamples == 0
                    ? 0.0
                    : std::sqrt(robot.squaredTrackingError /
                                double(robot.controlSamples)))
            << " tracking_max_rad=" << robot.maximumTrackingError
            << " saturation_by_joint_pct=";
  for (int joint = 0; joint < 4; ++joint) {
    if (joint) std::cout << ',';
    std::cout << (robot.samplesByJoint[joint] == 0
                      ? 0.0
                      : 100.0 * double(robot.saturationByJoint[joint]) /
                            double(robot.samplesByJoint[joint]));
  }
  std::cout << " tracking_rms_by_joint_rad=";
  for (int joint = 0; joint < 4; ++joint) {
    if (joint) std::cout << ',';
    std::cout << (robot.samplesByJoint[joint] == 0
                      ? 0.0
                      : std::sqrt(robot.squaredErrorByJoint[joint] /
                                  double(robot.samplesByJoint[joint])));
  }
  std::cout
            << " suction_welds=0\n";
  return 0;
}

} // namespace

int main(int argc, char **argv) {
  try {
    return run(parseOptions(argc, argv));
  } catch (const std::exception &error) {
    std::cerr << "SIMULATION_FAIL " << error.what() << '\n';
    return 1;
  }
}
