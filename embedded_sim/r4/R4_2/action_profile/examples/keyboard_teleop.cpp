#include "r4_position/teleop.hpp"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

#ifdef _WIN32
#include <conio.h>
#else
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace {

class Keyboard {
#ifdef _WIN32
public:
  Keyboard() = default;
  int read() { return _kbhit() ? _getch() : -1; }
#else
  termios original_{};
  int originalFlags_ = -1;
  bool active_ = false;

public:
  Keyboard() {
    if (!isatty(STDIN_FILENO))
      throw std::runtime_error("keyboard teleop requires an interactive terminal");
    if (tcgetattr(STDIN_FILENO, &original_) != 0)
      throw std::runtime_error("cannot read terminal settings");
    termios raw = original_;
    raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0)
      throw std::runtime_error("cannot enable raw keyboard input");
    originalFlags_ = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (originalFlags_ < 0 ||
        fcntl(STDIN_FILENO, F_SETFL, originalFlags_ | O_NONBLOCK) != 0) {
      tcsetattr(STDIN_FILENO, TCSANOW, &original_);
      throw std::runtime_error("cannot enable nonblocking keyboard input");
    }
    active_ = true;
  }

  ~Keyboard() {
    if (active_) {
      fcntl(STDIN_FILENO, F_SETFL, originalFlags_);
      tcsetattr(STDIN_FILENO, TCSANOW, &original_);
    }
  }

  int read() {
    unsigned char key = 0;
    return ::read(STDIN_FILENO, &key, 1) == 1 ? int(key) : -1;
  }
#endif
};

struct Options {
  std::string logPath;
};

Options options(int argc, char **argv) {
  Options result;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      std::cout
          << "Offline keyboard reference preview (no hardware transport)\n"
          << "Usage: " << argv[0] << " [--log NEW_CSV]\n"
          << "Keys: W forward, S/X backward, A left, D right, Space hold, Q quit.\n"
          << "Motion changes latch at the next 3.5 s diagonal boundary.\n";
      std::exit(0);
    }
    if (arg == "--log") {
      if (++i >= argc)
        throw std::runtime_error("--log needs a path");
      result.logPath = argv[i];
    } else {
      throw std::runtime_error("unknown option: " + arg);
    }
  }
  return result;
}

r4_mvp::MotionMode keyMode(int key, r4_mvp::MotionMode fallback) {
  switch (std::tolower(static_cast<unsigned char>(key))) {
  case 'w': return r4_mvp::MotionMode::Forward;
  case 's': return r4_mvp::MotionMode::Backward;
  case 'x': return r4_mvp::MotionMode::Backward;
  case 'a': return r4_mvp::MotionMode::TurnLeft;
  case 'd': return r4_mvp::MotionMode::TurnRight;
  case ' ': return r4_mvp::MotionMode::Hold;
  default: return fallback;
  }
}

bool moving(r4_mvp::MotionMode mode) {
  return mode != r4_mvp::MotionMode::Hold;
}

bool requiresHomeTransition(r4_mvp::MotionMode from,
                            r4_mvp::MotionMode to) {
  if (!moving(from) || !moving(to))
    return false;
  const bool changesDirection =
      (from == r4_mvp::MotionMode::Backward) !=
      (to == r4_mvp::MotionMode::Backward);
  return changesDirection;
}

r4_mvp::ReferenceSample holdSample(const r4_mvp::Axes &hold,
                                   double logicalTime,
                                   std::uint64_t halfIndex) {
  r4_mvp::ReferenceSample sample;
  sample.time_s = logicalTime;
  sample.cycle_index = unsigned(halfIndex / 2 + 1);
  sample.cycle_kind = "teleop_hold";
  sample.phase = "TELEOP_HOLD";
  sample.scheduled_group = "NONE";
  sample.channel_state = "ALL 16 AXES HOLD; J4 HOME HOLD";
  sample.q_ref = hold;
  sample.valid = sample.q_valid = sample.dq_valid = sample.ddq_valid = true;
  return sample;
}

} // namespace

int main(int argc, char **argv) {
  try {
    const Options option = options(argc, argv);
    r4_mvp::TeleopPlanner planner;
    r4_mvp::MockPositionBackend backend;
    Keyboard keyboard;
    std::ofstream log;
    if (!option.logPath.empty()) {
      if (std::filesystem::exists(option.logPath))
        throw std::runtime_error("refuse existing log output");
      log.open(option.logPath);
      if (!log)
        throw std::runtime_error("cannot create log output");
      log << "time_s,sequence,active_mode,queued_mode,half_index,phase_time_s";
      for (const auto &joint : r4_mvp::logical_joints())
        log << ',' << joint.name << "_q_target_rad";
      log << '\n';
    }

    const double dt = planner.command_interval_s();
    const std::uint64_t halfTicks = std::uint64_t(
        std::llround(planner.half_period_s() / dt));
    std::uint64_t sequence = 0;
    std::uint64_t halfIndex = 0;
    std::uint64_t phaseTick = 0;
    r4_mvp::MotionMode active = r4_mvp::MotionMode::Hold;
    r4_mvp::MotionMode queued = r4_mvp::MotionMode::Hold;
    r4_mvp::MotionMode lastMoving = r4_mvp::MotionMode::Hold;
    r4_mvp::Axes held = planner.boundary(0);
    bool recentering = false;
    bool running = true;
    auto wake = std::chrono::steady_clock::now();

    std::cout << "OFFLINE/MOCK ONLY — no motor transport or automatic START\n"
              << "W forward | S/X backward | A left | D right | Space hold | Q quit\n";

    while (running) {
      for (int key = keyboard.read(); key >= 0; key = keyboard.read()) {
        if (std::tolower(static_cast<unsigned char>(key)) == 'q') {
          running = false;
          break;
        }
        queued = keyMode(key, queued);
      }
      if (!running)
        break;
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

      const double logicalTime = double(sequence) * dt;
      const double phaseTime = double(phaseTick) * dt;
      r4_mvp::ReferenceSample reference;
      if (recentering) {
        reference = planner.transition_to_home(
            held, phaseTime, logicalTime).reference;
      } else if (active == r4_mvp::MotionMode::Hold) {
        reference = holdSample(held, logicalTime, halfIndex);
      } else {
        reference = planner.transition_sample(held, halfIndex, phaseTime,
                                              logicalTime, active).reference;
      }
      backend.submit(r4_mvp::position_command(reference, sequence));

      if (log) {
        log << std::setprecision(17) << logicalTime << ',' << sequence << ','
            << r4_mvp::motion_mode_name(active) << ','
            << r4_mvp::motion_mode_name(queued) << ',' << halfIndex << ','
            << phaseTime;
        for (double q : reference.q_ref)
          log << ',' << q;
        log << '\n';
      }

      if (sequence % 10 == 0) {
        std::cout << '\r' << std::left << std::setw(8)
                  << (recentering ? "recenter" :
                      r4_mvp::motion_mode_name(active)) << " queued="
                  << std::setw(8) << r4_mvp::motion_mode_name(queued)
                  << " half=" << halfIndex << " phase=" << std::fixed
                  << std::setprecision(2) << phaseTime << " s   " << std::flush;
      }

      if (recentering && ++phaseTick >= halfTicks) {
        held = {};
        halfIndex = phaseTick = 0;
        recentering = false;
        active = queued;
        if (moving(active))
          lastMoving = active;
      } else if (!recentering && active != r4_mvp::MotionMode::Hold &&
                 ++phaseTick >= halfTicks) {
        held = planner.transition_sample(held, halfIndex,
                                         planner.half_period_s(), logicalTime,
                                         active).reference.q_ref;
        ++halfIndex;
        phaseTick = 0;
        const auto completed = active;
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

      ++sequence;
      wake += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(dt));
      std::this_thread::sleep_until(wake);
    }

    std::cout << "\nStopped after " << backend.recorded_count()
              << " synchronized mock frames; no hardware commands sent.\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "TELEOP_FAIL " << error.what() << '\n';
    return 1;
  }
}
