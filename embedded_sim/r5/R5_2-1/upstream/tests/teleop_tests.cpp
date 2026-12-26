#include "r4_position/teleop.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

void require(bool condition, const char *message) {
  if (!condition)
    throw std::runtime_error(message);
}

double maximumDifference(const r4_mvp::Axes &a, const r4_mvp::Axes &b) {
  double result = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i)
    result = std::max(result, std::abs(a[i] - b[i]));
  return result;
}

} // namespace

int main() {
  try {
    r4_mvp::TeleopPlanner planner;
    const double half = planner.half_period_s();
    const double dt = planner.command_interval_s();
    const r4_mvp::MotionMode modes[] = {
        r4_mvp::MotionMode::Forward,
        r4_mvp::MotionMode::Backward,
        r4_mvp::MotionMode::TurnLeft,
        r4_mvp::MotionMode::TurnRight};
    double largestModeDifference = 0.0;
    double maximumVelocity = 0.0;
    double maximumAcceleration = 0.0;
    r4_mvp::Axes velocityByAxis{};
    r4_mvp::Axes accelerationByAxis{};
    std::array<std::string, r4_mvp::axes> velocityContext{};
    std::size_t samples = 0;

    for (std::uint64_t halfIndex = 0; halfIndex < 8; ++halfIndex) {
      for (const auto mode : modes) {
        const auto boundaryStart = planner.boundary(halfIndex, mode);
        const auto boundaryEnd = planner.boundary(halfIndex + 1, mode);
        const auto start = planner.sample(halfIndex, 0.0, 0.0, mode).reference;
        const auto end = planner.sample(halfIndex, half, half, mode).reference;
        require(maximumDifference(start.q_ref, boundaryStart) < 1e-14,
                "mode start position mismatch");
        require(maximumDifference(end.q_ref, boundaryEnd) < 1e-14,
                "mode end position mismatch");
        require(start.dq_ref == r4_mvp::Axes{} &&
                    start.ddq_ref == r4_mvp::Axes{} &&
                    end.dq_ref == r4_mvp::Axes{} &&
                    end.ddq_ref == r4_mvp::Axes{},
                "mode boundary is not C2 stationary");
      }

      for (const auto previous : modes) {
        for (const auto next : modes) {
          const auto previousEnd = planner.boundary(halfIndex, previous);
          const bool directionFamilyChange =
              (previous == r4_mvp::MotionMode::Backward) !=
              (next == r4_mvp::MotionMode::Backward);
          if (directionFamilyChange) {
            const auto recenterStart = planner.transition_to_home(
                previousEnd, 0.0, 0.0).reference;
            const auto recenterEnd = planner.transition_to_home(
                previousEnd, half, half).reference;
            require(maximumDifference(recenterStart.q_ref, previousEnd) <
                        1e-14 &&
                        recenterEnd.q_ref == r4_mvp::Axes{},
                    "direction change did not recenter through HOME");
            require(recenterStart.dq_ref == r4_mvp::Axes{} &&
                        recenterStart.ddq_ref == r4_mvp::Axes{} &&
                        recenterEnd.dq_ref == r4_mvp::Axes{} &&
                        recenterEnd.ddq_ref == r4_mvp::Axes{},
                    "HOME recenter boundary is not C2 stationary");
            const auto resumed = planner.transition_sample(
                r4_mvp::Axes{}, 0, 0.0, half, next).reference;
            require(resumed.q_ref == r4_mvp::Axes{},
                    "direction change did not restart from HOME");
            for (int tick = 0;
                 tick <= int(std::llround(half / dt)); ++tick) {
              const double phase = std::min(half, tick * dt);
              const auto transition = planner.transition_to_home(
                  previousEnd, phase, phase).reference;
              for (std::size_t axis = 0; axis < r4_mvp::axes; ++axis) {
                velocityByAxis[axis] = std::max(
                    velocityByAxis[axis],
                    std::abs(transition.dq_ref[axis]));
                accelerationByAxis[axis] = std::max(
                    accelerationByAxis[axis],
                    std::abs(transition.ddq_ref[axis]));
              }
            }
            continue;
          }
          const auto start = planner.transition_sample(
              previousEnd, halfIndex, 0.0, 0.0, next).reference;
          const auto endSample = planner.transition_sample(
              previousEnd, halfIndex, half, half, next);
          const auto &end = endSample.reference;
          const auto nextEnd = planner.boundary(endSample.half_index + 1, next);
          require(maximumDifference(start.q_ref, previousEnd) < 1e-14,
                  "mode transition start position jump");
          require(maximumDifference(end.q_ref, nextEnd) < 1e-14,
                  "mode transition end position mismatch");
          require(start.dq_ref == r4_mvp::Axes{} &&
                      start.ddq_ref == r4_mvp::Axes{} &&
                      end.dq_ref == r4_mvp::Axes{} &&
                      end.ddq_ref == r4_mvp::Axes{},
                  "mode transition boundary is not C2 stationary");
          for (int tick = 0; tick <= int(std::llround(half / dt)); ++tick) {
            const double phase = std::min(half, tick * dt);
            const auto transition = planner.transition_sample(
                previousEnd, halfIndex, phase, phase, next).reference;
            for (std::size_t axis = 0; axis < r4_mvp::axes; ++axis) {
              const auto &joint = r4_mvp::logical_joints()[axis];
              require(std::isfinite(transition.q_ref[axis]) &&
                          std::isfinite(transition.dq_ref[axis]) &&
                          std::isfinite(transition.ddq_ref[axis]) &&
                          transition.q_ref[axis] >= joint.minimum_rad &&
                          transition.q_ref[axis] <= joint.maximum_rad,
                      "invalid mode transition sample");
              if (std::abs(transition.dq_ref[axis]) >
                  velocityByAxis[axis]) {
                velocityByAxis[axis] = std::abs(transition.dq_ref[axis]);
                velocityContext[axis] =
                    std::string(r4_mvp::motion_mode_name(previous)) + "->" +
                    r4_mvp::motion_mode_name(next) + " half=" +
                    std::to_string(halfIndex);
              }
              accelerationByAxis[axis] = std::max(
                  accelerationByAxis[axis],
                  std::abs(transition.ddq_ref[axis]));
            }
          }
        }
      }

      for (int tick = 0; tick <= int(std::llround(half / dt)); ++tick) {
        const double phase = std::min(half, tick * dt);
        const auto forward = planner.sample(
            halfIndex, phase, samples * dt,
            r4_mvp::MotionMode::Forward).reference;
        const auto left = planner.sample(
            halfIndex, phase, samples * dt,
            r4_mvp::MotionMode::TurnLeft).reference;
        const auto right = planner.sample(
            halfIndex, phase, samples * dt,
            r4_mvp::MotionMode::TurnRight).reference;
        for (std::size_t axis = 0; axis < r4_mvp::axes; ++axis) {
          const auto &joint = r4_mvp::logical_joints()[axis];
          for (const auto *sample : {&forward, &left, &right}) {
            require(sample->q_ref[axis] >= joint.minimum_rad &&
                        sample->q_ref[axis] <= joint.maximum_rad,
                    "teleop position limit");
            require(std::isfinite(sample->q_ref[axis]) &&
                        std::isfinite(sample->dq_ref[axis]) &&
                        std::isfinite(sample->ddq_ref[axis]) &&
                        std::isfinite(sample->jerk_ref[axis]),
                    "non-finite teleop derivative");
            maximumVelocity = std::max(maximumVelocity,
                                       std::abs(sample->dq_ref[axis]));
            maximumAcceleration = std::max(
                maximumAcceleration, std::abs(sample->ddq_ref[axis]));
            velocityByAxis[axis] = std::max(
                velocityByAxis[axis], std::abs(sample->dq_ref[axis]));
            accelerationByAxis[axis] = std::max(
                accelerationByAxis[axis], std::abs(sample->ddq_ref[axis]));
          }
        }
        for (int leg = 0; leg < 4; ++leg) {
          for (const auto *sample : {&forward, &left, &right})
            require(std::abs(sample->q_ref[4 * leg + 2] +
                             0.9 * sample->q_ref[4 * leg]) < 1e-12,
                    "J1/J3 relation changed");
          require(forward.q_ref[4 * leg + 3] == 0.0 &&
                      left.q_ref[4 * leg + 3] == 0.0 &&
                      right.q_ref[4 * leg + 3] == 0.0,
                  "J4 home hold changed");
          const bool leftLeg = leg == 0 || leg == 2;
          const auto &unchangedTurn = leftLeg ? right : left;
          const auto &shortenedTurn = leftLeg ? left : right;
          const double insideScale = leftLeg ? -0.85 : -0.80;
          require(std::abs(unchangedTurn.q_ref[4 * leg] -
                           forward.q_ref[4 * leg]) < 1e-14 &&
                      std::abs(unchangedTurn.q_ref[4 * leg + 2] -
                               forward.q_ref[4 * leg + 2]) < 1e-14,
                  "turn-side mapping changed the wrong legs");
          require(std::abs(shortenedTurn.q_ref[4 * leg] -
                           insideScale * forward.q_ref[4 * leg]) < 1e-14 &&
                      std::abs(shortenedTurn.q_ref[4 * leg + 2] -
                               insideScale * forward.q_ref[4 * leg + 2]) < 1e-14,
                  "inside turn stride was not reversed");
          require(left.q_ref[4 * leg + 1] == forward.q_ref[4 * leg + 1] &&
                      right.q_ref[4 * leg + 1] == forward.q_ref[4 * leg + 1],
                  "turn mode changed lift trajectory");
        }
        largestModeDifference = std::max(
            largestModeDifference,
            std::max(maximumDifference(forward.q_ref, left.q_ref),
                     maximumDifference(forward.q_ref, right.q_ref)));
        ++samples;
      }
    }

    require(largestModeDifference > 0.1,
            "left/right references do not differ from forward");
    for (double intensity : {-0.5, 0.0, 0.5, 1.0}) {
      const auto startBoundary = planner.boundary(
          8, r4_mvp::MotionMode::TurnLeft, intensity);
      const auto start = planner.transition_sample(
          startBoundary, 8, 0.0, 0.0,
          r4_mvp::MotionMode::TurnLeft, intensity).reference;
      const auto end = planner.transition_sample(
          startBoundary, 8, half, half,
          r4_mvp::MotionMode::TurnLeft, intensity).reference;
      const auto endBoundary = planner.boundary(
          9, r4_mvp::MotionMode::TurnLeft, intensity);
      require(maximumDifference(start.q_ref, startBoundary) < 1e-14 &&
                  maximumDifference(end.q_ref, endBoundary) < 1e-14 &&
                  start.dq_ref == r4_mvp::Axes{} &&
                  end.dq_ref == r4_mvp::Axes{},
              "terminal turn intensity broke stationary boundaries");
    }
    r4_mvp::Planner admittedForward;
    const auto admittedExtrema = admittedForward.extrema();
    for (std::size_t axis = 0; axis < r4_mvp::axes; ++axis) {
      if (velocityByAxis[axis] >
          admittedExtrema[axis].velocity_rad_s + 1e-6)
        throw std::runtime_error(
            "teleop velocity exceeds admitted forward peak at axis " +
            std::to_string(axis) + ": " +
            std::to_string(velocityByAxis[axis]) + " > " +
            std::to_string(admittedExtrema[axis].velocity_rad_s) + " " +
            velocityContext[axis]);
      require(accelerationByAxis[axis] <=
                  admittedExtrema[axis].acceleration_rad_s2 + 1e-5,
              "teleop acceleration exceeds admitted forward peak");
    }
    bool rejectedHold = false;
    try {
      planner.sample(0, 0.0, 0.0, r4_mvp::MotionMode::Hold);
    } catch (const std::invalid_argument &) {
      rejectedHold = true;
    }
    require(rejectedHold, "moving planner accepted hold mode");

    std::cout << "TELEOP_TEST_PASS samples=" << samples
              << " max_mode_difference_rad=" << largestModeDifference
              << " max_velocity_rad_s=" << maximumVelocity
              << " max_acceleration_rad_s2=" << maximumAcceleration
              << " switch_boundary=C2\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "TELEOP_TEST_FAIL " << error.what() << '\n';
    return 1;
  }
}
