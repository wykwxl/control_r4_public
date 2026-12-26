#include "r4_position/teleop.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void require(bool condition, const char *message) {
  if (!condition)
    throw std::runtime_error(message);
}

std::vector<std::string> split(std::string line) {
  if (!line.empty() && line.back() == '\r')
    line.pop_back();
  std::stringstream stream(line);
  std::vector<std::string> fields;
  std::string field;
  while (std::getline(stream, field, ','))
    fields.push_back(field);
  return fields;
}

double maximumDifference(const r4_mvp::Axes &a, const r4_mvp::Axes &b) {
  double result = 0.0;
  for (std::size_t axis = 0; axis < a.size(); ++axis)
    result = std::max(result, std::abs(a[axis] - b[axis]));
  return result;
}

double templateTime(std::uint64_t halfIndex, double phase) {
  if (halfIndex < 2)
    return 3.0 + 3.5 * double(halfIndex) + phase;
  return 10.0 + 3.5 * double(halfIndex % 2) + phase;
}

} // namespace

int main(int argc, char **argv) {
  try {
    require(argc == 2, "backward reference CSV argument missing");
    r4_mvp::BackwardPlanner backward(8);
    std::ifstream input(argv[1]);
    require(bool(input), "cannot open Backward V1 reference CSV");
    std::string line;
    std::getline(input, line);
    const auto header = split(line);
    require(header.size() == 18, "invalid Backward V1 header");
    for (std::size_t axis = 0; axis < r4_mvp::axes; ++axis)
      require(header[axis + 2] ==
                  r4_mvp::logical_joints()[axis].name + "_q_target_rad",
              "Backward V1 logical axis order mismatch");

    std::size_t count = 0;
    double maximumError = 0.0;
    while (std::getline(input, line)) {
      const auto fields = split(line);
      require(fields.size() == 18, "invalid Backward V1 reference row");
      require(std::stoull(fields[1]) == count,
              "Backward V1 sequence mismatch");
      const auto sample = backward.sample(double(count) * 0.01);
      for (std::size_t axis = 0; axis < r4_mvp::axes; ++axis)
        maximumError = std::max(
            maximumError,
            std::abs(std::stod(fields[axis + 2]) - sample.q_ref[axis]));
      ++count;
    }
    require(count == 5900, "Backward V1 reference row count changed");
    require(maximumError <= 1e-12,
            "Backward V1 reference is not reproduced exactly");

    r4_mvp::TeleopPlanner teleop;
    double maximumTeleopError = 0.0;
    for (std::uint64_t halfIndex = 0; halfIndex < 4; ++halfIndex) {
      for (int tick = 0; tick <= 350; ++tick) {
        const double phase = std::min(3.5, tick * 0.01);
        const auto expected = backward.sample(
            templateTime(halfIndex, phase));
        const auto actual = teleop.sample(
            halfIndex, phase, phase,
            r4_mvp::MotionMode::Backward).reference;
        maximumTeleopError = std::max(
            maximumTeleopError,
            maximumDifference(expected.q_ref, actual.q_ref));
      }
    }
    require(maximumTeleopError <= 1e-12,
            "keyboard backward mode changed Backward V1 math");

    const auto start = backward.sample(3.0);
    const auto firstHalf = backward.sample(6.5);
    require(start.q_ref == r4_mvp::Axes{},
            "Backward V1 must start from HOME");
    require(firstHalf.q_ref[0] > 0.0 && firstHalf.q_ref[4] > 0.0 &&
                firstHalf.q_ref[8] < 0.0 && firstHalf.q_ref[12] < 0.0,
            "Backward endpoint roles changed");

    std::cout << "BACKWARD_REFERENCE_TEST_PASS samples=" << count
              << " max_source_error_rad=" << maximumError
              << " max_teleop_error_rad=" << maximumTeleopError << '\n';
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "BACKWARD_REFERENCE_TEST_FAIL " << error.what() << '\n';
    return 1;
  }
}
