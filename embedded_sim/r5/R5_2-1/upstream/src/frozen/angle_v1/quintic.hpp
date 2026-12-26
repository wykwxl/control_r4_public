#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace angle_v1 {
constexpr std::size_t axes = 16;
constexpr double pi = 3.14159265358979323846;
constexpr double rad(double degrees) { return degrees * pi / 180.0; }
using Joints = std::array<double, axes>;
struct Limits { Joints minimum{}, maximum{}, velocity{}, acceleration{}; };
enum class DurationPolicy { Strict, Stretch };
struct Reference { Joints q{}, dq{}, ddq{}; bool complete = false; };

} // namespace angle_v1
