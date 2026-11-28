#pragma once

#include <string>

#include "Manipulator/DhcParameters.h"
#include "Manipulator/GoalDescriptor/CartesianGoalDescriptor.h"
#include "Manipulator/Solution.h"

namespace ikc {

namespace utils {
inline namespace v1 {
/// @brief wraps an angle to [-180, 180.f)
/// @param angle any angle value in degrees
/// @return angle in degrees within the range [-180, 180.f)
inline auto wrap(float angle) -> decltype(auto) {
  if (angle < 0.f) {
    angle = std::fmod(angle - 180.f, -360.f);
    angle = angle + 180.f;
  } else {
    angle = std::fmod(angle + 180.f, 360.f);
    angle = angle - 180.f;
  }

  return angle;
}
}  // namespace v1
}  // namespace utils

class Solver {
 public:
  Solver(const std::string& t_name) noexcept : name(t_name) {}
  virtual ~Solver() noexcept = default;

  // DhcParameters := Denavit-Hartenberg convention
  virtual void run(const CartesianGoalDescriptor& goal, const DhcParameters& params, Solution& solution) noexcept = 0;

  std::string name;
};
}  // namespace ikc