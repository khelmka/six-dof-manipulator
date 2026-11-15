#pragma once

#include <chrono>

#include "Manipulator/Solution.h"

namespace ikc {
/// @brief represents a manipulator pose at a given timepoint
struct KeyFrame {
  /// @brief the pose
  ikc::Solution solution;

  /// @brief the timepoint at which the manipulator should assume this pose
  std::chrono::steady_clock::time_point timepoint;
};
}  // namespace ikc

template <>
struct std::greater<ikc::KeyFrame> {
  bool operator()(const ikc::KeyFrame& lhs, const ikc::KeyFrame& rhs) const { return lhs.timepoint > rhs.timepoint; }
};