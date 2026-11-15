#pragma once

#include <chrono>

#include "Manipulator/Solution.h"

namespace ikc {
/// @brief represents a manipulator pose at a given timepoint
struct KeyFrame {

  KeyFrame() = default;

  KeyFrame(const KeyFrame& other) noexcept : timepoint(other.timepoint) {
    std::copy(other.jointAngles.begin(), other.jointAngles.end(), jointAngles.begin());
  }

  KeyFrame& operator=(const KeyFrame & other) noexcept {
    timepoint = other.timepoint;
    std::copy(other.jointAngles.begin(), other.jointAngles.end(), jointAngles.begin());

    return *this;
  }

  /// @brief the joint angles
  std::array<float, 5> jointAngles;

  /// @brief the timepoint at which the manipulator should assume this pose
  std::chrono::steady_clock::time_point timepoint;
};
}  // namespace ikc

template <>
struct std::greater<ikc::KeyFrame> {
  bool operator()(const ikc::KeyFrame& lhs, const ikc::KeyFrame& rhs) const { return lhs.timepoint > rhs.timepoint; }
};