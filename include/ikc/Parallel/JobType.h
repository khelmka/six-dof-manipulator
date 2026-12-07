#pragma once

namespace ikc {
enum class JobType {
  /// @brief used to generate a set of random PRM configurations
  kRoadmapConfiguration,

  /// @brief used to compute the forward kinematics for all random PRM configurations
  kRoadmapForwardKinematics,
};
}