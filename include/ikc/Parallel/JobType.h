#pragma once

#include <string_view>
#include <map>

namespace ikc {
enum class JobType {
  /// @brief used to generate a set of random PRM configurations
  kRoadmapConfiguration,

  /// @brief used to compute the forward kinematics for all random PRM configurations
  kRoadmapForwardKinematics,

  /// @brief used to compute whether the positioning of all the joints results in a collision and can be discarded
  kRoadmapCollisions,
};

extern const std::map<JobType, std::string_view> jobTypeNameMapping;
}