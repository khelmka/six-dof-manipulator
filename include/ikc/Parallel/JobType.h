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

  /// @brief used to construct the roadmap using the remaining valid nodes
  kRoadmapConstruction,

  /// @brief used to connect each node with up to 16 neighboring nodes at a given connection radius for all 5 angles
  kRoadmapNeighborSearch,



  kRoadmapInterpolateEdges,
};

extern const std::map<JobType, std::string_view> jobTypeNameMapping;
}