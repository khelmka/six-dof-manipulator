#pragma once

#include <string_view>
#include <map>

namespace ikc {
enum class JobType {
  /// @brief used to generate a set of random PRM configurations
  kRoadmapNodeGeneration,

  /// @brief used to compute the forward kinematics for all random PRM configurations
  kRoadmapComputeForwardKinematics,

  /// @brief used to compute the capsule colliders for the manipulator links
  kRoadmapComputeLinkCapsules,

  /// @brief used to compute whether the positioning of all the joints results in a collision and can be discarded
  kRoadmapCheckCollisions,

  /// @brief used to construct the roadmap using the remaining valid nodes
  kRoadmapConstruction,

  /// @brief used to connect each node with up to 16 neighboring nodes at a given connection radius for all 5 angles
  kRoadmapNeighborSearch,

  /// @brief used to verify that a valid straight line movement exists between two nodes
  kRoadmapValidateNeighbors,
};

extern const std::map<JobType, std::string_view> jobTypeNameMapping;
}