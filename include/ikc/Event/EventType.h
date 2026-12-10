#pragma once

namespace ikc {
enum class EventType {
  /// @brief push and commit a key frame to the virtual manipulator
  kCommitKeyFrame,

  /// @brief push and commit a new centroid for processing
  kCommitCentroid,

  /// @brief used to change the target (goal) (and wrist center) of the manipulator's end effector
  kRequestRetarget,

  /// @brief used to compute a solution (if possible) for the active goal
  kRequestSolution,

  /// @brief used to perform validation on the working set of manipulator solutions
  kRequestValidation,

  /// @brief used to reposition the virtual or physical manipulator given the chosen solutions
  kRequestReposition,

  /// @brief used to request the worker threads a new set of pow(2, N) set of nodes for use in PRM
  kRequestRoadmapConfigurations,

  /// @brief used to request the worker threads to solve the forward kinematics for all of the configurations in the PRM
  kRequestRoadmapComputeForwardKinematics,

  /// @brief request the worker thread to compute the capule colliders
  kReuqestRoadmapComputeLinkCapsules,

  /// @brief used to request the worker threads to solve the worker threads to check collisions with obstacles in the PRM
  kRequestRoadmapCollisionCheck,
  
  /// @brief request the worker threads to connect the valid configurations to form a roadmap
  kRequestRoadmapNeighborSearch,

  /// @brief request the worker threads to validate the connection between neighbor nodes 
  kRequestRoadmapValidateNeighbors,

  /// @brief request a serial implementation of a search algorithm to find the optimal path between the begin and end nodes
  kRequestRoadmapNodes,
};
}  // namespace ikc
