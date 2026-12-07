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
};
}  // namespace ikc
