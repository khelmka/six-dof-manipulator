#pragma once

namespace ikc {
enum class EventType {
  /// @brief command the physical manipulator to a configuration
  kCommandPosition,

  /// @brief query the configuration from the physical manipulator over serial
  kQueryPosition,

  /// @brief request the physical manipulator to home its servos (eg. 0 degrees)
  kCommandHome,

  /// @brief command the physical manipulator to reset its servo drivers
  kCommandReset,

  /// @brief command the physical manipulator to sleep its servo driver
  kCommandSleep,

  /// @brief command the physical manipulator to awaken its servo driver
  kCommandAwake,

  /// @brief push and commit a key frame to the virtual manipulator
  kCommitKeyFrame,

  /// @brief request virtual the manipulator to recnofigure osg objects and transforms given a new set of dhc params
  kReconfigure,

  /// @brief push and commit a new centroid for processing
  kCommitCentroid,

  kGoalChanged,
  kRequestSolution,
  kRequestValidation,
};
}  // namespace ikc
