#pragma once

namespace ikc {
enum class EventType {
  kReconfigure,
  kCommandPosition,

  /// @brief query the configuration from the manipulator over serial
  kQueryPosition,

  /// @brief request the device to home its servos (eg. 0 degrees)
  kCommandHome,

  /// @brief command the device to reset its servo drivers
  kCommandReset,

  /// @brief command the device to sleep its servo driver
  kCommandSleep,

  /// @brief command the device to awaken its servo driver
  kCommandAwake,
};
}  // namespace ikc
