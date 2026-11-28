#pragma once

#include <serialib.h>

#include <chrono>
#include <format>
#include <iostream>
#include <thread>

#include "Event/EventHandler/EventHandler.h"
#include "Event/PositionEvent.h"

using namespace std::literals::chrono_literals;

extern serialib serial;

namespace ikc {
using JointIndex = unsigned char;

enum class UnitType : unsigned char {
  kInvalid,
  kDeg,
  kPwm,
};

enum class CommandType : unsigned char {
  kReset,
  kSleep,
  kWakeup,
  kJoint,
};

// size is 8 bytes, alignment is 4 bytes
// this means that 64/8 = 8 commands can fit in the incoming Serial queue at a time
struct alignas(4) Command {
  // command type
  CommandType commandType;
  // padding byte
  unsigned char : 8;
  // which joint is being addressed [0, 5]
  JointIndex jointIndex;
  // unit: see UnitType
  UnitType jointUnit;
  // 4 bytes
  float jointVariable;
};

static_assert(sizeof(Command) == 8, "Command is expected to be 8 bytes");
static_assert(alignof(Command) == 4, "Command is expected to be aligned to 4 bytes");

struct CommandPositionEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!serial.isDeviceOpen()) {
      std::cerr << "Device is not connected!" << std::endl;
      return false;
    }

    const auto contents = std::any_cast<ikc::PositionEvent>(event.contents);

    if ((contents.jointIndex < 0 || contents.jointIndex > 5)) {
      auto command = std::format("{},deg,{}", contents.jointIndex, contents.angle_deg);
      std::cerr << "Ignoring command: " << command << std::endl;
      std::cerr << " - reason: invalid joint index." << std::endl;
      return false;
    }

#ifndef BUILD_DEBUG
    Command command;
    command.commandType = CommandType::kJoint;
    command.jointIndex = contents.jointIndex;
    command.jointUnit = UnitType::kDeg;
    command.jointVariable = contents.angle_deg;

    std::cerr << std::format("Writing {0:} bytes", sizeof(command)) << std::endl;
    serial.writeBytes(&command, sizeof(command));

#else
    auto command = std::format("{},deg,{}", contents.jointIndex, contents.angle_deg);

    std::cerr << "Writing string: " << command << std::endl;
    serial.writeString(command.c_str());
#endif
    // wait for a response from the Arduino, eg. Ack or Nack
    const auto timeout = 10000ms;
    
    char response{};
    if (auto res = serial.readChar(&response, timeout.count()); res > 0) {
      switch (response) {
        case 0x06: {
          std::cout << "Received ACK from manipulator" << std::endl;
          break;
        }
        case 0x15: {
          std::cout << "Received NACK from manipulator" << std::endl;
          break;
        }
        default: {
          std::cout << "Received Unknown Response from manipulator" << std::endl;
          break;
        }
      }
    } else {
      std::cout << "Failed to receive response from manipulator" << std::endl;  
    }

    return true;
  }
};
}  // namespace ikc