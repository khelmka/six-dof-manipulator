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
struct CommandPositionEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!serial.isDeviceOpen()) {
      std::cerr << "Device is not connected!" << std::endl;
      return false;
    }

    const auto contents = std::any_cast<ikc::PositionEvent>(event.contents);
    auto command = std::format("{},deg,{}", contents.jointIndex, contents.angle_deg);

    if ((contents.jointIndex < 0 || contents.jointIndex > 5)) {
      std::cerr << "Ignoring command: " << command << std::endl;
      std::cerr << " - reason: invalid joint index." << std::endl;
      return false;
    }

    std::cerr << "Writing string: " << command << std::endl;
    serial.writeString(command.c_str());

    // wait for a response from the Arduino, eg. Ack or Nack
    const auto timeout = 1000ms;
    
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