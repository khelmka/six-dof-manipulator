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

    static std::array<char, 256> buffer;
    auto res = serial.readString(buffer.data(), '\n', sizeof(buffer), 1000);
    if (res > 0) {
      buffer.at(res) = 0;
      std::cout << buffer.data();
    }

    return false;
  }
};
}  // namespace ikc