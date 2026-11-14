#pragma once

#include <serialib.h>

#include <iostream>
#include <array>
#include <utility>

#include "Event/EventHandler/EventHandler.h"

extern serialib serial;

namespace ikc {
struct QueryPositionEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!serial.isDeviceOpen()) {
      std::cerr << "Device is not connected!" << std::endl;
      return false;
    }

    do {
      // 1. send a position request to the device: 'p' -> position
      if (auto res = serial.writeChar('p'); res != 1) {
        std::cerr << "Failed to send position request!" << std::endl;
        break;
      }

      // 2. wait for a response
      std::array<float, 6> jointAngles{};
      jointAngles.fill(0);
      if (auto res = serial.readBytes(&jointAngles, sizeof(jointAngles), 1000); std::cmp_not_equal(res, sizeof(jointAngles))) {
        std::cerr << "Failed to receive a valid response from the device!" << std::endl;
      } else {
        std::cout << "Received joint variables from device: " << std::endl;
        for (int i{}; i < jointAngles.size(); i++) {
          std::cout << i << ": " << jointAngles.at(i) << std::endl;
        }
      }
    } while (false);

    return true;
  }
};
}  // namespace ikc