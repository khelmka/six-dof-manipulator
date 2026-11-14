#pragma once

#include <serialib.h>

#include <iostream>

#include "Event/EventHandler/EventHandler.h"

extern serialib serial;

namespace ikc {
struct CommandAwakeEventHandler final : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!serial.isDeviceOpen()) {
      std::cerr << "Device is not connected!" << std::endl;
      return false;
    }

    do {
      // 1. send a awake request to the device: 'a' -> awake
      if (auto res = serial.writeChar('a'); res != 1) {
        std::cerr << "Failed to send awake request!" << std::endl;
        break;
      }

      // 2. wait for response (wait for 1000 ms)
      char response{};
      if (auto res = serial.readChar(&response, 1000); res != 1) {
        std::cerr << "Failed to receive a response from the device!" << std::endl;
        break;
      }

      // 3. check the response (wants to receive ACK (0x06))
      if (response != 0x06) {
        std::cerr << "Failed to recieve positive acknowledgement" << std::endl;
        break;
      }
    } while (false);

    return true;
  }
};
}  // namespace ikc