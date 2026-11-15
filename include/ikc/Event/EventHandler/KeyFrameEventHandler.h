#pragma once

#include <iostream>
#include <memory>

#include "Event/EventHandler/EventHandler.h"
#include "Manipulator/Manipulator.h"

extern std::unique_ptr<class ikc::Manipulator> manipulator;

namespace ikc {
struct KeyFrameEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!manipulator) {
      return false;
    }

    try {
      auto jointAngles = std::any_cast<std::array<float, 5>>(event.contents);
      std::copy(jointAngles.begin(), jointAngles.end(), manipulator->dhcParameters.jointAngles.begin());
    } catch (const std::bad_any_cast& e) {
      std::cerr << e.what() << std::endl;
    }

    return true;
  }
};
}  // namespace ikc