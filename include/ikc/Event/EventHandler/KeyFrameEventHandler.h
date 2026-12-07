#pragma once

#include <iostream>
#include <memory>

#include "Event/EventHandler/EventHandler.h"
#include "Manipulator/ManipulatorModel.h"

extern std::shared_ptr<ikc::ManipulatorModel> manipulatorModel;

namespace ikc {
struct KeyFrameEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!manipulatorModel) {
      return false;
    }

    try {
      auto jointAngles = std::any_cast<std::array<float, 5>>(event.contents);
      std::copy(jointAngles.begin(), jointAngles.end(), manipulatorModel->dhcParameters.jointAngles.begin());

      std::cout << std::format("0) {0:0.3f}, 1) {1:0.3f}, 2) {2:0.3f}, 3) {3:0.3f}, 4) {4:0.3f}", jointAngles[0],
                               jointAngles[1], jointAngles[2], jointAngles[3], jointAngles[4])
                << std::endl;

    } catch (const std::bad_any_cast& e) {
      std::cerr << e.what() << std::endl;
    }

    return true;
  }
};
}  // namespace ikc