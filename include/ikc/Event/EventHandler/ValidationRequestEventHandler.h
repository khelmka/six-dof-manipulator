#pragma once

#include <iostream>
#include <memory>

#include "Event/EventHandler/EventHandler.h"
#include "Manipulator/ManipulatorModel.h"

extern std::shared_ptr<ikc::ManipulatorModel> manipulatorModel;

namespace ikc {
struct ValidationRequestEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!manipulatorModel) [[unlikely]] {
      return false;
    }

    for (auto& solution : manipulatorModel->solutions) {
      if (!solution) [[unlikely]] {
        continue;
      }

      solution->valid = true;
      for (const auto& validator : manipulatorModel->validators) {
        if (!validator) [[unlikely]] {
          continue;
        }

        if (!validator->validate(manipulatorModel->dhcParameters, *solution)) {
          solution->valid = false;
          break;
        }
      }
    }

    return true;
  }
};
}  // namespace ikc