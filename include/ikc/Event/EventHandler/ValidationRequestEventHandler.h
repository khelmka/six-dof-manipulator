#pragma once

#include <iostream>
#include <memory>

#include "Event/EventHandler/EventHandler.h"
#include "Manipulator/Manipulator.h"

extern std::unique_ptr<class ikc::Manipulator> manipulator;

namespace ikc {
struct ValidationRequestEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!manipulator) [[unlikely]] {
      return false;
    }

    for (auto& solution : manipulator->solutions) {
      if (!solution) [[unlikely]] {
        continue;
      }

      solution->valid = true;
      for (const auto& validator : manipulator->validators) {
        if (!validator) [[unlikely]] {
          continue;
        }

        if (!validator->validate(manipulator->dhcParameters, *solution)) {
          solution->valid = false;
          break;
        }
      }
    }

    return true;
  }
};
}  // namespace ikc