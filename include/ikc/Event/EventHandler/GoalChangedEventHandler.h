#pragma once

#include <iostream>
#include <memory>

#include "Manipulator/GoalDescriptor/CartesianGoalDescriptor.h"
#include "Event/EventHandler/EventHandler.h"
#include "Manipulator/Manipulator.h"
#include "Event/EventQueue.h"

extern std::unique_ptr<class ikc::Manipulator> manipulator;

namespace ikc {
struct GoalChangedEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!manipulator) [[unlikely]] {
      return false;
    }

    try {
      const auto goal = std::any_cast<ikc::CartesianGoalDescriptor>(event.contents);

      manipulator->goal = goal;
    } catch (std::bad_any_cast e) {
      std::cerr << e.what() << std::endl;
    }

    return true;
  }
};
}  // namespace ikc