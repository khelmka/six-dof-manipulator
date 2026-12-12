#pragma once

#include <iostream>
#include <memory>

#include "Event/EventHandler/EventHandler.h"
#include "Event/EventQueue.h"
#include "Manipulator/GoalDescriptor/CartesianGoalDescriptor.h"
#include "Manipulator/ManipulatorModel.h"
#include "Manipulator/ManipulatorScene.h"

extern std::shared_ptr<ikc::ManipulatorModel> manipulatorModel;
extern std::shared_ptr<ikc::ManipulatorScene> manipulatorScene;

namespace ikc {
struct RetargetRequestEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!manipulatorModel) [[unlikely]] {
      return false;
    }

    try {
      const auto goal = std::any_cast<ikc::CartesianGoalDescriptor>(event.contents);

      manipulatorModel->goal = goal;      
    } catch (std::bad_any_cast e) {
      std::cerr << e.what() << std::endl;
    }

    return true;
  }
};
}  // namespace ikc