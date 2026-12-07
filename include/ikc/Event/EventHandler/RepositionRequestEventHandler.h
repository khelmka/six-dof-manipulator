#pragma once

#include <memory>

#include "Event/EventHandler/EventHandler.h"
#include "Manipulator/Command.h"
#include "Manipulator/ManipulatorModel.h"
#include "Manipulator/PhysicalManipulator.h"
#include "Manipulator/VirtualManipulator.h"

extern std::shared_ptr<ikc::ManipulatorModel> manipulatorModel;
extern std::shared_ptr<ikc::PhysicalManipulator> physicalManipulator;
extern std::shared_ptr<ikc::VirtualManipulator> virtualManipulator;

namespace ikc {
struct RepositionRequestEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!manipulatorModel) {
      return false;
    }

    if (!manipulatorModel->solutions.empty()) {
      const auto& solution = manipulatorModel->solutions.at(manipulatorModel->activeSolutionIndex);
  
      const auto& angles = solution->jointAngles;
      std::copy(angles.cbegin(), angles.cend(), manipulatorModel->dhcParameters.jointAngles.begin());
  
      manipulatorModel->wristCenter = solution->wristCenter;
    }

    for (int i{}; i < 6; i++) {
      Command command;
      command.commandType = CommandType::kJoint;
      command.jointIndex = i;
      command.jointUnit = UnitType::kDeg;
      command.jointVariable = manipulatorModel->dhcParameters.jointAngles.at(i);

      std::ignore = physicalManipulator->write(command);
      std::ignore = virtualManipulator->write(command);
    }

    return true;
  }
};
}  // namespace ikc