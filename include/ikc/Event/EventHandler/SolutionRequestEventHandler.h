#pragma once

#include <iostream>
#include <memory>

#include "Event/EventHandler/EventHandler.h"
#include "Manipulator/ManipulatorModel.h"

extern std::shared_ptr<ikc::ManipulatorModel> manipulatorModel;

namespace ikc {
struct SolutionRequestEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!manipulatorModel) [[unlikely]] {
      return false;
    }

    manipulatorModel->solutions.clear();

    for (const auto& solver : manipulatorModel->solvers) {
      if (!solver) [[unlikely]] {
        continue;
      }

      const auto& solution = manipulatorModel->solutions.emplace_back(new ikc::Solution);

      solver->run(manipulatorModel->goal, manipulatorModel->dhcParameters, *solution);
    }

    return true;
  }
};
}  // namespace ikc