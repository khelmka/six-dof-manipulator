#pragma once

#include <iostream>
#include <memory>

#include "Event/EventHandler/EventHandler.h"
#include "Manipulator/Manipulator.h"

extern std::unique_ptr<class ikc::Manipulator> manipulator;

namespace ikc {
struct SolutionRequestEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!manipulator) [[unlikely]] {
      return false;
    }

    manipulator->solutions.clear();

    for (const auto& solver : manipulator->solvers) {
      if (!solver) [[unlikely]] {
        continue;
      }

      const auto& solution = manipulator->solutions.emplace_back(new ikc::Solution);

      solver->run(manipulator->goal, manipulator->dhcParameters, *solution);
    }

    return true;
  }
};
}  // namespace ikc