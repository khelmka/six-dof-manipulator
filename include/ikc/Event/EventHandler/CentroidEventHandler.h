#pragma once

#include <iostream>
#include <memory>

#include "Event/EventHandler/EventHandler.h"
#include "Event/EventQueue.h"
#include "Manipulator/Manipulator.h"

extern std::unique_ptr<class ikc::Manipulator> manipulator;

namespace ikc {
struct CentroidEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!manipulator) {
      return false;
    }

    try {
      const auto ndc = std::any_cast<std::pair<double, double>>(event.contents);
      [[maybe_unused]] const auto& [x, y] = ndc;
      
      std::cout << std::format("CentroidEventHandler: ({0:0.3f}, {1:0.3f})", x, y) << std::endl;

      // get the manipulator and push it vertically and horizontally based on the ndc
      manipulator->cylindricalGoalDescriptor.goalHeight += y + 5;
      manipulator->cylindricalGoalDescriptor.goalAngle -= x * 5;

      // try {
      //   manipulator->solutions.at(manipulator->activeSolutionIndex)->jointAngles.at(0) -= x * 5.f;
      //   manipulator->solutions.at(manipulator->activeSolutionIndex)->jointAngles.at(3) += y* 5.f;
      // } catch (std::out_of_range e) {
      //   std::cerr << e.what() << std::endl;
      // }

      const auto goal = manipulator->cylindricalGoalDescriptor.toCartesian();

      manipulator->goal = goal;


            // const auto goal = manipulator->cylindricalGoalDescriptor.toCartesian();

    } catch (const std::bad_any_cast& e) {
      std::cerr << e.what() << std::endl;
    }

    return true;
  }
};
}  // namespace ikc