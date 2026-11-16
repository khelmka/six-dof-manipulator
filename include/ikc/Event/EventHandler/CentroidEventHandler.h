#pragma once

#include <iostream>
#include <memory>

#include "Event/EventHandler/EventHandler.h"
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

      

    } catch (const std::bad_any_cast& e) {
      std::cerr << e.what() << std::endl;
    }

    return true;
  }
};
}  // namespace ikc