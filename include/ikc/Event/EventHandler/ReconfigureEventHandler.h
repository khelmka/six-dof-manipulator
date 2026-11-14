#pragma once

#include <memory>

#include "Event/EventHandler/EventHandler.h"
#include "Manipulator/Manipulator.h"

extern std::unique_ptr<class ikc::Manipulator> manipulator;

namespace ikc {
struct ReconfigureEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!manipulator) {
      return false;
    }

    manipulator->reconfigure();
    return true;
  }
};
}  // namespace ikc