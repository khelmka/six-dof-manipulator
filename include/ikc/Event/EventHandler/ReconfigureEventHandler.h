#pragma once

#include <memory>

#include "Event/EventHandler/EventHandler.h"
#include "Manipulator/ManipulatorModel.h"

extern std::shared_ptr<ikc::ManipulatorModel> manipulatorModel;

namespace ikc {
struct ReconfigureEventHandler : public ikc::EventHandler {
 public:
  virtual bool handleEvent(const Event& event) const noexcept override {
    if (!manipulatorModel) {
      return false;
    }

    // manipulatorModel->reconfigure();
    return true;
  }
};
}  // namespace ikc