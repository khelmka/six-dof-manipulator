#pragma once

#include "Event/Event.h"

namespace ikc {
struct EventHandler {
  virtual ~EventHandler() noexcept = default;

 public:
  [[nodiscard]]
  virtual bool handleEvent(const Event& event) const noexcept = 0;
};
}