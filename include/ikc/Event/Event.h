#pragma once

#include <any>

#include "Event/EventType.h"

namespace ikc {
struct Event {
  Event(EventType t_type) : Event(t_type, 0) {}
  Event(EventType t_type, auto&& obj) : type(t_type), contents(obj) {}

  EventType type{};
  std::any contents;
};
}  // namespace ikc