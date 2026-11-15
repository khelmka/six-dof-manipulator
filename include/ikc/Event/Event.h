#pragma once

#include <any>

#include "Event/EventType.h"

namespace ikc {
struct Event {
  Event(EventType t_type) : Event(t_type, 0) {}
  Event(EventType t_type, auto&& obj) : type(t_type), contents(obj) {}

  template <typename T, typename... Args>
  Event(EventType t_type, std::in_place_type_t<T>, Args&&... args) : type(t_type), contents(std::in_place_type<T>, std::forward<Args>(args)...) {}

  EventType type{};
  std::any contents;
};
}  // namespace ikc