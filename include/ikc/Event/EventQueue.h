#pragma once

#include <iostream>
#include <mutex>
#include <queue>
#include <stdexcept>

#include "Event/Event.h"
#include "Event/EventType.h"

namespace ikc {
extern std::mutex eventQueueMutex;
extern std::queue<ikc::Event> eventQueue;

namespace utils {
inline void pushEvent(EventType t_type) noexcept {
  try {
    // see exceptions: https://cppreference.com/cpp/thread/lock_guard/lock_guard
    std::scoped_lock<std::mutex> lock(ikc::eventQueueMutex);
    eventQueue.emplace(t_type);
  } catch (std::system_error& e) {
    std::cerr << e.what() << std::endl;
  }
}

template <typename T>
inline void pushEvent(EventType t_type, T&& obj) noexcept {
  try {
    // see exceptions: https://cppreference.com/cpp/thread/lock_guard/lock_guard
    std::scoped_lock<std::mutex> lock(ikc::eventQueueMutex);
    eventQueue.emplace(t_type, std::forward<T>(obj));
  } catch (std::system_error& e) {
    std::cerr << e.what() << std::endl;
  }
}

template <typename T, typename... Args>
inline void pushEvent(EventType t_type, std::in_place_type_t<T>, Args&&... args) {
  try {
    // see exceptions: https://cppreference.com/cpp/thread/lock_guard/lock_guard
    std::scoped_lock<std::mutex> lock(ikc::eventQueueMutex);
    eventQueue.emplace(t_type, std::in_place_type<T>, std::forward<Args>(args)...);
  } catch (std::system_error& e) {
    std::cerr << e.what() << std::endl;
  }
}
}  // namespace utils
}  // namespace ikc