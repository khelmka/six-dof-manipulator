#include "Event/EventQueue.h"

namespace ikc {
std::mutex eventQueueMutex;
std::queue<ikc::Event> eventQueue;
}  // namespace ikc