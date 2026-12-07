#pragma once

#include <array>

namespace ikc {
struct alignas(32) State {
  std::array<float, 5> q;
};
};