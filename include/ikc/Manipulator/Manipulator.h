#pragma once

#include "Manipulator/Command.h"

namespace ikc {
struct Manipulator {
  virtual ~Manipulator() noexcept = default;
  
  [[nodiscard]]
  virtual int write(const Command& command) noexcept = 0;
};
}  // namespace ikc