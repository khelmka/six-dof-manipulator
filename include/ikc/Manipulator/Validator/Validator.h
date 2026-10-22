#pragma once

#include "Manipulator/DhcParameters.h"
#include "Manipulator/Solution.h"

namespace ikc {
class Validator {
 public:
  virtual bool validate(const DhcParameters& params, const Solution& solution) const noexcept = 0;
};
}  // namespace ikc