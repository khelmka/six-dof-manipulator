#pragma once

#include "Manipulator/Validator/Validator.h"

namespace ikc {
class AngleValidator final : public Validator {
 public:
  virtual bool validate(const DhcParameters& params, const Solution& solution) const noexcept override {
    // only check joints 1, 2, 3, 4, and 5
    for (auto&& i : {0, 1, 2, 3, 4}) {
      const auto t = solution.jointAngles.at(i);

      const auto [tmin, tmax] = params.jointAngleLimits.at(i);

      if ((t > tmax) || (t < tmin)) {
        return false;
      }
    }

    return true;
  }
};
}  // namespace ikc