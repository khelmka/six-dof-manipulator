#pragma once

#include "Manipulator/Validator/Validator.h"

namespace ikc {
class AngleValidator final : public Validator {
 public:
  virtual bool validate(const DhcParameters& params, const Solution& solution) const noexcept override {
    const auto kLimit = std::min<int>(std::size(params.jointAngles), std::size(params.jointAngleLimits));

    for (int i{}; i < kLimit; i++) {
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