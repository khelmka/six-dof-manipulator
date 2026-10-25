#pragma once

#include "Manipulator/Validator/Validator.h"

namespace ikc {
class AngleValidator final : public Validator {
 public:
  virtual bool validate(const DhcParameters& params, const Solution& solution) const noexcept override {
    const auto kLimit = std::min<int>(std::size(params.jointAngles), std::size(params.jointAngleLimits));

    // only check joints 1, 2, 3, and 5
    for (int i : {0, 1, 2, 4}) {
      const auto t = solution.jointAngles.at(i);

      const auto [tmin, tmax] = params.jointAngleLimits.at(i);

      if ((t > tmax) || (t < tmin)) {
        return false;
      }
    }

    // custom check for joint 4
    // {
    //   const auto t0 = solution.jointAngles.at(3);

    //   const auto [tmin, tmax] = params.jointAngleLimits.at(3);

    //   if ((t0 > tmax) || (t0 < tmin)) {
    //     return false;
    //   }

    //   if (t0 < 0) {
    //     const auto t1 = t0 + 360.f;
    //     if ((t1 > tmax) || (t1 < tmin)) {
    //       return false;
    //     }
    //   }
    // }

    return true;
  }
};
}  // namespace ikc