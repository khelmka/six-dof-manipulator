#pragma once

#include "Manipulator/Validator/Validator.h"

#include <cmath>

namespace ikc {
class ReachValidator final : public Validator {
 public:
  virtual bool validate(const DhcParameters& params, const Solution& solution) const noexcept override {  
    const auto r2 = params.jointRadii.at(2 - 1);
    const auto r3 = params.jointRadii.at(3 - 1);

    // distance to wrist center
    const auto target_dist = (solution.wristCenter - osg::Vec3(0.f, 0.f, 0.f)).length();
    // maximum distance that the wrist can reach
    const float max_reach = r2 + r3;
    // minimum distance that the wrist can reach
    const float min_reach = std::abs(r2 - r3);

    if ((target_dist > max_reach) || (target_dist < min_reach)) {
      return false;
    }

    return true;
  }
};
}  // namespace ikc