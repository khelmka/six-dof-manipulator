#pragma once

namespace ikc {
struct CylindricalGoalDescriptor {
  float approachAngle = 90.f;
  float wristAngle{};

  float goalAngle = 0.f;
  float goalRadius = 324.f;
  float goalHeight = +136.f;
};
}  // namespace ikc