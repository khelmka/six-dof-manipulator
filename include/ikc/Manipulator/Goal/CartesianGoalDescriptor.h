#pragma once

namespace ikc {
struct CartesianGoalDescriptor {
  float approachAngle = 90.f;
  float wristAngle{};

  float goalX = 324.f;
  float goalY = 0.f;
  float goalZ = +136.f;
};
}  // namespace ikc