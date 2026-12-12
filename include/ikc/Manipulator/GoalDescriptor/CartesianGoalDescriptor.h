#pragma once

#include <osg/Vec3>

namespace ikc {
struct CartesianGoalDescriptor {
  CartesianGoalDescriptor() : goal(324.f, 0.f, +136.f) {}

  float approachAngle = 90.f;
  float wristAngle = 90.f;

  osg::Vec3 goal;
};
}  // namespace ikc