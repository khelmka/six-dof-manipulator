#pragma once

#include <osg/Vec3>

#include "Manipulator/GoalDescriptor/CartesianGoalDescriptor.h"

namespace ikc {
struct CylindricalGoalDescriptor {
  float approachAngle = 90.f;
  float wristAngle = 90.f;

  float goalAngle = 0.f;
  float goalRadius = 324.f;
  float goalHeight = +136.f;

  ikc::CartesianGoalDescriptor toCartesian() const noexcept {
    ikc::CartesianGoalDescriptor desc;

    desc.goalX = +std::cos(osg::DegreesToRadians(goalAngle)) * goalRadius;
    desc.goalY = +std::sin(osg::DegreesToRadians(goalAngle)) * goalRadius;
    desc.goalZ = goalHeight - 104.4 - 37.f;

    desc.approachAngle = approachAngle;
    desc.wristAngle = wristAngle;

    return desc;
  }
};
}  // namespace ikc