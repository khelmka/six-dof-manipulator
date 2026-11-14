#pragma once

#include <osg/Vec3>

namespace ikc {
struct GoalDescriptor {
  osg::Vec3 position{};
  float approachAngle{};
  float wristAngle{};
};  
}