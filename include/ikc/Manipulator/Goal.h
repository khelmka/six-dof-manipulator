#pragma once

#include <osg/Vec3>

namespace ikc {
struct Goal {
  osg::Vec3 position{};
  float approachAngle{};
  float wristAngle{};
};  
}