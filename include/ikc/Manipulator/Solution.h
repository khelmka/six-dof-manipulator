#pragma once

#include <array>
#include <osg/Vec3>

namespace ikc {
struct Solution {
  std::array<float, 5> jointAngles;
  osg::Vec3 wristCenter;

  bool valid{};
};
}  // namespace ikc