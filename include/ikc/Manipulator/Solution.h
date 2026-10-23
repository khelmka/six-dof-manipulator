#pragma once

#include <array>
#include <osg/Vec3>
#include <string>

namespace ikc {
struct Solution {
  Solution() {
    std::fill(jointAngles.begin(), jointAngles.end(), 0.f);
    wristCenter = osg::Vec3(0, 0, 0);
  }

  std::array<float, 5> jointAngles;
  osg::Vec3 wristCenter;

  bool valid{true};
};
}  // namespace ikc