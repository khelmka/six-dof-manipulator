#pragma once

#include <array>

#include "JointType.h"

#include <osg/vec4>
#include <osg/vec3>
#include <osg/Quat>

namespace ikc {
// DhcParameters := Denavit-Hartenberg convention
struct alignas(32) DhcParameters {
  static const std::array<JointType, 5> jointTypes;
  
  static const std::array<float, 5> jointTwist;
  static const std::array<float, 5> jointOffset;
  static const std::array<float, 5> jointRadii;

  std::array<float, 6> jointAngles;
  static const std::array<std::pair<float, float>, 6> jointAngleLimits;

  static const std::array<float, 5> capsuleHeights;
  static const std::array<float, 5> capsuleRadii;
  static const std::array<osg::Quat, 5> capsuleRotations;
  static const std::array<osg::Vec3, 5> capsuleCenters;
  static const std::array<osg::Vec4, 5> capsuleColors;
};
}  // namespace ikc