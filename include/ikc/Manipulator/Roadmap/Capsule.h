#pragma once

#include <osg/Vec3>

namespace ikc {
struct Capsule {
  // endpoints := [p, q]
  std::pair<osg::Vec3, osg::Vec3> endpoints;
  float r;
};
}  // namespace ikc