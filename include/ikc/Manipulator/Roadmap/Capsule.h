#pragma once

#include <osg/Vec3>

namespace ikc {
struct Capsule {
  osg::Vec3 p, q;
  float r;
};
}  // namespace ikc