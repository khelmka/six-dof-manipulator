#pragma once

#include <osg/Vec3>

namespace ikc {
struct Capsule {
  Capsule() = default;
  Capsule(osg::Vec3 t_p, osg::Vec3 t_q, float t_r) : endpoints(t_p, t_q), r(t_r) {}
  // endpoints := [p, q]
  std::pair<osg::Vec3, osg::Vec3> endpoints;
  float r;
};
}  // namespace ikc