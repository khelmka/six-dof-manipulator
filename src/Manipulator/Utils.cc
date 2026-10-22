#include "Manipulator/Utils.h"

namespace ikc {
namespace utils {
osg::Matrix computeWristOrientation(float a, float b, float c) noexcept {
  // apply a ZYZ rotation
  osg::Matrix R1_z = osg::Matrix::identity();
  R1_z.makeRotate(osg::DegreesToRadians(a), osg::Vec3(0, 0, 1));

  osg::Matrix R2_y = osg::Matrix::identity();
  R2_y.makeRotate(osg::DegreesToRadians(b), osg::Vec3(0, 1, 0));

  osg::Matrix R3_z = osg::Matrix::identity();
  R3_z.makeRotate(osg::DegreesToRadians(c), osg::Vec3(0, 0, 1));

  const auto R = R1_z * R2_y * R3_z;

  return R;
}

osg::Matrix computeWristOrientation(const std::array<float, 3> angles) noexcept {
  const auto& [a, b, c] = angles;
  return computeWristOrientation(a, b, c);
}

osg::Vec3 computeWristCenter(const osg::Vec3& goal, const osg::Matrix& orientation, float d) noexcept {
  auto normal = orientation * osg::Vec3(0, 0, 1);
  auto length = normal.length();
  const osg::Vec3 wristCenter = goal + normal / length * d;
  return wristCenter;
}
}  // namespace utils
}  // namespace ikc