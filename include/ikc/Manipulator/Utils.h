#pragma once

#include <algorithm>
#include <array>
#include <osg/Matrix>
#include <osg/Vec3>

namespace ikc {
namespace utils {
osg::Matrix computeWristOrientation(float a, float b, float c) noexcept;
osg::Matrix computeWristOrientation(const std::array<float, 3> angles) noexcept;
osg::Vec3 computeWristCenter(const osg::Vec3& goal, const osg::Matrix& orientation, float) noexcept;
}  // namespace utils
}  // namespace ikc