#pragma once

#include <osg/Matrix>

namespace ikc {
namespace utils {
osg::Matrix computeHomogenousMatrix(float a, float r, float d, float t) noexcept;
osg::Matrix computeHomogenousMatrix(int i) noexcept;
osg::Matrix computeCumulativeHomogenousMatrix(int i) noexcept;
}  // namespace utils
}  // namespace ikc