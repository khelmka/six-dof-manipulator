#pragma once

#include <osg/Matrix>

#include "Manipulator/DhcParameters.h"

namespace ikc {
namespace utils {
osg::Matrix computeHomogenousMatrix(float a, float r, float d, float t) noexcept;
osg::Matrix computeHomogenousMatrix(const DhcParameters& params, int i) noexcept;
osg::Matrix computeCumulativeHomogenousMatrix(const DhcParameters& params, int i) noexcept;
}  // namespace utils
}  // namespace ikc