#include "Utilities.h"

#include <array>
#include <iostream>
#include <osg/Matrix>

#include "Manipulator/DhcParameters.h"

namespace ikc {
namespace utils {
// T = @(a,r, d, t) ...
//   [cos(t), -sin(t) * cos(a), sin(t) * sin(a), r * cos(t);
//   sin(t), cos(t) * cos(a), -cos(t) * sin(a), r * sin(t);
//   0, sin(a), cos(a), d;
//   0,0,0,1
//   ];
osg::Matrix computeHomogenousMatrix(float a, float r, float d, float t) noexcept {
  osg::Matrix T;

  // // row 1
  T(0, 0) = std::cos(t);
  T(0, 1) = -std::sin(t) * std::cos(a);
  T(0, 2) = std::sin(t) * std::sin(a);
  T(0, 3) = r * std::cos(t);

  // row 2
  T(1, 0) = std::sin(t);
  T(1, 1) = std::cos(t) * std::cos(a);
  T(1, 2) = -std::cos(t) * std::sin(a);
  T(1, 3) = r * std::sin(t);

  // row 3
  T(2, 0) = 0;
  T(2, 1) = std::sin(a);
  T(2, 2) = std::cos(a);
  T(2, 3) = d;

  // row 4
  T(3, 0) = 0;
  T(3, 1) = 0;
  T(3, 2) = 0;
  T(3, 3) = 1;

  return T;
}

osg::Matrix computeHomogenousMatrix(const DhcParameters& params, int i) noexcept {
  try {
    const float a = osg::DegreesToRadians(params.jointTwist.at(i));
    const float r = params.jointRadii.at(i);
    const float d = params.jointOffset.at(i);
    const float t = osg::DegreesToRadians(params.jointAngles.at(i));

    return computeHomogenousMatrix(a, r, d, t);
  } catch (const std::out_of_range& e) {
    std::cerr << e.what() << std::endl;
    return osg::Matrix::identity();
  }
}

osg::Matrix computeCumulativeHomogenousMatrix(const DhcParameters& params, int i) noexcept {
  if (i < 0) {
    return osg::Matrix::identity();
  }

  // pre-multiply: modify the world frame
  return computeCumulativeHomogenousMatrix(params, i - 1) * computeHomogenousMatrix(params, i);
}
}  // namespace utils
}  // namespace ikc