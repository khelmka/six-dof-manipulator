#pragma once

#include <array>
#include <osg/Matrix>

namespace ikc {
struct RoadmapTransform {
  std::array<osg::Matrix, 4> H;
};
}  // namespace ikc