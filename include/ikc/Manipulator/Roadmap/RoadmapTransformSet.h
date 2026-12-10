#pragma once

#include <array>
#include <osg/Matrix>

namespace ikc {
struct RoadmapTransformSet {
  std::array<osg::Matrix, 4> H;
};
}  // namespace ikc