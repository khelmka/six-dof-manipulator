#pragma once

#include <array>

#include <osg/Matrix>

namespace ikc {
struct alignas(64) DhcTransformations {
  std::array<osg::Matrix, 5> transformations;
};
}