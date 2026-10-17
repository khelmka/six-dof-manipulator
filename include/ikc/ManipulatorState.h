#pragma once

#include <array>
#include <memory>
#include <osg/Matrix>
#include <osg/MatrixTransform>
#include <osg/ref_ptr>

namespace ikc {
struct ManipulatorState {
  std::array<osg::ref_ptr<osg::MatrixTransform>, 5> jointTransforms;
  std::array<osg::ref_ptr<osg::MatrixTransform>, 5> modelTransforms;

  std::array<osg::ref_ptr<osg::Node>, 5> modelNodes;
};
}  // namespace ikc