#pragma once

#include <memory>
#include <osg/Group>

#include "Manipulator/DhcParameters.h"
#include "Manipulator/Goal.h"

namespace ikc {
struct Manipulator {
 public:
  Manipulator() noexcept;

  osg::ref_ptr<osg::Group> root;
  osg::ref_ptr<osg::MatrixTransform> wristCenterTransform;
  osg::ref_ptr<osg::MatrixTransform> goalTransform;

  std::unique_ptr<class ManipulatorState> state;

  ikc::Goal goal;
  ikc::DhcParameters dhcParameters;
};
}  // namespace ikc