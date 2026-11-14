#pragma once

#include <memory>
#include <osg/Group>

#include "Manipulator/DhcParameters.h"
#include "Manipulator/Goal.h"

namespace ikc {
struct Manipulator {
 public:
  Manipulator() noexcept;

 public:
  /**
   * @brief scene root; parent of all manipulator related nodes
   *
   */
  osg::ref_ptr<osg::Group> root;

  /**
   * @brief parent group of all transform objects
   * 
   */
  osg::ref_ptr<osg::Group> transformGroup;

  /**
   * @brief Denavit-Hartenberg convention parameters for the manipulator
   *
   */
  ikc::DhcParameters dhcParameters;

  /**
   * @brief Goal descriptor for the manipulator
   *
   */
  ikc::Goal goal;

  osg::ref_ptr<osg::MatrixTransform> wristCenterTransform;
  osg::ref_ptr<osg::MatrixTransform> goalTransform;
  
  std::array<osg::ref_ptr<osg::MatrixTransform>, 5> jointTransforms;
  std::array<osg::ref_ptr<osg::MatrixTransform>, 5> modelTransforms;

  std::array<osg::ref_ptr<osg::Node>, 5> modelNodes;
};
}  // namespace ikc