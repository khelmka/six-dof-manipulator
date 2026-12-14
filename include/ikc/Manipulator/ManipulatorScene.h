#pragma once

#include <memory>
#include <osg/Group>
#include <osg/ShapeDrawable>
#include <queue>

#include "Animation/KeyFrame.h"
#include "Manipulator/GoalDescriptor/CartesianGoalDescriptor.h"
#include "Manipulator/GoalDescriptor/CylindricalGoalDescriptor.h"
#include "Manipulator/Solver/Solver.h"
#include "Manipulator/Validator/Validator.h"

namespace ikc {
struct ManipulatorScene {
 public:
  /**
   * @brief Constructor. set up all osg objects (models, transforms, etc.) to a valid and ready to use state
   *
   */
  ManipulatorScene(int dof) noexcept;

  /// @brief recompute all the ogs object transforms using the current dhc parameters
  /// @param dhcParameters Denavit-Hartenberg convention parameters for the manipulator
  void applyConfiguration(const struct ikc::DhcParameters* dhcParameters) noexcept;

  void applyGoalPosition(osg::Vec3 position) noexcept;
  void applyStartPosition(osg::Vec3 position) noexcept;

  void applyWristCenter(osg::Vec3 position) noexcept;

 public:
  /// @brief scene root; parent of all manipulator related nodes
  osg::ref_ptr<osg::Group> root;

  /// @brief parent group of all transform objects
  osg::ref_ptr<osg::Group> transformGroup;

 public:
  /// @brief the associated transformation matrix for the wrist center
  osg::ref_ptr<osg::MatrixTransform> wristCenterTransform;

  /// @brief the associated transformation matrix for the goal
  osg::ref_ptr<osg::MatrixTransform> goalTransform;
  osg::ref_ptr<osg::MatrixTransform> startTransform;

 public:
  std::vector<osg::ref_ptr<osg::Capsule>> capsules;

 public:
  std::vector<osg::ref_ptr<osg::MatrixTransform>> jointTransforms;
  std::vector<osg::ref_ptr<osg::MatrixTransform>> modelTransforms;

  std::vector<osg::ref_ptr<osg::Node>> modelNodes;
};
}  // namespace ikc