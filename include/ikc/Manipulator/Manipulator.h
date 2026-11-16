#pragma once

#include <memory>
#include <osg/Group>
#include <queue>

#include "Animation/KeyFrame.h"
#include "Manipulator/DhcParameters.h"
#include "Manipulator/Goal/CartesianGoalDescriptor.h"
#include "Manipulator/Goal/CylindricalGoalDescriptor.h"
#include "Manipulator/GoalDescriptor.h"
#include "Manipulator/Solver/Solver.h"
#include "Manipulator/Validator/Validator.h"

namespace ikc {
struct Manipulator {
 public:
  /**
   * @brief Constructor. set up all osg objects (models, transforms, etc.) to a valid and ready to use state
   *
   */
  Manipulator() noexcept;

  /// @brief apply the solution found at the selected solution index
  void applySolution() noexcept;

  /// @brief recompute all the ogs object transforms using the current dhc parameters
  void reconfigure() noexcept;

  /// @brief get the current configuration as a keyframe
  /// @return
  ikc::KeyFrame keyframe() const noexcept;

  int activeSolutionIndex{};

 public:
  /// @brief scene root; parent of all manipulator related nodes
  osg::ref_ptr<osg::Group> root;

  /// @brief parent group of all transform objects
  osg::ref_ptr<osg::Group> transformGroup;

  /// @brief Denavit-Hartenberg convention parameters for the manipulator
  ikc::DhcParameters dhcParameters;

  /// @brief Goal descriptor for the manipulator
  ikc::GoalDescriptor goal;

  /// @brief solvers for this manipulator
  std::vector<std::unique_ptr<ikc::Solver>> solvers;

  /// @brief validators for this manipulator
  std::vector<std::unique_ptr<ikc::Validator>> validators;

  /// @brief solutions for the goal and constraints. not all solutions may be valid and should be checked
  std::vector<std::unique_ptr<ikc::Solution>> solutions;

  /// @brief use std::greater to have kyeframes with smallest timepoint at the top
  std::priority_queue<ikc::KeyFrame, std::vector<ikc::KeyFrame>, std::greater<ikc::KeyFrame>> keyframeQueue;

 public:
  /// @brief goal descriptors
  ikc::CartesianGoalDescriptor cartesianGoalDescriptor;
  ikc::CylindricalGoalDescriptor cylindricalGoalDescriptor;

 public:
  /// @brief the position of the wrist center in the world frame
  osg::Vec3 wristCenter;

  /// @brief the associated transformation matrix for the wrist center
  osg::ref_ptr<osg::MatrixTransform> wristCenterTransform;

  /// @brief the position of the goal in the world frame (not used, see goal.position)
  // osg::Vec3 goalPosition;

  /// @brief the associated transformation matrix for the goal
  osg::ref_ptr<osg::MatrixTransform> goalTransform;

 public:
  std::array<osg::ref_ptr<osg::MatrixTransform>, 5> jointTransforms;
  std::array<osg::ref_ptr<osg::MatrixTransform>, 5> modelTransforms;

  std::array<osg::ref_ptr<osg::Node>, 5> modelNodes;
};
}  // namespace ikc