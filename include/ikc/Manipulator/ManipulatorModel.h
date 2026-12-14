#pragma once

#include <memory>
#include <osg/Group>
#include <queue>

#include "Animation/KeyFrame.h"
#include "Manipulator/DhcParameters.h"
#include "Manipulator/GoalDescriptor/CartesianGoalDescriptor.h"
#include "Manipulator/GoalDescriptor/CylindricalGoalDescriptor.h"
#include "Manipulator/Solver/Solver.h"
#include "Manipulator/Validator/Validator.h"

namespace ikc {
struct ManipulatorModel {
 public:
  /**
   * @brief Constructor. set up all osg objects (models, transforms, etc.) to a valid and ready to use state
   *
   */
  ManipulatorModel(int dof) noexcept;

  std::shared_ptr<class Solution> findSolution(CartesianGoalDescriptor goal) noexcept;

  /// @brief apply the solution found at the selected solution index
  void applySolution(std::shared_ptr<class Solution> solution) noexcept;

  /// @brief get the current configuration as a keyframe
  /// @return
  ikc::KeyFrame keyframe() const noexcept;

  int activeSolutionIndex{};

 public:
  /// @brief Denavit-Hartenberg convention parameters for the manipulator
  ikc::DhcParameters dhcParameters;

  /// @brief Goal descriptor for the manipulator
  ikc::CartesianGoalDescriptor goal;

  /// @brief solvers for this manipulator
  std::vector<std::unique_ptr<ikc::Solver>> solvers;

  /// @brief validators for this manipulator
  std::vector<std::unique_ptr<ikc::Validator>> validators;

  /// @brief solutions for the goal and constraints. not all solutions may be valid and should be checked
  std::vector<std::shared_ptr<ikc::Solution>> solutions;

  /// @brief use std::greater to have kyeframes with smallest timepoint at the top
  std::priority_queue<ikc::KeyFrame, std::vector<ikc::KeyFrame>, std::greater<ikc::KeyFrame>> keyframeQueue;

 public:
  /// @brief the position of the wrist center in the world frame
  osg::Vec3 wristCenter;

  /// @brief goal descriptors
  ikc::CartesianGoalDescriptor cartesianGoalDescriptor;
  ikc::CylindricalGoalDescriptor cylindricalGoalDescriptor;
};
}  // namespace ikc