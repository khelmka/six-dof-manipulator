#include "Manipulator/ManipulatorModel.h"

#include <format>
#include <osg/AutoTransform>
#include <osg/Geode>
#include <osg/Group>
#include <osg/Light>
#include <osg/LightSource>
#include <osg/Material>
#include <osg/MatrixTransform>
#include <osg/Node>
#include <osg/ShapeDrawable>
#include <osg/Texture2D>
#include <osgDB/ReadFile>

#include "CoordinateAxis.h"
#include "Manipulator/Solver/ElbowDownBehindSolver.h"
#include "Manipulator/Solver/ElbowDownBehindSolver3.h"
#include "Manipulator/Solver/ElbowDownFrontSolver.h"
#include "Manipulator/Solver/ElbowDownFrontSolver3.h"
#include "Manipulator/Solver/ElbowUpBehindSolver.h"
#include "Manipulator/Solver/ElbowUpBehindSolver3.h"
#include "Manipulator/Solver/ElbowUpFrontSolver.h"
#include "Manipulator/Solver/ElbowUpFrontSolver3.h"
#include "Manipulator/Utils.h"
#include "Manipulator/Validator/AngleValidator.h"
#include "Manipulator/Validator/ReachValidator.h"
#include "Utilities.h"

namespace ikc {
ManipulatorModel::ManipulatorModel(int dof) noexcept {
  // solvers: 4 total
  switch (dof) {
    default:
    case 5: {
      solvers.emplace_back(new ikc::ElbowUpFrontSolver);
      solvers.emplace_back(new ikc::ElbowDownFrontSolver);
      solvers.emplace_back(new ikc::ElbowUpBehindSolver);
      solvers.emplace_back(new ikc::ElbowDownBehindSolver);
      break;
    }
    case 3: {
      solvers.emplace_back(new ikc::ElbowUpFrontSolver3);
      solvers.emplace_back(new ikc::ElbowDownFrontSolver3);
      solvers.emplace_back(new ikc::ElbowUpBehindSolver3);
      solvers.emplace_back(new ikc::ElbowDownBehindSolver3);
      break;
    }
  }

  // validator: 2 total
  validators.emplace_back(new ikc::AngleValidator);
  validators.emplace_back(new ikc::ReachValidator);
}

std::shared_ptr<class Solution> ManipulatorModel::findSolution(CartesianGoalDescriptor goal) noexcept {
  solutions.clear();

  for (const auto& solver : solvers) {
    if (!solver) [[unlikely]] {
      continue;
    }

    const auto& solution = solutions.emplace_back(new ikc::Solution);

    solver->run(goal, dhcParameters, *solution);
  }

  std::shared_ptr<Solution> output;
  for (auto& solution : solutions) {
    if (!solution) [[unlikely]] {
      continue;
    }

    solution->valid = true;
    for (const auto& validator : validators) {
      if (!validator) [[unlikely]] {
        continue;
      }

      if (!validator->validate(dhcParameters, *solution)) {
        solution->valid = false;
        break;
      }
    }

    if (solution->valid && !output) {
      output = solution;
    }
  }

  return output;
}

void ManipulatorModel::applySolution(std::shared_ptr<class Solution> solution) noexcept {
  const auto& angles = solution->jointAngles;
  std::copy(angles.cbegin(), angles.cend(), dhcParameters.jointAngles.begin());

  wristCenter = solution->wristCenter;

  // if (!solutions.empty()) {
  //   activeSolutionIndex = std::clamp<int>(activeSolutionIndex, 0, std::ssize(solutions) - 1);
  //   if (auto& solution = solutions.at(activeSolutionIndex); solution->valid || true) {
  //     const auto& angles = solution->jointAngles;
  //     std::copy(angles.cbegin(), angles.cend(), dhcParameters.jointAngles.begin());

  //     wristCenter = solution->wristCenter;
  //   }
  // }
}

ikc::KeyFrame ManipulatorModel::keyframe() const noexcept {
  ikc::KeyFrame output;

  std::copy(dhcParameters.jointAngles.begin(), dhcParameters.jointAngles.end(), output.jointAngles.begin());

  output.timepoint = std::chrono::steady_clock::now();

  return output;
}
}  // namespace ikc