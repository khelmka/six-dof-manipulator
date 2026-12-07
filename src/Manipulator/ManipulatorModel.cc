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
#include "Manipulator/ManipulatorModel.h"
#include "Manipulator/Solver/ElbowDownBehindSolver.h"
#include "Manipulator/Solver/ElbowDownFrontSolver.h"
#include "Manipulator/Solver/ElbowUpBehindSolver.h"
#include "Manipulator/Solver/ElbowUpFrontSolver.h"
#include "Manipulator/Utils.h"
#include "Manipulator/Validator/AngleValidator.h"
#include "Manipulator/Validator/ReachValidator.h"
#include "Utilities.h"

namespace ikc {
ManipulatorModel::ManipulatorModel() noexcept {
  // solvers: 4 total
  solvers.emplace_back(new ikc::ElbowUpFrontSolver);
  solvers.emplace_back(new ikc::ElbowDownFrontSolver);
  solvers.emplace_back(new ikc::ElbowUpBehindSolver);
  solvers.emplace_back(new ikc::ElbowDownBehindSolver);

  // validator: 2 total
  validators.emplace_back(new ikc::AngleValidator);
  validators.emplace_back(new ikc::ReachValidator);
}

// void ManipulatorModel::applySolution() noexcept {
//   if (!solutions.empty()) {
//     activeSolutionIndex = std::clamp<int>(activeSolutionIndex, 0, std::ssize(solutions) - 1);
//     if (auto& solution = solutions.at(activeSolutionIndex); solution->valid || true) {
//       const auto& angles = solution->jointAngles;
//       std::copy(angles.cbegin(), angles.cend(), dhcParameters.jointAngles.begin());

//       wristCenter = solution->wristCenter;
//     }
//   }
// }

ikc::KeyFrame ManipulatorModel::keyframe() const noexcept {
  ikc::KeyFrame output;

  std::copy(dhcParameters.jointAngles.begin(), dhcParameters.jointAngles.end(), output.jointAngles.begin());

  output.timepoint = std::chrono::steady_clock::now();

  return output;
}
}  // namespace ikc