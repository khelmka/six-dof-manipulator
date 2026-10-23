#include "Manipulator/Solver/ElbowDownFrontSolver.h"

#include "Manipulator/Utils.h"

namespace ikc {
ElbowDownFrontSolver::ElbowDownFrontSolver() noexcept : Solver("Elbow Down Front") {}

void ElbowDownFrontSolver::run(const Goal& goal, const DhcParameters& params, Solution& solution) noexcept {
  // goal position relative to world frame
  const auto gx = goal.position[0];
  const auto gy = goal.position[1];
  const auto gz = goal.position[2];

  // joint variables of interest
  const auto d1 = params.jointOffset.at(1 - 1);
  const auto r2 = params.jointRadii.at(2 - 1);
  const auto r3 = params.jointRadii.at(3 - 1);
  const auto d5 = params.jointOffset.at(5 - 1);

  float theta1_generic_deg = osg::RadiansToDegrees(std::atan2(gy, gx));

  // orientation of the wrist
  const auto orientation = utils::computeWristOrientation(-theta1_generic_deg, goal.approachAngle, 0.f);

  // oc := wrist center
  const auto oc = utils::computeWristCenter(goal.position, orientation, d5);

  const auto ox = oc[0];
  const auto oy = oc[1];
  const auto oz = oc[2];

  const float r_xy = std::sqrt(std::pow(ox, 2) + std::pow(oy, 2));
  const float z_rel = oz - d1;
  
  // complete linear distance
  const float r_xyz = std::pow(r_xy, 2.f) + std::pow(z_rel, 2.f);

  float cos_theta3 = (r_xyz - std::pow(r2, 2) - std::pow(r3, 2)) / (2 * r2 * r3);
  cos_theta3 = std::clamp(cos_theta3, -1.0f, 1.0f);

  float theta_3_rad = std::acos(cos_theta3);
  float theta_3_deg = osg::RadiansToDegrees(theta_3_rad);

  float gamma_rad = std::atan2(z_rel, r_xy);
  
  float alpha_rad = std::atan2(r3 * std::sin(theta_3_rad), r2 + r3 * std::cos(theta_3_rad));

  float theta_2_deg = osg::RadiansToDegrees(gamma_rad - alpha_rad);

  auto alpha4_up_deg = goal.approachAngle - (theta_2_deg + theta_3_deg);

  solution.jointAngles[0] = theta1_generic_deg;
  solution.jointAngles[1] = theta_2_deg;
  solution.jointAngles[2] = theta_3_deg;
  solution.jointAngles[3] = alpha4_up_deg;
  solution.jointAngles[4] = 0.0f;
  
  solution.wristCenter = oc;
}
}  // namespace ikc