#include "Manipulator/Solver/ElbowUpFrontSolver.h"

#include "Manipulator/Utils.h"

namespace ikc {
ElbowUpFrontSolver::ElbowUpFrontSolver() noexcept : Solver("Elbow Up Front") {}

void ElbowUpFrontSolver::run(const Goal& goal, const DhcParameters& params, Solution& solution) noexcept {
  // goal position relative to world frame
  const auto gx = goal.position[0];
  const auto gy = goal.position[1];
  const auto gz = goal.position[2];

  // joint variables of interest
  const auto d1 = params.jointOffset.at(1 - 1);
  const auto r2 = params.jointRadii.at(2 - 1);
  const auto r3 = params.jointRadii.at(3 - 1);
  const auto d5 = params.jointOffset.at(5 - 1);

  auto theta1_generic_deg = osg::RadiansToDegrees(std::atan2(gy, gx));

  // orientation of the wrist
  const auto orientation = utils::computeWristOrientation(-theta1_generic_deg, goal.approachAngle, 0.f);

  // wrist center
  const auto oc = utils::computeWristCenter(goal.position, orientation, d5);

  const auto ox = oc[0];
  const auto oy = oc[1];
  const auto oz = oc[2];

  // distance from origin to the wrist center
  auto r_xy = std::sqrt(std::pow(ox, 2.f) + std::pow(oy, 2.f));

  // distance from frame 0 to oc.z
  auto z_rel = oz - d1;

  // complete linear distance
  auto r_xyz = std::pow(r_xy, 2.f) + std::pow(z_rel, 2.f);

  // evaluated value of cosine
  auto cos_theta3 = (r_xyz - std::pow(r2, 2.f) - std::pow(r3, 2.f)) / (2.f * r2 * r3);
  cos_theta3 = std::clamp(cos_theta3, -1.0f, 1.0f);

  auto theta3_deg = osg::RadiansToDegrees(std::acos(cos_theta3));
  auto gamma_rad = std::atan2(z_rel, r_xy);

  // Option B: Elbow up
  auto theta3_up_deg = -theta3_deg;
  auto alpha_up_rad = std::atan2(r3 * std::sin(osg::DegreesToRadians(theta3_up_deg)),
                                 r2 + r3 * std::cos(osg::DegreesToRadians(theta3_up_deg)));

  auto theta2_up_deg = osg::RadiansToDegrees(gamma_rad - alpha_up_rad);
  auto alpha4_up_deg = goal.approachAngle - (theta2_up_deg + theta3_up_deg);

  // overwrite the angles given here
  solution.jointAngles[0] = theta1_generic_deg;
  solution.jointAngles[1] = theta2_up_deg;
  solution.jointAngles[2] = theta3_up_deg;
  solution.jointAngles[3] = alpha4_up_deg;
  solution.jointAngles[4] = 0.f;

  solution.wristCenter = oc;
}
}  // namespace ikc