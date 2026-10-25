#include "Manipulator/Solver/ElbowDownBehindSolver.h"

#include "Manipulator/Utils.h"

namespace ikc {
ElbowDownBehindSolver::ElbowDownBehindSolver() noexcept : Solver("Elbow Down Behind") {}

void ElbowDownBehindSolver::run(const Goal& goal, const DhcParameters& params, Solution& solution) noexcept {
  // goal position relative to world frame
  const auto gx = goal.position[0];
  const auto gy = goal.position[1];
  const auto gz = goal.position[2];

  // joint variables of interest
  const auto d1 = params.jointOffset.at(1 - 1);
  const auto r2 = params.jointRadii.at(2 - 1);
  const auto r3 = params.jointRadii.at(3 - 1);
  const auto d5 = params.jointOffset.at(5 - 1);

  const auto theta1_deg = osg::RadiansToDegrees(std::atan2(gy, gx));

  // orientation of the wrist
  const auto orientation = utils::computeWristOrientation(-theta1_deg, goal.approachAngle, 0.f);

  // wrist center
  const auto oc = utils::computeWristCenter(goal.position, orientation, d5);

  const auto ox = oc[0];
  const auto oy = oc[1];
  const auto oz = oc[2];

  // projection onto x1 y1 plane:
  auto r = std::sqrt(std::pow(ox, 2.f) + std::pow(oy, 2.f));

  // distance from frame 0 to oc.z
  auto s = oz - d1;

  // complete linear distance
  auto r_xyz = std::pow(r, 2.f) + std::pow(s, 2.f);

  // evaluated value of cosine from law of cosines
  auto cos_theta3 = (r_xyz - std::pow(r2, 2.f) - std::pow(r3, 2.f)) / (2.f * r2 * r3);
  cos_theta3 = std::clamp(cos_theta3, -1.0f, 1.0f);

  const auto theta3_rad = std::acos(cos_theta3);

  // phi
  auto phi_rad = std::atan2(s, -r);

  // alpha
  auto alpha_rad = std::atan2(r3 * std::sin(theta3_rad), r2 + r3 * std::cos(theta3_rad));

  // theta 2
  auto theta2_rad = phi_rad + alpha_rad;

  // theta 4
  auto theta4_rad = -(phi_rad + alpha_rad);

  // overwrite the angles given here
  solution.jointAngles[0] = theta1_deg + 180.f;
  solution.jointAngles[1] = osg::RadiansToDegrees(theta2_rad);
  solution.jointAngles[2] = -osg::RadiansToDegrees(theta3_rad);
  // solution.jointAngles[3] = -goal.approachAngle - osg::RadiansToDegrees(theta4_rad) - 90.f;
  // solution.jointAngles[3] = +goal.approachAngle + osg::RadiansToDegrees(theta2_rad - theta3_rad);
  // solution.jointAngles[3] = osg::RadiansToDegrees(phi_rad - alpha_rad + theta3_rad + theta3_rad);
  // solution.jointAngles[3] = 180.f - (goal.approachAngle - osg::RadiansToDegrees(theta2_rad + theta3_rad));
  // solution.jointAngles[3] =  goal.approachAngle - osg::RadiansToDegrees(theta2_rad + theta3_rad);
  solution.jointAngles[3] =  -goal.approachAngle + osg::RadiansToDegrees(theta2_rad + theta3_rad);
  solution.jointAngles[4] = goal.wristAngle;

  solution.wristCenter = oc;
}
}  // namespace ikc