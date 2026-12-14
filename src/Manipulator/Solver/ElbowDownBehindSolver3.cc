#include "Manipulator/Solver/ElbowDownBehindSolver3.h"

#include "Manipulator/Utils.h"

namespace ikc {
ElbowDownBehindSolver3::ElbowDownBehindSolver3() noexcept : Solver("Elbow Down Behind 3") {}

void ElbowDownBehindSolver3::run(const CartesianGoalDescriptor& goal, const DhcParameters& params, Solution& solution) noexcept {
  // goal position relative to world frame
  const auto gx = goal.goal[0];
  const auto gy = goal.goal[1];
  const auto gz = goal.goal[2];

  // joint variables of interest
  const auto d1 = params.jointOffset.at(1 - 1);
  const auto r2 = params.jointRadii.at(2 - 1);
  const auto r3 = params.jointRadii.at(3 - 1);

  const auto theta1_deg = osg::RadiansToDegrees(std::atan2(-gy, -gx));

  // projection onto x1 y1 plane:
  const auto r = std::sqrt(std::pow(gx, 2.f) + std::pow(gy, 2.f));

  // distance from frame 0 to oc.z
  const auto s = gz - d1;

  // complete linear distance
  const auto r_xyz = std::pow(r, 2.f) + std::pow(s, 2.f);

  // evaluated value of cosine from law of cosines
  auto cos_theta3 = (r_xyz - std::pow(r2, 2.f) - std::pow(r3, 2.f)) / (2.f * r2 * r3);
  cos_theta3 = std::clamp(cos_theta3, -1.0f, 1.0f);

  const auto theta3_rad = std::acos(cos_theta3);

  // phi
  const auto phi_rad = std::atan2(s, -r);

  // alpha
  const auto alpha_rad = std::atan2(r3 * std::sin(theta3_rad), r2 + r3 * std::cos(theta3_rad));

  // theta 2
  const auto theta2_rad = phi_rad + alpha_rad;

  // theta 4
  const auto theta4_deg = -goal.approachAngle - osg::RadiansToDegrees(theta2_rad - theta3_rad);

  // overwrite the angles given here
  solution.jointAngles[0] = utils::wrap(theta1_deg);
  solution.jointAngles[1] = utils::wrap(osg::RadiansToDegrees(theta2_rad));
  solution.jointAngles[2] = utils::wrap(-osg::RadiansToDegrees(theta3_rad));
  solution.jointAngles[3] = utils::wrap(0.f);
  solution.jointAngles[4] = utils::wrap(0.f);

  solution.wristCenter = goal.goal;
}
}  // namespace ikc