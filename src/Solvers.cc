#include "Solvers.h"

#include <algorithm>
#include <osg/Matrix>

namespace ikc {
namespace utils {
osg::Matrix computeZRotationMatrix(float t) noexcept {
  osg::Matrix T = osg::Matrix::identity();

  // row 1
  T(0, 0) = std::cos(t);
  T(0, 1) = -std::sin(t);
  T(0, 2) = 0;
  T(0, 3) = 0;

  // row 2
  T(1, 0) = std::sin(t);
  T(1, 1) = std::cos(t);
  T(1, 2) = 0;
  T(1, 3) = 0;

  // row 3
  T(2, 0) = 0;
  T(2, 1) = 0;
  T(2, 2) = 1;
  T(2, 3) = 0;

  // row 4
  T(2, 0) = 0;
  T(2, 1) = 0;
  T(2, 2) = 0;
  T(2, 3) = 1;

  return T;
}

osg::Matrix computeYRotationMatrix(float t) noexcept {
  osg::Matrix T = osg::Matrix::identity();

  // row 1
  T(0, 0) = std::cos(t);
  T(0, 1) = 0;
  T(0, 2) = std::sin(t);
  T(0, 3) = 0;

  // row 2
  T(1, 0) = 0;
  T(1, 1) = 1;
  T(1, 2) = 0;
  T(1, 3) = 0;

  // row 3
  T(2, 0) = -std::sin(t);
  T(2, 1) = 0;
  T(2, 2) = std::cos(t);
  T(2, 3) = 0;

  // row 4
  T(2, 0) = 0;
  T(2, 1) = 0;
  T(2, 2) = 0;
  T(2, 3) = 1;

  return T;
}
}  // namespace utils

osg::Matrix computeWristOrientation(float a, float b, float c) noexcept {
#if 1
  // apply a ZYZ rotation
  osg::Matrix R1_z = osg::Matrix::identity();
  R1_z.makeRotate(osg::DegreesToRadians(a), osg::Vec3(0, 0, 1));

  osg::Matrix R2_y = osg::Matrix::identity();
  R2_y.makeRotate(osg::DegreesToRadians(b), osg::Vec3(0, 1, 0));

  osg::Matrix R3_z = osg::Matrix::identity();
  R3_z.makeRotate(osg::DegreesToRadians(c), osg::Vec3(0, 0, 1));

  const auto R = R1_z * R2_y * R3_z;
#else

  const auto R1_z = utils::computeZRotationMatrix(osg::DegreesToRadians(a));
  const auto R2_y = utils::computeYRotationMatrix(osg::DegreesToRadians(b));
  const auto R3_z = utils::computeZRotationMatrix(osg::DegreesToRadians(c));

  auto R = R1_z * R2_y * R3_z;
#endif

  return R;
}

osg::Matrix computeWristOrientation(const std::array<float, 3> angles) noexcept {
  const auto& [a, b, c] = angles;
  return computeWristOrientation(a, b, c);
}

osg::Vec3 computeWristCenter(const osg::Vec3& goal, const osg::Matrix& orientation, float d) noexcept {
  auto normal = orientation * osg::Vec3(0, 0, 1);
  auto length = normal.length();
  const osg::Vec3 wristCenter = goal + normal / length * d;
  return wristCenter;
}

// A. Elbow down
bool inverse_kinematics_elbow_down(const osg::Vec3& goal, osg::Vec3& wrist, std::array<float, 6>& angles,
                                   const float approachAngle) noexcept {
  const auto gx = goal[0];
  const auto gy = goal[1];
  const auto gz = goal[2];

  const auto d1 = 0.f;
  const auto r2 = 105.0f;
  const auto r3 = 98.258f;
  const auto d5 = 174.295f;

  float theta1_generic_deg = osg::RadiansToDegrees(std::atan2(gy, gx));
  float r = std::sqrt(std::pow(gx, 2) + std::pow(gy, 2));
  float z_rel = gz - d1;
  float r_wc_sq = std::pow(r, 2) + z_rel * z_rel;

  float cos_theta3 = (r_wc_sq - std::pow(r2, 2) - std::pow(r3, 2)) / (2 * r2 * r3);
  cos_theta3 = std::max(-1.0f, std::min(1.0f, cos_theta3));

  float theta_3_rad = std::acos(cos_theta3);
  float theta_3 = osg::RadiansToDegrees(theta_3_rad);

  float gamma = std::atan2(z_rel, r);
  float alpha = std::atan2(r3 * std::sin(theta_3_rad), r2 + r3 * std::cos(theta_3_rad));

  float theta_2 = osg::RadiansToDegrees(gamma - alpha);

  float theta_4 = 0.0f;
  float theta_5 = 0.0f;
  float max_reach = r2 + r3;
  float min_reach = std::abs(r2 - r3);
  float target_dist = std::sqrt(r_wc_sq);

  if (target_dist > max_reach or target_dist < min_reach) {
    return false;
  }

  angles[0] = theta1_generic_deg;
  angles[1] = theta_2;
  angles[2] = theta_3;
  angles[3] = theta_4;
  angles[4] = theta_5;

  return true;
}

// B. Elbow up
bool inverse_kinematics_elbow_up(const osg::Vec3& goal, osg::Vec3& wrist, std::array<float, 6>& angles,
                                 const float approachAngle) noexcept {
  const auto d1 = 0.f;
  const auto r2 = 105.0f;
  const auto r3 = 98.258f;
  const auto d5 = 174.295f;

  const auto gx = goal[0];
  const auto gy = goal[1];
  const auto gz = goal[2];

  auto theta1_generic_deg = osg::RadiansToDegrees(std::atan2(gy, gx));

  // orientation of the wrist
  const auto orientation = computeWristOrientation(-theta1_generic_deg, approachAngle, angles[4]);

  // wrist center
  const auto oc = computeWristCenter(goal, orientation, d5);

  const auto ox = oc[0];
  const auto oy = oc[1];
  const auto oz = oc[2];

  wrist = oc;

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
  auto alpha4_up_deg = approachAngle - (theta2_up_deg + theta3_up_deg);

  // solution checking
  const auto target_dist = std::sqrt(r_xyz);

  // maximum distance that the wrist can reach
  const float max_reach = r2 + r3;
  // minimum distance that the wrist can reach
  const float min_reach = std::abs(r2 - r3);

  if ((target_dist > max_reach) || (target_dist < min_reach)) {
    return false;
  }

  // overwrite the angles given here
  angles[0] = theta1_generic_deg;
  angles[1] = theta2_up_deg;
  angles[2] = theta3_up_deg;
  angles[3] = alpha4_up_deg;

  // orientation of the wrist
  angles[4] = angles[4];

  return true;
}
}  // namespace ikc