#pragma once

#include <array>
#include <osg/Matrix>
#include <osg/Vec3>

namespace ikc {
namespace utils {
osg::Matrix computeZRotationMatrix(float t) noexcept;
osg::Matrix computeYRotationMatrix(float t) noexcept;
}  // namespace utils

osg::Matrix computeWristOrientation(float a, float b, float c) noexcept;
osg::Matrix computeWristOrientation(const std::array<float, 3> angles) noexcept;
osg::Vec3 computeWristCenter(const osg::Vec3& goal, const osg::Matrix& orientation, float) noexcept;

bool inverse_kinematics_elbow_down(const osg::Vec3& goal, osg::Vec3& wrist, std::array<float, 6>& angles,
                                   const float approachAngle) noexcept;
bool inverse_kinematics_elbow_up(const osg::Vec3& goal, osg::Vec3& wrist, std::array<float, 6>& angles,
                                 const float approachAngle) noexcept;
}  // namespace ikc