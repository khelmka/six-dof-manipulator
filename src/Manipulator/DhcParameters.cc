#include <array>

#include "Manipulator/DhcParameters.h"

namespace ikc {
const std::array<JointType, 5> DhcParameters::jointTypes{
    JointType::kRevolute,  // j1
    JointType::kRevolute,  // j2
    JointType::kRevolute,  // j3
    JointType::kRevolute,  // j4
    JointType::kRevolute,  // j5
};

const std::array<float, 5> DhcParameters::jointTwist{
    90.f,  // a1, (deg)
    0.f,   // a2, (deg)
    0.f,   // a3, (deg)
    90.f,  // a4, (deg)
    0.f,   // a5, (deg)
};

const std::array<float, 5> DhcParameters::jointOffset{
    0.f,       // d1, (mm)
    0.f,       // d2, (mm)
    0.f,       // d3, (mm)
    0.f,       // d4, (mm)
    174.295f,  // d5, (mm)
};

const std::array<float, 5> DhcParameters::jointRadii{
    0.f,      // r1, (mm)
    105.f,    // r2, (mm)
    98.258f,  // r3, (mm)
    // 158.954 + 31.75,  // r3e, (mm)
    0.f,      // r4, (mm)
    0.f,      // r5, (mm)
};

const std::array<std::pair<float, float>, 6> DhcParameters::jointAngleLimits{
    std::make_pair(-90.f, 90.f),  // min, max (deg)
    std::make_pair(0.f, 180.f),   // min, max (deg)
    std::make_pair(-120.f, 90.f),  // min, max (deg)
    std::make_pair(0.f, 180.f),   // min, max (deg)
    std::make_pair(0.f, 180.f),   // min, max (deg)
    std::make_pair(-45.f, -10.f),   // min, max (deg)
};

const std::array<std::pair<osg::Vec3, osg::Vec3>, 5> DhcParameters::capsuleEndPoints {
  std::make_pair(osg::Vec3(0, -96.f, 0), osg::Vec3(0, -32.f, 0)),
  std::make_pair(osg::Vec3(-105.f, 0, 0), osg::Vec3(0, 0, 0)),
  std::make_pair(osg::Vec3(-98.258f, 0, 0), osg::Vec3(0, 0, 0)),
  std::make_pair(osg::Vec3(10.f, 0, 16.f), osg::Vec3(10.f, 0, 48)),
  std::make_pair(osg::Vec3(0, 0, -174.295f), osg::Vec3(0, 0, 0)),
};

const std::array<float, 5> DhcParameters::capsuleHeights {
  64.f,      // r1, (mm)
  105.f,    // r2, (mm)
  98.258f,  // r3, (mm)
  32.f, 
  174.295f,
};

const std::array<float, 5> DhcParameters::capsuleRadii {
  64.f,
  32.f,
  32.f,
  32.f,
  32.f,
};

const std::array<osg::Quat, 5> DhcParameters::capsuleRotations {
  osg::Quat(osg::DegreesToRadians(90.f), osg::Vec3(1, 0, 0)),
  osg::Quat(osg::DegreesToRadians(90.f), osg::Vec3(0, 1, 0)),
  osg::Quat(osg::DegreesToRadians(90.f), osg::Vec3(0, 1, 0)),
  osg::Quat(osg::DegreesToRadians(90.f), osg::Vec3(0, 0, 1)),
  osg::Quat(osg::DegreesToRadians(90.f), osg::Vec3(0, 0, 1)),
};

const std::array<osg::Vec3, 5> DhcParameters::capsuleCenters {
  osg::Vec3(0, -128.f/ 2.f, 0),
  osg::Vec3(-105.f/ 2.f, 0, 0),
  osg::Vec3(-98.258f/ 2.f, 0, 0),
  osg::Vec3(10.f, 0.f, 32.f),
  osg::Vec3(0, 0, -174.295f/ 2.f),
};

const std::array<osg::Vec4, 5> DhcParameters::capsuleColors {
  osg::Vec4(252, 208, 161, 64.f) / 255.f,
  osg::Vec4(177, 182, 149, 64.f) / 255.f,
  osg::Vec4(166, 144, 164, 64.f) / 255.f,
  osg::Vec4(94, 75, 86, 64.f) / 255.f,
  osg::Vec4(175, 210, 233, 64.f) / 255.f,
};

}  // namespace ikc