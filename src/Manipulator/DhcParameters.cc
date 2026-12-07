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
    0.f,      // r4, (mm)
    0.f,      // r5, (mm)
};

const std::array<std::pair<float, float>, 6> DhcParameters::jointAngleLimits{
    std::make_pair(-90.f, 90.f),  // min, max (deg)
    std::make_pair(0.f, 180.f),   // min, max (deg)
    std::make_pair(-90.f, 90.f),  // min, max (deg)
    std::make_pair(0.f, 180.f),   // min, max (deg)
    std::make_pair(0.f, 180.f),   // min, max (deg)
    std::make_pair(-45.f, -10.f),   // min, max (deg)
};

const std::array<float, 5> DhcParameters::capsuleRadii {
  
};

const std::array<float, 5> DhcParameters::capsuleHeights {

};

const std::array<float, 5> DhcParameters::capsuleOffsets {
  
};
}  // namespace ikc