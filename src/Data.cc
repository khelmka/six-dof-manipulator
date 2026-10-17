#include "Data.h"

#include <array>

namespace ikc {
namespace data {
const std::array<float, 5> jointTwist{
    90.f,  // a1, rad
    0.f,   // a2, rad
    0.f,   // a3, rad
    90.f,  // a4, rad
    0.f,   // a5, rad
};

const std::array<float, 5> jointOffset{
    0.f,       // d1, mm
    0.f,       // d2, mm
    0.f,       // d3, mm
    0.f,       // d4, mm
    174.295f,  // d5, mm
};

const std::array<float, 5> jointRadii{
    0.f,      // r1, mm
    105.f,    // r2, mm
    98.258f,  // r3, mm
    0.f,      // r4, mm
    0.f,      // r5, mm
};

std::array<float, 6> jointAngles{
    0.f,  // t1, rad
    0.f,  // t2, rad
    0.f,  // t3, rad
    0.f,  // t4, rad
    0.f,  // t5, rad
    0.f,  // t6, rad
};
}  // namespace data
}  // namespace ikc