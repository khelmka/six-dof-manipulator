#pragma once

#include <array>

#include "Manipulator/Roadmap/Capsule.h"

namespace ikc {
struct RoadmapCapsuleSet {
  std::array<Capsule, 4> capsules;
};
}  // namespace ikc