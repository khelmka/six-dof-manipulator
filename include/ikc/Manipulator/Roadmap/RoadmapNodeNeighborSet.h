#pragma once

#include <vector>
#include <array>

#include "Manipulator/Roadmap/RoadmapNode.h"

namespace ikc {
struct RoadmapNodeNeighborSet {
  using const_iterator = typename std::vector<RoadmapNode>::const_iterator;

  // up to 16 neighbors: 15 valid + 1 sentinal node
  // NOTE: the sentinel value for the neighbors is equal to RoadmapContext::sharedRoadmapNodes::cend()
  std::array<const_iterator, 16> nodes;
};
}