#pragma once

#include <algorithm>
#include <utility>
#include <vector>

#include "Manipulator/Roadmap/RoadmapContext.h"

namespace ikc {
namespace utils {
namespace detail {
inline float roadmapNodeDistance(const RoadmapNode& node1, const RoadmapNode& node2, std::array<float, 5> weights) {
  float sum{};
  for (int i{}; i < weights.size(); ++i) {
    const auto delta = (node2.q.at(i) - node1.q.at(i)) * weights.at(i);
    sum += delta * delta;
  }

  return std::sqrt(sum);
}
}  // namespace detail

using const_iterator = typename std::vector<RoadmapNode>::const_iterator;
inline auto getNeighbors(const RoadmapContext* roadmapContext, const_iterator me) noexcept {
  std::vector<std::pair<float, ikc::RoadmapContext::const_node_iterator>> neighbors;
  for (auto it = roadmapContext->sharedRoadmapNodeArray.cbegin(); it != roadmapContext->sharedRoadmapNodeArray.cend();
       it++) {
    if (me == it) {
      continue;
    }

    const auto distance = detail::roadmapNodeDistance(*me, *it, {1.f, 1.f, 1.f, 1.f, 0.f});
    if (distance <= roadmapContext->kConnectionDistanceLimit) {
      neighbors.emplace_back(distance, it);
    }
  }

  // now find up to the first 15 elements
  const auto k = std::min<int>(neighbors.size(), 15);

  // sort by connection distance using std::less
  std::nth_element(neighbors.begin(), std::next(neighbors.begin(), k), neighbors.end(),
                   [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });

  neighbors.resize(k);

  return neighbors;
}

inline auto getNeighbors2(const RoadmapContext* roadmapContext, const RoadmapNode* me) noexcept {
  std::vector<std::pair<float, ikc::RoadmapContext::const_node_iterator>> neighbors;
  for (auto it = roadmapContext->sharedRoadmapNodeArray.cbegin(); it != roadmapContext->sharedRoadmapNodeArray.cend();
       it++) {
    const auto distance = detail::roadmapNodeDistance(*me, *it, {1.f, 1.f, 1.f, 1.f, 1.f});
    if (distance <= roadmapContext->kConnectionDistanceLimit) {
      neighbors.emplace_back(distance, it);
    }
  }

  // now find up to the first 15 elements
  const auto k = std::min<int>(neighbors.size(), 15);

  // sort by connection distance using std::less
  std::nth_element(neighbors.begin(), std::next(neighbors.begin(), k), neighbors.end(),
                   [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });

  neighbors.resize(k);

  return neighbors;
}
}  // namespace utils
}  // namespace ikc