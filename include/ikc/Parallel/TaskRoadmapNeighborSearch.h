#pragma once

#include "Manipulator/Roadmap/RoadmapContext.h"
#include "Parallel/TaskDescription.h"

namespace ikc {
namespace detail {
using const_iterator = std::vector<RoadmapNode>::const_iterator;
inline float getEdgeLength(const_iterator lhs, const_iterator rhs, std::array<float, 5> weights) {
  float sum{};
  for (int i{}; i < weights.size(); ++i) {
    const auto delta = (rhs->q.at(i) - lhs->q.at(i)) * weights.at(i);
    sum += delta * delta;
  }

  return std::sqrt(sum);
}
}  // namespace detail

inline void taskRoadmapNeighborSearch(TaskDescription* task, RoadmapContext* roadmapContext) {
  // edge: two nodes
  // neighbor sets: each node get an allocation of 16 iterators, which point to
  // the sentinel value is an iterator that is the nodes::end()
  for (int yi = task->y0; yi < task->y1; yi++) {
    for (int xi = task->x0; xi < task->x1; xi++) {
      const auto index = (yi * roadmapContext->kWorkspaceSize) + (xi);

      const auto me = std::next(roadmapContext->sharedRoadmapNodeArray.cbegin(), index);
      auto neighbors = roadmapContext->sharedRoadmapNodeNeighborSetArray.at(index);

      std::vector<std::pair<float, ikc::RoadmapContext::const_node_iterator>> neighborCandidates;
      for (auto it = roadmapContext->sharedRoadmapNodeArray.cbegin(); it != roadmapContext->sharedRoadmapNodeArray.cend(); it++) {
        if (me == it) {
          continue;
        }

        const auto distance = detail::getEdgeLength(me, it, {1.f, 1.f, 1.f, 1.f, 1.f});
        if (distance <= roadmapContext->kConnectionDistanceLimit) {
          neighborCandidates.emplace_back(distance, it);
        }
      }

      // now find up to the first 15 elements
      const auto k = std::min<int>(neighborCandidates.size(), 15);

      // sort by connection distance using std::less
      std::nth_element(neighborCandidates.begin(), std::next(neighborCandidates.begin(), k), neighborCandidates.end(),
                       [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });

      neighborCandidates.resize(k);

      // neighborCandidates is now sorted based on distance, copy this range into sharedNeighborArray
      auto out = neighbors.nodes.begin();
      for ([[maybe_unused]] const auto& [distance, it] : neighborCandidates) {
        if (it < me) {
          continue;
        }

        *out++ = it;
      }

      // append a sentinel value to mark the end of the neighbors listing
      *out = roadmapContext->sharedRoadmapNodeArray.cend();
    }
  }
}
}  // namespace ikc
