#pragma once

#include "Manipulator/Roadmap/RoadmapContext.h"
#include "Manipulator/Roadmap/Utils.h"
#include "Parallel/TaskDescription.h"

namespace ikc {
inline void taskRoadmapNeighborSearch(TaskDescription* task, RoadmapContext* roadmapContext) {
  // edge: two nodes
  // neighbor sets: each node get an allocation of 16 iterators, which point to
  // the sentinel value is an iterator that is the nodes::end()
  for (int yi = task->y0; yi < task->y1; yi++) {
    for (int xi = task->x0; xi < task->x1; xi++) {
      const auto index = (yi * roadmapContext->kWorkspaceSize) + (xi);

      const auto me = std::next(roadmapContext->sharedRoadmapNodeArray.cbegin(), index);

      const auto neighbors = utils::getNeighbors(roadmapContext, me);

      // neighborCandidates is now sorted based on distance, copy this range into sharedNeighborArray
      auto& neighborSet = roadmapContext->sharedRoadmapNodeNeighborSetArray.at(index);
      const auto sentinel = roadmapContext->sharedRoadmapNodeArray.cend();
      neighborSet.nodes.fill(sentinel);
      auto out = neighborSet.nodes.begin();
      for ([[maybe_unused]] const auto& [distance, it] : neighbors) {
        // if (it < me) {
        //   continue;
        // }

        *out++ = it;
      }
    }
  }
}
}  // namespace ikc
