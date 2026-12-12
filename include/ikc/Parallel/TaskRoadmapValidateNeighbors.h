#pragma once

#include "Manipulator/Roadmap/RoadmapContext.h"
#include "Parallel/TaskDescription.h"

namespace ikc {
inline void taskRoadmapValidateNeighbors(TaskDescription* task, RoadmapContext* roadmapContext) {
  for (int yi = task->y0; yi < task->y1; yi++) {
    for (int xi = task->x0; xi < task->x1; xi++) {
      const auto index = (yi * roadmapContext->kWorkspaceSize) + (xi);
      
    }
  }
}
}  // namespace ikc