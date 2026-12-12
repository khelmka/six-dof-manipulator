#pragma once

#include "Manipulator/Roadmap/RoadmapContext.h"
#include "Parallel/TaskDescription.h"

namespace ikc {
inline void taskRoadmapComputeLinkCapsule(TaskDescription* task, RoadmapContext* roadmapContext) {
  for (int yi = task->y0; yi < task->y1; yi++) {
    for (int xi = task->x0; xi < task->x1; xi++) {
      const auto index = (yi * roadmapContext->kWorkspaceSize) + (xi);

      auto& capsuleSet = roadmapContext->sharedRoadmapCapsuleSetArray.at(index);
      auto& transformationSet = roadmapContext->sharedRoadmapTransformSetArray.at(index);

      for (int i = 0; i < capsuleSet.capsules.size(); i++) {
        const auto& [p, q] = DhcParameters::capsuleEndPoints.at(i);
        const osg::Matrix& H = transformationSet.H.at(i);

        Capsule capsule;
        capsule.endpoints.first = H * p;
        capsule.endpoints.second = H * q;

        capsule.r = DhcParameters::capsuleRadii.at(i);
        capsuleSet.capsules.at(i) = capsule;
      }
    }
  }
}
}  // namespace ikc