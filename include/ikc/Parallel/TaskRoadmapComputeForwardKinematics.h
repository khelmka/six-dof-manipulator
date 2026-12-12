#pragma once

#include "Manipulator/Roadmap/RoadmapContext.h"
#include "Parallel/TaskDescription.h"
#include "Utilities.h"

namespace ikc {
namespace detail {
osg::Matrix computeHomogenousMatrix(const RoadmapNode* node, int i) noexcept {
  try {
    const float a = osg::DegreesToRadians(DhcParameters::jointTwist.at(i));
    const float r = DhcParameters::jointRadii.at(i);
    const float d = DhcParameters::jointOffset.at(i);
    const float t = osg::DegreesToRadians(node->q.at(i));

    return ikc::utils::computeHomogenousMatrix(a, r, d, t);
  } catch (const std::out_of_range& e) {
    std::cerr << e.what() << std::endl;
    return osg::Matrix::identity();
  }
}

osg::Matrix computeCumulativeHomogenousMatrix(const RoadmapNode* node, int i) noexcept {
  if (i < 0) {
    return osg::Matrix::identity();
  }

  // pre-multiply: modify the world frame
  return computeCumulativeHomogenousMatrix(node, i - 1) * computeHomogenousMatrix(node, i);
}
}  // namespace detail

inline void taskRoadmapComputeForwardKinematics(TaskDescription* task, RoadmapContext* roadmapContext) {
  for (int yi = task->y0; yi < task->y1; yi++) {
    for (int xi = task->x0; xi < task->x1; xi++) {
      const auto index = (yi * roadmapContext->kWorkspaceSize) + (xi);

      auto& node = roadmapContext->sharedRoadmapNodeArray.at(index);
      auto& transformation = roadmapContext->sharedRoadmapTransformSetArray.at(index);

      for (int i = 0; i < node.q.size(); ++i) {
        osg::Matrix matrix = detail::computeCumulativeHomogenousMatrix(&node, i);
        // store H matrix in appropriate slot
        transformation.H.at(i) = matrix;
      }
    }
  }
}
}  // namespace ikc