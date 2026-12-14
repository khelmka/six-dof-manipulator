#pragma once

#include <cmath>
#include <vector>

#include "Manipulator/Roadmap/RoadmapCapsuleSet.h"
#include "Manipulator/Roadmap/RoadmapNode.h"
#include "Manipulator/Roadmap/RoadmapNodeNeighborSet.h"
#include "Manipulator/Roadmap/RoadmapTransformSet.h"
#include "Manipulator/Roadmap/Capsule.h"

namespace ikc {
struct RoadmapContext {
 public:
  RoadmapContext() {
    sharedRoadmapNodeArray.resize(kWorkspaceSize * kWorkspaceSize);
    sharedRoadmapTransformSetArray.resize(kWorkspaceSize * kWorkspaceSize);
    sharedRoadmapCapsuleSetArray.resize(kWorkspaceSize * kWorkspaceSize);
    sharedRandomNodeArrayValidityFlag.resize(kWorkspaceSize * kWorkspaceSize);

    sharedRoadmapNodeNeighborSetArray.resize(kWorkspaceSize * kWorkspaceSize);
    
    sharedNeighborDistanceArray.resize(kWorkspaceSize * kWorkspaceSize * 16);
  }

 public:
  // this is how many configurations we want to generate
  static constexpr int kWorkspaceSize = 128;  // 32 * 32 = 1024 nodes
  static constexpr int kTaskSize = 16;
  static constexpr int kTaskCount = std::pow(kWorkspaceSize / kTaskSize, 2);

  const float kConnectionDistanceLimit = 45.f;  // 45 degrees
  const float kInterpolationStepSize = 0.5f;   // 0.5 deg

 public:
  using const_node_iterator = std::vector<RoadmapNode>::const_iterator;

  // 1. compute a set of random nodes (configurations)
  std::vector<RoadmapNode> sharedRoadmapNodeArray;

  // 1a. these are the start and goal configurations of the roadmap
  RoadmapNode startNode, goalNode;

  // 2. compute the forward kinematics of the random nodes
  std::vector<RoadmapTransformSet> sharedRoadmapTransformSetArray;

  // 3. compute the capsule colliders of the node configurations
  std::vector<RoadmapCapsuleSet> sharedRoadmapCapsuleSetArray;

  // 4. check collisions with obstacles and produce a new vector of iterators that have been confired as good to go
  std::vector<int> sharedRandomNodeArrayValidityFlag;

  // 5. search for neighbors for each node
  std::vector<RoadmapNodeNeighborSet> sharedRoadmapNodeNeighborSetArray;
  std::vector<float> sharedNeighborDistanceArray;
  std::vector<int> sharedNeighborStepCountArray;

  // 6. interpolate between each node-neighbor pair to produce up to 8 sub-nodes
  std::vector<RoadmapNode> sharedSubnodeArray;

  // 7. validate connectivty between node-neighbor pairs
  std::vector<Capsule> obstacles;

  std::vector<RoadmapTransformSet> sharedSubnodeTransformationArray;

  // 8. find optimal path nodes [single threaded]
  // std::vector<const_node_iterator> nodeArray;

  // 9. compute forward kinematics for the roadmap
  std::vector<RoadmapTransformSet> transformationArray;

  std::vector<RoadmapNode> path;

  const_node_iterator nodeSentinel;
};
}  // namespace ikc