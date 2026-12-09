#pragma once

#include <vector>
#include <cmath>

#include "Manipulator/Roadmap/RoadmapTransform.h"
#include "Manipulator/Roadmap/RoadmapNode.h"

namespace ikc {
struct RoadmapContext {
 public:
  RoadmapContext() {
    sharedRandomNodeArray.resize((kWorkspaceSize * kWorkspaceSize));
    sharedNodeTransformationArray.resize(kWorkspaceSize* kWorkspaceSize);

    const auto kMaximumNeightborCount = (kWorkspaceSize * kWorkspaceSize) * (kNeighborLimit + 1);
    sharedNeighborArray.resize(kMaximumNeightborCount);
    sharedNeighborDistanceArray.resize(kMaximumNeightborCount);

    nodeSentinel = sharedRandomNodeArray.cend();
  }

 public:
  // this is how many configurations we want to generate
  static constexpr int kWorkspaceSize = 32;  // 32 * 32 = 1024 nodes
  static constexpr int kTaskSize = 16;
  static constexpr int kTaskCount = std::pow(kWorkspaceSize / kTaskSize, 2);

  // up to 16 neighbors: 15 valid + 1 sentinal neighbor
  const std::size_t kNeighborLimit = 15;

  const float kConnectionDistanceLimit = 4.f;  // 5 degrees
  const float kInterpolationStepSize = 0.5f;   // 0.5 deg

 public:
  using const_node_iterator = std::vector<RoadmapNode>::const_iterator;

  // 1. Step 1: compute a set of random nodes (configurations)
  std::vector<RoadmapNode> sharedRandomNodeArray;
  
  // 2. Step 2: compute the forward kinematics of the random nodes
  std::vector<RoadmapTransform> sharedNodeTransformationArray;
  
  // 3. Step 3: check collisions with obstacles and produce a new vector of iterators that have been confired as good to go
  std::vector<int> sharedRandomNodeArrayValidityFlag;
  
  // 4. Step 4: search for neighbors for each node
  std::vector<const_node_iterator> sharedNeighborArray;
  std::vector<float> sharedNeighborDistanceArray;
  std::vector<int> sharedNeighborStepCountArray;

  // 5. Step 5: interpolate between each node-neighbor pair to produce up to 8 sub-nodes
  std::vector<RoadmapNode> sharedSubnodeArray;

  // 6. Step 6: validate connectivty between node-neighbor pairs
  std::vector<RoadmapTransform> sharedSubnodeTransformationArray;

  // 7. Step 7: find optimal path nodes [single threaded]
  std::vector<const_node_iterator> nodeArray;

  // 8. Step 8: compute forward kinematics for the roadmap
  std::vector<RoadmapTransform> transformationArray;

  const_node_iterator nodeSentinel;
};
}  // namespace ikc