#pragma once

#include <algorithm>
#include <cassert>
#include <iostream>
#include <queue>
#include <unordered_map>
#include <unordered_set>

#include "Manipulator/Roadmap/RoadmapContext.h"
#include "Manipulator/Roadmap/RoadmapNode.h"
#include "Manipulator/Roadmap/Utils.h"

namespace ikc {
inline float roadmapNodeDistance(const RoadmapNode& node1, const RoadmapNode& node2) {
  float sum{};

  const std::array<float, 5> weights{1.f, 1.f, 1.f, 1.f, 0.f};

  for (int i{}; i < node1.q.size(); ++i) {
    const auto delta = (node2.q.at(i) - node1.q.at(i)) * weights.at(i);
    sum += delta * delta;
  }

  return std::sqrt(sum);
}

inline std::size_t findNearestNodeIndex(const std::vector<RoadmapNode>& nodes, const std::vector<int>& validityFlags,
                                        const RoadmapNode& target) {
  std::size_t best_idx = 0;
  float best_dist_sq = std::numeric_limits<float>::infinity();

  for (std::size_t i = 0; i < nodes.size(); ++i) {
    if (!validityFlags.at(i)) {
      continue;
    }

    const float d2 = roadmapNodeDistance(nodes[i], target);
    if (d2 < best_dist_sq) {
      best_dist_sq = d2;
      best_idx = i;
    }
  }
  return best_idx;
}

struct AStarEntry {
  float f_score;
  std::size_t node_idx;

  bool operator>(const AStarEntry& other) const { return f_score > other.f_score; }
};

inline std::vector<RoadmapNode> astar(const std::vector<RoadmapNode>& nodes,
                                      const std::vector<RoadmapNodeNeighborSet>& neighborSets,
                                      const std::vector<int>& validityFlags, const RoadmapNode& startNode,
                                      const RoadmapNode& goalNode) {
  if (nodes.empty() || (nodes.size() != neighborSets.size())) {
    std::cout << "Empty nodes or mismatched node and neighbor sets sizes" << std::endl;
    return {startNode, goalNode};
  }

  const std::size_t startIndex = findNearestNodeIndex(nodes, validityFlags, startNode);
  const std::size_t goalIndex = findNearestNodeIndex(nodes, validityFlags, goalNode);

  if (startIndex == goalIndex) {
    return {startNode, nodes[startIndex], goalNode};
  }

  const std::size_t n = nodes.size();
  constexpr float kInf = std::numeric_limits<float>::infinity();
  constexpr std::size_t kInvalid = std::numeric_limits<std::size_t>::max();

  std::vector<float> g_score(n, kInf);
  std::vector<std::size_t> parent(n, kInvalid);
  std::vector<bool> closed(n, false);

  std::priority_queue<AStarEntry, std::vector<AStarEntry>, std::greater<AStarEntry>> openSet;

  g_score[startIndex] = 0.0f;
  openSet.push({roadmapNodeDistance(nodes[startIndex], nodes[goalIndex]), startIndex});

  bool found{};

  while (!openSet.empty()) {
    const AStarEntry currentEntry = openSet.top();
    openSet.pop();

    const std::size_t curr = currentEntry.node_idx;
    if (closed[curr] || !validityFlags[curr]) {
      // Stale duplicate entry in priority queue
      continue;
    }

    closed[curr] = true;

    if (curr == goalIndex) {
      found = true;
      break;
    }

    const auto& adj = neighborSets[curr].nodes;
    for (auto nb_it : adj) {
      if (nb_it == nodes.end()) {
        continue;
      }

      const std::size_t next = static_cast<std::size_t>(std::distance(nodes.cbegin(), nb_it));
      if (next >= n || closed[next] || !validityFlags[next]) {
        continue;
      }

      const float step_cost = roadmapNodeDistance(nodes[curr], nodes[next]);
      const float tentative_g = g_score[curr] + step_cost;

      if (tentative_g < g_score[next]) {
        parent[next] = curr;
        g_score[next] = tentative_g;
        const float h = roadmapNodeDistance(nodes[next], nodes[goalIndex]);
        openSet.push({tentative_g + h, next});
      }
    }
  }

  if (!found) {
    std::cout << "No solution found!" << std::endl;
    return {startNode, goalNode};
  }

  std::vector<std::size_t> indexPath;
  for (std::size_t curr = goalIndex; curr != kInvalid; curr = parent[curr]) {
    indexPath.push_back(curr);
  }

  std::vector<RoadmapNode> nodePath;
  nodePath.reserve(indexPath.size() + 2);
  nodePath.push_back(startNode);

  for (auto it = indexPath.rbegin(); it != indexPath.rend(); ++it) {
    nodePath.push_back(nodes[*it]);
  }
  nodePath.push_back(goalNode);

  return nodePath;
}

// perform A* search algorithm to find the optimal path for this
void createRoadmapNodeSequence(RoadmapContext* roadmapContext) {
  const auto& nodes = roadmapContext->sharedRoadmapNodeArray;
  const auto& neighborSet = roadmapContext->sharedRoadmapNodeNeighborSetArray;
  const auto& validityFlags = roadmapContext->sharedRandomNodeArrayValidityFlag;
  const auto& startNode = roadmapContext->startNode;
  const auto& goalNode = roadmapContext->goalNode;

  const auto nodePath = astar(nodes, neighborSet, validityFlags, startNode, goalNode);

  std::cout << "nodePath.size(): " << nodePath.size() << std::endl;

  roadmapContext->path = std::move(nodePath);
}
}  // namespace ikc