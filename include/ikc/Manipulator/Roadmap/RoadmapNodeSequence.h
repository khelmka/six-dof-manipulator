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
struct BfsResult {
  bool found = false;
  std::vector<int> path;
  int hops = -1;  // number of edges traversed; 0 if start == goal
};

inline float distance(const RoadmapNode& node1, const RoadmapNode& node2) {
  float sum{};

  const std::array<float, 5> weights{1.f, 1.f, 1.f, 1.f, 0.f};

  for (int i{}; i < node1.q.size(); ++i) {
    const auto delta = (node2.q.at(i) - node1.q.at(i)) * weights.at(i);
    sum += delta * delta;
  }

  return std::sqrt(sum);
}

inline std::size_t findNearestNodeIndex(const std::vector<RoadmapNode>& nodes, const RoadmapNode& target) {
  std::size_t best_idx = 0;
  float best_dist_sq = std::numeric_limits<float>::infinity();

  for (std::size_t i = 0; i < nodes.size(); ++i) {
    const float d2 = distance(nodes[i], target);
    if (d2 < best_dist_sq) {
      best_dist_sq = d2;
      best_idx = i;
    }
  }
  return best_idx;
}

using NodeIter = std::vector<RoadmapNode>::iterator;

inline std::vector<RoadmapNode> queryPRM_BFS(const std::vector<RoadmapNode>& nodes,
                                      const std::vector<RoadmapNodeNeighborSet>& neighbor_sets,
                                      const RoadmapNode& start_pos, const RoadmapNode& goal_pos) {
  if (nodes.empty() || (nodes.size() != neighbor_sets.size())) {
    std::cout << "nodes.empty() || (nodes.size() != neighbor_sets.size())" << std::endl;
    return {start_pos, goal_pos};
  }

  const size_t start_idx = findNearestNodeIndex(nodes, start_pos);
  const size_t goal_idx = findNearestNodeIndex(nodes, goal_pos);

  if (start_idx == goal_idx) {
    std::cout << "start_pos, goal_pos" << std::endl;
    return {start_pos, nodes[start_idx], goal_pos};
  }

  const size_t n = nodes.size();
  constexpr size_t kInvalid = std::numeric_limits<size_t>::max();

  std::vector<bool> visited(n, false);
  std::vector<size_t> parent(n, kInvalid);
  std::queue<size_t> frontier;

  visited[start_idx] = true;
  frontier.push(start_idx);

  bool found = false;
  while (!frontier.empty()) {
    const size_t curr = frontier.front();
    frontier.pop();

    if (curr == goal_idx) {
      found = true;
      break;
    }

    const auto& adj = neighbor_sets[curr].nodes;
    for (auto nb_it : adj) {
      if (nb_it == nodes.end()) {
        continue;  // Unused slot
      }

      const size_t next = static_cast<size_t>(std::distance(nodes.cbegin(), nb_it));
      if (next >= n || visited[next]) {
        continue;
      }

      visited[next] = true;
      parent[next] = curr;

      if (next == goal_idx) {
        found = true;
        break;
      }
      frontier.push(next);
    }

    if (found) {
      break;
    }
  }

  if (!found) {
    std::cout << "Disconnected path in roadmap" << std::endl;
    return {start_pos, goal_pos};  // Disconnected components in roadmap
  }

  // Reconstruct path from goal back to start
  std::vector<size_t> index_path;
  for (size_t curr = goal_idx; curr != kInvalid; curr = parent[curr]) {
    index_path.push_back(curr);
  }

  std::vector<RoadmapNode> waypoint_path;
  waypoint_path.reserve(index_path.size() + 2);
  waypoint_path.push_back(start_pos);

  for (auto it = index_path.rbegin(); it != index_path.rend(); ++it) {
    waypoint_path.push_back(nodes[*it]);
  }
  waypoint_path.push_back(goal_pos);

  return waypoint_path;
}

// perform A* or BFS search algorithm to find the optimal path for this
void createRoadmapNodeSequence(RoadmapContext* roadmapContext) {
  const auto path =
      queryPRM_BFS(roadmapContext->sharedRoadmapNodeArray, roadmapContext->sharedRoadmapNodeNeighborSetArray,
                   roadmapContext->start, roadmapContext->goal);

  std::cout << "path.size(): " << path.size() << std::endl;

  roadmapContext->path = std::move(path);
}
}  // namespace ikc