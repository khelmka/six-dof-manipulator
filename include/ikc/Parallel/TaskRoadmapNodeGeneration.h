#pragma once

#include <random>
#include <thread>

#include "Manipulator/Roadmap/RoadmapContext.h"
#include "Parallel/TaskDescription.h"

namespace ikc {
inline void taskRoadmapNodeGeneration(TaskDescription* task, RoadmapContext* roadmapContext) {
  // https://cppreference.com/cpp/utility/hash
  // const auto h1 = std::hash<std::thread::id>{}(std::this_thread::get_id());
  // const auto h2 = std::hash<std::chrono::steady_clock::time_point>{}(std::chrono::steady_clock::now());
  // std::mt19937 gen32(h1 ^ (h2 << 1));

  const auto h1 = std::hash<std::thread::id>{}(std::this_thread::get_id());
  const auto tp = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto h2 = std::hash<typename std::decay_t<decltype(tp)>>{}(tp);

  std::mt19937 gen32(h1 ^ (h2 << 1));

  // unit range output
  std::uniform_real_distribution<> real_dist(0.f, 1.f);

  for (int yi = task->y0; yi < task->y1; yi++) {
    for (int xi = task->x0; xi < task->x1; xi++) {
      const auto index = (yi * roadmapContext->kWorkspaceSize) + (xi);

      auto& node = roadmapContext->sharedRoadmapNodeArray.at(index);

      // then multiply res to get a valid angle range for this joint:
      for (int i = 0; i < node.q.size(); i++) {
        const auto [tmin, tmax] = ikc::DhcParameters::jointAngleLimits.at(i);
        const auto unit = real_dist(gen32);
        node.q.at(i) = tmin + unit * (tmax - tmin);
      }
    }
  }
}
}  // namespace ikc