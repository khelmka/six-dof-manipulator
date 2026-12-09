#include "Parallel/JobType.h"

using namespace std::literals::string_view_literals;

namespace ikc {
const std::map<JobType, std::string_view> jobTypeNameMapping{
    std::make_pair(JobType::kRoadmapConfiguration, "Roadmap Configuration"sv),
    std::make_pair(JobType::kRoadmapForwardKinematics, "Roadmap Forward Kinematics"sv),
    std::make_pair(JobType::kRoadmapCollisions, "Roadmap Collisions"sv),
    std::make_pair(JobType::kRoadmapNeighborSearch, "Roadmap Neighbor Search"sv),
    std::make_pair(JobType::kRoadmapConstruction, "Roadmap Construction"sv),
};
}  // namespace ikc
