#include "Parallel/JobType.h"

using namespace std::literals::string_view_literals;

namespace ikc {
const std::map<JobType, std::string_view> jobTypeNameMapping{
    std::make_pair(JobType::kRoadmapNodeGeneration, "Roadmap Configuration"sv),
    std::make_pair(JobType::kRoadmapComputeForwardKinematics, "Roadmap Forward Kinematics"sv),
    std::make_pair(JobType::kRoadmapComputeLinkCapsules, "Roadmap Compute Link Capsules"sv),

    std::make_pair(JobType::kRoadmapCheckCollisions, "Roadmap Collisions"sv),
    std::make_pair(JobType::kRoadmapNeighborSearch, "Roadmap Neighbor Search"sv),
    std::make_pair(JobType::kRoadmapConstruction, "Roadmap Construction"sv),
};
}  // namespace ikc
