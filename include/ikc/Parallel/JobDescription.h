#pragma once

#include <vector>

#include "Parallel/TaskDescription.h"
#include "Parallel/JobType.h"

namespace ikc {
struct JobDescription {
  std::vector<ikc::TaskDescription> tasks;
  JobType jobType;
};
}  // namespace ikc