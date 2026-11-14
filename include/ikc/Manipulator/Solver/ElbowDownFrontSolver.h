#pragma once

#include "Manipulator/Solver/Solver.h"

namespace ikc {
class ElbowDownFrontSolver final : public Solver {
 public:
  ElbowDownFrontSolver() noexcept;

  virtual void run(const GoalDescriptor& goal, const DhcParameters& params, Solution& solution) noexcept override;
};
}  // namespace ikc