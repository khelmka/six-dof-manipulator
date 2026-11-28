#pragma once

#include "Manipulator/Solver/Solver.h"

namespace ikc {
class ElbowDownBehindSolver final : public Solver {
 public:
  ElbowDownBehindSolver() noexcept;

  virtual void run(const CartesianGoalDescriptor& goal, const DhcParameters& params, Solution& solution) noexcept override;
};
}  // namespace ikc