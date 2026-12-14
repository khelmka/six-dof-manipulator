#pragma once

#include "Manipulator/Solver/Solver.h"

namespace ikc {
class ElbowDownBehindSolver3 final : public Solver {
 public:
  ElbowDownBehindSolver3() noexcept;

  virtual void run(const CartesianGoalDescriptor& goal, const DhcParameters& params, Solution& solution) noexcept override;
};
}  // namespace ikc