#pragma once

#include "Manipulator/Solver/Solver.h"

namespace ikc {
class ElbowDownFrontSolver3 final : public Solver {
 public:
  ElbowDownFrontSolver3() noexcept;

  virtual void run(const CartesianGoalDescriptor& goal, const DhcParameters& params, Solution& solution) noexcept override;
};
}  // namespace ikc