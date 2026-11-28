#pragma once

#include "Manipulator/Solver/Solver.h"

namespace ikc {
class ElbowDownFrontSolver final : public Solver {
 public:
  ElbowDownFrontSolver() noexcept;

  virtual void run(const CartesianGoalDescriptor& goal, const DhcParameters& params, Solution& solution) noexcept override;
};
}  // namespace ikc