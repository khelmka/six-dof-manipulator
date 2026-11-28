#pragma once

#include "Manipulator/Solver/Solver.h"

namespace ikc {
class ElbowUpFrontSolver final : public Solver {
 public:
  ElbowUpFrontSolver() noexcept;

  virtual void run(const CartesianGoalDescriptor& goal, const DhcParameters& params, Solution& solution) noexcept override;
};
}  // namespace ikc