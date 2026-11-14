#pragma once

#include "Manipulator/Solver/Solver.h"

namespace ikc {
class ElbowUpFrontSolver final : public Solver {
 public:
  ElbowUpFrontSolver() noexcept;

  virtual void run(const GoalDescriptor& goal, const DhcParameters& params, Solution& solution) noexcept override;
};
}  // namespace ikc