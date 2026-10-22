#pragma once

#include "Manipulator/Solver/Solver.h"

namespace ikc {
class ElbowUpFrontSolver final : public Solver {
 public:
  ElbowUpFrontSolver() noexcept;

  virtual void run(const Goal& goal, const DhcParameters& params, Solution& solution) noexcept override;
};
}  // namespace ikc