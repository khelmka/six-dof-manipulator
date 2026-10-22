#pragma once

#include "Manipulator/Solver/Solver.h"

namespace ikc {
class ElbowUpBehindSolver final : public Solver {
 public:
  ElbowUpBehindSolver() noexcept;

  virtual void run(const Goal& goal, const DhcParameters& params, Solution& solution) noexcept override;
};
}  // namespace ikc