#pragma once

#include <string>

#include "Manipulator/DhcParameters.h"
#include "Manipulator/Goal.h"
#include "Manipulator/Solution.h"

namespace ikc {
class Solver {
 public:
  Solver(const std::string& t_name) noexcept : name(t_name) {}
  virtual ~Solver() noexcept = default;

  // DhcParameters := Denavit-Hartenberg convention
  virtual void run(const Goal& goal, const DhcParameters& params, Solution& solution) noexcept;

  bool hasSolution() const noexcept { return valid; }

 protected:
  std::string name;
};
}  // namespace ikc