#pragma once

#include "Manipulator/Manipulator.h"
#include <memory>

class serialib;

namespace ikc {
struct PhysicalManipulator final : public Manipulator {
  PhysicalManipulator() noexcept;
  virtual ~PhysicalManipulator() noexcept override;

  virtual int write(const Command& command) noexcept override;

 private:
  std::unique_ptr<serialib> device;
};
}