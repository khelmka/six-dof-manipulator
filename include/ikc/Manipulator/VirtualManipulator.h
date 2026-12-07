#pragma once

#include <memory>

#include "Manipulator/Manipulator.h"
#include "Manipulator/ManipulatorModel.h"
#include "Manipulator/DhcParameters.h"

namespace ikc {
class ManipulatorScene;
struct DhcParameters;

struct VirtualManipulator final : public Manipulator {
  VirtualManipulator(std::shared_ptr<ManipulatorScene> t_sharedScene) noexcept;
  virtual ~VirtualManipulator() noexcept override {};

  /// @brief 
  /// @param command Command object to command a joint variable to the specified variable
  /// @return ACK (0x06) if success, 0x15 (NACK) if failure
  virtual int write(const Command& command) noexcept override;

 private:
  std::shared_ptr<ManipulatorScene> scene;
  std::unique_ptr<DhcParameters> dhcParameters;
};
}  // namespace ikc