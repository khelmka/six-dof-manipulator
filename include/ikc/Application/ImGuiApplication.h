#pragma once

#include "Application/OsgImGuiHandler.h"

namespace ikc {
class ImGuiApplication final : public OsgImGuiHandler {
 protected:
  virtual void drawUi() override;

 private:
  void buildConfigurationEditor() const noexcept;
  void buildRoadmapEditor() const noexcept;
};
}  // namespace ikc