#pragma once

#include "Application/OsgImGuiHandler.h"

namespace ikc {
class ImGuiApplication final : public OsgImGuiHandler {
 protected:
  virtual void drawUi() override;

 private:
  void buildRoadmapEditor() const noexcept;
  
  void buildKeyFrameEditor() const noexcept;
};
}  // namespace ikc