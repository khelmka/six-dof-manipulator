#pragma once

namespace ikc {
struct PositionEvent {
  int jointIndex{};
  float angle_deg{};
};
}  // namespace ikc