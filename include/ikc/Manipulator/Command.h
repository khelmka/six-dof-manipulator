#pragma once
namespace ikc {
using JointIndex = unsigned char;

enum class UnitType : unsigned char {
  kInvalid,
  kDeg,
  kPwm,
};

enum class CommandType : unsigned char {
  kReset,
  kSleep,
  kWakeup,
  kJoint,
};

// size is 8 bytes, alignment is 4 bytes
// this means that 64/8 = 8 commands can fit in the incoming Serial queue at a time
struct alignas(4) Command {
  // command type
  CommandType commandType;
  // padding byte
  unsigned char : 8;
  // which joint is being addressed [0, 5]
  JointIndex jointIndex;
  // unit: see UnitType
  UnitType jointUnit;
  // 4 bytes
  float jointVariable;
};

static_assert(sizeof(Command) == 8, "Command is expected to be 8 bytes");
static_assert(alignof(Command) == 4, "Command is expected to be aligned to 4 bytes");
}  // namespace ikc