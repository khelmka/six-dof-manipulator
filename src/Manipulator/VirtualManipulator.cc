#include "Manipulator/VirtualManipulator.h"

#include "Manipulator/DhcParameters.h"
#include "Manipulator/ManipulatorScene.h"

namespace ikc {
VirtualManipulator::VirtualManipulator(std::shared_ptr<ManipulatorScene> t_sharedScene) noexcept
    : scene(t_sharedScene), dhcParameters(new DhcParameters) {}

int VirtualManipulator::write(const Command& command) noexcept {
  switch (command.commandType) {
    case CommandType::kReset: {
      return 0x06;
    }
    case CommandType::kSleep: {
      return 0x06;
    }
    case CommandType::kWakeup: {
      return 0x06;
    }
    case CommandType::kJoint: {
      const int index = command.jointIndex;
      const float value = command.jointVariable;

      // if ((index > configurations.size()) || (index < 0)) {
      //   break;
      // }

      // auto& configuration = configurations.at(index);

      switch (command.jointUnit) {
        case UnitType::kDeg: {
          dhcParameters->jointAngles.at(index) = value;

          scene->applyConfiguration(dhcParameters.get());
          return 0x06;
        }
        case UnitType::kPwm: {
          // const float angleRange = configuration.angleMaximum - configuration.angleMinimum;
          // const float scalar = (value - configuration.angleMinimum) / angleRange;

          // const float pwmRange = configuration.pwmMaximum - configuration.pwmMinimum;
          // const int result = scalar * pwmRange + configuration.pwmMinimum;

          // configuration.angleCurrent = value;

          // pwm.setPWM(configuration.i2cAddress, kPwmBaseFreq, value);
          return 0x06;
        }
      }
      break;
    }
  }

  return 0x15;
}
}  // namespace ikc