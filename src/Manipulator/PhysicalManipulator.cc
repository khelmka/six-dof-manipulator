#include "Manipulator/PhysicalManipulator.h"

#include <chrono>
#include <iostream>
#include "serialib.h"

using namespace std::literals::chrono_literals;

namespace ikc {
PhysicalManipulator::PhysicalManipulator(const std::string& t_serialPort) noexcept : device(new serialib) {
  // attempt a connection to serial port
  if (auto res = device->openDevice(t_serialPort.c_str(), 9600); res != 1) {
    std::cerr << "Could not open device: " << t_serialPort << std::endl;
  } else {
    std::cout << "Successful connection to " << t_serialPort << std::endl;
  }
}

PhysicalManipulator::~PhysicalManipulator() noexcept {
  if (device->isDeviceOpen()) {
    device->closeDevice();
  }
}

int PhysicalManipulator::write(const Command& command) noexcept {
  if (!device->isDeviceOpen()) {
    return 0x15;
  }

  std::cerr << std::format("Writing {0:} bytes", sizeof(command)) << std::endl;
  device->writeBytes(&command, sizeof(command));

  // wait for a response from the Arduino, eg. Ack or Nack
  const auto timeout = 10000ms;

  char response{};
  if (auto res = device->readChar(&response, timeout.count()); res > 0) {
    switch (response) {
      case 0x06: {
        std::cout << "Received ACK from manipulator" << std::endl;
        return 0x06;
      }
      case 0x15: {
        std::cout << "Received NACK from manipulator" << std::endl;
        break;
      }
      default: {
        std::cout << "Received Unknown Response from manipulator" << std::endl;
        break;
      }
    }
  } else {
    std::cout << "Failed to receive response from manipulator" << std::endl;
  }

  return 0x15;
}
}  // namespace ikc