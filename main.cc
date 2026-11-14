#include <imgui.h>
#include <imgui_impl_opengl3.h>
#include <imgui_impl_win32.h>
#include <windows.h>

#include <any>
#include <array>
#include <cmath>
#include <format>
#include <iostream>
#include <osg/AutoTransform>
#include <osg/Geode>
#include <osg/Group>
#include <osg/Light>
#include <osg/LightSource>
#include <osg/Material>
#include <osg/MatrixTransform>
#include <osg/Node>
#include <osg/ShapeDrawable>
#include <osg/Texture2D>
#include <osgDB/ReadFile>
#include <osgGA/TrackballManipulator>
#include <osgViewer/Viewer>
#include <osgViewer/api/Win32/GraphicsWindowWin32>
#include <osgViewer/config/SingleWindow>
#include <queue>
#include <thread>
#include <vector>

#include "Application/ImGuiApplication.h"
#include "Application/ImGuiInitOperation.h"
#include "CoordinateAxis.h"
#include "Event/Event.h"
#include "Event/EventType.h"
#include "Event/PositionEvent.h"
#include "Manipulator/Manipulator.h"
#include "Manipulator/Solution.h"
#include "Manipulator/Solver/Solver.h"
#include "Utilities.h"
#include "serialib.h"

using namespace std::literals::string_view_literals;
using namespace std::literals::string_literals;
using namespace std::literals::chrono_literals;

osg::Vec3 wristCenter;

// Serial object
serialib serial;

std::unique_ptr<ikc::Manipulator> manipulator;

std::queue<ikc::Event> eventQueue;

int main(int argc, char** argv) {
  // Connection to serial port
  char errorOpening = serial.openDevice("COM3", 9600);

  // If connection fails, return the error code otherwise, display a success message
  if (errorOpening != 1) {
    std::cout << "Could not open device: " << "COM3" << std::endl;
  } else {
    std::cout << "Successful connection to " << "COM3" << std::endl;
  }

  osgViewer::Viewer viewer;
  viewer.setRealizeOperation(new ikc::ImGuiInitOperation);
  viewer.addEventHandler(new ikc::ImGuiApplication);

  manipulator = std::make_unique<ikc::Manipulator>();

  viewer.setSceneData(manipulator->root);

  // Set up standard orbit camera controls
  viewer.setCameraManipulator(new osgGA::OrbitManipulator());
  viewer.getCamera()->setInitialBound(osg::BoundingSphere({0, 0, 0}, 1000.f));

  viewer.apply(new osgViewer::SingleWindow(100, 100, 1200, 800));

  osgViewer::ViewerBase::Windows windows;
  viewer.getWindows(windows, true);
  if (!windows.empty()) {
    windows.front()->setWindowName("Inverse Kinematics Controller");
  }

  viewer.setThreadingModel(osgViewer::Viewer::SingleThreaded);

  viewer.realize();

  while (!viewer.done()) {
    while (!eventQueue.empty()) {
      const auto event = eventQueue.front();
      eventQueue.pop();

      switch (event.type) {
        case ikc::EventType::kCommandPosition: {
          const auto contents = std::any_cast<ikc::PositionEvent>(event.contents);
          auto command = std::format("{},deg,{}", contents.jointIndex, contents.angle_deg);

          if ((contents.jointIndex < 0 || contents.jointIndex > 5)) {
            std::cout << "Ignoring command: " << command << std::endl;
            std::cout << " - reason: invalid joint index." << std::endl;
            break;
          }

          if (!serial.isDeviceOpen()) {
            std::cout << "Ignoring command: " << command << std::endl;
            std::cout << " - reason: no device connected." << std::endl;
            break;
          }

          std::cout << "Writing string: " << command << std::endl;
          serial.writeString(command.c_str());

          std::this_thread::sleep_for(1000ms);

          static std::array<char, 256> buffer;
          auto res = serial.readString(buffer.data(), '\n', 256, 1000);
          if (res > 0) {
            buffer.at(res) = 0;
            std::cout << buffer.data();
          }

          break;
        }
        case ikc::EventType::kQueryPosition: {
          if (!serial.isDeviceOpen()) {
            std::cerr << "Device is not connected!" << std::endl;
            break;
          }

          // 1. send a position request to the device: 'p' -> position
          if (auto res = serial.writeChar('p'); res != 1) {
            std::cerr << "Failed to send position request!" << std::endl;
            break;
          }
          

          break;
        }
        case ikc::EventType::kCommandReset: {
          if (!serial.isDeviceOpen()) {
            std::cerr << "Device is not connected!" << std::endl;
            break;
          }

          // 1. send a reset request to the device: 'r' -> reset
          if (auto res = serial.writeChar('r'); res != 1) {
            std::cerr << "Failed to send reset request!" << std::endl;
            break;
          }

          // 2. wait for response (wait for 1000 ms)
          char response{};
          if (auto res = serial.readChar(&response, 1000); res != 1) {
            std::cerr << "Failed to receive a response from the device!" << std::endl;
            break;
          }

          // 3. check the response (wants to receive ACK (0x06))
          if (response != 0x06) {
            std::cerr << "Failed to recieve positive acknowledgement" << std::endl;
          }

          break;
        }
        case ikc::EventType::kCommandSleep: {
          if (!serial.isDeviceOpen()) {
            std::cerr << "Device is not connected!" << std::endl;
            break;
          }

          // 1. send a sleep request to the device: 's' -> sleep
          if (auto res = serial.writeChar('s'); res != 1) {
            std::cerr << "Failed to send sleep request!" << std::endl;
            break;
          }

          // 2. wait for response (wait for 1000 ms)
          char response{};
          if (auto res = serial.readChar(&response, 1000); res != 1) {
            std::cerr << "Failed to receive a response from the device!" << std::endl;
            break;
          }

          // 3. check the response (wants to receive ACK (0x06))
          if (response != 0x06) {
            std::cerr << "Failed to recieve positive acknowledgement" << std::endl;
          }
          
          break;
        }
        case ikc::EventType::kCommandAwake: {
          if (!serial.isDeviceOpen()) {
            std::cerr << "Device is not connected!" << std::endl;
            break;
          }

          // 1. send a awake request to the device: 'a' -> awake
          if (auto res = serial.writeChar('a'); res != 1) {
            std::cerr << "Failed to send awake request!" << std::endl;
            break;
          }

          // 2. wait for response (wait for 1000 ms)
          char response{};
          if (auto res = serial.readChar(&response, 1000); res != 1) {
            std::cerr << "Failed to receive a response from the device!" << std::endl;
            break;
          }

          // 3. check the response (wants to receive ACK (0x06))
          if (response != 0x06) {
            std::cerr << "Failed to recieve positive acknowledgement" << std::endl;
          }
          
          break;
        }
        case ikc::EventType::kReconfigure: {
          manipulator->reconfigure();
          break;
        }
      }
    }

    if (serial.isDeviceOpen()) {
      while (serial.available()) {
        char c{};
        int res = serial.readChar(&c);
        if (res > 0) {
          std::cout << c << std::endl;
        }
      }
    }

    viewer.frame();
  }

  if (serial.isDeviceOpen()) {
    serial.closeDevice();
  }

  return EXIT_SUCCESS;
}