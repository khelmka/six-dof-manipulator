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

#include "Animation/KeyFrame.h"
#include "Application/ImGuiApplication.h"
#include "Application/ImGuiInitOperation.h"
#include "CoordinateAxis.h"
#include "Event/Event.h"
#include "Event/EventHandler/CommandAwakeEventHandler.h"
#include "Event/EventHandler/CommandHomeEventHandler.h"
#include "Event/EventHandler/CommandPositionEventHandler.h"
#include "Event/EventHandler/CommandResetEventHander.h"
#include "Event/EventHandler/CommandSleepEventHandler.h"
#include "Event/EventHandler/EventHandler.h"
#include "Event/EventHandler/KeyFrameEventHandler.h"
#include "Event/EventHandler/QueryPositionEventHandler.h"
#include "Event/EventHandler/ReconfigureEventHandler.h"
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

// Serial object
serialib serial;

std::unique_ptr<ikc::Manipulator> manipulator;

std::queue<ikc::Event> eventQueue;

int main(int argc, char** argv) {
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

  // attempt a connection to serial port
  if (auto res = serial.openDevice("COM3", 9600); res != 1) {
    std::cerr << "Could not open device: " << "COM3" << std::endl;
  } else {
    std::cout << "Successful connection to " << "COM3" << std::endl;
  }

  // Set up the event handlers
  std::unordered_map<ikc::EventType, std::unique_ptr<ikc::EventHandler>> eventHandlers;

  eventHandlers.emplace(ikc::EventType::kCommandAwake, new ikc::CommandAwakeEventHandler);
  eventHandlers.emplace(ikc::EventType::kCommandHome, new ikc::CommandHomeEventHandler);
  eventHandlers.emplace(ikc::EventType::kCommandPosition, new ikc::CommandPositionEventHandler);
  eventHandlers.emplace(ikc::EventType::kCommandReset, new ikc::CommandResetEventHandler);
  eventHandlers.emplace(ikc::EventType::kCommandSleep, new ikc::CommandSleepEventHandler);
  eventHandlers.emplace(ikc::EventType::kCommitKeyFrame, new ikc::KeyFrameEventHandler);
  eventHandlers.emplace(ikc::EventType::kQueryPosition, new ikc::QueryPositionEventHandler);
  eventHandlers.emplace(ikc::EventType::kReconfigure, new ikc::ReconfigureEventHandler);

  while (!viewer.done()) {
    // process pending keyframes (if any). may produce events
    if (!manipulator->keyframeQueue.empty()) {
      const auto now = std::chrono::steady_clock::now();

      auto& keyframe = manipulator->keyframeQueue.top();
      if (keyframe.timepoint > now) {
        break;
      }

      eventQueue.emplace(ikc::EventType::kCommitKeyFrame, keyframe.jointAngles);
      eventQueue.emplace(ikc::EventType::kReconfigure);

      manipulator->keyframeQueue.pop();
    }

    // process events (if any)
    while (!eventQueue.empty()) {
      const auto event = eventQueue.front();
      eventQueue.pop();

      if (auto it = eventHandlers.find(event.type); it != eventHandlers.end()) {
        [[maybe_unused]] const auto& [type, handler] = *it;
        handler->handleEvent(event);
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