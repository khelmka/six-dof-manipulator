#include <imgui.h>
#include <imgui_impl_opengl3.h>
#include <imgui_impl_win32.h>
#include <windows.h>

#include <any>
#include <array>
#include <cmath>
#include <format>
#include <iostream>
#include <mutex>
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

// Sockpp: sockets for TCP server
#include <sockpp/tcp_connector.h>
#include <sockpp/version.h>

// Argh! A minimalist argument handler.
#include <argh.h>

// include after winsock2.h
#include <windows.h>

#include "Animation/KeyFrame.h"
#include "Application/ImGuiApplication.h"
#include "Application/ImGuiInitOperation.h"
#include "CoordinateAxis.h"
#include "Event/Event.h"
#include "Event/EventHandler/CentroidEventHandler.h"
#include "Event/EventHandler/CommandAwakeEventHandler.h"
#include "Event/EventHandler/CommandHomeEventHandler.h"
#include "Event/EventHandler/CommandPositionEventHandler.h"
#include "Event/EventHandler/CommandResetEventHander.h"
#include "Event/EventHandler/CommandSleepEventHandler.h"
#include "Event/EventHandler/EventHandler.h"
#include "Event/EventHandler/GoalChangedEventHandler.h"
#include "Event/EventHandler/KeyFrameEventHandler.h"
#include "Event/EventHandler/QueryPositionEventHandler.h"
#include "Event/EventHandler/ReconfigureEventHandler.h"
#include "Event/EventHandler/SolutionRequestEventHandler.h"
#include "Event/EventHandler/ValidationRequestEventHandler.h"
#include "Event/EventQueue.h"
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

std::mutex mutex_centroidQueue;
std::queue<std::pair<double, double>> centroidQueue;

int main(int argc, char** argv) {
  argh::parser cmdl(argc, argv, 1);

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

  // Image Client
  std::jthread tcpImageClientThread;
  if (cmdl["--port"]) {
    tcpImageClientThread = std::jthread([](std::stop_token stop_token) {
      std::cout << "Sample IPv4 TCP echo client for 'sockpp' " << sockpp::SOCKPP_VERSION << '\n' << std::endl;

      std::string host = "127.0.0.1";
      in_port_t port = 8888;

      sockpp::initialize();
      sockpp::tcp_connector conn;

      // 1. Attempt to connect with a 5sec timeout.
      {
        auto res = conn.connect(host, port, 5s);
        while (!res) {
          std::cerr << "Error connecting to server at: '" << host << "':\n\t" << res.error_message() << std::endl;
          res = conn.connect(host, port, 5s);
        }
      }

      std::cout << "Created a connection from " << conn.address() << std::endl;

      // 2. Set a timeout for the responses
      if (auto res = conn.read_timeout(5s); !res) {
        std::cerr << "Error setting timeout on TCP stream: " << res.error_message() << std::endl;
      }

      // 3. send a request for the centroid every 500ms
      const std::chrono::steady_clock::duration timeout = 500ms;

      std::chrono::steady_clock::time_point now, last;
      now = last = std::chrono::steady_clock::now();

      // 4. main tcp client loop
      while (!stop_token.stop_requested()) {
        now = std::chrono::steady_clock::now();

        // send a request for the centroid
        if (now - last > timeout) {
          last = now;

          const char c{'!'};
          if (auto res = conn.write(&c, sizeof(c)); res.is_error()) {
            std::cerr << "Error writing to TCP stream: " << res.error_message() << std::endl;
          } else {
            std::cout << "sent position request to image server" << std::endl;
          }

          // get the response and send to main queue (if valid)
          std::pair<double, double> centroid;  // [x, y]
          if (auto res = conn.read(&centroid, sizeof(centroid)); res.is_error()) {
            std::cerr << "Error reading from TCP stream: " << res.error_message() << std::endl;
          } else {
            centroidQueue.emplace(centroid);
          }
        }
      }

      std::cerr << "Thread exited" << std::endl;
    });
  }

  // Set up the event handlers
  std::unordered_map<ikc::EventType, std::unique_ptr<ikc::EventHandler>> eventHandlers;

  eventHandlers.emplace(ikc::EventType::kCommitCentroid, new ikc::CentroidEventHandler);
  eventHandlers.emplace(ikc::EventType::kCommandAwake, new ikc::CommandAwakeEventHandler);
  eventHandlers.emplace(ikc::EventType::kCommandHome, new ikc::CommandHomeEventHandler);
  eventHandlers.emplace(ikc::EventType::kCommandPosition, new ikc::CommandPositionEventHandler);
  eventHandlers.emplace(ikc::EventType::kCommandReset, new ikc::CommandResetEventHandler);
  eventHandlers.emplace(ikc::EventType::kCommandSleep, new ikc::CommandSleepEventHandler);
  eventHandlers.emplace(ikc::EventType::kCommitKeyFrame, new ikc::KeyFrameEventHandler);
  eventHandlers.emplace(ikc::EventType::kQueryPosition, new ikc::QueryPositionEventHandler);
  eventHandlers.emplace(ikc::EventType::kReconfigure, new ikc::ReconfigureEventHandler);
  eventHandlers.emplace(ikc::EventType::kGoalChanged, new ikc::GoalChangedEventHandler);
  eventHandlers.emplace(ikc::EventType::kRequestSolution, new ikc::SolutionRequestEventHandler);
  eventHandlers.emplace(ikc::EventType::kRequestValidation, new ikc::ValidationRequestEventHandler);

  ikc::utils::pushEvent(ikc::EventType::kReconfigure);

  while (!viewer.done()) {
    // process pending keyframes (if any). may produce events
    if (!manipulator->keyframeQueue.empty()) {
      const auto now = std::chrono::steady_clock::now();

      auto& keyframe = manipulator->keyframeQueue.top();
      if (keyframe.timepoint > now) {
        break;
      }

      ikc::utils::pushEvent(ikc::EventType::kCommitKeyFrame, keyframe.jointAngles);
      ikc::utils::pushEvent(ikc::EventType::kReconfigure);

      manipulator->keyframeQueue.pop();
    }

    // process pending centroids from image server (if any). may produce events
    do {
      std::lock_guard<std::mutex> lock(mutex_centroidQueue);
      if (centroidQueue.empty()) {
        break;
      }

      const auto& [x, y] = centroidQueue.front();
      centroidQueue.pop();

      if (std::isnan(x) || std::isnan(y)) {
        std::cout << "Received invalid coordinates. Ignoring." << std::endl;
      } else {
        std::cout << std::format("Received ({0:0.3f}, {1:0.3f})", x, y) << std::endl;
      }
    } while (false);

    // process events (if any)
    try {
      std::scoped_lock<std::mutex> lock(ikc::eventQueueMutex);

      if (!ikc::eventQueue.empty()) {
        const auto event = ikc::eventQueue.front();
        ikc::eventQueue.pop();

        if (auto it = eventHandlers.find(event.type); it != eventHandlers.end()) {
          [[maybe_unused]] const auto& [type, handler] = *it;
          handler->handleEvent(event);
        }
      }

      std::this_thread::yield();
    } catch (std::system_error e) {
      std::cerr << e.what() << std::endl;
    }

    if (serial.isDeviceOpen()) {
      while (serial.available()) {
        char c{};
        int res = serial.readChar(&c);
        if (res > 0) {
          std::cout << c;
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