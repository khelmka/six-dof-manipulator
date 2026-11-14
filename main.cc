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
#include "Manipulator/Solution.h"
#include "Manipulator/Solver/ElbowDownBehindSolver.h"
#include "Manipulator/Solver/ElbowDownFrontSolver.h"
#include "Manipulator/Solver/ElbowUpBehindSolver.h"
#include "Manipulator/Solver/ElbowUpFrontSolver.h"
#include "Manipulator/Solver/Solver.h"
#include "Manipulator/Validator/AngleValidator.h"
#include "Manipulator/Validator/ReachValidator.h"
#include "Manipulator/Validator/Validator.h"
#include "Manipulator/Manipulator.h"
#include "ManipulatorState.h"
#include "Utilities.h"
#include "serialib.h"

using namespace std::literals::string_view_literals;
using namespace std::literals::string_literals;
using namespace std::literals::chrono_literals;


osg::Vec3 wristCenter;

// Serial object
serialib serial;

ikc::Goal goal;
ikc::DhcParameters dhcParameters;

// there are 4 solvers
std::vector<std::unique_ptr<ikc::Solver>> solvers;

std::vector<std::unique_ptr<ikc::Validator>> validators;

// and up to four solutions
std::vector<std::unique_ptr<ikc::Solution>> solutions;

std::queue<ikc::Event> eventQueue;

std::unique_ptr<ikc::Manipulator> manipulator;

int main(int argc, char** argv) {
  // solvers: 4 total
  solvers.emplace_back(new ikc::ElbowUpFrontSolver);
  solvers.emplace_back(new ikc::ElbowDownFrontSolver);
  solvers.emplace_back(new ikc::ElbowUpBehindSolver);
  solvers.emplace_back(new ikc::ElbowDownBehindSolver);

  // validator: 2 total
  validators.emplace_back(new ikc::AngleValidator);
  validators.emplace_back(new ikc::ReachValidator);

  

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
        case ikc::EventType::kPosition: {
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

    // update matrices
    for (int i = 0; i < 5; ++i) {
      // update the coordinate axes transforms
      {
        osg::Matrix matrix = ikc::utils::computeCumulativeHomogenousMatrix(dhcParameters, i);
        matrix.transpose(matrix);
        manipulator->state->jointTransforms.at(i)->setMatrix(matrix);
      }

      // osg::Matrix mat = osg::Matrix::identity();
      // mat.makeTranslate(osg::Vec3(100, 100, 100));

      // goalTransform->setMatrix(mat);
    }

    // update goal position (sphere)
    {
      osg::Matrix mat = osg::Matrix::identity();
      mat.makeTranslate(goal.position);
      manipulator->goalTransform->setMatrix(mat);
    }

    // update wrist center (sphere)
    {
      osg::Matrix mat = osg::Matrix::identity();
      mat.makeTranslate(wristCenter);
      manipulator->wristCenterTransform->setMatrix(mat);
    }

    viewer.frame();
  }

  if (serial.isDeviceOpen()) {
    serial.closeDevice();
  }

  return EXIT_SUCCESS;
}