#include <imgui.h>
#include <imgui_impl_opengl3.h>
#include <imgui_impl_win32.h>
#include <windows.h>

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
#include <thread>
#include <vector>

#include "CoordinateAxis.h"
#include "Manipulator/Solution.h"
#include "Manipulator/Solver/Solver.h"
#include "Manipulator/Validator/Validator.h"
#include "OsgImGuiHandler.h"
#include "Utilities.h"
#include "serialib.h"

using namespace std::literals::string_view_literals;
using namespace std::literals::string_literals;
using namespace std::literals::chrono_literals;

osg::ref_ptr<osg::MatrixTransform> goalTransform;

osg::Vec3 wristCenter;
osg::ref_ptr<osg::MatrixTransform> wristCenterTransform;

class ImGuiInitOperation : public osg::Operation {
 public:
  ImGuiInitOperation() : osg::Operation("ImGuiInitOperation", false) {}

  void operator()(osg::Object* object) override {
    osg::GraphicsContext* context = dynamic_cast<osg::GraphicsContext*>(object);
    if (!context) return;

    if (!ImGui_ImplOpenGL3_Init()) {
      std::cout << "ImGui_ImplOpenGL3_Init() failed\n";
    }
  }
};

// Serial object
serialib serial;

ikc::Goal goal;
ikc::DhcParameters dhcParameters;

// there are 4 solvers
std::vector<std::unique_ptr<ikc::Solver>> solvers;

std::vector<std::unique_ptr<ikc::Validator>> validators;

// and up to four solutions
std::vector<std::unique_ptr<ikc::Solution>> solutions;

enum class EventType {
  kReconfigure,
};

// std::queue<EventType> queue;

class ImGuiDemo : public OsgImGuiHandler {
 protected:
  void drawUi() override {
    // arm angle controller
    if (ImGui::Begin("Robot Arm Joint Controls")) {
      // 1. Solution
      int goalChanged{};

      // 1. Approach Angle (degrees)
      goalChanged = goalChanged + ImGui::SliderFloat("Approach Angle", &goal.approachAngle, -360.f, 360.f, "%0.3f deg");

      goalChanged = goalChanged + ImGui::SliderFloat("Wrist Angle", &goal.wristAngle, -0.f, 180.f, "%0.3f deg");

      do {
        if (!ImGui::BeginTabBar("Goal::Position")) {
          break;
        }

        if (ImGui::BeginTabItem("Cylindrical Coordinates")) {
          int changed{};

          static float goalAngle{0.f};
          static float goalRadius{150.f};
          static float goalHeight{+50.f};

          // 2. Goal Angle
          changed = changed + ImGui::SliderFloat("Goal Angle", &goalAngle, -360.f, 360.f, "%0.3f deg");

          // 3. Goal Radius
          changed = changed + ImGui::SliderFloat("Goal Radius", &goalRadius, 0.f, 500.f, "%0.3f mm");

          // 4. Goal Height
          changed = changed + ImGui::SliderFloat("Goal Height", &goalHeight, -500.f, 500.f, "%0.3f mm");

          if (changed) {
            goal.position[0] = +std::cos(osg::DegreesToRadians(goalAngle)) * goalRadius;
            goal.position[1] = +std::sin(osg::DegreesToRadians(goalAngle)) * goalRadius;
            goal.position[2] = goalHeight - 104.4 - 37.f;
            goalChanged++;
          }

          ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("Cartesian Coordinates")) {
          int changed{};

          static float goalX{150.f};
          static float goalY{0.f};
          static float goalZ{+50.f};

          // 2. Goal X
          changed = changed + ImGui::SliderFloat("Goal X", &goalX, -500.f, 500.f, "%0.3f mm");

          // 3. Goal Y
          changed = changed + ImGui::SliderFloat("Goal Y", &goalY, -500.f, 500.f, "%0.3f mm");

          // 4. Goal Z
          changed = changed + ImGui::SliderFloat("Goal Z", &goalZ, -500.f, 500.f, "%0.3f mm");

          if (changed) {
            goal.position[0] = goalX;
            goal.position[1] = goalY;
            goal.position[2] = goalZ - 104.4 - 37.f;
            goalChanged++;
          }

          ImGui::EndTabItem();
        }

        ImGui::EndTabBar();
      } while (false);

      goalChanged = goalChanged + ImGui::Button("Compute IK");

      static int activeSolutionIndex;

      if (goalChanged) {
        solutions.clear();

        for (const auto& solver : solvers) {
          const auto& solution = solutions.emplace_back(new ikc::Solution);

          solver->run(goal, dhcParameters, *solution);

          solution->valid = true;
          for (const auto& validator : validators) {
            if (!validator->validate(dhcParameters, *solution)) {
              solution->valid = false;
            }
          }
        }

        if (!solutions.empty()) {
          activeSolutionIndex = std::clamp<int>(activeSolutionIndex, 0, std::ssize(solutions) - 1);
          if (auto& solution = solutions.at(activeSolutionIndex); solution->valid || true) {
            const auto& angles = solution->jointAngles;
            std::copy(angles.cbegin(), angles.cend(), dhcParameters.jointAngles.begin());

            wristCenter = solution->wristCenter;
          }
        }
      }

      ImGui::Separator();

      const auto numValid = std::count_if(solutions.begin(), solutions.end(), [](auto&& lhs) { return lhs->valid; });

      const auto numSolutions = solutions.size();

      std::array<char, 64> buffer;
      const auto res =
          std::format_to_n(buffer.data(), std::ssize(buffer) - 1, "Valid Solutions: {0:}/{1:}", numValid, numSolutions);
      *res.out = 0;

      ImGui::TextUnformatted(buffer.data(), res.out);

      const ImVec2 kTableSize(ImGui::GetContentRegionAvail().x, ImGui::GetFrameHeightWithSpacing() * 5.f);
      const int kTableFlags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY;
      if (ImGui::BeginTable("Solution Table", 2, kTableFlags, kTableSize)) {
        ImGui::TableSetupScrollFreeze(0, 1);

        ImGui::TableSetupColumn("Solution");
        ImGui::TableSetupColumn("Valid");
        ImGui::TableHeadersRow();

        for (int i{}; i < solutions.size(); i++) {
          const auto& solution = solutions.at(i);
          const auto& solver = solvers.at(i);

          // 1. Solution name and radio button
          ImGui::TableNextRow();
          ImGui::TableNextColumn();

          const bool active = (i == activeSolutionIndex);

          if (ImGui::RadioButton(solver->name.data(), active)) {
            activeSolutionIndex = i;

            const auto& angles = solution->jointAngles;
            std::copy(angles.cbegin(), angles.cend(), dhcParameters.jointAngles.begin());

            wristCenter = solution->wristCenter;
          }

          // 2. Valid solution?
          ImGui::TableNextColumn();

          const auto label = solution->valid ? "TRUE"sv : "FALSE"sv;

          ImGui::TextUnformatted(label.begin(), label.end());
        }

        ImGui::EndTable();
      }

      ImGui::Separator();

      ImGui::Text("Selected Solution Configuration:");

      // 2. Individual Controls
      for (int i{}; i < 5; i++) {
      }

      if (ImGui::SliderFloat("Theta 1", &dhcParameters.jointAngles[0], -90.f, 90.f)) {
      }

      ImGui::SameLine();

      if (ImGui::Button("Write 0")) {
        auto command = std::format("0,deg,{}", dhcParameters.jointAngles[0]);
        if (serial.isDeviceOpen()) {
          serial.writeString(command.c_str());
        }
      }

      if (ImGui::SliderFloat("Theta 2", &dhcParameters.jointAngles[1], 0.f, 180.f)) {
      }

      ImGui::SameLine();

      if (ImGui::Button("Write 1")) {
        auto command = std::format("1,deg,{}", dhcParameters.jointAngles[1]);
        if (serial.isDeviceOpen()) {
          serial.writeString(command.c_str());
        }
      }

      if (ImGui::SliderFloat("Theta 3", &dhcParameters.jointAngles[2], -90.f, 90.f)) {
      }
      ImGui::SameLine();

      if (ImGui::Button("Write 2")) {
        auto command = std::format("2,deg,{}", dhcParameters.jointAngles[2]);
        if (serial.isDeviceOpen()) {
          serial.writeString(command.c_str());
        }
      }

      if (ImGui::SliderFloat("Theta 4", &dhcParameters.jointAngles[3], 0.f, +180.f)) {
      }
      ImGui::SameLine();

      if (ImGui::Button("Write 3")) {
        auto command = std::format("3,deg,{}", dhcParameters.jointAngles[3]);
        if (serial.isDeviceOpen()) {
          serial.writeString(command.c_str());
        }
      }

      if (ImGui::SliderFloat("Theta 5", &dhcParameters.jointAngles[4], 0, 180.f)) {
      }
      ImGui::SameLine();

      if (ImGui::Button("Write 4")) {
        auto command = std::format("4,deg,{}", dhcParameters.jointAngles[4]);
        if (serial.isDeviceOpen()) {
          serial.writeString(command.c_str());
        }
      }

      if (ImGui::SliderFloat("Theta 6", &dhcParameters.jointAngles[5], -45.f, 20.f)) {
      }
      ImGui::SameLine();

      if (ImGui::Button("Write 5")) {
        auto command = std::format("5,deg,{}", dhcParameters.jointAngles[4]);
        if (serial.isDeviceOpen()) {
          serial.writeString(command.c_str());
        }
      }

      // ImGui::Separator();

      // if (ImGui::Button("Run Solution to location")) {
      //   for (auto it = ikc::data::jointAngles.rbegin(); it != ikc::data::jointAngles.rend(); it++) {
      //     const auto index = std::distance(it, ikc::data::jointAngles.rend());

      //     auto command = std::format("{},deg,{}", index - 1, *it);
      //     if (serial.isDeviceOpen()) {
      //       std::cout << "Writing string: " << command << std::endl;
      //       serial.writeString(command.c_str());
      //       std::this_thread::sleep_for(500ms);
      //       static std::array<char, 256> buffer;
      //       auto res = serial.readString(buffer.data(), '\n', 256, 1000);
      //       if (res > 0) {
      //         buffer.at(res) = 0;
      //         std::cout << buffer.data();
      //       }
      //     }
      //   }
      // }

      // if (ImGui::Button("Run Solution to pickup")) {
      //   for (auto it = ikc::data::jointAngles.rbegin(); it != ikc::data::jointAngles.rend(); it++) {
      //     const auto index = std::distance(it, ikc::data::jointAngles.rend());

      //     auto command = std::format("{},deg,{}", index - 1, *it);
      //     if (serial.isDeviceOpen()) {
      //       std::cout << "Writing string: " << command << std::endl;
      //       serial.writeString(command.c_str());
      //       std::this_thread::sleep_for(500ms);
      //       static std::array<char, 256> buffer;
      //       auto res = serial.readString(buffer.data(), '\n', 256, 1000);
      //       if (res > 0) {
      //         buffer.at(res) = 0;
      //         std::cout << buffer.data();
      //       }
      //     }
      //   }

      //   auto command = std::format("{},deg,{}", 5, -10);
      //   if (serial.isDeviceOpen()) {
      //     std::cout << "Writing string: " << command << std::endl;
      //     serial.writeString(command.c_str());
      //     std::this_thread::sleep_for(500ms);
      //     static std::array<char, 256> buffer;
      //     auto res = serial.readString(buffer.data(), '\n', 256, 1000);
      //     if (res > 0) {
      //       buffer.at(res) = 0;
      //       std::cout << buffer.data();
      //     }
      //   }
      // }

      // if (ImGui::Button("Run Solution to drop off")) {
      //   for (auto it = ikc::data::jointAngles.rbegin(); it != ikc::data::jointAngles.rend(); it++) {
      //     const auto index = std::distance(it, ikc::data::jointAngles.rend());

      //     auto command = std::format("{},deg,{}", index - 1, *it);
      //     if (serial.isDeviceOpen()) {
      //       std::cout << "Writing string: " << command << std::endl;
      //       serial.writeString(command.c_str());
      //       std::this_thread::sleep_for(500ms);
      //       static std::array<char, 256> buffer;
      //       auto res = serial.readString(buffer.data(), '\n', 256, 1000);
      //       if (res > 0) {
      //         buffer.at(res) = 0;
      //         std::cout << buffer.data();
      //       }
      //     }
      //   }

      //   auto command = std::format("{},deg,{}", 5, -45);
      //   if (serial.isDeviceOpen()) {
      //     std::cout << "Writing string: " << command << std::endl;
      //     serial.writeString(command.c_str());
      //     std::this_thread::sleep_for(500ms);
      //     static std::array<char, 256> buffer;
      //     auto res = serial.readString(buffer.data(), '\n', 256, 1000);
      //     if (res > 0) {
      //       buffer.at(res) = 0;
      //       std::cout << buffer.data();
      //     }
      //   }
      // }

      // ImGui::Separator();

      // if (ImGui::Button("Open Gripper (Motor 5)")) {
      //   auto command = std::format("5,deg,-45");
      //   if (serial.isDeviceOpen()) {
      //     serial.writeString(command.c_str());
      //   }
      // }

      // if (ImGui::Button("Close Gripper (Motor 5)")) {
      //   auto command = std::format("5,deg,-10");
      //   if (serial.isDeviceOpen()) {
      //     serial.writeString(command.c_str());
      //   }
      // }
    }

    ImGui::End();
  }
};

#include "Manipulator/Solver/ElbowDownBehindSolver.h"
#include "Manipulator/Solver/ElbowDownFrontSolver.h"
#include "Manipulator/Solver/ElbowUpBehindSolver.h"
#include "Manipulator/Solver/ElbowUpFrontSolver.h"
#include "Manipulator/Validator/AngleValidator.h"
#include "Manipulator/Validator/ReachValidator.h"
#include "ManipulatorState.h"

int main(int argc, char** argv) {
  // solvers: 4 total
  solvers.emplace_back(new ikc::ElbowUpFrontSolver);
  solvers.emplace_back(new ikc::ElbowDownFrontSolver);
  solvers.emplace_back(new ikc::ElbowUpBehindSolver);
  solvers.emplace_back(new ikc::ElbowDownBehindSolver);

  // validator: 2 total
  validators.emplace_back(new ikc::AngleValidator);
  validators.emplace_back(new ikc::ReachValidator);

  auto manipulatorState(std::make_unique<ikc::ManipulatorState>());

  // Connection to serial port
  char errorOpening = serial.openDevice("COM3", 9600);

  // If connection fails, return the error code otherwise, display a success message
  if (errorOpening != 1) {
    std::cout << "Could not open device: " << "COM3" << std::endl;
  } else {
    std::cout << "Successful connection to " << "COM3" << std::endl;
    ;
  }

  osgViewer::Viewer viewer;
  viewer.setRealizeOperation(new ImGuiInitOperation);
  viewer.addEventHandler(new ImGuiDemo);

  // root group
  osg::ref_ptr<osg::Group> root = new osg::Group();

  // make transforms
  osg::ref_ptr<osg::Group> transformGroup = new osg::Group();

  // base transform and motor
  transformGroup->addChild(ikc::createScreenScaleAxisNode(64.4f));
  transformGroup->addChild(ikc::createAxisLabel(std::format("X{0:}", 0), osg::Vec4(1.0f, 0.0f, 0.0f, 1.0f),
                                                osg::Vec3(64.f, 0.0f, 0.0f)));  // Red X
  transformGroup->addChild(ikc::createAxisLabel(std::format("Y{0:}", 0), osg::Vec4(0.0f, 1.0f, 0.0f, 1.0f),
                                                osg::Vec3(0.0f, 64.f, 0.0f)));  // Green Y
  transformGroup->addChild(ikc::createAxisLabel(std::format("Z{0:}", 0), osg::Vec4(0.0f, 0.0f, 1.0f, 1.0f),
                                                osg::Vec3(0.0f, 0.0f, 64.f)));  // Blue Z

  osg::ref_ptr<osg::Node> node1 = osgDB::readNodeFile("assets/1.obj");
  transformGroup->addChild(node1);

  // coordinate axes
  for (int i = 0; i < 5; ++i) {
    osg::ref_ptr transform(new osg::MatrixTransform());
    manipulatorState->jointTransforms.at(i) = transform;

    osg::Matrix matrix = ikc::utils::computeCumulativeHomogenousMatrix(dhcParameters, i);

    matrix.transpose(matrix);
    transform->setMatrix(matrix);

    // std::cout << matrix(0, 0) << ',' << matrix(0, 1) << ',' << matrix(0, 2) << ',' << matrix(0, 3) << std::endl;
    // std::cout << matrix(1, 0) << ',' << matrix(1, 1) << ',' << matrix(1, 2) << ',' << matrix(1, 3) << std::endl;
    // std::cout << matrix(2, 0) << ',' << matrix(2, 1) << ',' << matrix(2, 2) << ',' << matrix(2, 3) << std::endl;
    // std::cout << matrix(3, 0) << ',' << matrix(3, 1) << ',' << matrix(3, 2) << ',' << matrix(3, 3) << std::endl;
    // std::cout << std::endl;

    // Add axis at the joint origin
    transform->addChild(ikc::createScreenScaleAxisNode(64.4f));

    // Add RGB axis labels positioned slightly past the tip of each axis line
    transform->addChild(ikc::createAxisLabel(std::format("X{0:}", i + 1), osg::Vec4(1.0f, 0.0f, 0.0f, 1.0f),
                                             osg::Vec3(64.f, 0.0f, 0.0f)));  // Red X
    transform->addChild(ikc::createAxisLabel(std::format("Y{0:}", i + 1), osg::Vec4(0.0f, 1.0f, 0.0f, 1.0f),
                                             osg::Vec3(0.0f, 64.f, 0.0f)));  // Green Y
    transform->addChild(ikc::createAxisLabel(std::format("Z{0:}", i + 1), osg::Vec4(0.0f, 0.0f, 1.0f, 1.0f),
                                             osg::Vec3(0.0f, 0.0f, 64.f)));  // Blue Z

    osg::ref_ptr<osg::Node> model = osgDB::readNodeFile(std::format("assets/{0:}.obj", i + 2));
    transform->addChild(model);

    transformGroup->addChild(transform.get());
  }

  // goalTransform = new osg::MatrixTransform;
  {
    goalTransform = new osg::MatrixTransform;

    osg::Geode* sphereGeode = new osg::Geode;
    osg::Sphere* sphere = new osg::Sphere(osg::Vec3(), 5.f);
    osg::ShapeDrawable* sphereDrawable = new osg::ShapeDrawable(sphere);
    sphereDrawable->setColor(osg::Vec4(1.f, 1.f, 0.f, 1.0f));
    sphereGeode->addDrawable(sphereDrawable);

    // Disable lighting for clear axes colors
    auto state = sphereGeode->getOrCreateStateSet();
    state->setMode(GL_LIGHTING, osg::StateAttribute::OFF);

    // Disable depth testing so it renders over other objects
    state->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    // Ensure it renders after the main scene by placing it in a higher render bin
    state->setRenderBinDetails(10, "RenderBin");

    goalTransform->addChild(sphereGeode);

    root->addChild(goalTransform);
  }

  // wrist center
  {
    wristCenterTransform = new osg::MatrixTransform;

    osg::Geode* sphereGeode = new osg::Geode;
    osg::Sphere* sphere = new osg::Sphere(osg::Vec3(), 5.f);
    osg::ShapeDrawable* sphereDrawable = new osg::ShapeDrawable(sphere);
    sphereDrawable->setColor(osg::Vec4(1.f, 0.f, 1.0f, 1.0f));
    sphereGeode->addDrawable(sphereDrawable);

    // Disable lighting for clear axes colors
    auto state = sphereGeode->getOrCreateStateSet();
    state->setMode(GL_LIGHTING, osg::StateAttribute::OFF);

    // Disable depth testing so it renders over other objects
    state->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    // Ensure it renders after the main scene by placing it in a higher render bin
    state->setRenderBinDetails(10, "RenderBin");

    wristCenterTransform->addChild(sphereGeode);

    root->addChild(wristCenterTransform);
  }

  // goalTransform->addChild(boxGeode);

  // root->addChild(goalTransform);

  root->addChild(transformGroup);

  // floor box
  osg::Geode* floorGeode = new osg::Geode();
  osg::Box* floorBox = new osg::Box(osg::Vec3(0.0f, 0.0f, -37.f / 2.f - 104.40f), 140.f, 215.0f, 37.0f);
  // osg::Cylinder* floorBox = new osg::Cylinder(osg::Vec3(0.f, 0.f, -0.5f - 104.40f), 100.f, 1.f);
  osg::ShapeDrawable* floorSD = new osg::ShapeDrawable(floorBox);
  floorSD->setColor(osg::Vec4(0.3f, 0.3f, 0.35f, 1.0f));
  floorGeode->addDrawable(floorSD);
  root->addChild(floorGeode);

  viewer.setSceneData(root.get());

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
    if (serial.isDeviceOpen()) {
      while (serial.available()) {
        char c;
        if (serial.readChar(&c, 1000)) {
          std::cout << c;
        }
      }
    }

    // update matrices
    for (int i = 0; i < 5; ++i) {
      // update the coordinate axes transforms
      {
        osg::Matrix matrix = ikc::utils::computeCumulativeHomogenousMatrix(dhcParameters, i);
        matrix.transpose(matrix);
        manipulatorState->jointTransforms.at(i)->setMatrix(matrix);
      }

      // osg::Matrix mat = osg::Matrix::identity();
      // mat.makeTranslate(osg::Vec3(100, 100, 100));

      // goalTransform->setMatrix(mat);
    }

    // update goal position (sphere)
    {
      osg::Matrix mat = osg::Matrix::identity();
      mat.makeTranslate(goal.position);
      goalTransform->setMatrix(mat);
    }

    // update wrist center (sphere)
    {
      osg::Matrix mat = osg::Matrix::identity();
      mat.makeTranslate(wristCenter);
      wristCenterTransform->setMatrix(mat);
    }

    viewer.frame();
  }

  if (serial.isDeviceOpen()) {
    serial.closeDevice();
  }

  return EXIT_SUCCESS;
}