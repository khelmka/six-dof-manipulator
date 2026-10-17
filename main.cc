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
#include "Data.h"
#include "OsgImGuiHandler.h"
#include "Solvers.h"
#include "Utilities.h"
#include "serialib.h"

using namespace std::literals::string_view_literals;
using namespace std::literals::string_literals;
using namespace std::literals::chrono_literals;

osg::Vec3 goalPosition(300, 50, -130);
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

class ImGuiDemo : public OsgImGuiHandler {
 protected:
  void drawUi() override {
    static float approachAngle;

    // arm angle controller
    if (ImGui::Begin("Robot Arm Joint Controls")) {
      // 1. Solution
      int changed{};

      // 1. Approach Angle (degrees)
      changed = changed + ImGui::SliderFloat("Approach Angle", &approachAngle, -360.f, 360.f, "%0.3f deg");

      // 2. Goal Angle
      static float goalAngle{0.f};
      changed = changed + ImGui::SliderFloat("Goal Angle", &goalAngle, -360.f, 360.f, "%0.3f deg");

      // 3. Goal Radius
      static float goalRadius{200.f};
      changed = changed + ImGui::SliderFloat("Goal Radius", &goalRadius, 0.f, 300.f, "%0.3f mm");

      // 4. Goal Height
      static float goalHeight{-130.f};
      changed = changed + ImGui::SliderFloat("Goal Height", &goalHeight, -300.f, 300.f, "%0.3f mm");

      changed = changed + ImGui::Button("Compute IK");

      static int activeSolutionIndex;
      static std::vector<std::pair<std::string, std::array<float, 6>>> solutions;
      if (changed) {
        goalPosition[0] = +std::cos(osg::DegreesToRadians(goalAngle)) * goalRadius;
        goalPosition[1] = +std::sin(osg::DegreesToRadians(goalAngle)) * goalRadius;

        goalPosition[2] = goalHeight;

        solutions.clear();
        activeSolutionIndex = 0;

        std::array<float, 6> angles;
        if (ikc::inverse_kinematics_elbow_up(goalPosition, wristCenter, angles, approachAngle)) {
          solutions.emplace_back("ikc::inverse_kinematics_elbow_up"s, angles);
        }

        if (ikc::inverse_kinematics_elbow_down(goalPosition, wristCenter, angles, approachAngle)) {
          solutions.emplace_back("ikc::inverse_kinematics_elbow_down"s, angles);
        }

        if (!solutions.empty()) {
          const auto& angles = solutions.front().second;
          std::copy(angles.cbegin(), angles.cend(), ikc::data::jointAngles.begin());
        }
      }

      const ImVec2 kTableSize(ImGui::GetContentRegionAvail().x, 100.f);
      const int kTableFlags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY;
      if (ImGui::BeginTable("Solution Table", 1, kTableFlags, kTableSize)) {
        ImGui::TableSetupScrollFreeze(0, 1);

        ImGui::TableSetupColumn("Solution");
        ImGui::TableHeadersRow();

        for (int i{}; i < solutions.size(); i++) {
          const auto& solution = solutions.at(i);

          ImGui::TableNextRow();
          ImGui::TableNextColumn();

          const bool active = (i == activeSolutionIndex);

          if (ImGui::RadioButton(solution.first.data(), active)) {
            activeSolutionIndex = i;

            // copy the data
            const auto& angles = solution.second;
            std::copy(angles.cbegin(), angles.cend(), ikc::data::jointAngles.begin());
          }
        }

        ImGui::EndTable();
      }
      
      ImGui::Separator();

      // 2. Individual Controls
      if (ImGui::SliderFloat("Joint 1 (Motor 0)", &ikc::data::jointAngles[0], -90.f, 90.f)) {
      }

      ImGui::SameLine();

      if (ImGui::Button("Write 0")) {
        auto command = std::format("0,deg,{}", ikc::data::jointAngles[0]);
        if (serial.isDeviceOpen()) {
          serial.writeString(command.c_str());
        }
      }

      if (ImGui::SliderFloat("Joint 2 (Motor 1)", &ikc::data::jointAngles[1], 0.f, 180.f)) {
      }

      ImGui::SameLine();

      if (ImGui::Button("Write 1")) {
        auto command = std::format("1,deg,{}", ikc::data::jointAngles[1]);
        if (serial.isDeviceOpen()) {
          serial.writeString(command.c_str());
        }
      }

      if (ImGui::SliderFloat("Joint 3 (Motor 2)", &ikc::data::jointAngles[2], -90.f, 90.f)) {
      }
      ImGui::SameLine();

      if (ImGui::Button("Write 2")) {
        auto command = std::format("2,deg,{}", ikc::data::jointAngles[2]);
        if (serial.isDeviceOpen()) {
          serial.writeString(command.c_str());
        }
      }

      if (ImGui::SliderFloat("Joint 4 (Motor 3)", &ikc::data::jointAngles[3], 0.f, -180.f)) {
      }
      ImGui::SameLine();

      if (ImGui::Button("Write 3")) {
        auto command = std::format("3,deg,{}", ikc::data::jointAngles[3]);
        if (serial.isDeviceOpen()) {
          serial.writeString(command.c_str());
        }
      }

      if (ImGui::SliderFloat("Joint 5 (Motor 4)", &ikc::data::jointAngles[4], 0, 180.f)) {
      }
      ImGui::SameLine();

      if (ImGui::Button("Write 4")) {
        auto command = std::format("4,deg,{}", ikc::data::jointAngles[4]);
        if (serial.isDeviceOpen()) {
          serial.writeString(command.c_str());
        }
      }

      if (ImGui::SliderFloat("Gripper (Motor 5)", &ikc::data::jointAngles[5], -45.f, 20.f)) {
      }
      ImGui::SameLine();

      if (ImGui::Button("Write 5")) {
        auto command = std::format("5,deg,{}", ikc::data::jointAngles[4]);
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

#include "ManipulatorState.h"

int main(int argc, char** argv) {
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

    osg::Matrix matrix = ikc::utils::computeCumulativeHomogenousMatrix(i);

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
    sphereDrawable->setColor(osg::Vec4(1.f, 1.f, 0.f, 0.5f));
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
    sphereDrawable->setColor(osg::Vec4(0.f, 0.25f, 1.f, 0.5f));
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
        osg::Matrix matrix = ikc::utils::computeCumulativeHomogenousMatrix(i);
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
      mat.makeTranslate(goalPosition);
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