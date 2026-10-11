#include <imgui.h>
#include <imgui_impl_opengl3.h>
#include <imgui_impl_win32.h>
#include <windows.h>

#include <iostream>
#include <osg/AutoTransform>
#include <osg/Geode>
#include <osg/Group>
#include <osg/Light>
#include <osg/LightSource>
#include <osg/Material>
#include <osg/MatrixTransform>
#include <osg/ShapeDrawable>
#include <osg/Texture2D>
#include <osgGA/TrackballManipulator>
#include <osgViewer/Viewer>
#include <osgViewer/api/Win32/GraphicsWindowWin32>
// #include <backends/imgui_impl_osg.h> // Or standard OSG-ImGui integration event handler

#include <array>
#include <cmath>
#include <vector>

// Helper to create an RGB coordinate axis node (X=Red, Y=Green, Z=Blue)
osg::Node* createAxisNode(float size = 0.5f) {
  osg::Geode* geode = new osg::Geode();
  osg::Geometry* geom = new osg::Geometry();

  osg::Vec3Array* vertices = new osg::Vec3Array();
  vertices->push_back(osg::Vec3(0.0f, 0.0f, 0.0f));
  vertices->push_back(osg::Vec3(size, 0.0f, 0.0f));  // X
  vertices->push_back(osg::Vec3(0.0f, 0.0f, 0.0f));
  vertices->push_back(osg::Vec3(0.0f, size, 0.0f));  // Y
  vertices->push_back(osg::Vec3(0.0f, 0.0f, 0.0f));
  vertices->push_back(osg::Vec3(0.0f, 0.0f, size));  // Z
  geom->setVertexArray(vertices);

  osg::Vec4Array* colors = new osg::Vec4Array();
  colors->push_back(osg::Vec4(1.0f, 0.0f, 0.0f, 1.0f));
  colors->push_back(osg::Vec4(1.0f, 0.0f, 0.0f, 1.0f));
  colors->push_back(osg::Vec4(0.0f, 1.0f, 0.0f, 1.0f));
  colors->push_back(osg::Vec4(0.0f, 1.0f, 0.0f, 1.0f));
  colors->push_back(osg::Vec4(0.0f, 0.0f, 1.0f, 1.0f));
  colors->push_back(osg::Vec4(0.0f, 0.0f, 1.0f, 1.0f));
  geom->setColorArray(colors, osg::Array::BIND_PER_VERTEX);

  geom->addPrimitiveSet(new osg::DrawArrays(osg::PrimitiveSet::LINES, 0, 6));
  geode->addDrawable(geom);

  // Disable lighting for clear axes colors
  auto state = geode->getOrCreateStateSet();
  state->setMode(GL_LIGHTING, osg::StateAttribute::OFF);

  // Disable depth testing so it renders over other objects
  state->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
  // Ensure it renders after the main scene by placing it in a higher render bin
  state->setRenderBinDetails(10, "RenderBin");

  return geode;
}

osg::Node* createScreenScaleAxisNode(float baseSize = 0.4f) {
  osg::AutoTransform* autoTransform = new osg::AutoTransform();

  // Keep orientation fixed relative to the joint, or use ROTATE_TO_SCREEN if it should always face the camera
  autoTransform->setAutoRotateMode(osg::AutoTransform::NO_ROTATION);

  // Enable automatic scaling based on distance to the camera
  autoTransform->setAutoScaleToScreen(true);

  // Add your existing axis geometry as a child of the auto-transform
  autoTransform->addChild(createAxisNode(64.f));

  return autoTransform;
}

// Helper to create a visual link geometry (cylinder)
osg::Node* createLinkGeometry(float radius, float length) {
  osg::Geode* geode = new osg::Geode();
  osg::Cylinder* cylinder = new osg::Cylinder(osg::Vec3(0.0f, 0.0f, length / 2.0f), radius, length);
  // Rotate cylinder to align with Z-axis
  cylinder->setRotation(osg::Quat(osg::inDegrees(90.0f), osg::Vec3(1.0f, 0.0f, 0.0f)));
  osg::ShapeDrawable* sd = new osg::ShapeDrawable(cylinder);
  sd->setColor(osg::Vec4(0.8f, 0.8f, 0.85f, 1.0f));
  geode->addDrawable(sd);
  return geode;
}

class RobotArmApp {
 public:
  std::array<float, 5> jointAngles = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  std::vector<osg::ref_ptr<osg::MatrixTransform>> jointTransforms;

  osg::ref_ptr<osg::Node> buildScene() {
    osg::ref_ptr<osg::Group> root = new osg::Group();

    // 1. Plane at (0,0,0) - Ground Grid / Floor
    osg::Geode* floorGeode = new osg::Geode();
    osg::Box* floorBox = new osg::Box(osg::Vec3(0.0f, 0.0f, -0.05f), 10.0f, 10.0f, 0.1f);
    osg::ShapeDrawable* floorSD = new osg::ShapeDrawable(floorBox);
    floorSD->setColor(osg::Vec4(0.3f, 0.3f, 0.35f, 1.0f));
    floorGeode->addDrawable(floorSD);
    root->addChild(floorGeode);

    // 2. Base Coordinate Axis
    root->addChild(createAxisNode(1.0f));

    // 3. 5-DOF Robot Arm Hierarchy Construction
    // Link lengths
    const float lengths[] = {1.5f, 1.2f, 1.0f, 0.8f, 0.5f};
    const float radii = 0.1f;

    osg::Group* currentParent = root.get();

    for (int i = 0; i < 5; ++i) {
      osg::MatrixTransform* transform = new osg::MatrixTransform();
      jointTransforms.push_back(transform);
      currentParent->addChild(transform);

      // Add axis at the joint origin
      transform->addChild(createAxisNode(0.4f));

      // Add link geometry (except maybe for the last joint if it's just an end effector)
      if (i < 4) {
        transform->addChild(createLinkGeometry(radii, lengths[i]));
      }

      // Create a dummy group offset to the end of the link for the next joint parent hierarchy
      osg::MatrixTransform* nextJointOffset = new osg::MatrixTransform();
      if (i == 0) {
        nextJointOffset->setMatrix(osg::Matrix::translate(0.0f, 0.0f, lengths[i]));
      } else {
        nextJointOffset->setMatrix(osg::Matrix::translate(0.0f, lengths[i], 0.0f));
      }
      transform->addChild(nextJointOffset);
      currentParent = nextJointOffset;
    }

    return root.get();
  }

  void updateTransforms() {
    // Apply pure rotation based on joint angles (in degrees)
    // Joint 0: Base rotation around Z
    jointTransforms[0]->setMatrix(osg::Matrix::rotate(osg::inDegrees(jointAngles[0]), osg::Vec3(0, 0, 1)));
    // Joint 1: Shoulder rotation around Y
    jointTransforms[1]->setMatrix(osg::Matrix::rotate(osg::inDegrees(jointAngles[1]), osg::Vec3(0, 1, 0)));
    // Joint 2: Elbow rotation around Y
    jointTransforms[2]->setMatrix(osg::Matrix::rotate(osg::inDegrees(jointAngles[2]), osg::Vec3(0, 1, 0)));
    // Joint 3: Wrist Pitch around Y
    jointTransforms[3]->setMatrix(osg::Matrix::rotate(osg::inDegrees(jointAngles[3]), osg::Vec3(0, 1, 0)));
    // Joint 4: Wrist Roll around Z
    jointTransforms[4]->setMatrix(osg::Matrix::rotate(osg::inDegrees(jointAngles[4]), osg::Vec3(0, 0, 1)));
  }
};

class ImGuiEventAdapterHandler : public osgGA::GUIEventHandler {
 public:
  bool handle(const osgGA::GUIEventAdapter& ea, osgGA::GUIActionAdapter& aa) override {
    ImGuiIO& io = ImGui::GetIO();
    switch (ea.getEventType()) {
      case osgGA::GUIEventAdapter::MOVE:
      case osgGA::GUIEventAdapter::DRAG:
        io.AddMousePosEvent(ea.getX(), ea.getWindowHeight() - ea.getY());
        break;
      case osgGA::GUIEventAdapter::PUSH:
        io.AddMouseButtonEvent(ea.getButton() - 1, true);
        break;
      case osgGA::GUIEventAdapter::RELEASE:
        io.AddMouseButtonEvent(ea.getButton() - 1, false);
        break;
      case osgGA::GUIEventAdapter::SCROLL:
        io.AddMouseWheelEvent(0.0f, ea.getScrollingMotion() == osgGA::GUIEventAdapter::SCROLL_UP ? 1.0f : -1.0f);
        break;
      default:
        break;
    }
    // Return false so OSG camera manipulator still receives events unless ImGui wants them
    return false;
  }
};

struct ImGuiDrawCallback : public osg::Camera::DrawCallback {
  RobotArmApp* robotApp;

  mutable bool initialized = false;
  ImGuiDrawCallback(RobotArmApp* app) : robotApp(app) {}

  void operator()(osg::RenderInfo& renderInfo) const override {
    if (!initialized) {
      // Now the OSG OpenGL context is fully active and current on this thread
      IMGUI_CHECKVERSION();
      ImGui::CreateContext();
      ImGuiIO& io = ImGui::GetIO();
      io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;

      // Initialize backends
      osgViewer::GraphicsWindow* gw =
          dynamic_cast<osgViewer::GraphicsWindow*>(renderInfo.getState()->getGraphicsContext());
      if (gw) {
        osgViewer::GraphicsWindowWin32* gwwin = dynamic_cast<osgViewer::GraphicsWindowWin32*>(gw);
        if (gwwin) {
          ImGui_ImplWin32_InitForOpenGL(gwwin->getHWND());
        }
      }
      ImGui_ImplOpenGL3_Init("#version 330 core");
      initialized = true;
    }

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplWin32_NewFrame();
    ImGui::NewFrame();

    // Draw your Robot Controls UI Window
    ImGui::Begin("Robot Arm Joint Controls");
    ImGui::SliderFloat("Joint 1 (Base)", &robotApp->jointAngles[0], -180.0f, 180.0f);
    ImGui::SliderFloat("Joint 2 (Shoulder)", &robotApp->jointAngles[1], -90.0f, 90.0f);
    ImGui::SliderFloat("Joint 3 (Elbow)", &robotApp->jointAngles[2], -120.0f, 120.0f);
    ImGui::SliderFloat("Joint 4 (Wrist Pitch)", &robotApp->jointAngles[3], -90.0f, 90.0f);
    ImGui::SliderFloat("Joint 5 (Wrist Roll)", &robotApp->jointAngles[4], -180.0f, 180.0f);
    ImGui::End();

    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
  }
};

int main(int argc, char** argv) {
  // SET UP THE THINGS
  osgViewer::Viewer viewer;
  RobotArmApp robotApp;

  osg::ref_ptr<osg::Node> sceneNode = robotApp.buildScene();
  sceneNode->setInitialBound(osg::BoundingSphere({0.f, 0.f, 0.f}, 10.f));
  viewer.setSceneData(sceneNode.get());

  // Set up standard trackball camera controls
  // viewer.setCameraManipulator(new osgGA::TrackballManipulator());

  osg::ref_ptr<osgGA::TrackballManipulator> trackball = new osgGA::TrackballManipulator();
  trackball->setCenter(osg::Vec3(0.0f, 0.0f, 0.0f));

  viewer.setCameraManipulator(trackball.get());

  viewer.setUpViewInWindow(0, 100, 800, 800); // ensure it's windowed

  // viewer.

  // Attach callback to the viewer's camera
  viewer.getCamera()->setPostDrawCallback(new ImGuiDrawCallback(&robotApp));

  // osg::ref_ptr<osg::Texture2D> rttTexture = new osg::Texture2D();
  // rttTexture->setTextureWidth(1024);
  // rttTexture->setTextureHeight(768);
  // rttTexture->setInternalFormat(GL_RGBA8);
  // rttTexture->setFilter(osg::Texture2D::MIN_FILTER, osg::Texture2D::LINEAR);
  // rttTexture->setFilter(osg::Texture2D::MAG_FILTER, osg::Texture2D::LINEAR);

  // osg::ref_ptr<osg::Camera> rttCamera = new osg::Camera();
  // rttCamera->setClearColor(osg::Vec4(0.15f, 0.15f, 0.2f, 1.0f));
  // rttCamera->setClearMask(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  // rttCamera->setRenderTargetImplementation(osg::Camera::FRAME_BUFFER_OBJECT);
  // rttCamera->setRenderOrder(osg::Camera::PRE_RENDER);
  // rttCamera->setViewport(0, 0, 1024, 768);
  // rttCamera->attach(osg::Camera::COLOR_BUFFER, rttTexture.get());

  // Add your robot arm scene as a child of the RTT camera
  // rttCamera->addChild(sceneNode);

  // Add default lighting
  // osg::LightSource* lightSource = new osg::LightSource();
  // lightSource->getLight()->setPosition(osg::Vec4(5.0f, -5.0f, 10.0f, 1.0f));
  // lightSource->getLight()->setDiffuse(osg::Vec4(1.0f, 1.0f, 1.0f, 1.0f));
  // scene.get()->asGroup()->addChild(lightSource);

  viewer.setThreadingModel(osgViewer::Viewer::SingleThreaded);
  viewer.setSceneData(sceneNode);
  // viewer.setSceneData(rttCamera.get());
  viewer.addEventHandler(new ImGuiEventAdapterHandler());

  viewer.realize();

  // Inside main, after viewer.realize():
  osgViewer::Viewer::Windows windows;
  // viewer.getWindows(windows);
  // if (!windows.empty()) {
  //   osgViewer::GraphicsWindowWin32* gw = dynamic_cast<osgViewer::GraphicsWindowWin32*>(windows[0]);
  //   if (gw) {
  //     HWND hwnd = gw->getHWND();

  //     IMGUI_CHECKVERSION();
  //     ImGui::CreateContext();
  //     ImGuiIO& io = ImGui::GetIO();
  //     io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;

  //     ImGui_ImplWin32_InitForOpenGL(hwnd);
  //     ImGui_ImplOpenGL3_Init("#version 330 core");
  //   }
  // }

  // std::cout << rttTexture->getTextureObject(0) << std::endl;

  while (!viewer.done()) {
    robotApp.updateTransforms();
    viewer.frame();
  }

  return EXIT_SUCCESS;
}