#pragma once

#include <imgui_impl_opengl3.h>

#include <iostream>
#include <osgViewer/api/Win32/GraphicsWindowWin32>

namespace ikc {
class ImGuiInitOperation : public osg::Operation {
 public:
  ImGuiInitOperation() : osg::Operation("ImGuiInitOperation", false) {}

  void operator()(osg::Object* object) override {
    osg::GraphicsContext* roadmapContext = dynamic_cast<osg::GraphicsContext*>(object);
    if (!roadmapContext) return;

    if (!ImGui_ImplOpenGL3_Init()) {
      std::cout << "ImGui_ImplOpenGL3_Init() failed" << std::endl;
    }
  }
};
}  // namespace ikc