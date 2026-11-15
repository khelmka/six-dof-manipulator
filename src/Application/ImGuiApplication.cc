#include "Application/ImGuiApplication.h"

#include <imgui.h>

#include <format>
#include <iostream>
#include <memory>
#include <queue>

#include "Animation/Animator.h"
#include "Event/Event.h"
#include "Event/EventType.h"
#include "Event/PositionEvent.h"
#include "Manipulator/DhcParameters.h"
#include "Manipulator/GoalDescriptor.h"
#include "Manipulator/Manipulator.h"
#include "Manipulator/Solution.h"
#include "Manipulator/Solver/Solver.h"
#include "Manipulator/Validator/Validator.h"

using namespace std::literals::string_view_literals;

extern std::unique_ptr<ikc::Manipulator> manipulator;
extern std::queue<ikc::Event> eventQueue;

namespace ikc {
void ImGuiApplication::drawUi() {
  // arm angle controller
  if (ImGui::Begin("Robot Arm Joint Controls")) {
    // 1. Solution
    int goalChanged{};

    // 1. Approach Angle (degrees)
    goalChanged = goalChanged +
                  ImGui::SliderFloat("Approach Angle", &manipulator->goal.approachAngle, -360.f, 360.f, "%0.3f deg");

    goalChanged =
        goalChanged + ImGui::SliderFloat("Wrist Angle", &manipulator->goal.wristAngle, -0.f, 180.f, "%0.3f deg");

    do {
      if (!ImGui::BeginTabBar("Goal::Position")) {
        break;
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

        // recompute position
        changed = changed + ImGui::Button("Compute IK for Cartesian Position");

        if (changed) {
          manipulator->goal.position[0] = goalX;
          manipulator->goal.position[1] = goalY;
          manipulator->goal.position[2] = goalZ - 104.4 - 37.f;
          goalChanged++;
        }

        ImGui::EndTabItem();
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

        // Recompute position
        changed = changed + ImGui::Button("Compute IK for Cylindrical Position");

        if (changed) {
          manipulator->goal.position[0] = +std::cos(osg::DegreesToRadians(goalAngle)) * goalRadius;
          manipulator->goal.position[1] = +std::sin(osg::DegreesToRadians(goalAngle)) * goalRadius;
          manipulator->goal.position[2] = goalHeight - 104.4 - 37.f;
          goalChanged++;
        }

        ImGui::EndTabItem();
      }

      ImGui::EndTabBar();
    } while (false);

    static int activeSolutionIndex;

    if (goalChanged) {
      manipulator->solutions.clear();

      for (const auto& solver : manipulator->solvers) {
        const auto& solution = manipulator->solutions.emplace_back(new ikc::Solution);

        solver->run(manipulator->goal, manipulator->dhcParameters, *solution);

        solution->valid = true;
        for (const auto& validator : manipulator->validators) {
          if (!validator->validate(manipulator->dhcParameters, *solution)) {
            solution->valid = false;
          }
        }
      }

      if (!manipulator->solutions.empty()) {
        activeSolutionIndex = std::clamp<int>(activeSolutionIndex, 0, std::ssize(manipulator->solutions) - 1);
        if (auto& solution = manipulator->solutions.at(activeSolutionIndex); solution->valid || true) {
          const auto& angles = solution->jointAngles;
          std::copy(angles.cbegin(), angles.cend(), manipulator->dhcParameters.jointAngles.begin());

          manipulator->wristCenter = solution->wristCenter;
        }
      }

      eventQueue.emplace(EventType::kReconfigure);
    }

    ImGui::Separator();

    const auto numValid = std::count_if(manipulator->solutions.begin(), manipulator->solutions.end(),
                                        [](auto&& lhs) { return lhs->valid; });

    const auto numSolutions = manipulator->solutions.size();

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

      for (int i{}; i < manipulator->solutions.size(); i++) {
        const auto& solution = manipulator->solutions.at(i);
        const auto& solver = manipulator->solvers.at(i);

        // 1. Solution name and radio button
        ImGui::TableNextRow();
        ImGui::TableNextColumn();

        const bool active = (i == activeSolutionIndex);

        if (ImGui::RadioButton(solver->name.data(), active)) {
          activeSolutionIndex = i;

          const auto& angles = solution->jointAngles;
          std::copy(angles.cbegin(), angles.cend(), manipulator->dhcParameters.jointAngles.begin());

          manipulator->wristCenter = solution->wristCenter;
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
    do {
      const ImVec2 kTableSize(ImGui::GetContentRegionAvail().x, ImGui::GetFrameHeightWithSpacing() * 7.f);
      const int kTableFlags =
          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp;
      if (!ImGui::BeginTable("Current Solution Table", 2, kTableFlags, kTableSize)) {
        break;
      }

      ImGui::TableSetupScrollFreeze(0, 1);

      ImGui::TableSetupColumn("Joint Variable");
      ImGui::TableSetupColumn("Action");
      ImGui::TableHeadersRow();

      for (const auto& [name, index] : {
               std::make_pair("Theta 1"sv, 0),
               std::make_pair("Theta 2"sv, 1),
               std::make_pair("Theta 3"sv, 2),
               std::make_pair("Theta 4"sv, 3),
               std::make_pair("Theta 5"sv, 4),
               std::make_pair("Theta 6"sv, 5),
           }) {
        ImGui::TableNextRow();

        // 1. Value
        ImGui::TableNextColumn();
        ImGui::PushID(index * 6 + 0);
        {
          const auto& [tmin, tmax] = ikc::DhcParameters::jointAngleLimits.at(index);

          ImGui::SliderFloat(name.data(), &manipulator->dhcParameters.jointAngles.at(index), tmin, tmax);
        }
        ImGui::PopID();

        // 2. Action
        ImGui::TableNextColumn();

        ImGui::PushID(index * 6 + 1);
        if (ImGui::Button("Write")) {
          ikc::PositionEvent event;
          event.jointIndex = index;
          event.angle_deg = manipulator->dhcParameters.jointAngles.at(index);
          eventQueue.emplace(ikc::EventType::kCommandPosition, event);
        }
        ImGui::PopID();
      }

      ImGui::EndTable();
    } while (false);

    ImGui::Separator();

    ImGui::Text("Commands: ");

    if (ImGui::Button("Run Solution to location")) {
      for (auto it = manipulator->dhcParameters.jointAngles.rbegin();
           it != manipulator->dhcParameters.jointAngles.rend(); it++) {
        const auto index = std::distance(it, manipulator->dhcParameters.jointAngles.rend());

        ikc::PositionEvent event;
        event.jointIndex = index - 1;
        event.angle_deg = *it;
        eventQueue.emplace(ikc::EventType::kCommandPosition, event);
      }
    }

    if (ImGui::Button("Run Solution to pickup")) {
      for (auto it = manipulator->dhcParameters.jointAngles.rbegin();
           it != manipulator->dhcParameters.jointAngles.rend(); it++) {
        const auto index = std::distance(it, manipulator->dhcParameters.jointAngles.rend());

        ikc::PositionEvent event;
        event.jointIndex = index - 1;
        event.angle_deg = *it;
        eventQueue.emplace(ikc::EventType::kCommandPosition, event);
      }

      ikc::PositionEvent event;
      event.jointIndex = 5;
      event.angle_deg = -10;
      eventQueue.emplace(ikc::EventType::kCommandPosition, event);
    }

    if (ImGui::Button("Run Solution to drop off")) {
      for (auto it = manipulator->dhcParameters.jointAngles.rbegin();
           it != manipulator->dhcParameters.jointAngles.rend(); it++) {
        const auto index = std::distance(it, manipulator->dhcParameters.jointAngles.rend());

        ikc::PositionEvent event;
        event.jointIndex = index - 1;
        event.angle_deg = *it;
        eventQueue.emplace(ikc::EventType::kCommandPosition, event);
      }

      ikc::PositionEvent event;
      event.jointIndex = 5;
      event.angle_deg = -45;
      eventQueue.emplace(ikc::EventType::kCommandPosition, event);
    }

    ImGui::Separator();

    if (ImGui::Button("Open Gripper (Motor 5)")) {
      ikc::PositionEvent event;
      event.jointIndex = 5;
      event.angle_deg = -45;
      eventQueue.emplace(ikc::EventType::kCommandPosition, event);
    }

    if (ImGui::Button("Close Gripper (Motor 5)")) {
      ikc::PositionEvent event;
      event.jointIndex = 5;
      event.angle_deg = -10;
      eventQueue.emplace(ikc::EventType::kCommandPosition, event);
    }
  }

  ImGui::End();

  buildKeyFrameEditor();
}
#include <deque>
namespace detail {
std::deque<ikc::KeyFrame> keyframes;

ikc::KeyFrame key1, key2;
}  // namespace detail

void ImGuiApplication::buildKeyFrameEditor() const noexcept {
  if (ImGui::Begin("KeyFrame Editor")) {
    if (ImGui::Button("Record Key 1")) {
      // copy these guys
      auto& host = manipulator->dhcParameters.jointAngles;
      std::copy(host.begin(), host.end(), detail::key1.solution.jointAngles.begin());
    }

    if (ImGui::Button("Record Key 2")) {
      // copy these guys
      auto& host = manipulator->dhcParameters.jointAngles;
      std::copy(host.begin(), host.end(), detail::key2.solution.jointAngles.begin());
    }

    if (ImGui::Button("Animate")) {
      // run the animator
      ikc::Animator animator;
      auto keyframes = animator.run(detail::key1, detail::key2);

      std::cout << keyframes.size() << std::endl;
    }

    // const ImVec2 kTableSize(ImGui::GetContentRegionAvail().x, ImGui::GetFrameHeightWithSpacing() * 7.f);
    // const int kTableFlags =
    //     ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY |
    //     ImGuiTableFlags_SizingStretchProp;
    // if (ImGui::BeginTable("KeyFrame Table", 2, kTableFlags, kTableSize)) {
    //   ImGui::TableSetupScrollFreeze(0, 1);

    //   ImGui::TableSetupColumn("Timestamp");
    //   ImGui::TableSetupColumn("KeyFrame");
    //   ImGui::TableHeadersRow();

    //   for (auto& keyframe : detail::keyframes) {
    //     ImGui::TableNextRow();
    //     ImGui::TableNextColumn();
    //     ImGui::TextUnformatted();

    //     ImGui::TableNextColumn();
    //     ImGui::TextUnformatted();

    //   }
    // }

    ImGui::Text("keyframes.size(): %i", detail::keyframes.size());

    // remove one key frame from the queue and commit to the manipulator
    if (ImGui::Button("Commit Key")) {
      // manipulator->keyframeQueue.push();
    }
  }

  ImGui::End();
}

}  // namespace ikc