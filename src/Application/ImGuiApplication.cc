#include "Application/ImGuiApplication.h"

#include <imgui.h>

#include <deque>
#include <format>
#include <iostream>
#include <memory>
#include <queue>

#include "Animation/Animation.h"
#include "Event/Event.h"
#include "Event/EventQueue.h"
#include "Event/EventType.h"
#include "Event/PositionEvent.h"
#include "Manipulator/DhcParameters.h"
#include "Manipulator/GoalDescriptor/CartesianGoalDescriptor.h"
#include "Manipulator/ManipulatorModel.h"
#include "Manipulator/Solution.h"
#include "Manipulator/Solver/Solver.h"
#include "Manipulator/Validator/Validator.h"

using namespace std::literals::string_view_literals;

extern std::shared_ptr<ikc::ManipulatorModel> manipulatorModel;

namespace ikc {
void ImGuiApplication::drawUi() {
  // arm angle controller
  if (ImGui::Begin("Robot Arm Joint Controls")) {
    do {
      if (!ImGui::BeginTabBar("Goal::Position")) {
        break;
      }

      // 1. Cartesian Coordinates
      if (ImGui::BeginTabItem("Cartesian Coordinates")) {
        int changed{};

        changed =
            changed + ImGui::SliderFloat("Approach Angle", &manipulatorModel->cartesianGoalDescriptor.approachAngle,
                                         -360.f, 360.f, "%0.3f deg");

        changed = changed + ImGui::SliderFloat("Wrist Angle", &manipulatorModel->cartesianGoalDescriptor.wristAngle,
                                               -0.f, 180.f, "%0.3f deg");

        // 2. Goal X
        changed = changed + ImGui::SliderFloat("Goal X", &manipulatorModel->cartesianGoalDescriptor.goalX, -500.f,
                                               500.f, "%0.3f mm");

        // 3. Goal Y
        changed = changed + ImGui::SliderFloat("Goal Y", &manipulatorModel->cartesianGoalDescriptor.goalY, -500.f,
                                               500.f, "%0.3f mm");

        // 4. Goal Z
        changed = changed + ImGui::SliderFloat("Goal Z", &manipulatorModel->cartesianGoalDescriptor.goalZ, -500.f,
                                               500.f, "%0.3f mm");

        // recompute position
        changed = changed + ImGui::Button("Compute IK for Cartesian Position");

        if (changed) {
          ikc::CartesianGoalDescriptor desc;
          desc.goalX = manipulatorModel->cartesianGoalDescriptor.goalX;
          desc.goalY = manipulatorModel->cartesianGoalDescriptor.goalY;
          desc.goalZ = manipulatorModel->cartesianGoalDescriptor.goalZ - 104.4 - 37.f;

          desc.approachAngle = manipulatorModel->cartesianGoalDescriptor.approachAngle;
          desc.wristAngle = manipulatorModel->cartesianGoalDescriptor.wristAngle;

          ikc::utils::pushEvent(ikc::EventType::kGoalChanged, desc);
          ikc::utils::pushEvent(ikc::EventType::kRequestSolution);
          ikc::utils::pushEvent(ikc::EventType::kRequestValidation);
          ikc::utils::pushEvent(ikc::EventType::kReconfigure);
        }

        ImGui::EndTabItem();
      }

      // 2. Cylindrical Coordinates
      if (ImGui::BeginTabItem("Cylindrical Coordinates")) {
        int changed{};

        changed =
            changed + ImGui::SliderFloat("Approach Angle", &manipulatorModel->cylindricalGoalDescriptor.approachAngle,
                                         -360.f, 360.f, "%0.3f deg");

        changed = changed + ImGui::SliderFloat("Wrist Angle", &manipulatorModel->cylindricalGoalDescriptor.wristAngle,
                                               -0.f, 180.f, "%0.3f deg");

        // 2. Goal Angle
        changed = changed + ImGui::SliderFloat("Goal Angle", &manipulatorModel->cylindricalGoalDescriptor.goalAngle,
                                               -360.f, 360.f, "%0.3f deg");

        // 3. Goal Radius
        changed = changed + ImGui::SliderFloat("Goal Radius", &manipulatorModel->cylindricalGoalDescriptor.goalRadius,
                                               0.f, 500.f, "%0.3f mm");

        // 4. Goal Height
        changed = changed + ImGui::SliderFloat("Goal Height", &manipulatorModel->cylindricalGoalDescriptor.goalHeight,
                                               -500.f, 500.f, "%0.3f mm");

        // Recompute position
        changed = changed + ImGui::Button("Compute IK for Cylindrical Position");

        if (changed) {
          ikc::CartesianGoalDescriptor desc;
          desc.goalX = +std::cos(osg::DegreesToRadians(manipulatorModel->cylindricalGoalDescriptor.goalAngle)) *
                       manipulatorModel->cylindricalGoalDescriptor.goalRadius;
          desc.goalY = +std::sin(osg::DegreesToRadians(manipulatorModel->cylindricalGoalDescriptor.goalAngle)) *
                       manipulatorModel->cylindricalGoalDescriptor.goalRadius;

          desc.goalZ = manipulatorModel->cylindricalGoalDescriptor.goalHeight - 104.4 - 37.f;

          desc.approachAngle = manipulatorModel->cylindricalGoalDescriptor.approachAngle;
          desc.wristAngle = manipulatorModel->cylindricalGoalDescriptor.wristAngle;

          ikc::utils::pushEvent(ikc::EventType::kGoalChanged, desc);
          ikc::utils::pushEvent(ikc::EventType::kRequestSolution);
          ikc::utils::pushEvent(ikc::EventType::kRequestValidation);
          ikc::utils::pushEvent(ikc::EventType::kReconfigure);
        }

        ImGui::EndTabItem();
      }

      ImGui::EndTabBar();
    } while (false);

    // if (goalChanged) {
    //   manipulatorModel->solutions.clear();

    //   for (const auto& solver : manipulatorModel->solvers) {
    //     const auto& solution = manipulatorModel->solutions.emplace_back(new ikc::Solution);

    //     solver->run(manipulatorModel->goal, manipulatorModel->dhcParameters, *solution);

    //     solution->valid = true;
    //     for (const auto& validator : manipulatorModel->validators) {
    //       if (!validator->validate(manipulatorModel->dhcParameters, *solution)) {
    //         solution->valid = false;
    //       }
    //     }
    //   }

    //   if (!manipulatorModel->solutions.empty()) {
    //     activeSolutionIndex = std::clamp<int>(activeSolutionIndex, 0, std::ssize(manipulatorModel->solutions) - 1);
    //     if (auto& solution = manipulatorModel->solutions.at(activeSolutionIndex); solution->valid || true) {
    //       const auto& angles = solution->jointAngles;
    //       std::copy(angles.cbegin(), angles.cend(), manipulatorModel->dhcParameters.jointAngles.begin());

    //       manipulatorModel->wristCenter = solution->wristCenter;
    //     }
    //   }

    //   ikc::utils::pushEvent(EventType::kReconfigure);
    // }

    ImGui::Separator();

    const auto numValid = std::count_if(manipulatorModel->solutions.begin(), manipulatorModel->solutions.end(),
                                        [](auto&& lhs) { return lhs->valid; });

    const auto numSolutions = manipulatorModel->solutions.size();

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

      for (int i{}; i < manipulatorModel->solutions.size(); i++) {
        const auto& solution = manipulatorModel->solutions.at(i);
        const auto& solver = manipulatorModel->solvers.at(i);

        // 1. Solution name and radio button
        ImGui::TableNextRow();
        ImGui::TableNextColumn();

        const bool active = (i == manipulatorModel->activeSolutionIndex);

        if (ImGui::RadioButton(solver->name.data(), active)) {
          manipulatorModel->activeSolutionIndex = i;

          const auto& angles = solution->jointAngles;
          std::copy(angles.cbegin(), angles.cend(), manipulatorModel->dhcParameters.jointAngles.begin());

          manipulatorModel->wristCenter = solution->wristCenter;

          ikc::utils::pushEvent(EventType::kReconfigure);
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

          ImGui::SliderFloat(name.data(), &manipulatorModel->dhcParameters.jointAngles.at(index), tmin, tmax);
        }
        ImGui::PopID();

        // 2. Action
        ImGui::TableNextColumn();

        ImGui::PushID(index * 6 + 1);
        if (ImGui::Button("Write")) {
          ikc::PositionEvent event;
          event.jointIndex = index;
          event.angle_deg = manipulatorModel->dhcParameters.jointAngles.at(index);
          ikc::utils::pushEvent(ikc::EventType::kCommandPosition, event);
        }
        ImGui::PopID();
      }

      ImGui::EndTable();
    } while (false);

    ImGui::Separator();

    ImGui::Text("Commands: ");

    if (ImGui::Button("Run Solution to location")) {
      for (auto it = manipulatorModel->dhcParameters.jointAngles.rbegin();
           it != manipulatorModel->dhcParameters.jointAngles.rend(); it++) {
        const auto index = std::distance(it, manipulatorModel->dhcParameters.jointAngles.rend());

        ikc::PositionEvent event;
        event.jointIndex = index - 1;
        event.angle_deg = *it;
        ikc::utils::pushEvent(ikc::EventType::kCommandPosition, event);
      }
    }

    if (ImGui::Button("Run Solution to pickup")) {
      for (auto it = manipulatorModel->dhcParameters.jointAngles.rbegin();
           it != manipulatorModel->dhcParameters.jointAngles.rend(); it++) {
        const auto index = std::distance(it, manipulatorModel->dhcParameters.jointAngles.rend());

        ikc::PositionEvent event;
        event.jointIndex = index - 1;
        event.angle_deg = *it;
        ikc::utils::pushEvent(ikc::EventType::kCommandPosition, event);
      }

      ikc::PositionEvent event;
      event.jointIndex = 5;
      event.angle_deg = -10;
      ikc::utils::pushEvent(ikc::EventType::kCommandPosition, event);
    }

    if (ImGui::Button("Run Solution to drop off")) {
      for (auto it = manipulatorModel->dhcParameters.jointAngles.rbegin();
           it != manipulatorModel->dhcParameters.jointAngles.rend(); it++) {
        const auto index = std::distance(it, manipulatorModel->dhcParameters.jointAngles.rend());

        ikc::PositionEvent event;
        event.jointIndex = index - 1;
        event.angle_deg = *it;
        ikc::utils::pushEvent(ikc::EventType::kCommandPosition, event);
      }

      ikc::PositionEvent event;
      event.jointIndex = 5;
      event.angle_deg = -45;
      ikc::utils::pushEvent(ikc::EventType::kCommandPosition, event);
    }

    ImGui::Separator();

    if (ImGui::Button("Open Gripper (Motor 5)")) {
      ikc::PositionEvent event;
      event.jointIndex = 5;
      event.angle_deg = -45;
      ikc::utils::pushEvent(ikc::EventType::kCommandPosition, event);
    }

    if (ImGui::Button("Close Gripper (Motor 5)")) {
      ikc::PositionEvent event;
      event.jointIndex = 5;
      event.angle_deg = -10;
      ikc::utils::pushEvent(ikc::EventType::kCommandPosition, event);
    }
  }

  ImGui::End();

  buildKeyFrameEditor();
}

void ImGuiApplication::buildKeyFrameEditor() const noexcept {
  static std::deque<ikc::KeyFrame> keyFrameQueue;
  static ikc::KeyFrame begin, end;

  if (ImGui::Begin("KeyFrame Editor")) {
    if (ImGui::Button("Record Key 1")) {
      begin = manipulatorModel->keyframe();
    }

    if (ImGui::Button("Record Key 2")) {
      end = manipulatorModel->keyframe();
    }

    if (ImGui::Button("Animate")) {
      const auto keyframes = ikc::animate(begin, end);

      std::cout << keyframes.size() << std::endl;

      keyFrameQueue.clear();
      for (auto& key : keyframes) {
        keyFrameQueue.push_back(key);
      }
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

    //   for (auto& keyframe : keyFrameQueue) {
    //     ImGui::TableNextRow();
    //     ImGui::TableNextColumn();
    //     ImGui::TextUnformatted();

    //     ImGui::TableNextColumn();
    //     ImGui::TextUnformatted();

    //   }
    // }

    ImGui::Text("keyframes.size(): %i", keyFrameQueue.size());

    // remove one key frame from the queue and commit to the manipulator
    if (ImGui::Button("Commit Key")) {
      while (!keyFrameQueue.empty()) {
        manipulatorModel->keyframeQueue.push(keyFrameQueue.front());
        keyFrameQueue.pop_front();
      }
    }
  }

  ImGui::End();
}

}  // namespace ikc