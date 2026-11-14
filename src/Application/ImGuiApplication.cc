#include "Application/ImGuiApplication.h"

#include <imgui.h>

#include <memory>
#include <queue>
#include <format>

#include "Event/Event.h"
#include "Event/EventType.h"
#include "Event/PositionEvent.h"
#include "Manipulator/DhcParameters.h"
#include "Manipulator/Goal.h"
#include "Manipulator/Solution.h"
#include "Manipulator/Solver/Solver.h"
#include "Manipulator/Validator/Validator.h"

using namespace std::literals::string_view_literals;

extern ikc::Goal goal;
extern ikc::DhcParameters dhcParameters;

extern osg::Vec3 wristCenter;

extern std::vector<std::unique_ptr<ikc::Solver>> solvers;
extern std::vector<std::unique_ptr<ikc::Validator>> validators;
extern std::vector<std::unique_ptr<ikc::Solution>> solutions;

extern std::queue<ikc::Event> eventQueue;

namespace ikc {
void ImGuiApplication::drawUi() {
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
          goal.position[0] = goalX;
          goal.position[1] = goalY;
          goal.position[2] = goalZ - 104.4 - 37.f;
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
          goal.position[0] = +std::cos(osg::DegreesToRadians(goalAngle)) * goalRadius;
          goal.position[1] = +std::sin(osg::DegreesToRadians(goalAngle)) * goalRadius;
          goal.position[2] = goalHeight - 104.4 - 37.f;
          goalChanged++;
        }

        ImGui::EndTabItem();
      }

      ImGui::EndTabBar();
    } while (false);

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

          ImGui::SliderFloat(name.data(), &dhcParameters.jointAngles.at(index), tmin, tmax);
        }
        ImGui::PopID();

        // 2. Action
        ImGui::TableNextColumn();

        ImGui::PushID(index * 6 + 1);
        if (ImGui::Button("Write")) {
          ikc::PositionEvent event;
          event.jointIndex = index;
          event.angle_deg = dhcParameters.jointAngles.at(index);
          eventQueue.emplace(ikc::EventType::kPosition, event);
        }
        ImGui::PopID();
      }

      ImGui::EndTable();
    } while (false);

    ImGui::Separator();

    ImGui::Text("Commands: ");

    if (ImGui::Button("Run Solution to location")) {
      for (auto it = dhcParameters.jointAngles.rbegin(); it != dhcParameters.jointAngles.rend(); it++) {
        const auto index = std::distance(it, dhcParameters.jointAngles.rend());

        ikc::PositionEvent event;
        event.jointIndex = index - 1;
        event.angle_deg = *it;
        eventQueue.emplace(ikc::EventType::kPosition, event);
      }
    }

    if (ImGui::Button("Run Solution to pickup")) {
      for (auto it = dhcParameters.jointAngles.rbegin(); it != dhcParameters.jointAngles.rend(); it++) {
        const auto index = std::distance(it, dhcParameters.jointAngles.rend());

        ikc::PositionEvent event;
        event.jointIndex = index - 1;
        event.angle_deg = *it;
        eventQueue.emplace(ikc::EventType::kPosition, event);
      }

      ikc::PositionEvent event;
      event.jointIndex = 5;
      event.angle_deg = -10;
      eventQueue.emplace(ikc::EventType::kPosition, event);
    }

    if (ImGui::Button("Run Solution to drop off")) {
      for (auto it = dhcParameters.jointAngles.rbegin(); it != dhcParameters.jointAngles.rend(); it++) {
        const auto index = std::distance(it, dhcParameters.jointAngles.rend());

        ikc::PositionEvent event;
        event.jointIndex = index - 1;
        event.angle_deg = *it;
        eventQueue.emplace(ikc::EventType::kPosition, event);
      }

      ikc::PositionEvent event;
      event.jointIndex = 5;
      event.angle_deg = -45;
      eventQueue.emplace(ikc::EventType::kPosition, event);
    }

    ImGui::Separator();

    if (ImGui::Button("Open Gripper (Motor 5)")) {
      ikc::PositionEvent event;
      event.jointIndex = 5;
      event.angle_deg = -45;
      eventQueue.emplace(ikc::EventType::kPosition, event);
    }

    if (ImGui::Button("Close Gripper (Motor 5)")) {
      ikc::PositionEvent event;
      event.jointIndex = 5;
      event.angle_deg = -10;
      eventQueue.emplace(ikc::EventType::kPosition, event);
    }
  }

  ImGui::End();
}
}  // namespace ikc