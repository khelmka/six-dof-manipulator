#pragma once

#include <vector>

#include "Animation/KeyFrame.h"

namespace ikc {
struct Animator {
  // Servos: https://www.amazon.com/diymore-Aluminium-Mechanical-Robotic-Arduino/dp/B01LW0LUPT/
  // Updated - MG996R micro servo motor, updated from SG90 micro servo and MG90S servos, increase the speed, tension and
  // accuracy. Operating Speed - 0.17 seconds / 60 degrees (4.8 V without load); 0.13 seconds / 60 degrees (6.0 V
  // without load)." Stop Torque - 13.5kg/cm (4.8 V); 15.2kg/cm (6.0 V ). 180°rotation, high torque, stable and
  // shockproof and even at high speed. Metal Gear - Servo is made of Metal gear, Stable and Shock Proof,connector wire
  // length 300mm.(PWM 500-2500μs) Applicable - MG996R Micro Servo for 1:10 RC car robot helicopter aircraft and
  // suitable for most DIY projects. Compatible with most standard receiver connector. [500, 2500]

  /**
   * @brief generate a set of keyframes (individual positions) between two points based on physical servo
   * characteristics like speed, and the desired movement completion time
   *
   * @return std::vector<ikc::KeyFrame>
   */
  std::vector<ikc::KeyFrame> run(ikc::KeyFrame& key1, ikc::KeyFrame& key2) const noexcept {
    // get the minimum number of keyframes to generate based on angle spacing requirements

    // 1. compute the angular delta (angular distance to travel)
    std::array<float, 5> delta;
    for (int i{}; i < delta.size(); i++) {
      delta.at(i) = key2.solution.jointAngles.at(i) - key1.solution.jointAngles.at(i);
    }

    std::array<float, 5> stepSize;

    // 2. get the number of steps to use
    std::array<int, 5> stepCounts;
    for (int i{}; i < delta.size(); i++) {
      stepCounts.at(i) = std::ceil(delta.at(i) / stepSize.at(i));
    }

    // 3. get the minimum numbers of steps required (largest value)
    const int stepCount = *std::max_element(stepCounts.begin(), stepCounts.end());

    // 4. generate keyframes between these two positions
    std::array<std::vector<ikc::KeyFrame>, 5> keyframes;
    for (int i{}; i < delta.size(); i++) {
      const float stepDelta = delta.at(i) / stepCount;

      for (int s{}; s < stepCount; s++) {
        const float angleStart = key1.solution.jointAngles.at(i);
        const float angleEnd = key2.solution.jointAngles.at(i);

        const float angle = angleStart + stepDelta * s;

        ikc::KeyFrame next;
        std::copy(key1.solution.jointAngles.begin(), key1.solution.jointAngles.end(),
                  next.solution.jointAngles.begin());
        next.solution.jointAngles.at(i) = angle;

        keyframes.at(i).push_back(next);
      }
    }

    // 5. blend the individial joint keyframes into a single stream of keyframes
    // the timepoint will be assigned here
    std::vector<ikc::KeyFrame> output;

    for (int s{}; s < stepCount; s++) {
      for (int i{}; i < delta.size(); i++) {
        output.push_back(keyframes.at(i).at(s));
      }
    }

    return output;
  }
};
}  // namespace ikc