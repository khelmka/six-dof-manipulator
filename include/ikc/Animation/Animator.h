#pragma once

#include <vector>

#include "Animation/KeyFrame.h"

namespace ikc {

namespace detail {

/**
 * @brief compute the number of steps to take when interpolating between two values
 *
 * @param begin
 * @param end
 * @param stepSize step size between the begin and end
 * @return the number of steps to take
 */
int computeStepCount(float begin, float end, float stepSize = 1) noexcept {
  const float distance = end - begin;
  return std::floor(distance / stepSize);
}

/**
 * @brief
 *
 * @param begin
 * @param end
 * @param step
 * @return int
 */
int computeStepCount(const ikc::KeyFrame& begin, const ikc::KeyFrame& end, const std::array<float, 5>& steps) noexcept {
  // 1. compute the step counts for each [begin, end] pair
  std::array<int, 5> counts{};
  for (int i{}; i < 5; i++) {
    counts.at(i) = ikc::detail::computeStepCount(begin.jointAngles.at(i), end.jointAngles.at(i), steps.at(i));
  }

  // 2. return the minimum numbers of steps required (largest value)
  return *std::max_element(counts.begin(), counts.end());
}

/**
 * @brief animate a single joint movement
 *
 */
std::vector<float> animate(float begin, float end, int count) noexcept {
  const float distance = end - begin;

  const float increment = distance / count;  // degrees

  if (count < 2) {
    return {begin, end};
  }

  std::vector<float> output;

  for (int i{}; i < count; i++) {
    output.push_back(begin + increment * i);
  }

  output.push_back(end);

  return output;
}

std::vector<ikc::KeyFrame> animate(const ikc::KeyFrame& begin, const ikc::KeyFrame& end) noexcept {
  const std::array steps{2.f, 2.f, 2.f, 2.f, 2.f};
  int count = ikc::detail::computeStepCount(begin, end, steps);

  // 1. create the individual axis animations
  std::array<std::vector<float>, 5> animations;
  for (int i{}; i < 5; i++) {
    animations.at(i) = animate(begin.jointAngles.at(i), end.jointAngles.at(i), count);
  }

  // 2. blend them together to make the keyframes
  ikc::KeyFrame keyframe = begin;

  std::vector<ikc::KeyFrame> keyframes;

  for (int s{}; s < count + 1; s++) {
    for (int i{}; i < 5; i++) {
      keyframe.jointAngles.at(i) = animations.at(i).at(s);

      keyframes.push_back(keyframe);
    }
  }

  return keyframes;
}
}  // namespace detail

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
    return detail::animate(key1, key2);
  }
};
}  // namespace ikc