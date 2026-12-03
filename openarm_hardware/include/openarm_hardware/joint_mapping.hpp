// Copyright 2025 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <algorithm>
#include <charconv>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"

namespace openarm_hardware {

struct MotorGains {
  double kp;
  double kd;
};

inline std::optional<double> read_joint_gain(
    const hardware_interface::ComponentInfo& joint, const char* key) {
  const auto parameter = joint.parameters.find(key);
  if (parameter == joint.parameters.end()) {
    return std::nullopt;
  }

  const auto& value = parameter->second;
  double gain = 0.0;
  const auto parsed =
      std::from_chars(value.data(), value.data() + value.size(), gain);
  if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
      !std::isfinite(gain) || gain < 0.0) {
    throw std::invalid_argument(
        std::string("Expected a finite, non-negative ") + key + " for joint " +
        joint.name);
  }
  return gain;
}

inline std::vector<MotorGains> joint_gains_by_motor(
    const std::vector<hardware_interface::ComponentInfo>& joints,
    const std::vector<std::string>& joint_names,
    const std::vector<MotorGains>& motor_gains) {
  auto gains = motor_gains;
  for (const auto& joint : joints) {
    const auto kp = read_joint_gain(joint, "kp");
    const auto kd = read_joint_gain(joint, "kd");
    if (!kp && !kd) {
      continue;
    }
    const auto motor =
        std::find(joint_names.begin(), joint_names.end(), joint.name);
    if (motor == joint_names.end()) {
      throw std::invalid_argument(
          "Gain override has no motor mapping for joint " + joint.name);
    }
    auto& joint_gains = gains[std::distance(joint_names.begin(), motor)];
    joint_gains.kp = kp.value_or(joint_gains.kp);
    joint_gains.kd = kd.value_or(joint_gains.kd);
  }
  return gains;
}

}  // namespace openarm_hardware
