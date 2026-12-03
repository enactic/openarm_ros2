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
#include <cstdint>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include "hardware_interface/hardware_info.hpp"

namespace openarm_hardware {

struct JointMotorBindings {
  std::vector<std::string> joint_names;
  std::vector<size_t> motor_indices;
};

inline JointMotorBindings joint_bindings_by_motor_id(
    const std::vector<hardware_interface::ComponentInfo>& joints,
    const std::vector<uint32_t>& motor_ids, size_t arm_dof, bool has_gripper) {
  if (joints.size() != arm_dof + (has_gripper ? 1 : 0))
    throw std::invalid_argument(
        "Joint count does not match the configured motors");
  std::vector<std::string> names(motor_ids.size());
  std::optional<size_t> gripper_index;
  std::unordered_set<std::string> seen;
  for (const auto& joint : joints) {
    const auto field = joint.parameters.find("motor_id");
    if (field == joint.parameters.end())
      throw std::invalid_argument("Missing motor_id on joint " + joint.name);
    const auto& value = field->second;
    uint32_t id = 0;
    const auto parsed =
        std::from_chars(value.data(), value.data() + value.size(), id);
    const auto motor = std::find(motor_ids.begin(), motor_ids.end(), id);
    if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
        motor == motor_ids.end())
      throw std::invalid_argument("Invalid motor_id on joint " + joint.name);

    const auto role = joint.parameters.find("motor_role");
    const size_t motor_index = std::distance(motor_ids.begin(), motor);
    if (role != joint.parameters.end()) {
      if (role->second != "gripper")
        throw std::invalid_argument("Invalid motor_role on joint " +
                                    joint.name);
      if (!has_gripper)
        throw std::invalid_argument("Gripper motor is disabled for joint " +
                                    joint.name);
      if (gripper_index)
        throw std::invalid_argument(
            "Only one joint can have motor_role=gripper");
      gripper_index = motor_index;
    }
    auto& name = names[motor_index];
    if (!name.empty() || joint.name.empty() || !seen.insert(joint.name).second)
      throw std::invalid_argument("Duplicate motor_id or joint name: " +
                                  joint.name);
    name = joint.name;
  }
  if (has_gripper && !gripper_index)
    throw std::invalid_argument("Missing joint with motor_role=gripper");

  // Arm entries follow the motor table, with the gripper at the final index.
  JointMotorBindings bindings;
  for (size_t i = 0; i < names.size(); ++i) {
    if (!names[i].empty() && gripper_index != i) {
      bindings.joint_names.push_back(names[i]);
      bindings.motor_indices.push_back(i);
    }
  }
  if (gripper_index) {
    bindings.joint_names.push_back(names[*gripper_index]);
    bindings.motor_indices.push_back(*gripper_index);
  }
  return bindings;
}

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
    const std::vector<size_t>& motor_indices,
    const std::vector<MotorGains>& motor_gains) {
  std::vector<MotorGains> gains;
  gains.reserve(joint_names.size());
  for (size_t i = 0; i < joint_names.size(); ++i) {
    const auto motor = motor_indices.empty() ? i : motor_indices[i];
    gains.push_back(motor_gains[motor]);
  }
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
