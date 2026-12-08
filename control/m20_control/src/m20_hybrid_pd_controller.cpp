#include "m20_control/m20_hybrid_pd_controller.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace m20_control
{

controller_interface::CallbackReturn M20HybridPDController::on_init()
{
  command_buffer_.initRT(HybridCommand{});
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
M20HybridPDController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  configuration.names.reserve(kJointCount);
  for (const auto & joint_name : joint_names_) {
    configuration.names.push_back(joint_name + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return configuration;
}

controller_interface::InterfaceConfiguration
M20HybridPDController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  configuration.names.reserve(2 * kJointCount);
  for (const auto & joint_name : joint_names_) {
    configuration.names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
    configuration.names.push_back(joint_name + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  return configuration;
}

controller_interface::CallbackReturn M20HybridPDController::on_configure(
  const rclcpp_lifecycle::State &)
{
  command_buffer_.writeFromNonRT(HybridCommand{});
  command_subscription_ = get_node()->create_subscription<drdds::msg::JointsDataCmd>(
    "/JOINTS_CMD", rclcpp::QoS(50),
    std::bind(&M20HybridPDController::command_callback, this, std::placeholders::_1));

  RCLCPP_INFO(
    get_node()->get_logger(),
    "M20 hybrid PD controller configured; targets arrive on /JOINTS_CMD");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn M20HybridPDController::on_activate(
  const rclcpp_lifecycle::State &)
{
  write_zero_effort();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn M20HybridPDController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  write_zero_effort();
  return controller_interface::CallbackReturn::SUCCESS;
}

void M20HybridPDController::command_callback(
  const drdds::msg::JointsDataCmd::SharedPtr message)
{
  HybridCommand command;
  const auto & joints = message->data.joints_data;
  if (joints.size() != kJointCount) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 2000,
      "Ignoring /JOINTS_CMD with %zu joints; expected %zu", joints.size(), kJointCount);
    return;
  }

  command.received = true;
  for (std::size_t index = 0; index < kJointCount; ++index) {
    const auto & input = joints[index];
    const bool finite =
      std::isfinite(input.kp) && std::isfinite(input.position) &&
      std::isfinite(input.kd) && std::isfinite(input.velocity) &&
      std::isfinite(input.torque);
    command.enabled[index] = finite && input.control_word == kMotorControlWord;
    if (!command.enabled[index]) {
      continue;
    }

    const double direction = joint_direction_[index];
    command.kp[index] = input.kp;
    command.position[index] = input.position * direction + position_offset_rad_[index];
    command.kd[index] = input.kd;
    command.velocity[index] = input.velocity * direction;
    command.feedforward[index] = input.torque;
  }
  command_buffer_.writeFromNonRT(command);
}

controller_interface::return_type M20HybridPDController::update(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const HybridCommand * command = command_buffer_.readFromRT();
  if (command == nullptr || !command->received) {
    write_zero_effort();
    return controller_interface::return_type::OK;
  }

  for (std::size_t index = 0; index < kJointCount; ++index) {
    double effort = 0.0;
    const double position = state_interfaces_[2 * index].get_value();
    const double velocity = state_interfaces_[2 * index + 1].get_value();
    if (command->enabled[index] && std::isfinite(position) && std::isfinite(velocity)) {
      effort =
        command->kp[index] * (command->position[index] - position) +
        command->kd[index] * (command->velocity[index] - velocity) +
        command->feedforward[index];
      effort = std::clamp(effort, -effort_limit_[index], effort_limit_[index]);
    }
    command_interfaces_[index].set_value(effort);
  }
  return controller_interface::return_type::OK;
}

void M20HybridPDController::write_zero_effort()
{
  for (auto & command_interface : command_interfaces_) {
    command_interface.set_value(0.0);
  }
}

}  // namespace m20_control

PLUGINLIB_EXPORT_CLASS(
  m20_control::M20HybridPDController, controller_interface::ControllerInterface)
