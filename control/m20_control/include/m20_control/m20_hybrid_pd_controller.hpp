#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "drdds/msg/joints_data_cmd.hpp"
#include "rclcpp/subscription.hpp"
#include "realtime_tools/realtime_buffer.hpp"

namespace m20_control
{

class M20HybridPDController final : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr std::size_t kJointCount = 16;
  static constexpr std::uint16_t kMotorControlWord = 4;

  struct HybridCommand
  {
    std::array<double, kJointCount> kp{};
    std::array<double, kJointCount> position{};
    std::array<double, kJointCount> kd{};
    std::array<double, kJointCount> velocity{};
    std::array<double, kJointCount> feedforward{};
    std::array<bool, kJointCount> enabled{};
    bool received{false};
  };

  void command_callback(const drdds::msg::JointsDataCmd::SharedPtr message);
  void write_zero_effort();

  const std::array<std::string, kJointCount> joint_names_{
    "fl_hipx_joint", "fl_hipy_joint", "fl_knee_joint", "fl_wheel_joint",
    "fr_hipx_joint", "fr_hipy_joint", "fr_knee_joint", "fr_wheel_joint",
    "hl_hipx_joint", "hl_hipy_joint", "hl_knee_joint", "hl_wheel_joint",
    "hr_hipx_joint", "hr_hipy_joint", "hr_knee_joint", "hr_wheel_joint"};

  const std::array<double, kJointCount> joint_direction_{
    1.0, 1.0, -1.0, 1.0,
    1.0, -1.0, 1.0, -1.0,
    -1.0, 1.0, -1.0, 1.0,
    -1.0, -1.0, 1.0, -1.0};

  const std::array<double, kJointCount> position_offset_rad_{
    -0.4363323129985824, 3.9968039870670147, 2.792526803190927, 0.0,
    0.4363323129985824, -2.2863813201125716, -3.490658503988659, 0.0,
    -0.4363323129985824, -3.9968039870670147, -2.792526803190927, 0.0,
    0.4363323129985824, 2.2863813201125716, 3.490658503988659, 0.0};

  const std::array<double, kJointCount> effort_limit_{
    76.4, 76.4, 76.4, 21.6,
    76.4, 76.4, 76.4, 21.6,
    76.4, 76.4, 76.4, 21.6,
    76.4, 76.4, 76.4, 21.6};

  realtime_tools::RealtimeBuffer<HybridCommand> command_buffer_;
  rclcpp::Subscription<drdds::msg::JointsDataCmd>::SharedPtr command_subscription_;
};

}  // namespace m20_control
