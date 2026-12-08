
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <string>

#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{

class TerminalRawMode
{
public:
  TerminalRawMode()
  {
    if (!isatty(STDIN_FILENO)) {
      throw std::runtime_error("keyboard teleop requires an interactive terminal");
    }
    if (tcgetattr(STDIN_FILENO, &original_) != 0) {
      throw std::runtime_error("failed to read terminal settings");
    }

    termios raw = original_;
    raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0) {
      throw std::runtime_error("failed to enable raw terminal mode");
    }
    active_ = true;
  }

  TerminalRawMode(const TerminalRawMode &) = delete;
  TerminalRawMode & operator=(const TerminalRawMode &) = delete;

  ~TerminalRawMode()
  {
    if (active_) {
      tcsetattr(STDIN_FILENO, TCSANOW, &original_);
    }
  }

  bool read_key(char & key) const
  {
    fd_set descriptors;
    FD_ZERO(&descriptors);
    FD_SET(STDIN_FILENO, &descriptors);
    timeval timeout{0, 0};
    const int ready = select(STDIN_FILENO + 1, &descriptors, nullptr, nullptr, &timeout);
    return ready > 0 && ::read(STDIN_FILENO, &key, 1) == 1;
  }

private:
  termios original_{};
  bool active_{false};
};

class M20KeyboardTeleop : public rclcpp::Node
{
public:
  M20KeyboardTeleop()
  : Node("m20_keyboard_teleop")
  {
    linear_speed_ = declare_parameter<double>("linear_speed", 0.10);
    yaw_speed_ = declare_parameter<double>("yaw_speed", 0.20);
    publish_rate_ = declare_parameter<double>("publish_rate", 20.0);
    if (!std::isfinite(linear_speed_) || linear_speed_ < 0.0 || linear_speed_ > kMaxForward ||
      !std::isfinite(yaw_speed_) || yaw_speed_ < 0.0 || yaw_speed_ > kMaxYaw ||
      !std::isfinite(publish_rate_) || publish_rate_ <= 4.0)
    {
      throw std::invalid_argument("invalid speed or publish_rate parameter");
    }

    velocity_publisher_ = create_publisher<geometry_msgs::msg::Twist>(
      "/rl_deploy/cmd_vel", rclcpp::QoS(1).best_effort().durability_volatile());
    state_publisher_ = create_publisher<std_msgs::msg::String>(
      "/rl_deploy/command_state", rclcpp::QoS(1).reliable().durability_volatile());
  }

  void run()
  {
    TerminalRawMode terminal;
    print_help();
    print_command();

    rclcpp::WallRate rate(publish_rate_);
    while (rclcpp::ok() && !quit_) {
      char key = 0;
      while (terminal.read_key(key)) {
        handle_key(key);
      }
      velocity_publisher_->publish(command_);
      rclcpp::spin_some(shared_from_this());
      rate.sleep();
    }
    std::cout << std::endl;
  }

private:
  static constexpr double kMaxForward = 0.7;
  static constexpr double kMaxSide = 0.5;
  static constexpr double kMaxYaw = 0.7;

  void handle_key(char key)
  {
    bool command_changed = true;
    switch (key) {
      case 'w': command_.linear.x = linear_speed_; break;
      case 's': command_.linear.x = -linear_speed_; break;
      case 'a': command_.linear.y = std::min(linear_speed_, kMaxSide); break;
      case 'd': command_.linear.y = -std::min(linear_speed_, kMaxSide); break;
      case 'q': command_.angular.z = yaw_speed_; break;
      case 'e': command_.angular.z = -yaw_speed_; break;
      case ' ':
      case 'k': command_ = geometry_msgs::msg::Twist{}; break;
      case '+':
      case '=':
        linear_speed_ = std::min(kMaxForward, linear_speed_ + 0.05);
        yaw_speed_ = std::min(kMaxYaw, yaw_speed_ + 0.05);
        break;
      case '-':
      case '_':
        linear_speed_ = std::max(0.0, linear_speed_ - 0.05);
        yaw_speed_ = std::max(0.0, yaw_speed_ - 0.05);
        break;
      case '1': publish_state("stand"); command_changed = false; break;
      case '2': publish_state("rl_control"); command_changed = false; break;
      case '3':
        command_ = geometry_msgs::msg::Twist{};
        publish_state("lie_down");
        break;
      case '4':
        command_ = geometry_msgs::msg::Twist{};
        publish_state("damping");
        break;
      case 'h': print_help(); command_changed = false; break;
      case 3:  // Ctrl+C in raw mode.
        quit_ = true;
        command_ = geometry_msgs::msg::Twist{};
        break;
      default: command_changed = false; break;
    }
    if (command_changed) {
      velocity_publisher_->publish(command_);
      print_command();
    }
  }

  void publish_state(const std::string & state)
  {
    std_msgs::msg::String message;
    message.data = state;
    state_publisher_->publish(message);
    std::cout << "\nrequested state: " << state << std::endl;
  }

  void print_help() const
  {
    std::cout <<
      "\nM20 keyboard control\n"
      "  w/s : forward/backward       a/d : left/right\n"
      "  q/e : turn CCW/CW            space or k : stop\n"
      "  +/- : adjust speed           h : show this help\n"
      "  1 : stand   2 : RL control   3 : lie down   4 : damping\n"
      "  Ctrl+C : exit (command becomes zero after the 0.25 s timeout)\n";
  }

  void print_command() const
  {
    std::printf(
      "\rcommand x=% .2f  y=% .2f  yaw=% .2f | speed linear=%.2f yaw=%.2f   ",
      command_.linear.x, command_.linear.y, command_.angular.z,
      linear_speed_, yaw_speed_);
    std::fflush(stdout);
  }

  double linear_speed_{0.10};
  double yaw_speed_{0.20};
  double publish_rate_{20.0};
  bool quit_{false};
  geometry_msgs::msg::Twist command_{};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_publisher_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<M20KeyboardTeleop>();
    node->run();
  } catch (const std::exception & error) {
    std::cerr << "m20_keyboard_teleop: " << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
