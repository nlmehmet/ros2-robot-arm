#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "linux_serial_port.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_arm_control/joystick_protocol.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace robot_arm_control
{
namespace
{
using namespace std::chrono_literals;
using joystick_protocol::LinkState;
using Clock = joystick_protocol::Receiver::Clock;
using Joy = sensor_msgs::msg::Joy;
using Trigger = std_srvs::srv::Trigger;

speed_t baud_rate(std::int64_t rate)
{
  switch (rate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default: throw std::invalid_argument("unsupported baud_rate");
  }
}

class JoystickBridge : public rclcpp::Node
{
public:
  JoystickBridge()
  : Node("stm32_joystick_bridge"),
    port_(serial_path(), baud_rate(startup_parameter<std::int64_t>("baud_rate", 115200))),
    receiver_(timeout()),
    mapping_(axis_mapping()),
    invalidate_legacy_neutral_(startup_parameter<bool>("invalidate_legacy_neutral", false))
  {
    publisher_ = create_publisher<Joy>("joy", rclcpp::SensorDataQoS().keep_last(1));
    if (invalidate_legacy_neutral_) {
      diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/status", 1);
      diagnostic_timer_ = create_wall_timer(250ms, [this]() {publish_status();});
    }
    rearm_ = create_service<Trigger>(
      "~/rearm",
      [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        if (state_ != LinkState::faulted) {
          response->message = "Joystick link has no latched fault";
          return;
        }
        if (!port_.connect()) {
          response->message = "Could not open serial port";
          return;
        }
        // Opening the port flushes queued bytes before the receiver accepts a new frame.
        receiver_.reset();
        state_ = LinkState::awaiting_sample;
        bytes_since_sample_ = 0;
        RCLCPP_INFO(get_logger(), "Serial port reopened; waiting for a fresh released sample");
        response->success = true;
        response->message = "Waiting for a fresh sample with all buttons released";
      });
    port_.connect();
    timer_ = create_wall_timer(5ms, [this]() {poll_serial();});
  }

private:
  template<typename T>
  T startup_parameter(const std::string & name, const T & value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }

  std::string serial_path()
  {
    auto path = startup_parameter<std::string>("port", "");
    if (path.empty()) {
      throw std::invalid_argument("port must name a serial device");
    }
    return path;
  }

  std::chrono::milliseconds timeout()
  {
    const auto value = startup_parameter<std::int64_t>("timeout_ms", 250);
    if (value <= 5 || value > 1000) {
      throw std::invalid_argument("timeout_ms must be in [6, 1000]");
    }
    return std::chrono::milliseconds(value);
  }

  std::array<std::int64_t, 2> axis_mapping()
  {
    const auto first = startup_parameter<std::int64_t>("axis_0", 1);
    const auto second = startup_parameter<std::int64_t>("axis_1", 2);
    if (first == 0 || first < -2 || first > 2 || second == 0 || second < -2 ||
      second > 2 || first == second || first == -second)
    {
      throw std::invalid_argument("axis_0 and axis_1 must map distinct axes using ±1 (X) or ±2 (Y)");
    }
    return {first, second};
  }

  void poll_serial()
  {
    const auto now = Clock::now();
    bool connected = port_.connected();
    auto state = receiver_.update(now, connected);
    bool accepted = false;
    if (state != LinkState::faulted) {
      // Bound the work per tick so incoming data cannot starve the watchdog or service.
      std::array<std::uint8_t, 256> bytes;
      const auto count = port_.read_bytes(bytes.data(), bytes.size());
      connected = count >= 0 && port_.connected();
      state = receiver_.update(now, connected);
      if (state != LinkState::faulted) {
        for (ssize_t i = 0; i < count; ++i) {
          if (receiver_.push(bytes[i], now, connected)) {
            accepted = true;
            bytes_since_sample_ = 0;
          } else {
            ++bytes_since_sample_;
          }
        }
        state = receiver_.update(now, connected);
      }
    }

    const bool new_fault = state == LinkState::faulted && state_ != state;
    state_ = state;
    if (new_fault) {
      port_.disconnect();
      released_ = false;
      RCLCPP_WARN(
        get_logger(), "Joystick link fault latched: %s (%zu bytes since last accepted frame). "
        "Call ~/rearm after restoring the link.",
        connected ? "no fresh valid frame before watchdog deadline" : "serial port unavailable or disconnected",
        bytes_since_sample_);
    }

    if (accepted) {
      const auto sample = receiver_.sample();
      // A held button must never become active after startup or rearm.
      if (!released_ && sample->buttons == 0) {
        RCLCPP_INFO(get_logger(), "Fresh released sample received; deadman input enabled");
        released_ = true;
      }
      if (released_) {
        publish(&*sample);
        return;
      }
    }
    if (new_fault || (!released_ && now >= next_neutral_)) {
      publish(nullptr);
      next_neutral_ = now + 50ms;
    }
  }

  void publish(const joystick_protocol::Sample * sample)
  {
    Joy message;
    message.header.stamp = get_clock()->now();
    // A generated neutral must not qualify as a real centered release for
    // paired-mode arming. Keep the legacy zero-filled message for old callers.
    if (!sample && invalidate_legacy_neutral_) {
      publisher_->publish(message);
      return;
    }
    message.axes.resize(2);
    message.buttons.resize(16);
    if (sample) {
      const std::array<float, 2> values{sample->x / 1000.0F, sample->y / 1000.0F};
      for (std::size_t i = 0; i < mapping_.size(); ++i) {
        const auto axis = mapping_[i];
        message.axes[i] = axis > 0 ? values[axis - 1] : -values[-axis - 1];
      }
      for (std::size_t i = 0; i < message.buttons.size(); ++i) {
        message.buttons[i] = (sample->buttons >> i) & 1;
      }
    }
    publisher_->publish(message);
  }

  void publish_status()
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    DiagnosticStatus status;
    status.name = "stm32_serial";
    status.level = DiagnosticStatus::WARN;
    if (state_ == LinkState::faulted) {
      status.message = "fault_latched";
    } else if (state_ != LinkState::healthy || !released_) {
      status.message = "awaiting_release";
    } else {
      status.level = DiagnosticStatus::OK;
      status.message = "receiving";
    }
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = get_clock()->now();
    message.status.push_back(status);
    diagnostics_->publish(message);
  }

  LinuxSerialPort port_;
  joystick_protocol::Receiver receiver_;
  const std::array<std::int64_t, 2> mapping_;
  const bool invalidate_legacy_neutral_;
  LinkState state_{LinkState::awaiting_sample};
  bool released_{false};
  std::size_t bytes_since_sample_{0};
  Clock::time_point next_neutral_{Clock::time_point::min()};
  rclcpp::Publisher<Joy>::SharedPtr publisher_;
  rclcpp::Service<Trigger>::SharedPtr rearm_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr diagnostic_timer_;
};
}  // namespace
}  // namespace robot_arm_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<robot_arm_control::JoystickBridge>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("stm32_joystick_bridge"), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
