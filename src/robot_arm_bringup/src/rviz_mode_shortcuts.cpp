#include <array>
#include <chrono>
#include <cstdint>
#include <memory>

#include <QKeySequence>
#include <QPointer>
#include <QShortcut>
#include <QWidget>

#include "pluginlib/class_list_macros.hpp"
#include "rcl_interfaces/srv/set_parameters_atomically.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/display.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "rviz_common/window_manager_interface.hpp"

namespace robot_arm_bringup
{

class ModeShortcuts : public rviz_common::Display
{
public:
  ~ModeShortcuts() override { onDisable(); }

protected:
  void onEnable() override
  {
    auto * manager = context_->getWindowManager();
    auto * window = manager ? manager->getParentWindow() : nullptr;
    auto abstraction = context_->getRosNodeAbstraction().lock();
    if (!window || !abstraction) {
      return;
    }
    auto node = abstraction->get_raw_node();
    client_ = node->create_client<Service>("/sim_joystick/set_parameters_atomically");
    for (std::size_t index = 0; index < shortcuts_.size(); ++index) {
      const auto mode = static_cast<int>(index) + 1;
      auto * shortcut = new QShortcut(QKeySequence(Qt::Key_F6 + mode - 1), window);
      shortcut->setContext(Qt::WindowShortcut);
      shortcut->setAutoRepeat(false);
      shortcuts_[index] = shortcut;
      connect(shortcut, &QShortcut::activated, this, [this, mode]() {selectMode(mode);});
    }
    RCLCPP_INFO(logger_, "RViz window shortcuts F6/F7/F8 enabled");
  }

  void onDisable() override
  {
    for (const auto & shortcut : shortcuts_) {
      delete shortcut.data();
    }
    client_.reset();
  }

private:
  using Service = rcl_interfaces::srv::SetParametersAtomically;
  using Client = rclcpp::Client<Service>;

  void selectMode(int mode)
  {
    if (!client_->service_is_ready()) {
      RCLCPP_WARN(logger_, "RViz mode %d ignored: joystick mode service unavailable", mode);
      return;
    }
    auto request = std::make_shared<Service::Request>();
    request->parameters = {
      rclcpp::Parameter("mode", static_cast<int64_t>(mode)).to_parameter_msg(),
      rclcpp::Parameter("individual_joint", int64_t{0}).to_parameter_msg(),
    };
    client_->prune_requests_older_than(std::chrono::system_clock::now() - std::chrono::seconds(2));
    client_->async_send_request(
      request, [logger = logger_, mode](Client::SharedFuture future) {
        const auto & result = future.get()->result;
        if (result.successful) {
          RCLCPP_INFO(logger, "RViz mode %d accepted", mode);
        } else {
          RCLCPP_WARN(logger, "RViz mode %d rejected: %s", mode, result.reason.c_str());
        }
      });
  }

  rclcpp::Logger logger_{rclcpp::get_logger("robot_arm.rviz_mode_shortcuts")};
  Client::SharedPtr client_;
  std::array<QPointer<QShortcut>, 3> shortcuts_{};
};

}  // namespace robot_arm_bringup

PLUGINLIB_EXPORT_CLASS(robot_arm_bringup::ModeShortcuts, rviz_common::Display)
