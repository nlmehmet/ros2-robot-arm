#ifndef ROBOT_ARM_CONTROL__LINUX_SERIAL_TRANSPORT_HPP_
#define ROBOT_ARM_CONTROL__LINUX_SERIAL_TRANSPORT_HPP_

#include <memory>
#include <string>
#include <termios.h>

#include "robot_arm_control/stm32_mock.hpp"

namespace robot_arm_control
{
class LinuxSerialPort;
}

namespace robot_arm_control::stm32_mock
{

// Linux byte transport for the host fixture. Use from one caller thread.
class LinuxSerialTransport final : public Transport
{
public:
  explicit LinuxSerialTransport(std::string path, speed_t baud = B115200);
  ~LinuxSerialTransport() override;
  LinuxSerialTransport(const LinuxSerialTransport &) = delete;
  LinuxSerialTransport & operator=(const LinuxSerialTransport &) = delete;

  bool connect();
  void disconnect();
  bool connected() const override;
  // Success means the transport accepted the frame, possibly with bytes still queued.
  bool send(const Frame & frame) override;
  // Also advances a pending write. Call regularly while an exchange is pending.
  std::optional<Frame> receive() override;

private:
  bool advance_write();

  std::unique_ptr<LinuxSerialPort> port_;
  Frame rx_{};
  Frame tx_{};
  std::size_t rx_size_{0};
  std::size_t tx_offset_{tx_.size()};
};

}  // namespace robot_arm_control::stm32_mock

#endif
