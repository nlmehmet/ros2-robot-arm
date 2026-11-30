#include "robot_arm_control/linux_serial_transport.hpp"

#include <utility>

#include "linux_serial_port.hpp"

namespace robot_arm_control::stm32_mock
{

LinuxSerialTransport::LinuxSerialTransport(std::string path, speed_t baud)
: port_(std::make_unique<LinuxSerialPort>(std::move(path), baud)) {}

LinuxSerialTransport::~LinuxSerialTransport() = default;

bool LinuxSerialTransport::connect()
{
  if (connected()) {
    return true;
  }
  disconnect();
  return port_->connect();
}

void LinuxSerialTransport::disconnect()
{
  port_->disconnect();
  rx_size_ = 0;
  tx_offset_ = tx_.size();
}

bool LinuxSerialTransport::connected() const
{
  return port_->connected();
}

bool LinuxSerialTransport::send(const Frame & frame)
{
  if (!connected()) {
    disconnect();
    return false;
  }
  if (tx_offset_ != tx_.size()) {
    return false;
  }
  tx_ = frame;
  tx_offset_ = 0;
  return advance_write();
}

bool LinuxSerialTransport::advance_write()
{
  if (tx_offset_ == tx_.size()) {
    return true;
  }
  const auto count = port_->write_bytes(tx_.data() + tx_offset_, tx_.size() - tx_offset_);
  if (count > 0) {
    tx_offset_ += static_cast<std::size_t>(count);
  } else if (count < 0) {
    disconnect();
    return false;
  }
  return true;
}

std::optional<Frame> LinuxSerialTransport::receive()
{
  if (!connected()) {
    disconnect();
    return std::nullopt;
  }
  if (!advance_write()) {
    return std::nullopt;
  }
  const auto count = port_->read_bytes(rx_.data() + rx_size_, rx_.size() - rx_size_);
  if (count > 0) {
    rx_size_ += static_cast<std::size_t>(count);
    if (rx_size_ == rx_.size()) {
      rx_size_ = 0;
      return rx_;
    }
  } else if (count < 0) {
    disconnect();
  }
  return std::nullopt;
}

}  // namespace robot_arm_control::stm32_mock
