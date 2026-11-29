#include "robot_arm_control/linux_serial_transport.hpp"

#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <utility>

namespace robot_arm_control::stm32_mock
{
namespace
{
bool retry_later()
{
  return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
}
}  // namespace

LinuxSerialTransport::LinuxSerialTransport(std::string path, speed_t baud)
: path_(std::move(path)), baud_(baud) {}

LinuxSerialTransport::~LinuxSerialTransport()
{
  disconnect();
}

bool LinuxSerialTransport::connect()
{
  if (connected()) {
    return true;
  }
  disconnect();
  fd_ = open(path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    return false;
  }

  termios settings{};
  if (tcgetattr(fd_, &settings) != 0) {
    disconnect();
    return false;
  }
  cfmakeraw(&settings);
  settings.c_iflag = 0;
  settings.c_cflag &= ~(CSTOPB | CRTSCTS);
  settings.c_cflag |= CLOCAL | CREAD;
  settings.c_cc[VMIN] = 1;
  settings.c_cc[VTIME] = 0;
  if (baud_ == B0 || cfsetispeed(&settings, baud_) != 0 ||
    cfsetospeed(&settings, baud_) != 0 || tcsetattr(fd_, TCSANOW, &settings) != 0 ||
    tcflush(fd_, TCIOFLUSH) != 0 || !connected())
  {
    disconnect();
    return false;
  }
  return true;
}

void LinuxSerialTransport::disconnect()
{
  if (fd_ >= 0) {
    close(fd_);
    fd_ = -1;
  }
  rx_size_ = 0;
  tx_offset_ = tx_.size();
}

bool LinuxSerialTransport::connected() const
{
  if (fd_ < 0) {
    return false;
  }
  // Linux reports hangup and descriptor errors even with no events requested.
  pollfd descriptor{fd_, 0, 0};
  const auto result = poll(&descriptor, 1, 0);
  return result < 0 ? errno == EINTR : descriptor.revents == 0;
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
  const auto count = write(fd_, tx_.data() + tx_offset_, tx_.size() - tx_offset_);
  if (count > 0) {
    tx_offset_ += static_cast<std::size_t>(count);
  } else if (count < 0 && !retry_later()) {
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
  const auto count = read(fd_, rx_.data() + rx_size_, rx_.size() - rx_size_);
  if (count > 0) {
    rx_size_ += static_cast<std::size_t>(count);
    if (rx_size_ == rx_.size()) {
      rx_size_ = 0;
      return rx_;
    }
  } else if (count == 0 || !retry_later()) {
    disconnect();
  }
  return std::nullopt;
}

}  // namespace robot_arm_control::stm32_mock
