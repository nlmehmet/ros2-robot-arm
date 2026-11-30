#include "linux_serial_port.hpp"

#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <unistd.h>
#include <utility>

namespace robot_arm_control
{
namespace
{
bool retry_later()
{
  return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
}
}  // namespace

LinuxSerialPort::LinuxSerialPort(std::string path, speed_t baud)
: path_(std::move(path)), baud_(baud) {}

LinuxSerialPort::~LinuxSerialPort()
{
  disconnect();
}

bool LinuxSerialPort::connect()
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
  if (flock(fd_, LOCK_EX | LOCK_NB) != 0 || tcgetattr(fd_, &settings) != 0) {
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

void LinuxSerialPort::disconnect()
{
  if (fd_ >= 0) {
    close(fd_);
    fd_ = -1;
  }
}

bool LinuxSerialPort::connected() const
{
  if (fd_ < 0) {
    return false;
  }
  // Linux reports hangup and descriptor errors even with no events requested.
  pollfd descriptor{fd_, 0, 0};
  const auto result = poll(&descriptor, 1, 0);
  return result < 0 ? errno == EINTR : descriptor.revents == 0;
}

ssize_t LinuxSerialPort::read_bytes(std::uint8_t * data, std::size_t size)
{
  const auto count = read(fd_, data, size);
  if (count > 0) {
    return count;
  }
  if (count < 0 && retry_later()) {
    return 0;
  }
  disconnect();
  return -1;
}

ssize_t LinuxSerialPort::write_bytes(const std::uint8_t * data, std::size_t size)
{
  const auto count = write(fd_, data, size);
  if (count >= 0) {
    return count;
  }
  if (retry_later()) {
    return 0;
  }
  disconnect();
  return -1;
}

}  // namespace robot_arm_control
