#ifndef ROBOT_ARM_CONTROL__LINUX_SERIAL_PORT_HPP_
#define ROBOT_ARM_CONTROL__LINUX_SERIAL_PORT_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <sys/types.h>
#include <termios.h>

namespace robot_arm_control
{

// Nonblocking raw byte I/O shared by the heartbeat and joystick endpoints.
class LinuxSerialPort
{
public:
  LinuxSerialPort(std::string path, speed_t baud);
  ~LinuxSerialPort();
  LinuxSerialPort(const LinuxSerialPort &) = delete;
  LinuxSerialPort & operator=(const LinuxSerialPort &) = delete;

  bool connect();
  void disconnect();
  bool connected() const;
  // Return bytes transferred, zero for retry, or -1 after a link failure.
  ssize_t read_bytes(std::uint8_t * data, std::size_t size);
  ssize_t write_bytes(const std::uint8_t * data, std::size_t size);

private:
  std::string path_;
  speed_t baud_;
  int fd_{-1};
};

}  // namespace robot_arm_control

#endif
