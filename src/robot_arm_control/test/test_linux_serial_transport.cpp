#include "robot_arm_control/linux_serial_transport.hpp"

#include <cerrno>
#include <cstdlib>
#include <fcntl.h>
#include <iostream>
#include <poll.h>
#include <stdexcept>
#include <unistd.h>

namespace mock = robot_arm_control::stm32_mock;
using namespace std::chrono_literals;

namespace
{
enum class WriteResult {normal, short_write, would_block, interrupted};
WriteResult next_write = WriteResult::normal;
}

extern "C" ssize_t __real_write(int fd, const void * bytes, std::size_t count);

extern "C" ssize_t __wrap_write(int fd, const void * bytes, std::size_t count)
{
  // Force rare short writes and transient failures on the real PTY connection.
  const auto result = next_write;
  next_write = WriteResult::normal;
  if (result == WriteResult::would_block || result == WriteResult::interrupted) {
    errno = result == WriteResult::would_block ? EAGAIN : EINTR;
    return -1;
  }
  return __real_write(fd, bytes, result == WriteResult::short_write && count > 3 ? 3 : count);
}

namespace
{
constexpr mock::Frame request_one{0x53, 0x4d, 1, 1, 1, 0, 0, 0, 0x8c, 0x9c};
constexpr mock::Frame reply_one{0x53, 0x4d, 1, 2, 1, 0, 0, 0, 0x5e, 0x72};
constexpr mock::Frame reply_two{0x53, 0x4d, 1, 2, 2, 0, 0, 0, 0x82, 0xe9};
constexpr mock::Frame reply_three{0x53, 0x4d, 1, 2, 3, 0, 0, 0, 0x36, 0x9f};

void check(bool condition, const char * message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

void wait_for_input(int fd)
{
  pollfd descriptor{fd, POLLIN, 0};
  check(poll(&descriptor, 1, 500) == 1 && (descriptor.revents & POLLIN),
    "PTY did not deliver bytes");
}

struct Pty
{
  int master{-1};
  int observer{-1};
  std::string path;

  void open_pair()
  {
    master = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    check(master >= 0 && grantpt(master) == 0 && unlockpt(master) == 0, "PTY setup failed");
    char * name = ptsname(master);
    check(name != nullptr, "PTY slave path unavailable");
    path = name;
    observer = open(name, O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    check(observer >= 0, "PTY observer open failed");
  }

  void unplug()
  {
    close(master);
    master = -1;
  }

  ~Pty()
  {
    if (master >= 0) {
      close(master);
    }
    if (observer >= 0) {
      close(observer);
    }
  }

  void reply(const mock::Frame & frame, std::size_t offset, std::size_t size) const
  {
    check(write(master, frame.data() + offset, size) == static_cast<ssize_t>(size),
      "PTY peer write failed");
    wait_for_input(observer);
  }

  void read_bytes(mock::Frame & frame, std::size_t offset, std::size_t end) const
  {
    while (offset < end) {
      wait_for_input(master);
      const auto count = read(master, frame.data() + offset, end - offset);
      check(count > 0, "PTY peer read failed");
      offset += static_cast<std::size_t>(count);
    }
  }
};

struct DevicePath
{
  char directory[32] = "/tmp/stm32-serial-XXXXXX";
  std::string path;

  void create()
  {
    check(mkdtemp(directory) != nullptr, "Temporary directory creation failed");
    path = std::string(directory) + "/serial";
  }

  void attach(const Pty & pty) const
  {
    check(symlink(pty.path.c_str(), path.c_str()) == 0, "PTY device symlink failed");
  }

  ~DevicePath()
  {
    if (!path.empty()) {
      unlink(path.c_str());
      rmdir(directory);
    }
  }
};

void check_stream()
{
  Pty pty;
  pty.open_pair();
  mock::LinuxSerialTransport serial(pty.path);
  check(!serial.connected() && !serial.send(request_one) && !serial.receive(),
    "Serial transport did not start disconnected");
  check(serial.connect() && serial.connected() && !serial.receive(), "Serial open failed");
  mock::LinuxSerialTransport competing_reader(pty.path);
  check(!competing_reader.connect(), "A second reader opened the same serial device");

  next_write = WriteResult::short_write;
  check(serial.send(request_one), "Short write rejected the frame");
  mock::Frame actual{};
  pty.read_bytes(actual, 0, 3);
  check(!serial.send(reply_one), "Queued transmit frame was overwritten");
  next_write = WriteResult::would_block;
  check(!serial.receive() && serial.connected(), "EAGAIN dropped the serial connection");
  next_write = WriteResult::interrupted;
  check(!serial.receive() && serial.connected(), "EINTR dropped the serial connection");
  check(!serial.receive(), "Unexpected reply while draining transmit queue");
  pty.read_bytes(actual, 3, actual.size());
  check(actual == request_one, "Short write recovery changed the frame");

  const mock::Frame binary{0x00, 0x0a, 0x0d, 0x11, 0x13, 0xff, 0x03, 0x04, 0x7f, 0x80};
  pty.reply(binary, 0, 3);
  check(!serial.receive() && !serial.receive(), "Incomplete receive escaped");
  pty.reply(binary, 3, binary.size() - 3);
  pty.reply(reply_one, 0, reply_one.size());
  check(serial.receive() == binary, "Raw receive bytes changed");
  wait_for_input(pty.observer);
  check(serial.receive() == reply_one && !serial.receive(), "Second receive frame was lost");

  next_write = WriteResult::would_block;
  check(serial.send(reply_one), "Transport did not queue an unwritable frame");
  serial.disconnect();
  check(competing_reader.connect(), "Closing the serial device did not release ownership");
  competing_reader.disconnect();
  check(serial.connect() && !serial.receive() && serial.send(request_one),
    "Reconnect retained a queued write");
  pty.read_bytes(actual, 0, actual.size());
  check(actual == request_one, "Reconnect replayed the old frame");
}

void check_heartbeat()
{
  using State = mock::LinkState;
  using Status = mock::Status;
  DevicePath device;
  device.create();
  Pty first;
  first.open_pair();
  mock::LinuxSerialTransport serial(device.path);
  check(!serial.connect(), "Missing device opened");
  device.attach(first);
  check(serial.connect(), "Initial serial open failed");

  mock::Heartbeat heartbeat(serial, 20ms, 10ms);
  mock::Loopback peer;
  peer.set_connected(true);
  mock::Frame request{};
  const mock::Heartbeat::Clock::time_point start{};

  check(heartbeat.update(start) == State::awaiting_heartbeat, "Initial probe failed");
  first.read_bytes(request, 0, request.size());
  check(request == request_one && peer.send(request), "Initial request was invalid");
  first.reply(*peer.receive(), 0, reply_one.size());
  check(heartbeat.update(start + 1ms) == State::healthy, "Valid reply did not restore health");

  heartbeat.update(start + 20ms);
  first.read_bytes(request, 0, request.size());
  check(peer.send(request) && peer.receive() == reply_two, "Second request was invalid");
  first.reply(reply_two, 0, 4);
  check(heartbeat.update(start + 29ms) == State::healthy, "Partial reply faulted early");
  check(heartbeat.update(start + 30ms) == State::faulted &&
    heartbeat.fault() == Status::timed_out, "Truncated serial reply did not trip the watchdog");
  serial.disconnect();
  check(serial.connect() && heartbeat.reset_fault(), "Timeout recovery failed");

  heartbeat.update(start + 31ms);
  first.read_bytes(request, 0, request.size());
  check(peer.send(request) && peer.receive() == reply_three, "Sequence restarted after timeout");
  first.reply(reply_three, 0, 3);
  check(heartbeat.update(start + 32ms) == State::awaiting_heartbeat,
    "Partial reply after timeout recovery completed early");
  first.unplug();
  check(!serial.connected() && heartbeat.update(start + 33ms) == State::faulted &&
    heartbeat.fault() == Status::disconnected && !heartbeat.reset_fault(),
    "PTY unplug did not latch disconnect");

  Pty replacement;
  replacement.open_pair();
  check(unlink(device.path.c_str()) == 0, "Old PTY path could not be removed");
  device.attach(replacement);
  check(serial.connect() && heartbeat.update(start + 34ms) == State::faulted,
    "Reconnect cleared the watchdog fault");
  check(!serial.receive(), "Reconnect retained partial input");
  check(heartbeat.reset_fault(), "Explicit reset after reconnect failed");
  heartbeat.update(start + 35ms);
  replacement.read_bytes(request, 0, request.size());
  check(request[4] == 4 && peer.send(request), "Reconnect did not send a fresh sequence");
  replacement.reply(*peer.receive(), 0, reply_one.size());
  check(heartbeat.update(start + 36ms) == State::healthy, "Recovered heartbeat failed");

  heartbeat.update(start + 55ms);
  replacement.read_bytes(request, 0, request.size());
  check(peer.send(request), "Periodic request after reconnect was invalid");
  auto corrupt = *peer.receive();
  corrupt.back() ^= 1;
  replacement.reply(corrupt, 0, corrupt.size());
  check(heartbeat.update(start + 56ms) == State::faulted &&
    heartbeat.fault() == Status::invalid_reply, "Corrupt serial reply escaped CRC validation");
}
}  // namespace

int main()
{
  try {
    check_stream();
    check_heartbeat();
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
