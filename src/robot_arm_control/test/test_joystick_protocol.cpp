#include "robot_arm_control/joystick_protocol.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <initializer_list>
#include <iostream>

namespace
{
using namespace robot_arm_control::joystick_protocol;
using namespace std::chrono_literals;
using Fixture = std::array<std::uint8_t, 19>;

// CRCs generated independently with Python binascii.crc_hqx(payload, 0xffff).
constexpr Fixture valid{
  0x7e, 1, 1, 0x7d, 0x5d, 0x7d, 0x5e, 0x34, 0x12, 0x18,
  0xfc, 0xe8, 0x03, 0x7d, 0x5e, 0x80, 0xe6, 0x8f, 0x7e
};

void check(bool condition, const char * message)
{
  if (!condition) {
    std::cerr << message << '\n';
    std::exit(EXIT_FAILURE);
  }
}

void test_codec()
{
  const auto encoded = encode({0x12347e7d, -1000, 1000, 0x807e});
  check(encoded && encoded->size == valid.size() &&
    std::equal(valid.begin(), valid.end(), encoded->bytes.begin()), "version 1 wire vector");
  check(!encode({0, -1001, 0, 0}) && !encode({0, 0, 1001, 0}), "encoder axis limits");

  Decoder decoder;
  auto bad_crc = valid;
  bad_crc[9] ^= 1;
  auto bad_version = valid;
  bad_version[1] = 2;
  bad_version[16] = 0x79;
  bad_version[17] = 0x8a;
  auto bad_kind = valid;
  bad_kind[2] = 2;
  bad_kind[16] = 0x1c;
  bad_kind[17] = 0xf7;
  auto bad_axis = valid;
  bad_axis[9] = 0xe9;
  bad_axis[10] = 0x03;
  bad_axis[16] = 0x55;
  bad_axis[17] = 0x01;
  for (const auto & fixture : {bad_crc, bad_version, bad_kind, bad_axis}) {
    for (auto byte : fixture) {
      check(!decoder.push(byte), "reject invalid payload");
    }
  }

  decoder.reset();
  for (std::uint8_t byte : {0x11, 0x7e, 0x01, 0x7e, 0x7d, 0x00, 0x7e}) {
    check(!decoder.push(byte), "discard noise, truncation and malformed escapes");
  }
  for (int index = 0; index < 15; ++index) {
    check(!decoder.push(0x01), "discard overlong frame");
  }
  for (auto byte : {0x7e, 0x01, 0x7d}) {
    check(!decoder.push(byte), "retain incomplete escape");
  }
  for (std::size_t index = 0; index < valid.size() - 1; ++index) {
    check(!decoder.push(valid[index]), "fragmented frame stays pending");
  }
  const auto sample = decoder.push(valid.back());
  check(sample && sample->sequence == 0x12347e7d && sample->x == -1000 &&
    sample->y == 1000 && sample->buttons == 0x807e, "resynchronize and decode signed axes and buttons");
}

bool send(Receiver & receiver, std::uint32_t sequence, Receiver::Clock::time_point now)
{
  const auto frame = encode({sequence, 0, 0, 1});
  for (std::size_t index = 0; index + 1 < frame->size; ++index) {
    check(!receiver.push(frame->bytes[index], now, true), "wait for closing delimiter");
  }
  return receiver.push(frame->bytes[frame->size - 1], now, true);
}

void test_receiver()
{
  const Receiver::Clock::time_point start{};
  Receiver receiver(10ms);
  check(receiver.update(start, true) == LinkState::awaiting_sample &&
    !receiver.sample(), "startup suppresses input");
  check(receiver.update(start + 10ms, true) == LinkState::faulted, "startup watchdog");
  receiver.reset();

  check(send(receiver, 0xfffffffe, start + 10ms), "initial sequence accepted");
  check(send(receiver, 0, start + 11ms), "sequence gap and wrap accepted");
  check(!send(receiver, 0, start + 12ms), "duplicates discarded");
  check(!send(receiver, 0xffffffff, start + 13ms), "out-of-order sequence discarded");
  check(!send(receiver, 0x80000000, start + 14ms), "half-range sequence discarded");
  for (std::size_t index = 0; index < valid.size() - 1; ++index) {
    check(!receiver.push(valid[index], start + 20ms, true), "partial frame cannot refresh watchdog");
  }
  check(receiver.update(start + 20ms, true) == LinkState::healthy &&
    receiver.sample() && receiver.sample()->sequence == 0, "hold last sample within deadline");
  check(!receiver.push(valid.back(), start + 21ms, true) &&
    !receiver.sample(), "late completion clears sample");
  check(!send(receiver, 1, start + 22ms), "fault latches until explicit reset");
  receiver.reset();
  check(!send(receiver, 0, start + 23ms), "reset preserves sequence history");
  check(send(receiver, 1, start + 24ms), "fresh sequence restores input");
  check(receiver.update(start + 25ms, false) == LinkState::faulted &&
    !receiver.sample() && !send(receiver, 2, start + 26ms), "disconnect and reconnect stay fail-safe");
}
}  // namespace

int main()
{
  test_codec();
  test_receiver();
}
