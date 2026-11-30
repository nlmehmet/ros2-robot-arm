#ifndef ROBOT_ARM_CONTROL__JOYSTICK_PROTOCOL_HPP_
#define ROBOT_ARM_CONTROL__JOYSTICK_PROTOCOL_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace robot_arm_control::joystick_protocol
{

struct Sample
{
  std::uint32_t sequence;
  std::int16_t x;
  std::int16_t y;
  std::uint16_t buttons;
};

struct EncodedFrame
{
  std::array<std::uint8_t, 30> bytes{};
  std::size_t size{0};
};

std::optional<EncodedFrame> encode(const Sample & sample);

class Decoder
{
public:
  std::optional<Sample> push(std::uint8_t byte);
  void reset();

private:
  std::array<std::uint8_t, 14> payload_{};
  std::size_t size_{0};
  bool in_frame_{false};
  bool escaped_{false};
};

enum class LinkState {awaiting_sample, healthy, faulted};

// Supply nondecreasing steady-clock times and call update even when no bytes arrive.
class Receiver
{
public:
  using Clock = std::chrono::steady_clock;

  explicit Receiver(Clock::duration timeout);
  LinkState update(Clock::time_point now, bool connected);
  bool push(std::uint8_t byte, Clock::time_point now, bool connected);
  std::optional<Sample> sample() const;
  void reset();

private:
  Decoder decoder_;
  Clock::duration timeout_;
  std::optional<Clock::time_point> last_activity_;
  std::optional<std::uint32_t> last_sequence_;
  std::optional<Sample> sample_;
  LinkState state_{LinkState::awaiting_sample};
};

}  // namespace robot_arm_control::joystick_protocol

#endif
