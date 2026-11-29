#include "robot_arm_control/joystick_protocol.hpp"

#include "crc16.hpp"

#include <stdexcept>

namespace robot_arm_control::joystick_protocol
{
namespace
{
constexpr std::uint8_t delimiter = 0x7e;
constexpr std::uint8_t escape = 0x7d;
constexpr std::uint8_t escape_mask = 0x20;
constexpr std::uint8_t version = 1;
constexpr std::uint8_t joystick_kind = 1;
constexpr std::size_t crc_offset = 12;
constexpr int axis_limit = 1000;

void write_le(std::uint8_t * data, std::size_t size, std::uint32_t value)
{
  for (std::size_t index = 0; index < size; ++index) {
    data[index] = static_cast<std::uint8_t>(value >> (8 * index));
  }
}

std::uint32_t read_le(const std::uint8_t * data, std::size_t size)
{
  std::uint32_t value = 0;
  for (std::size_t index = 0; index < size; ++index) {
    value |= static_cast<std::uint32_t>(data[index]) << (8 * index);
  }
  return value;
}

std::int16_t read_axis(const std::uint8_t * data)
{
  const auto value = static_cast<std::int32_t>(read_le(data, 2));
  return static_cast<std::int16_t>(value < 0x8000 ? value : value - 0x10000);
}

bool valid_axes(const Sample & sample)
{
  return sample.x >= -axis_limit && sample.x <= axis_limit &&
         sample.y >= -axis_limit && sample.y <= axis_limit;
}
}  // namespace

std::optional<EncodedFrame> encode(const Sample & sample)
{
  if (!valid_axes(sample)) {
    return std::nullopt;
  }

  std::array<std::uint8_t, 14> payload{version, joystick_kind};
  write_le(payload.data() + 2, 4, sample.sequence);
  write_le(payload.data() + 6, 2, static_cast<std::uint16_t>(sample.x));
  write_le(payload.data() + 8, 2, static_cast<std::uint16_t>(sample.y));
  write_le(payload.data() + 10, 2, sample.buttons);
  write_le(payload.data() + crc_offset, 2, detail::crc16_ccitt_false(payload.data(), crc_offset));

  EncodedFrame frame;
  frame.bytes[frame.size++] = delimiter;
  for (auto byte : payload) {
    if (byte == delimiter || byte == escape) {
      frame.bytes[frame.size++] = escape;
      byte ^= escape_mask;
    }
    frame.bytes[frame.size++] = byte;
  }
  frame.bytes[frame.size++] = delimiter;
  return frame;
}

std::optional<Sample> Decoder::push(std::uint8_t byte)
{
  if (byte == delimiter) {
    const bool complete = in_frame_ && !escaped_ && size_ == payload_.size();
    size_ = 0;
    escaped_ = false;
    in_frame_ = true;
    if (!complete || payload_[0] != version || payload_[1] != joystick_kind ||
      read_le(payload_.data() + crc_offset, 2) != detail::crc16_ccitt_false(payload_.data(), crc_offset))
    {
      return std::nullopt;
    }
    const Sample sample{
      read_le(payload_.data() + 2, 4), read_axis(payload_.data() + 6),
      read_axis(payload_.data() + 8), static_cast<std::uint16_t>(read_le(payload_.data() + 10, 2))
    };
    if (valid_axes(sample)) {
      return sample;
    }
    return std::nullopt;
  }

  if (!in_frame_) {
    return std::nullopt;
  }
  if (escaped_) {
    byte ^= escape_mask;
    if (byte != delimiter && byte != escape) {
      reset();
      return std::nullopt;
    }
    escaped_ = false;
  } else if (byte == escape) {
    escaped_ = true;
    return std::nullopt;
  }
  if (size_ == payload_.size()) {
    reset();
    return std::nullopt;
  }
  payload_[size_++] = byte;
  return std::nullopt;
}

void Decoder::reset()
{
  size_ = 0;
  in_frame_ = false;
  escaped_ = false;
}

Receiver::Receiver(Clock::duration timeout)
: timeout_(timeout)
{
  if (timeout_ <= Clock::duration::zero()) {
    throw std::invalid_argument("joystick timeout must be positive");
  }
}

LinkState Receiver::update(Clock::time_point now, bool connected)
{
  if (state_ == LinkState::faulted) {
    return state_;
  }
  if (!last_activity_) {
    last_activity_ = now;
  }
  if (!connected || now - *last_activity_ >= timeout_) {
    state_ = LinkState::faulted;
    sample_.reset();
    decoder_.reset();
  }
  return state_;
}

bool Receiver::push(std::uint8_t byte, Clock::time_point now, bool connected)
{
  if (update(now, connected) == LinkState::faulted) {
    return false;
  }
  const auto received = decoder_.push(byte);
  if (!received) {
    return false;
  }
  if (last_sequence_) {
    const std::uint32_t delta = received->sequence - *last_sequence_;
    if (delta == 0 || delta >= 0x80000000u) {
      return false;
    }
  }
  last_sequence_ = received->sequence;
  last_activity_ = now;
  sample_ = received;
  state_ = LinkState::healthy;
  return true;
}

std::optional<Sample> Receiver::sample() const
{
  return sample_;
}

void Receiver::reset()
{
  decoder_.reset();
  sample_.reset();
  last_activity_.reset();
  state_ = LinkState::awaiting_sample;
}

}  // namespace robot_arm_control::joystick_protocol
