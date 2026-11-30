#ifndef ROBOT_ARM_CONTROL__CRC16_HPP_
#define ROBOT_ARM_CONTROL__CRC16_HPP_

#include <cstddef>
#include <cstdint>

namespace robot_arm_control::detail
{

inline std::uint16_t crc16_ccitt_false(const std::uint8_t * data, std::size_t size)
{
  std::uint16_t crc = 0xffff;
  for (std::size_t index = 0; index < size; ++index) {
    crc ^= static_cast<std::uint16_t>(data[index]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = static_cast<std::uint16_t>((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
  }
  return crc;
}

}  // namespace robot_arm_control::detail

#endif
