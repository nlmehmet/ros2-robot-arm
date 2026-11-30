#include "joystick.h"
#include "robot_arm_control/joystick_protocol.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <iostream>

namespace protocol = robot_arm_control::joystick_protocol;
using namespace std::chrono_literals;

static void wire_vectors()
{
    constexpr std::array<std::uint8_t, 19> documented{
        0x7e, 0x01, 0x01, 0x7d, 0x5d, 0x7d, 0x5e, 0x34, 0x12, 0x18,
        0xfc, 0xe8, 0x03, 0x7d, 0x5e, 0x80, 0xe6, 0x8f, 0x7e
    };
    // Independent CRC-16/CCITT-FALSE vector with both CRC bytes escaped.
    constexpr std::array<std::uint8_t, 18> escaped_crc{
        0x7e, 0x01, 0x01, 0x13, 0x14, 0x00, 0x00, 0x18, 0xfc, 0xe8,
        0x03, 0x01, 0x00, 0x7d, 0x5e, 0x7d, 0x5d, 0x7e
    };
    std::uint8_t bytes[JOYSTICK_FRAME_SIZE];
    assert(joystick_encode(bytes, 0x12347e7d, -1000, 1000, 0x807e) == documented.size());
    assert(std::equal(documented.begin(), documented.end(), bytes));
    assert(joystick_encode(bytes, 5139, -1000, 1000, 1) == escaped_crc.size());
    assert(std::equal(escaped_crc.begin(), escaped_crc.end(), bytes));
}

static void receiver_compatibility()
{
    protocol::Receiver receiver(250ms);
    const auto start = protocol::Receiver::Clock::time_point{};
    auto now = start;
    auto send = [&](std::uint32_t sequence, std::int16_t x, std::int16_t y, std::uint16_t buttons) {
        std::uint8_t bytes[JOYSTICK_FRAME_SIZE];
        const auto size = joystick_encode(bytes, sequence, x, y, buttons);
        const auto expected = protocol::encode({sequence, x, y, buttons});
        assert(expected && size == expected->size);
        assert(std::equal(bytes, bytes + size, expected->bytes.begin()));
        bool accepted = false;
        for (std::size_t i = 0; i < size; ++i) {
            const bool complete = receiver.push(bytes[i], now, true);
            assert(!complete || i == size - 1);
            accepted |= complete;
        }
        now += 20ms;
        return accepted;
    };

    std::uint32_t sequence = 0xffffffff;
    assert(send(sequence++, -1000, 1000, 1));
    for (std::int16_t axis = -1000; axis <= 1000; ++axis) {
        const auto buttons = static_cast<std::uint16_t>(axis & 1);
        assert(send(sequence, axis, -axis, buttons));
        const auto sample = receiver.sample();
        assert(sample && sample->sequence == sequence && sample->x == axis &&
               sample->y == -axis && sample->buttons == buttons);
        ++sequence;
    }
    const auto last_valid = now - 20ms;
    while (now - last_valid < 250ms) {
        assert(!send(sequence - 1, 0, 0, 0));
    }
    assert(receiver.update(now, true) == protocol::LinkState::faulted);
    assert(!receiver.sample());
}

static void calibration_and_button()
{
    axis_calibration axis{200, 2048, 3900};
    center_measurement center{};
    for (int i = 0; i < CENTER_SAMPLES; ++i) {
        center_add(&center, 2000 + i % 2);
    }
    assert(center_finish(&center, &axis) && axis.center == 2001);
    assert(axis_normalize(&axis, 1921) == 0 && axis_normalize(&axis, 2081) == 0);
    assert(axis_normalize(&axis, 0) == -1000 && axis_normalize(&axis, 4095) == 1000);
    assert(axis_normalize(&axis, 1000) < 0 && axis_normalize(&axis, 3000) > 0);

    center_measurement moving{}, deflected{};
    for (int i = 0; i < CENTER_SAMPLES; ++i) {
        center_add(&moving, i % 2 ? 1900 : 2100);
        center_add(&deflected, 2800);
    }
    assert(!center_finish(&moving, &axis) && !center_finish(&deflected, &axis));

    button_filter filter{};
    for (int i = 0; i < 16; ++i) {
        assert(!button_update(&filter, true));
    }
    for (int i = 0; i < 8; ++i) {
        assert(!button_update(&filter, false));
    }
    for (int i = 0; i < 7; ++i) {
        assert(!button_update(&filter, true));
    }
    assert(!button_update(&filter, false));  // Bounce cancels the incomplete press.
    for (int i = 0; i < 7; ++i) {
        assert(!button_update(&filter, true));
    }
    assert(button_update(&filter, true));
    for (int i = 0; i < 7; ++i) {
        assert(button_update(&filter, false));
    }
    assert(!button_update(&filter, false));
}

int main()
{
    wire_vectors();
    receiver_compatibility();
    calibration_and_button();
    std::cout << "PASS firmware wire vectors, ROS receiver compatibility, calibration and debounce\n";
}
