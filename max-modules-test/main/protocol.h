#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace maxbus {

using Commands = std::array<uint8_t, 4>;

inline std::array<uint8_t, 6> frame(const Commands& commands, uint8_t slot) {
    unsigned sum = 0;
    for (auto byte : commands) sum += byte;
    sum += sum >> 8;
    sum += sum << 4;
    return {0xff, commands[0], commands[1], commands[2], commands[3],
            static_cast<uint8_t>((sum & 0xf0) | (slot & 3))};
}

struct Pulse {
    unsigned duration;
    bool high;
};

enum class Status { ok, no_reply, bad_pulse, incomplete, transport_error };

struct Reply {
    Status status;
    uint8_t value = 0;
};

inline Reply decode(const Pulse* pulses, size_t count) {
    if (count == 0) return {Status::no_reply};
    size_t index = 0;
    // Trên board thật motor kéo LOW mở đầu ngay khi master phát xong, trước khi RX kịp mở:
    // RMT bỏ lỡ cạnh xuống và bản ghi bắt đầu bằng bit HIGH đầu tiên. Khi đó coi như đã ở trong
    // xung mở đầu. Nếu bản ghi bắt đầu bằng LOW thì vẫn đòi xung mở đầu 1,5-3 ms như cũ.
    if (!pulses[0].high) {
        size_t start = 0;
        while (start < count &&
               (pulses[start].high || pulses[start].duration < 1500 ||
                pulses[start].duration > 3000)) {
            ++start;
        }
        if (start == count) return {Status::no_reply};
        index = start + 1;
    }

    uint8_t value = 0;
    for (unsigned bit = 0; bit < 8; ++bit) {
        if (index >= count) return {Status::incomplete};
        const auto pulse = pulses[index++];
        const bool zero = pulse.duration >= 180 && pulse.duration <= 420;
        const bool one = pulse.duration >= 600 && pulse.duration <= 1050;
        if (!pulse.high || (!zero && !one)) return {Status::bad_pulse};
        if (one) value |= 1u << bit;
        if (bit == 7) break;
        if (index >= count) return {Status::incomplete};
        const auto gap = pulses[index++];
        if (gap.high || gap.duration < (one ? 180u : 600u) ||
            gap.duration > (one ? 460u : 1050u)) {
            return {Status::bad_pulse};
        }
    }
    return {Status::ok, value};
}
}
