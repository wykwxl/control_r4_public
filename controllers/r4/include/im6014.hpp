// 功能与用途：定义IM6014电机命令和反馈协议，处理量纲转换、数据编码与CRC校验。
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace im6014 {

inline constexpr double pi = 3.14159265358979323846;
inline constexpr double ratio = 38.0 / 3.0;
using Command = std::array<uint8_t, 20>;
using RawReply = std::array<uint8_t, 26>;

inline uint32_t u32(const uint8_t* p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
           (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

inline uint16_t u16(const uint8_t* p) {
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

inline void put32(uint8_t* p, uint32_t value) {
    for (int i = 0; i < 4; ++i) p[i] = uint8_t(value >> (8 * i));
}

inline void put16(uint8_t* p, uint16_t value) {
    p[0] = uint8_t(value);
    p[1] = uint8_t(value >> 8);
}

inline uint32_t crc(const uint8_t* p, unsigned words) {
    uint32_t value = 0xffffffffU;
    for (unsigned i = 0; i < words; ++i) {
        value ^= u32(p + 4 * i);
        for (int bit = 0; bit < 32; ++bit)
            value = (value & 0x80000000U)
                ? (value << 1) ^ 0x04c11db7U : value << 1;
    }
    return value;
}

inline void checkId(int id) {
    if (id < 0 || id > 14)
        throw std::runtime_error("IM6014 ID must be 0..14 (no broadcast)");
}

inline Command stop(int id) {
    checkId(id);
    Command command{};
    command[0] = 0xfe;
    command[1] = 0xee;
    command[2] = uint8_t(id);
    put32(command.data() + 16, crc(command.data(), 4));
    return command;
}

inline int32_t rawPosition(double outputRad) {
    const double raw = std::round(
        outputRad * ratio * 32768.0 / (2.0 * pi));
    if (!std::isfinite(raw) ||
        raw < std::numeric_limits<int32_t>::min() ||
        raw > std::numeric_limits<int32_t>::max())
        throw std::runtime_error("Position cannot be encoded");
    return int32_t(raw);
}

inline uint16_t rawGain(double gain, double scale) {
    const double raw = std::round(gain / (ratio * ratio) * scale);
    if (!std::isfinite(gain) || gain < 0 || raw > 32767)
        throw std::runtime_error("Gain cannot be encoded");
    return uint16_t(raw);
}

inline Command position(int id, double outputRad, double kp, double kd) {
    auto command = stop(id);
    command[2] |= 0x90U;  // FOC plus command-loss watchdog.
    // This V0 mode intentionally commands zero velocity and zero feed-forward.
    put32(command.data() + 8, uint32_t(rawPosition(outputRad)));
    put16(command.data() + 12, rawGain(kp, 12800.0));
    put16(command.data() + 14, rawGain(kd, 51200.0));
    put32(command.data() + 16, crc(command.data(), 4));
    return command;
}

struct Reply {
    int id{};
    int mode{};
    bool timeout{};
    double outputRad{};
    double torqueNm{};
    double speedRadS{};
    double voltage{};
    uint32_t error{};
    unsigned warning{};
};

inline Reply decode(const RawReply& raw) {
    if (raw[0] != 0xfc || raw[1] != 0xee ||
        crc(raw.data() + 2, 5) != u32(raw.data() + 22))
        throw std::runtime_error("Invalid IM6014 feedback header/CRC");
    Reply reply;
    reply.id = raw[2] & 15;
    reply.mode = (raw[2] >> 4) & 7;
    reply.timeout = (raw[2] & 128) != 0;
    reply.outputRad = int32_t(u32(raw.data() + 10)) *
                      (2.0 * pi) / (32768.0 * ratio);
    reply.speedRadS = int16_t(u16(raw.data() + 8)) *
                      (2.0 * pi) / (64.0 * ratio);
    reply.torqueNm = int16_t(u16(raw.data() + 6)) * ratio / 2560.0;
    reply.voltage = raw[5] * 0.5;
    reply.error = u32(raw.data() + 14);
    reply.warning = u16(raw.data() + 18) >> 13;
    return reply;
}

class Serial {
public:
    explicit Serial(const char* port);
    ~Serial();
    Serial(const Serial&) = delete;
    Serial& operator=(const Serial&) = delete;
    Reply exchange(const Command& command);

private:
    int fd_ = -1;
    void writeFrame(const Command& command);
};

}  // namespace im6014
