// 功能与用途：提供四路PTY假电机应答器，供原生控制器离线回归使用，不连接真实电机。
// Test-only four-channel motor emulator. Accepts inherited PTY masters only;
// never opens hardware, reads calibration or participates in deployment/run.
// A single native poll loop replies without a Python interpreter or GIL.
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
constexpr double pi = 3.14159265358979323846, ratio = 38.0 / 3;
constexpr std::size_t capacity = 65536, record_size = 30;
using Frame = std::array<uint8_t, 20>;
using Reply = std::array<uint8_t, 26>;
using Record = std::array<uint8_t, record_size>;

uint32_t u32(const uint8_t* p) {
    return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}
int16_t i16(const uint8_t* p) { return static_cast<int16_t>(uint16_t(p[0]) | uint16_t(p[1]) << 8); }
void put16(uint8_t* p, int value) { p[0] = value & 255; p[1] = (value >> 8) & 255; }
void put32(uint8_t* p, uint32_t value) { for (int i = 0; i < 4; ++i) p[i] = (value >> (i * 8)) & 255; }
// Intentionally independent of the production codec and Python table codec.
uint32_t crc(const uint8_t* data, std::size_t size) {
    uint32_t value = 0xffffffff;
    for (std::size_t at = 0; at < size; at += 4) {
        value ^= u32(data + at);
        for (int bit = 0; bit < 32; ++bit)
            value = (value << 1) ^ ((value & 0x80000000) ? 0x04c11db7 : 0);
    }
    return value;
}
double seconds() { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); }
struct Delayed { Clock::time_point due; Reply reply; };
struct Channel {
    int fd = -1, first_id = 0;
    bool follow = true, noise = false;
    double speed = 0, max_service_us = 0;
    int fault = 0;
    std::array<int, 4> foc_requests{};
    std::array<double, 4> q{};
    std::vector<uint8_t> input;
    std::vector<Record> records;
    std::deque<Delayed> delayed;

    void write(const Reply& raw) {
        std::array<uint8_t, 57> output{};
        std::size_t size = 0;
        if (noise) {
            std::copy_n("noise", 5, output.begin());
            std::copy(raw.begin(), raw.end(), output.begin() + 5);
            output[30] ^= 1; size = 31;
        }
        std::copy(raw.begin(), raw.end(), output.begin() + size); size += raw.size();
        const auto count = ::write(fd, output.data(), size);
        if (count != static_cast<ssize_t>(size))
            throw std::runtime_error("PTY reply write failed/short; test reader is not draining replies");
    }
    void accept(const Frame& frame) {
        const auto begin = Clock::now();
        if (frame[0] != 0xfe || frame[1] != 0xee || crc(frame.data(), 16) != u32(frame.data() + 16))
            throw std::runtime_error("invalid command header/CRC from controller");
        const int id = frame[2] & 15, mode = (frame[2] >> 4) & 7;
        if (records.size() == capacity) throw std::runtime_error("emulator frame buffer full");
        Record record{};
        const double when = seconds();
        static_assert(sizeof(double) == 8, "test record requires 64-bit double");
        std::memcpy(record.data(), &when, 8); record[8] = id; record[9] = mode;
        std::copy(frame.begin(), frame.end(), record.begin() + 10); records.push_back(record);
        const int slot = id - first_id;
        if (slot < 0 || slot >= 4) {
            if (mode) throw std::runtime_error("FOC sent to unmapped motor ID");
            return;
        }
        const double target = static_cast<int32_t>(u32(frame.data() + 8)) * 2 * pi / (32768 * ratio);
        const double tau = i16(frame.data() + 4) * ratio / 2560;
        const double kp = i16(frame.data() + 12) * ratio * ratio / 12800;
        if (mode) ++foc_requests[slot]; else foc_requests[slot] = 0;
        const bool stopped_echo=mode&&((fault==5&&foc_requests[slot]<=3)||fault==6||fault==8);
        const int reported_mode=stopped_echo?0:(mode&&fault==7?2:mode);
        const double torque = reported_mode==1 ? tau + kp * (target - q[slot]) : 0;
        if (reported_mode==1 && follow) {
            if(kp>0)q[slot]=target;
            // Test-only first-order response, not a robot dynamics model.
            // q is ignored by a zero-Kp drive; pure torque must not teleport
            // the encoder to the placeholder position command.
            else q[slot]+=std::clamp(tau*.02,-.2,.2);
        }
        Reply raw{}; raw[0] = 0xfc; raw[1] = 0xee; raw[2] = id | (reported_mode << 4);
        raw[3] = raw[4] = 30; raw[5] = 96;
        put16(raw.data() + 6, std::lround(std::clamp(torque, -31.0, 31.0) / ratio * 2560));
        put16(raw.data() + 8, std::lround(speed * ratio * 64 / (2 * pi)));
        put32(raw.data() + 10, static_cast<int32_t>(std::lround(q[slot] * ratio * 32768 / (2 * pi))));
        if (mode && (fault == 1 || fault == 8)) put32(raw.data() + 14, 1);
        if (mode && fault == 2) raw[2] = 14 | (mode << 4);
        put32(raw.data() + 22, crc(raw.data() + 2, 20));
        if (!mode) delayed.clear(); // STOP must not wait behind injected FOC delay.
        if (mode && fault == 3) return;
        if (mode && fault == 4) delayed.push_back({begin + std::chrono::milliseconds(12), raw});
        else write(raw);
        max_service_us = std::max(max_service_us, std::chrono::duration<double, std::micro>(Clock::now() - begin).count());
    }
    void read() {
        uint8_t bytes[4096];
        for (;;) {
            const auto n = ::read(fd, bytes, sizeof(bytes));
            if (n < 0 && errno == EINTR) continue;
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
            if (n <= 0) throw std::runtime_error("PTY read failed/disconnected");
            input.insert(input.end(), bytes, bytes + n);
            std::size_t at = 0;
            while (input.size() - at >= 20) {
                Frame frame{}; std::copy_n(input.begin() + at, 20, frame.begin());
                accept(frame); at += 20;
            }
            input.erase(input.begin(), input.begin() + at);
        }
    }
};
void send(int fd, const void* bytes, std::size_t size) {
    if (::send(fd, bytes, size, MSG_NOSIGNAL) != static_cast<ssize_t>(size))
        throw std::runtime_error("test control reply failed");
}
void send(int fd, const std::string& text) { send(fd, text.data(), text.size()); }

bool control(int fd, std::array<Channel, 4>& channels) {
    char buffer[256]; const auto n = ::recv(fd, buffer, sizeof(buffer), 0);
    if (n == 0) return false;
    if (n < 0) throw std::runtime_error("test control read failed");
    std::istringstream request(std::string(buffer, n)); std::string command; request >> command;
    if (command == "PING") { send(fd, "OK"); return true; }
    if (command == "QUIT") { send(fd, "OK"); return false; }
    if (command == "STATS") {
        std::ostringstream out; out << "{\"channels\":[";
        for (int i = 0; i < 4; ++i) {
            if (i) out << ',';
            out << "{\"frames\":" << channels[i].records.size()
                << ",\"max_native_service_us\":" << channels[i].max_service_us << '}';
        }
        out << "]}"; send(fd, out.str()); return true;
    }
    int ch = -1; if (!(request >> ch) || ch < 0 || ch > 3) throw std::runtime_error("invalid test channel");
    auto& c = channels[ch];
    if (command == "Q") {
        std::ostringstream out; out << std::setprecision(17);
        for (double q : c.q) out << q << ' ';
        send(fd, out.str());
    } else if (command == "P") {
        int id = -1; double q = 0;
        if (!(request >> id >> q) || id < c.first_id || id >= c.first_id + 4 || !std::isfinite(q))
            throw std::runtime_error("invalid test position");
        c.q[id - c.first_id] = q; send(fd, "OK");
    } else if (command == "FLAGS") {
        int follow = 0, noise = 0, fault = -1; double speed = 0;
        if (!(request >> follow >> noise >> speed >> fault) || fault < 0 || fault > 8 || !std::isfinite(speed))
            throw std::runtime_error("invalid test fault flags");
        c.follow = follow; c.noise = noise; c.speed = speed; c.fault = fault; send(fd, "OK");
    } else if (command == "FRAMES") {
        std::size_t start = 0;
        if (!(request >> start) || start > c.records.size()) throw std::runtime_error("invalid test record cursor");
        const auto count = std::min<std::size_t>(128, c.records.size() - start);
        std::array<uint8_t, 9 + 128 * record_size> out{};
        out[0] = 'F'; put32(out.data() + 1, c.records.size()); put32(out.data() + 5, count);
        for (std::size_t i = 0; i < count; ++i)
            std::copy(c.records[start + i].begin(), c.records[start + i].end(), out.begin() + 9 + i * record_size);
        send(fd, out.data(), 9 + count * record_size);
    } else throw std::runtime_error("unknown test control command");
    return true;
}
} // namespace

int main(int argc, char** argv) {
    try {
        if (argc != 6) throw std::runtime_error("test helper requires control FD and four inherited PTY master FDs");
        const int control_fd = std::stoi(argv[1]);
        std::array<Channel, 4> channels;
        for (int ch = 0; ch < 4; ++ch) {
            auto& c = channels[ch]; c.fd = std::stoi(argv[ch + 2]); c.first_id = ch < 2 ? 1 : 5;
            unsigned pty_number = 0;
            if (::ioctl(c.fd, TIOCGPTN, &pty_number) != 0) throw std::runtime_error("refusing non-PTY descriptor");
            if (::fcntl(c.fd, F_SETFL, ::fcntl(c.fd, F_GETFL) | O_NONBLOCK) != 0)
                throw std::runtime_error("cannot set nonblocking PTY master");
            c.input.reserve(4096); c.records.reserve(capacity);
            for (int slot = 0; slot < 4; ++slot) c.q[slot] = 2 + (4 * ch + slot) * .1 + (slot % 2 ? -.015 : .015);
        }
        bool running = true;
        while (running) {
            std::array<pollfd, 5> fds{};
            for (int ch = 0; ch < 4; ++ch) fds[ch] = {channels[ch].fd, POLLIN, 0};
            fds[4] = {control_fd, POLLIN, 0};
            bool delayed = false;
            for (const auto& c : channels) delayed = delayed || !c.delayed.empty();
            if (::poll(fds.data(), fds.size(), delayed ? 1 : -1) < 0) {
                if (errno == EINTR) continue;
                throw std::runtime_error("test poll failed");
            }
            // Drain motor requests before one short inspection/fault command.
            for (int ch = 0; ch < 4; ++ch) {
                if (fds[ch].revents & POLLIN) channels[ch].read();
                if (fds[ch].revents & (POLLERR | POLLHUP | POLLNVAL)) throw std::runtime_error("test PTY disconnected");
                auto& c = channels[ch];
                while (!c.delayed.empty() && c.delayed.front().due <= Clock::now()) {
                    c.write(c.delayed.front().reply); c.delayed.pop_front();
                }
            }
            if (fds[4].revents & POLLIN) running = control(control_fd, channels);
            if (fds[4].revents & (POLLERR | POLLHUP | POLLNVAL)) break;
        }
        return 0;
    } catch (const std::exception& e) { std::cerr << "PTY motor emulator: " << e.what() << '\n'; return 1; }
}
