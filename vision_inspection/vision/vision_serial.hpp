#pragma once

#include "vision_link.hpp"
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <optional>
#include <random>

namespace vision_link {

// 纯状态机：使用单调毫秒时间，测试无需串口或相机。
class Handshake {
public:
    explicit Handshake(std::uint32_t session) : session_(session) {}
    std::uint32_t session() const { return session_; }
    bool online(std::uint64_t now) const { return last_ && now - seenAt_ < kStatusOfflineMs; }
    bool canTrack() const { return bound_ && !protocolError_; }
    bool lowLatency() const { return canTrack() && low_; }
    bool legacy() const { return legacy_; }
    const std::optional<F407Status>& status() const { return last_; }
    const char* phase(std::uint64_t now) const {
        if (!online(now)) return "OFFLINE";
        if (protocolError_) return "PROTOCOL_ERROR";
        if (bound_) return low_ ? "LOW_LATENCY" : "BOUND";
        return pending_ ? "REBIND" : "WAIT_ALLOW";
    }
    // 仅显式手动兜底、且从未收到 STATUS 时调用；不是对端绑定确认。
    bool enableLegacy(std::uint64_t now) {
        if (last_ || lastHello_) return false;
        lastHello_ = now; bound_ = legacy_ = true;
        return true;
    }
    template<class NextSession> void observe(const F407Status& s, std::uint64_t now, NextSession next) {
        if (last_ && !online(now)) pending_ = false;
        const bool reset = last_ && s.uptimeMs < last_->uptimeMs;
        const bool newReject = !last_ || reset || last_->rejected != s.rejected || last_->reject != s.reject;
        last_ = s; seenAt_ = now; legacy_ = false;
        if (reset) { bound_ = pending_ = low_ = protocolError_ = false; }
        if (newReject && (s.reject == Reject::Field || s.reject == Reject::TypeOrLength || s.reject == Reject::Tile))
            protocolError_ = true;
        const bool match = (s.flags & SessionValid) && s.boundSession == session_;
        const bool allow = s.state == F407State::Stop && (s.flags & AllowHello) && !(s.flags & FinishPending);
        const bool rejectedSession = newReject && (s.reject == Reject::SessionMismatch || s.reject == Reject::Sequence);
        if (!protocolError_ && allow && ((!match && !pending_) || (match && reset) ||
                                       (rejectedSession && !pending_))) {
            const auto newId = next(session_, s.boundSession);
            if (!newId || newId == session_ || newId == s.boundSession)
                throw std::logic_error("Invalid replacement session");
            session_ = newId; pending_ = true; bound_ = low_ = false;
        } else if (match && !reset) {
            bound_ = true; pending_ = false;
            if (s.reject == Reject::Age || (s.obsAgeMs != kNoObservation && s.obsAgeMs > 160)) low_ = true;
            // 只有对端真的报来一个可接受的年龄样本才退出降级；
            // 无观测（0xFFFF）说明拿不到证据，继续保守降级。
            else if (s.obsAgeMs != kNoObservation && s.obsAgeMs <= 160) low_ = false;
        } else {
            bound_ = low_ = false;
            if (!allow) pending_ = false;
        }
    }
    bool helloDue(std::uint64_t now) const {
        return online(now) && pending_ && !protocolError_ && last_->state == F407State::Stop &&
               (last_->flags & AllowHello) && !(last_->flags & FinishPending) &&
               (!lastHello_ || now - *lastHello_ >= kHelloRetryMs);
    }
    void helloAttempted(std::uint64_t now) { lastHello_ = now; }
private:
    std::uint32_t session_;
    std::optional<F407Status> last_;
    std::optional<std::uint64_t> lastHello_;
    std::uint64_t seenAt_ = 0;
    bool bound_ = false, pending_ = false, legacy_ = false, low_ = false, protocolError_ = false;
};

// 业务帧（TYPE=1 观测、TYPE=2 数独块）的统一发送判据。
// TYPE=1 与 TYPE=2 必须走同一个函数，避免两处逻辑漂移：
// 未绑定或已进入 PROTOCOL_ERROR 时一律不发，否则 F407 会以 reject=3 拒绝，
// 而 reject=3 又会反过来触发多余的重绑。
inline bool maySendBusiness(const Handshake& handshake) { return handshake.canTrack(); }

// 串口读写均由主线程调用；相机线程不持有串口，避免帧交错。
class SerialSender {
public:
    SerialSender(const std::string& device, std::uint32_t session)
        : session_(session) {
        if (device.empty() || session == 0) throw std::invalid_argument("Serial device and nonzero session are required");
        fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) throw std::runtime_error("Cannot open vision UART " + device + ": " + std::string(std::strerror(errno)));
        if (!::isatty(fd_)) {
            close();
            throw std::runtime_error("Vision UART is not a TTY: " + device +
                                     " (check /dev/ttyS*, /dev/ttyUSB*, or the UART overlay)");
        }
        termios tty{};
        if (tcgetattr(fd_, &tty) != 0) {
            const int err = errno;
            close();
            throw std::runtime_error("tcgetattr failed on " + device + ": " + std::string(std::strerror(err)));
        }
        cfmakeraw(&tty);
        cfsetispeed(&tty, B115200);
        cfsetospeed(&tty, B115200);
        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cflag &= ~CSTOPB;
        tty.c_cflag &= ~PARENB;
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS8;
#ifdef CRTSCTS
        tty.c_cflag &= ~CRTSCTS;
#endif
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 0;
        if (tcsetattr(fd_, TCSANOW, &tty) != 0) { close(); throw std::runtime_error("tcsetattr failed"); }
        tcflush(fd_, TCIOFLUSH);
    }

    SerialSender(const SerialSender&) = delete;
    SerialSender& operator=(const SerialSender&) = delete;
    ~SerialSender() { close(); }

    void setSession(std::uint32_t session) {
        if (!session) throw std::invalid_argument("Vision session must be nonzero");
        if (session != session_) { session_ = session; sequence_ = 1; }
    }
    void sendCameraStatus(bool streaming) { writeAll(encodeCameraStatus(session_, streaming)); }

    // 有界非阻塞读取，跨调用保留残帧，遇到坏帧滑动一字节重新同步。
    template<class Handler> void readStatus(Handler handler) {
        std::array<std::uint8_t, 512> incoming{};
        const auto n = ::read(fd_, incoming.data(), incoming.size());
        if (n <= 0) {
            if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
                throw std::runtime_error("Vision UART read failed: " + std::string(std::strerror(errno)));
            return;
        }
        rx_.insert(rx_.end(), incoming.begin(), incoming.begin() + n);
        std::size_t pos = 0;
        while (rx_.size() - pos >= 2) {
            const auto* p = rx_.data() + pos;
            if (p[0] != kStatusSync0 || p[1] != kStatusSync1) { ++pos; continue; }
            if (rx_.size() - pos < 6) break;
            // 帧长随版本不同：v1=36、v2=38，必须先按 version 定长再判断完整。
            std::size_t frameSize = 0, payloadSize = 0;
            if (p[2] == kStatusVersionV1) { frameSize = kStatusFrameSize; payloadSize = kStatusPayloadSize; }
            else if (p[2] == kStatusVersionV2) { frameSize = kStatusV2FrameSize; payloadSize = kStatusV2PayloadSize; }
            else if (p[2] == kStatusVersionV3) { frameSize = kStatusV3FrameSize; payloadSize = kStatusV3PayloadSize; }
            else { ++pos; continue; }
            if (p[3] != kTypeStatus || readU16(p + 4) != payloadSize) { ++pos; continue; }
            if (rx_.size() - pos < frameSize) break;
            F407Status status;
            if (!decodeStatus(p, frameSize, status)) { ++pos; continue; }
            pos += frameSize;
            handler(status);
        }
        rx_.erase(rx_.begin(), rx_.begin() + pos);
    }

    // One-shot HELLO. Caller is responsible for ensuring the F407 is physically in STOP.
    void sendHello() { writeAll(encodeHello(session_)); }

    // Send current track/element observation and advance the shared business sequence.
    void sendTrack(std::uint16_t processingAgeMs, const TrackObservation& observation) {
        const auto frame = encodeTrack(sequence_, session_, processingAgeMs, observation);
        writeAll(frame);
        sequence_ = static_cast<std::uint16_t>(sequence_ + 1);
    }

    // Send one 3x3 Sudoku tile using the same session-wide sequence.
    void sendTile(std::uint16_t processingAgeMs, std::uint8_t tileIndex,
                  const std::array<std::uint8_t, 9>& cells) {
        const auto frame = encodeTile(sequence_, session_, processingAgeMs, tileIndex, cells);
        writeAll(frame);
        sequence_ = static_cast<std::uint16_t>(sequence_ + 1);
    }

private:
    void close() {
        if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
    }

    void writeAll(const std::vector<std::uint8_t>& bytes) {
        std::size_t offset = 0;
        while (offset < bytes.size()) {
            const ssize_t n = ::write(fd_, bytes.data() + offset, bytes.size() - offset);
            if (n > 0) { offset += static_cast<std::size_t>(n); continue; }
            if (n < 0 && errno == EINTR) continue;
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                // Never wait indefinitely behind a stale vision queue.
                throw std::runtime_error("Vision UART would block; drop frame rather than queue stale data");
            }
            throw std::runtime_error("Vision UART write failed: " + std::string(std::strerror(errno)));
        }
    }

    std::vector<std::uint8_t> rx_;
    int fd_ = -1;
    std::uint32_t session_;
    std::uint16_t sequence_ = 1; // HELLO uses seq=0; business frames start at 1.
};

} // namespace vision_link
