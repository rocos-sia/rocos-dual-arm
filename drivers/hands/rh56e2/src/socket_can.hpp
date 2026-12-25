#pragma once

#include <linux/can.h>

#include <chrono>
#include <optional>
#include <functional>
#include <string>

namespace rh56e2 {

using Clock = std::chrono::steady_clock;
using Deadline = Clock::time_point;
using FrameValidator = bool (*)(const can_frame&);

class SocketCan {
public:
    // Optional fixed device filter avoids changing kernel filters in the control loop.
    // Responses are still verified against the complete CAN ID for each transaction.
    SocketCan(const std::string& interface, int hand_id, Deadline deadline,
              std::optional<can_filter> device_filter = std::nullopt);
    ~SocketCan();

    SocketCan(const SocketCan&) = delete;
    SocketCan& operator=(const SocketCan&) = delete;

    void send(const can_frame& frame, Deadline deadline) const;
    bool receive_series(const can_frame& request, Deadline deadline,
                        const std::function<bool(const can_frame&)>& consume) const;
    // Zero requests a write ACK (empty or 0x02). Other lengths are exact.
    std::optional<can_frame> exchange(const can_frame& request, unsigned reply_length,
                                      Deadline deadline, FrameValidator valid = nullptr) const;

private:
    int fd_ = -1;
    int lock_fd_ = -1;
    const bool fixed_filter_;
};

}  // namespace rh56e2
