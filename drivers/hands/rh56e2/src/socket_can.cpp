#include "socket_can.hpp"
#include "rh56e2.hpp"

#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstddef>
#include <stdexcept>
#include <system_error>
#include <thread>

namespace rh56e2 {
namespace {

[[noreturn]] void throw_errno(const char* context) {
    throw std::system_error(errno, std::generic_category(), context);
}

void wait_for_retry(Deadline deadline) {
    std::this_thread::sleep_until(std::min(deadline, Clock::now() + std::chrono::milliseconds(2)));
}

void lock_device(int fd, unsigned index, int hand_id, Deadline deadline) {
    // The abstract address is local to the network namespace and disappears on close.
    // It coordinates CLI processes without a persistent lock file.
    const auto name = "rh56e2." + std::to_string(index) + "." + std::to_string(hand_id);
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::copy(name.begin(), name.end(), address.sun_path + 1);
    const auto size = static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + 1 + name.size());

    while (Clock::now() < deadline) {
        if (bind(fd, reinterpret_cast<const sockaddr*>(&address), size) == 0) {
            return;
        }
        if (errno != EADDRINUSE && errno != EINTR) {
            throw_errno("locking CAN hand");
        }
        wait_for_retry(deadline);
    }
    throw std::runtime_error("CAN hand is busy: timed out waiting for another rh56e2 command");
}

bool receive_frame(int fd, can_frame& frame) {
    const auto length = recv(fd, &frame, sizeof(frame), 0);
    if (length < 0 && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
        throw_errno("receiving CAN reply");
    }
    return length == sizeof(frame);
}

}  // namespace

SocketCan::SocketCan(const std::string& interface, int hand_id, Deadline deadline,
                     std::optional<can_filter> device_filter)
    : fixed_filter_(device_filter.has_value()) {
    const auto index = if_nametoindex(interface.c_str());
    if (index == 0) {
        const int interface_error = errno;
        throw std::system_error(interface_error, std::generic_category(), "finding interface " + interface);
    }

    lock_fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (lock_fd_ < 0) {
        throw_errno("opening CAN hand lock");
    }
    try {
        lock_device(lock_fd_, index, hand_id, deadline);
        fd_ = socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, CAN_RAW);
        if (fd_ < 0) {
            throw_errno("opening SocketCAN");
        }
        const auto* filter = device_filter ? &*device_filter : nullptr;
        if (setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filter, filter ? sizeof(*filter) : 0) < 0) {
            throw_errno("initializing CAN receive filter");
        }

        sockaddr_can address{};
        address.can_family = AF_CAN;
        address.can_ifindex = static_cast<int>(index);
        if (bind(fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0) {
            const int bind_error = errno;
            throw std::system_error(bind_error, std::generic_category(), "binding " + interface);
        }
    } catch (...) {
        if (fd_ >= 0) {
            close(fd_);
        }
        close(lock_fd_);
        throw;
    }
}

SocketCan::~SocketCan() {
    close(fd_);
    close(lock_fd_);
}

void SocketCan::send(const can_frame& frame, Deadline deadline) const {
    while (Clock::now() < deadline) {
        const auto length = write(fd_, &frame, sizeof(frame));
        if (length == sizeof(frame)) {
            return;
        }
        if (length >= 0) {
            throw std::runtime_error("short CAN frame write");
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != ENOBUFS) {
            throw_errno("sending CAN frame");
        }
        wait_for_retry(deadline);
    }
    throw std::system_error(std::make_error_code(std::errc::timed_out), "sending CAN frame");
}

std::optional<can_frame> SocketCan::exchange(const can_frame& request, unsigned reply_length,
                                             Deadline deadline, FrameValidator valid) const {
    std::optional<can_frame> result;
    receive_series(request, deadline, [&](const can_frame& reply) {
        const bool matches = reply_length == 0 ? is_write_ack(request, reply) : reply.len == reply_length;
        if (!matches || (valid && !valid(reply))) return false;
        result = reply;
        return true;
    });
    return result;
}

bool SocketCan::receive_series(const can_frame& request, Deadline deadline,
                              const std::function<bool(const can_frame&)>& consume) const {
    // CAN_ERR_FLAG in the mask would select the kernel's error-frame filter list.
    const can_filter filter{request.can_id, CAN_EFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG};
    if (!fixed_filter_ && setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0) {
        throw_errno("setting receive filter");
    }

    can_frame reply{};
    // Discard frames queued under the old filter or already received before this request.
    while (Clock::now() < deadline && receive_frame(fd_, reply)) {
    }
    send(request, deadline);

    while (true) {
        const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
        if (remaining.count() <= 0) {
            break;
        }
        pollfd poll_fd{fd_, POLLIN, 0};
        const int ready = poll(&poll_fd, 1, static_cast<int>(remaining.count()));
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw_errno("waiting for CAN reply");
        }
        if (ready == 0 || Clock::now() >= deadline) {
            break;
        }
        if (poll_fd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            throw std::runtime_error("SocketCAN receive error");
        }
        if (!receive_frame(fd_, reply) || reply.can_id != request.can_id) {
            continue;
        }
        if (consume(reply)) return true;
    }
    return false;
}

}  // namespace rh56e2
