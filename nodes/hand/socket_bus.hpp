#pragma once
#include "hand.hpp"
#include "socket_can.hpp"

namespace devices::hands {
struct TouchMatrix {
    unsigned rows, cols, sum = 0, count = 0;
    bool mass = false;
    std::array<bool, 560> seen{};
    TouchMatrix(unsigned r, unsigned c) : rows(r), cols(c) {
        if (!r || !c || r > 28 || c > 20)
            throw std::invalid_argument("touch size");
    }
    bool accept(const can_frame &r) {
        if (r.len < 4 || r.len > 8)
            return false;
        if (r.data[1] == 0xff) {
            if (r.len == 4 || r.len == 6 || r.len == 8)
                mass = true;
        } else {
            if (r.data[1] >= rows || r.data[2] >= cols)
                return false;
            unsigned j = r.data[1] * cols + r.data[2];
            for (unsigned k = 3; k < r.len && j < rows * cols; ++k, ++j)
                if (!seen[j]) {
                    seen[j] = true;
                    ++count;
                    sum += r.data[k];
                }
        }
        return mass && count == rows * cols;
    }
};
// Call only after checking the physical adapter or creating a private vcan fixture.
class SocketBus final : public Bus {
    unsigned id;
    rh56e2::SocketCan socket;

  public:
    SocketBus(const std::string &name, const Config &c)
        : id(c.id), socket(name, c.id, Clock::now() + 500ms,
                           c.l20() ? can_filter{c.id, CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_SFF_MASK}
                                   : can_filter{CAN_EFF_FLAG | c.id, CAN_EFF_FLAG | CAN_RTR_FLAG | 0x3fffU}) {
    }
    unsigned touch(unsigned region, unsigned rows, unsigned cols) override {
        can_frame request{};
        if (region >= 6 || !rows || !cols || rows > 28 || cols > 20)
            throw std::invalid_argument("touch layout");
        request.can_id = id;
        request.len = 4;
        request.data[0] = 0xb1 + region;
        request.data[1] = rows;
        request.data[2] = cols;
        request.data[3] = 1;
        TouchMatrix matrix(rows, cols);
        if (!socket.receive_series(request, Clock::now() + 20ms, [&](const can_frame &r) {
                return r.len >= 2 && r.data[0] == request.data[0] && matrix.accept(r);
            }))
            throw std::runtime_error("incomplete touch matrix");
        return matrix.sum;
    }
    can_frame exchange(const can_frame &f, unsigned size) override {
        auto result = socket.exchange(f, size, Clock::now() + 12ms);
        if (!result)
            throw std::runtime_error("CAN response timeout");
        return *result;
    }
};
} // namespace devices::hands
