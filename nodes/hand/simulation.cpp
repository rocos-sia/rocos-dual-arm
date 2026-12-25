#include "hand.hpp"
#include "rh56e2.hpp"
#include <algorithm>
namespace devices::hands {
namespace {
// Instantaneous position register model. No device, socket or motor dynamics.
class Simulation final : public Bus {
    Config c;
    std::array<std::array<unsigned char, 6>, 5> fingers{};
    std::array<int, 6> angles{985, 320, 999, 1000, 1000, 1000};

  public:
    explicit Simulation(const Config &cfg) : c(cfg) {
        for (auto &f : fingers)
            f = {128, 0, 252, 0, 0, 250};
        fingers[0] = {255, 171, 253, 0, 0, 254};
    }
    unsigned touch(unsigned region, unsigned rows, unsigned cols) override {
        return (region + 1) * rows * cols;
    }
    can_frame exchange(const can_frame &f, unsigned) override {
        using namespace rh56e2;
        can_frame r{};
        r.can_id = f.can_id;
        if (c.l20()) {
            unsigned cmd = f.data[0];
            r.data[0] = cmd;
            r.len = 7;
            if (cmd >= 0x41 && cmd <= 0x45) {
                auto &row = fingers[cmd - 0x41];
                if (f.len == 7)
                    std::copy_n(f.data + 1, 6, row.begin());
                std::copy(row.begin(), row.end(), r.data + 1);
            } else if (cmd >= 0x61 && cmd <= 0x65)
                std::fill_n(r.data + 1, 6, 32);
            else if (cmd == 0xc3) {
                r.len = 2;
                r.data[1] = c.id;
            } else if (cmd == 0xc4) {
                r.len = 4;
                r.data[1] = 10;
                r.data[2] = 1;
            } else if (cmd == 0xc1) {
                r.len = 4;
                r.data[1] = 4;
                r.data[3] = 1;
            } else if (cmd == 0xc2) {
                r.len = 4;
                r.data[1] = 1;
                r.data[3] = 10;
            } else if (cmd < 0x59 || cmd > 0x5d)
                throw std::runtime_error("unexpected L20 command");
            return r;
        }
        for (unsigned i = 0; i < 6; ++i) {
            if (f.can_id == make_write(c.id, Setting::position, i, 0).can_id) {
                angles[i] = word_value(f);
                r.len = 1;
                r.data[0] = 2;
                return r;
            }
            const bool current = f.can_id == make_read_request(c.id, Register::current, i).can_id;
            if (current || f.can_id == make_read_request(c.id, Register::force, i).can_id) {
                int value = current ? -int(i + 1) : int(i + 20);
                r.len = 2;
                r.data[0] = value & 255;
                r.data[1] = (value >> 8) & 255;
                return r;
            }
            bool speed = f.can_id == make_read_request(c.id, Register::speed, i).can_id;
            if (speed || f.can_id == make_position_request(c.id, i).can_id) {
                int value = speed ? int(c.speed) : angles[i];
                r.len = 2;
                r.data[0] = value & 255;
                r.data[1] = value >> 8;
                return r;
            }
        }
        r.len = 6;
        if (f.can_id == make_read_request(c.id, Register::temperature, {}).can_id)
            std::fill_n(r.data, 6, 35);
        else if (f.can_id != make_read_request(c.id, Register::error, {}).can_id)
            throw std::runtime_error("unexpected RH56E2 command");
        return r;
    }
};
} // namespace
class Generic final : public Backend {
    Config cfg;
    std::array<double, 32> position{};

  public:
    explicit Generic(const Config &c) : cfg(c) {
        for (unsigned i = 0; i < c.resource.dof; ++i)
            position[i] = i % (c.resource.maximum + 1);
    }
    void sample(State &s) override {
        for (unsigned i = 0; i < cfg.resource.dof; ++i)
            s.actual()[i] = position[cfg.schedule.order[i]];
        s.stamp_ns(now());
        s.valid(true);
    }
    void start(State &s) override {
        sample(s);
        s.reference(s.actual());
        s.session(s.generation());
    }
    void send(const Target &t, State &s) override {
        s.attempted(t.seq());
        s.written_mask(0);
        for (unsigned i = 0; i < cfg.resource.dof; ++i) {
            position[cfg.schedule.order[i]] = t.q()[i];
            s.written_mask(s.written_mask() | (1U << i));
        }
        s.reference(t.q());
        s.submitted_ns(now());
        s.applied(t.seq());
        s.first_applied(t.seq());
    }
    bool stop(bool finish, State &s) override {
        sample(s);
        s.normal(finish);
        return true;
    }
};
std::unique_ptr<Backend> generic_simulation(const Config &c) {
    if (c.mode != Mode::sim || !c.generic())
        throw std::invalid_argument("simulation only");
    return std::make_unique<Generic>(c);
}
std::unique_ptr<Bus> simulated_bus(const Config &cfg) {
    return std::make_unique<Simulation>(cfg);
}
} // namespace devices::hands
