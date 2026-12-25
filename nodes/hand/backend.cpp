#include "hand.hpp"
#include "rh56e2.hpp"
#include <algorithm>
#include <iostream>
namespace devices::hands {
namespace {
using namespace rh56e2;
using Pose = std::array<double, 32>;
void require(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}
// Device v1 omits four unused positions from the vendor's 20-entry layout.
constexpr int slots[5][6] = {{10, 5, 0, -1, -1, 11},
                             {6, -1, 1, -1, -1, 12},
                             {7, -1, 2, -1, -1, 13},
                             {8, -1, 3, -1, -1, 14},
                             {9, -1, 4, -1, -1, 15}};

class Hand final : public Backend {
    Config c;
    std::unique_ptr<Bus> bus;
    Pose origin{};
    int64_t health_due = 0;
    bool failed = false;
    unsigned peak = 0;
    unsigned region = 0;
    std::array<int64_t, 6> touch_times{};
    std::array<unsigned, 6> totals{};
    int64_t last_aux = 0;
    void auxiliary(State &s) {
        if (!c.read_aux)
            return;
        const auto stamp = now();
        if (c.l20()) {
            if (!c.touch_type)
                return;
            const bool palm = region == 5, large = c.touch_type == 5;
            unsigned rows = large ? (palm ? 28 : 23) : (palm ? 14 : 12);
            unsigned cols = large ? (palm ? 20 : 9) : (palm ? 16 : 6);
            totals[region] = bus->touch(region, rows, cols);
            touch_times[region] = stamp;
            region = (region + 1) % 6;
            auto oldest = *std::min_element(touch_times.begin(), touch_times.end());
            s.tactile(totals);
            s.tactile_count(6);
            s.auxiliary_ns(oldest);
            s.tactile_valid(oldest > 0);
        } else if (!s.current_valid() || stamp - last_aux >= 200 * ms) {
            for (unsigned i = 0; i < c.resource.dof; ++i) {
                auto channel = c.schedule.order[i];
                s.current()[i] = word_value(read_rh(Register::current, channel), true);
                s.force()[i] = word_value(read_rh(Register::force, channel), true);
            }
            last_aux = stamp;
            s.auxiliary_ns(stamp);
            s.current_valid(true);
            s.force_valid(true);
        }
    }
    can_frame l20(unsigned cmd, unsigned size = 6, const Pose *q = nullptr) {
        can_frame f{};
        f.can_id = c.id;
        f.len = q ? 7 : 1;
        f.data[0] = cmd;
        if (q)
            for (int j = 0; j < 6; ++j) {
                const int k = slots[cmd - 0x41][j];
                if (k >= 0)
                    f.data[1 + j] = (*q)[c.native_to_public[k]];
            }
        auto reply = bus->exchange(f, size + 1);
        require(reply.can_id == c.id && reply.len == size + 1 && reply.data[0] == cmd,
                "L20 mismatched response");
        return reply;
    }
    can_frame read_rh(Register reg, std::optional<size_t> channel = {}) {
        auto f = make_read_request(c.id, reg, channel);
        auto reply = bus->exchange(f, f.data[0]);
        require(reply.can_id == f.can_id && reply.len == f.data[0], "RH56E2 mismatched response");
        return reply;
    }
    void health() {
        unsigned hottest = 0;
        auto check = [&](unsigned error, unsigned temp) {
            require(!error, "hand fault");
            require(temp > 0 && temp < 100, "invalid temperature");
            hottest = std::max(hottest, temp);
        };
        if (c.l20()) {
            for (int i = 0; i < 5; ++i) {
                auto err = l20(0x59 + i), temp = l20(0x61 + i);
                for (int j = 0; j < 6; ++j)
                    if (slots[i][j] >= 0)
                        check(err.data[j + 1], temp.data[j + 1]);
            }
        } else {
            auto err = read_rh(Register::error), temp = read_rh(Register::temperature);
            for (int j = 0; j < 6; ++j)
                check(err.data[j], temp.data[j]);
        }
        if (peak != hottest) {
            peak = hottest;
            std::clog << c.resource.name << " peak_c=" << peak << '\n';
        }
        require(c.schedule.read_only || peak < 40, "motion paused at 40 C");
        health_due = now() + 200 * ms;
    }

  public:
    Hand(const Config &cfg, std::unique_ptr<Bus> b) : c(cfg), bus(std::move(b)) {
        if (c.l20()) {
            auto identify = [&](unsigned cmd, std::initializer_list<unsigned char> expected) {
                auto f = l20(cmd, expected.size());
                require(std::equal(expected.begin(), expected.end(), f.data + 1), "unexpected L20 identity");
            };
            identify(0xc3, {0x28});
            identify(0xc4, {10, 1, 0});
            identify(0xc1, {4, 0, 1});
            identify(0xc2, {1, 0, 10});
        }
        health();
    }
    void start(State &s) override {
        failed = true;
        require(!c.schedule.read_only, "read-only");
        if (!c.l20())
            for (unsigned i = 0; i < 6; ++i)
                if (c.mode != Mode::index || i == 2)
                    require(word_value(read_rh(Register::speed, i)) == int(c.speed),
                            "RH56E2 speed differs from YAML");
        health_due = 0;
        sample(s);
        failed = true;
        origin = s.actual();
        if (c.mode == Mode::index)
            require(c.l20() ? origin[c.native_to_public[1]] >= 245 : origin[c.native_to_public[2]] >= 990,
                    "index must start open");
        s.reference(origin);
        s.session(s.generation());
        failed = false;
    }
    void sample(State &s) override {
        failed = true;
        auxiliary(s);
        if (now() >= health_due)
            health();
        Pose actual{};
        auto stamp = now();
        if (c.l20()) {
            for (int i = 0; i < 5; ++i) {
                auto reply = l20(0x41 + i);
                for (int j = 0; j < 6; ++j)
                    if (slots[i][j] >= 0)
                        actual[c.native_to_public[slots[i][j]]] = reply.data[j + 1];
            }
        } else {
            for (int i = 0; i < 6; ++i) {
                auto f = read_rh(Register::position, i);
                require(valid_position_payload(f), "RH56E2 invalid position");
                actual[c.native_to_public[i]] = word_value(f);
            }
        }
        if (c.mode == Mode::index)
            require(c.l20() ? actual[c.native_to_public[1]] >= 210 : actual[c.native_to_public[2]] >= 880,
                    "index feedback outside test range");
        s.actual(actual);
        s.valid(true);
        s.stamp_ns(stamp);
        failed = false;
    }
    void send(const Target &t, State &s) override {
        failed = true;
        s.attempted(t.seq());
        s.written_mask(0);
        require(!c.schedule.read_only, "read-only");
        bool index = c.mode == Mode::index;
        if (index) {
            unsigned k = c.native_to_public[c.l20() ? 1 : 2];
            for (unsigned i = 0; i < c.resource.dof; ++i)
                if (i != k)
                    require(t.q()[i] == origin[i], "index-only mode");
            require(t.q()[k] >= (c.l20() ? 225 : 900), "index target outside test range");
        }
        for (unsigned i = 0; i < (c.l20() ? 5U : 6U); ++i) {
            if (index && i != (c.l20() ? 1U : 2U))
                continue;
            require(running() && now() < t.expires_ns(), "interrupted or expired during write");
            unsigned mask = 0;
            if (c.l20()) {
                l20(0x41 + i, 6, &t.q());
                for (int k : slots[i])
                    if (k >= 0)
                        mask |= 1U << c.native_to_public[k];
            } else {
                auto f = make_write(c.id, Setting::position, i, t.q()[c.native_to_public[i]]);
                require(is_write_ack(f, bus->exchange(f, 0)), "RH56E2 write not confirmed");
                mask = 1U << c.native_to_public[i];
            }
            s.written_mask(s.written_mask() | mask);
        }
        s.reference(t.q());
        s.submitted_ns(now());
        s.applied(t.seq());
        s.first_applied(t.seq());
        failed = false;
    }
    bool stop(bool finish, State &s) override {
        // No retries, reversal or speed writes on stop. Only confirm the end of submission.
        if (failed)
            return false;
        sample(s);
        s.normal(finish);
        return true;
    }
};
} // namespace
std::unique_ptr<Backend> make_backend(const Config &cfg, std::unique_ptr<Bus> bus) {
    if (cfg.generic())
        return generic_simulation(cfg);
    return std::make_unique<Hand>(cfg, std::move(bus));
}
} // namespace devices::hands
