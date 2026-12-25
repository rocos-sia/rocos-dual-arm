#include "device.hpp"
#include <iostream>

namespace devices {
class MockHand final : public Backend {
    std::array<double, 32> position_{};
    uint64_t partial_at_;

  public:
    explicit MockHand(uint64_t partial) : partial_at_(partial) {}
    void start(State &s) override {
        s.session(s.generation());
        s.reference(position_);
        sample(s);
    }
    void sample(State &s) override {
        s.stamp_ns(now());
        s.actual(position_);
        s.valid(true);
    }
    void send(const Target &t, State &s) override {
        s.attempted(t.seq());
        s.written_mask(0);
        for (unsigned i = 0; i < t.dof(); ++i) {
            if (partial_at_ && t.seq() >= partial_at_ && i == t.dof() / 2)
                throw std::runtime_error("injected partial hand write");
            position_[i] = t.q()[i];
            s.written_mask(s.written_mask() | (1U << i));
        }
        s.reference(position_);
        s.submitted_ns(now());
        s.applied(t.seq());
        s.first_applied(t.seq());
    }
    bool stop(bool finish, State &s) override {
        sample(s);
        s.normal(finish);
        return true; // Simulation holds the current pose.
    }
};
} // namespace devices

int main(int argc, char **argv) try {
    using namespace devices;
    if (argc != 4 && argc != 5)
        throw std::invalid_argument(
            "usage: rocos_mock_hand DOMAIN NAMESPACE hands/left|hands/right [partial_seq]");
    auto r = route(argv[3]);
    if (!r.hand)
        throw std::invalid_argument("hand resource required");
    install_signals();
    comm::Node node(config(argv[1], argv[2], "mock_" + r.side()));
    Resources pool;
    Schedule schedule;
    const bool is_left = r.mask == left_hand.mask;
    r.dof = is_left ? 16 : 6;
    r.maximum = is_left ? 255 : 1000;
    schedule.model = is_left ? "mock_g20" : "mock_rh56e2";
    Endpoint hand(node, r, pool, std::make_unique<MockHand>(argc == 5 ? std::stoull(argv[4]) : 0), schedule);
    std::cout << "ready " << r.name << " simulation only" << std::endl;
    while (running())
        std::this_thread::sleep_for(20ms);
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
