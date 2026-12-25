#include "idle.hpp"
#include <dualarm_streaming.h>
#include <rocos_robot/json.hpp>
#include <iostream>

namespace devices {
class ArmStream final : public Backend {
    using Observer = librocos::StreamingObserver;
    ArmMonitor &monitor_;
    int port_;
    const Route &r_;
    std::unique_ptr<librocos::dualarm::Client> client_;
    std::unique_ptr<Observer> first_, second_;
    uint64_t session_ = 0;
    bool paired() const { return r_.dof == 14; }

    bool read(Observer &reader, State &s, unsigned offset) {
        librocos::Observation x;
        auto status = reader.tryReadLatest(x);
        auto &a = x.state;
        if ((status != librocos::ReadStatus::Updated && status != librocos::ReadStatus::Unchanged) ||
            !x.sequence || a.session != session_ || !a.cycle || !a.feedback_valid || !a.output_valid ||
            a.error || a.reason != rocos::stream::Reason::None || a.phase > rocos::stream::Phase::EndBrake ||
            a.stamp <= 0 || a.stamp > local_now() || local_now() - a.stamp >= 100 * ms)
            return false;
        for (unsigned i = 0; i < 7; ++i) {
            if (!std::isfinite(a.velocity[i]) || !std::isfinite(a.torque[i]))
                return false;
            s.velocity()[offset + i] = a.velocity[i];
            s.torque()[offset + i] = a.torque[i];
            s.actual()[offset + i] = a.actual[i];
            s.reference()[offset + i] = a.ref.q[i];
        }
        if (!offset) {
            s.stamp_ns(a.stamp + clock_offset());
            s.first_applied(a.applied);
            s.applied(a.applied);
            s.submitted_ns(a.submitted + clock_offset());
        } else {
            s.peer_stamp_ns(a.stamp + clock_offset());
            s.peer_applied(a.applied);
            s.applied(std::min(s.applied(), a.applied));
            s.submitted_ns(std::max(s.submitted_ns(), a.submitted + clock_offset()));
        }
        return true;
    }

  public:
    ArmStream(ArmMonitor &m, int port, const Route &r) : monitor_(m), port_(port), r_(r) {}
    void idle(State &s) override { monitor_.sample(s, r_); }
    void start(State &s) override {
        using librocos::StreamEndpoint;
        first_ = std::make_unique<Observer>(StreamEndpoint{port_, paired() ? "left" : r_.side()});
        if (paired())
            second_ = std::make_unique<Observer>(StreamEndpoint{port_, "right"});
        client_ = std::make_unique<librocos::dualarm::Client>(StreamEndpoint{port_, r_.side()});
        session_ = client_->start();
        s.session(session_);
        auto deadline = Clock::now() + 500ms;
        do {
            sample(s);
            if (s.valid())
                return;
            std::this_thread::sleep_for(1ms);
        } while (Clock::now() < deadline);
        throw std::runtime_error("no fresh feedback for new arm session");
    }
    void sample(State &s) override {
        s.valid(read(*first_, s, 0) && (!paired() || read(*second_, s, 7)));
        s.dynamics_valid(s.valid());
    }
    void send(const Target &t, State &) override {
        auto block = [&](unsigned k) {
            librocos::JointTarget a{};
            a.dof = 7;
            a.seq = t.seq();
            a.sampled = t.sampled_ns() - clock_offset();
            a.has_dq = t.velocity_mask() & (1U << k);
            for (unsigned j = 0; j < 7; ++j) {
                a.q[j] = t.q()[j + 7 * k];
                if (a.has_dq)
                    a.dq[j] = t.dq()[j + 7 * k];
            }
            return a;
        };
        if (paired())
            client_->sendPair(block(0), block(1));
        else
            client_->sendJointTarget(block(0));
    }
    bool stop(bool finish, State &s) override {
        // Keep the leases until the terminal state has been checked.
        auto writer = std::move(client_);
        auto a = std::move(first_), b = std::move(second_);
        if (!session_)
            return true;
        auto id = std::exchange(session_, uint64_t{0});
        if (finish && paired()) {
            auto result = writer->finishPair(*a, *b);
            if (result.final_applied) {
                s.applied(s.accepted());
                s.first_applied(s.accepted());
                s.peer_applied(s.accepted());
            }
            s.normal(result.normal_stop_confirmed);
            return result.stopped;
        }
        bool observed = false;
        if (finish) {
            auto until = Clock::now() + 50ms;
            do {
                librocos::Observation obs;
                auto status = a->tryReadLatest(obs);
                if ((status != librocos::ReadStatus::Updated && status != librocos::ReadStatus::Unchanged) ||
                    obs.state.session != id || obs.state.error || !obs.state.feedback_valid ||
                    !obs.state.output_valid || obs.state.reason != rocos::stream::Reason::None)
                    break;
                if (obs.state.applied == s.accepted()) {
                    observed = true;
                    break;
                }
                std::this_thread::sleep_for(200us);
            } while (Clock::now() < until);
        }
        writer->stop();
        if (!writer->waitStopped(3s))
            return false;
        auto terminal = [&](Observer &reader) {
            const auto j = nlohmann::json::parse(reader.status());
            if (j.at("session") != id || j.at("active") != false || j.at("state") != "STOPPED" ||
                j.at("phase") != int(rocos::stream::Phase::Finished) || j.at("error") != 0)
                return false;
            if (finish) {
                s.applied(j.at("applied").get<uint64_t>());
                s.first_applied(s.applied());
                s.normal(observed && j.at("reason") == int(rocos::stream::Reason::Stop) &&
                         s.applied() == s.accepted());
            }
            return true;
        };
        return terminal(*a) && (!b || terminal(*b));
    }
};
} // namespace devices

int main(int argc, char **argv) try {
    using namespace devices;
    if (argc != 4)
        throw std::invalid_argument("usage: rocos_dual_arm_node DOMAIN NAMESPACE SIM_HTTP_PORT");
    const int port = std::stoi(argv[3]);
    if (port <= 0 || port > 65535)
        throw std::invalid_argument("invalid loopback port");
    install_signals();
    comm::Node node(config(argv[1], argv[2], "dual_arm"));
    ArmMonitor monitor(port);
    Resources pool;
    Endpoint l(node, left, pool, std::make_unique<ArmStream>(monitor, port, left));
    Endpoint r(node, right, pool, std::make_unique<ArmStream>(monitor, port, right));
    Endpoint both(node, pair, pool, std::make_unique<ArmStream>(monitor, port, pair));
    std::cout << "ready arms simulation only" << std::endl;
    while (running())
        std::this_thread::sleep_for(20ms);
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
