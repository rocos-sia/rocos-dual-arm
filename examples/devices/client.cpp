// External DDS test client for the isolated simulator and mock hands.
#include "device.hpp"
#include <cmath>
#include "trace.hpp"
#include <iostream>
#include <random>

namespace devices {
void require(bool ok, const std::string &message) {
    if (!ok)
        throw std::runtime_error(message);
}

class Stream {
    comm::Node &node;
    Route r;
    comm::Subscriber<StatePubSubType> sub;
    comm::Publisher<TargetPubSubType> pub;
    Client control, stop;
    Control key;
    State state;
    Trace trace;
    uint64_t samples = 0;
    int64_t seen = 0;
    bool acquired = false;

    std::future<Reply> request(Operation op) {
        key.op(op);
        key.deadline_ns(now() + 500 * ms);
        auto &service = (op == Operation::FINISH || op == Operation::ABORT) ? stop : control;
        return service.async_call(key, 500ms);
    }
    void observe() {
        auto msg = sub.take();
        if (!msg)
            return;
        auto &s = *msg.value;
        if (key.instance().size())
            require(s.instance() == key.instance(), "device restarted");
        if (acquired && s.generation() < key.generation())
            return;
        if (acquired)
            require(s.generation() == key.generation(), "lease changed");
        if (r.hand && !r.dof) {
            require(s.dof() && s.dof() <= 32 && s.maximum() && s.maximum() <= 65535, "bad hand profile");
            r.dof = s.dof();
            r.maximum = s.maximum();
        }
        require(s.resource().c_str() == r.name && s.dof() == r.dof, "wrong resource");
        state = s;
        seen = now();
        ++samples;
        trace.record(seen, state.stamp_ns(), state.accepted(), state.applied(), state.accepted_ns(),
                     state.submitted_ns(), state.ticks(), state.missed(), int(state.phase()), state.valid(),
                     state.rejected());
    }
    template <class F> void until(F predicate, std::chrono::milliseconds timeout) {
        const auto end = Clock::now() + timeout;
        do {
            observe();
            require(state.phase() != Phase::FAULT, "unconfirmed device stop");
            if (predicate())
                return;
            std::this_thread::sleep_for(500us);
        } while (Clock::now() < end);
        throw std::runtime_error("state timeout, phase=" + std::to_string(int(state.phase())) +
                                 " reason=" + state.reason().c_str());
    }
    Grant call(Operation op) {
        auto reply = request(op).get();
        require(bool(reply), "service: " + reply.status.detail);
        return *reply.value;
    }

  public:
    Stream(comm::Node &n, const Route &route)
        : node(n), r(route), sub(n.subscriber<StatePubSubType>(r.state(), comm::Qos::state())),
          pub(n.publisher<TargetPubSubType>(r.target(), target_qos())), control(n, r.control()),
          stop(n, r.stop()) {
        key.owner(comm::detail::new_identity());
    }
    ~Stream() {
        if (acquired)
            try {
                request(Operation::ABORT).get();
            } catch (...) {
            }
    }
    void run(double duration, const std::string &mode) {
        require(control.wait_for_service(6s) && stop.wait_for_service(6s) && pub.wait_for_subscribers(3s),
                "service or topic unavailable");
        until([&] { return samples > 0; }, 2s);
        key.instance(state.instance());
        key.generation(state.generation());
        if (mode == "busy") {
            auto res = request(Operation::ACQUIRE).get();
            require(res.status.code == comm::Error::busy, "expected resource conflict");
            std::cout << "BUSY_OK" << std::endl;
            return;
        }
        int hand_interval_ms = 10;
        if (r.hand) {
            Inspector inspect_node(node, r.inspect());
            Inspect query;
            query.resource(r.name);
            require(bool(inspect_node.wait_for_service(3s)), "inspection unavailable");
            auto info = inspect_node.async_call(query, 500ms).get();
            require(info && info.value->snapshot().instance() == key.instance(), "unexpected hand instance");
            const std::string model = info.value->model().c_str();
            if (mode == "yaml-sim") {
                require((model == "l20_sim" || model == "rh56e2_sim" || model == "generic_sim") &&
                            info.value->period_us() == 20000,
                        "requires 50 Hz YAML simulation");
                hand_interval_ms = 20;
            } else
                require(model == (r.dof == 16 ? "mock_g20" : "mock_rh56e2"), "mock hands only");
        }
        auto grant = call(Operation::ACQUIRE);
        acquired = true;
        key.generation(grant.generation());
        key.lease(grant.lease());
        until(
            [&] {
                return state.generation() == key.generation() && state.valid() &&
                       state.phase() == Phase::READY;
            },
            1500ms);
        Target t;
        t.instance(key.instance());
        t.generation(key.generation());
        t.session(state.session());
        t.lease(key.lease());
        t.dof(r.dof);
        auto origin = state.reference();
        std::cout << "READY " << r.name << " generation=" << key.generation()
                  << " session=" << state.session() << std::endl;
        std::mt19937 rng(1225);
        const auto begin = now(), end = begin + int64_t(duration * 1e9);
        auto next = begin, renew = begin + 250 * ms;
        std::future<Reply> heartbeat;
        while (now() < end && running()) {
            observe();
            const auto time = now();
            if (mode == "partial" && state.phase() == Phase::STOPPED)
                break;
            require(state.valid() && time - seen < 150 * ms && time - state.stamp_ns() < 150 * ms &&
                        (state.phase() == Phase::READY || state.phase() == Phase::RUNNING),
                    std::string("invalid or stale state: ") + state.reason().c_str() +
                        " receive_age_ns=" + std::to_string(time - seen) +
                        " source_age_ns=" + std::to_string(time - state.stamp_ns()));
            if (heartbeat.valid() && heartbeat.wait_for(0ms) == std::future_status::ready)
                require(bool(heartbeat.get()), "lost lease");
            if (time >= renew && !heartbeat.valid()) {
                heartbeat = request(Operation::RENEW);
                renew = time + 250 * ms;
            }
            if (time >= next) {
                t.seq(t.seq() + 1);
                t.sampled_ns(time);
                t.expires_ns(time + 200 * ms);
                const double seconds = (time - begin) / 1e9;
                t.velocity_mask(r.hand || mode == "position" ? 0 : t.seq() % (r.dof == 14 ? 4 : 2));
                for (unsigned j = 0; j < r.dof; ++j) {
                    const double freq = 1. + .12 * j;
                    if (r.hand)
                        t.q()[j] = std::round(r.maximum / 2 + std::min(30u, r.maximum / 2) *
                                                               std::sin(freq * seconds));
                    else {
                        t.q()[j] = origin[j] + .018 * std::sin(freq * seconds);
                        t.dq()[j] = (t.velocity_mask() & (1U << (j / 7)))
                                        ? .018 * freq * std::cos(freq * seconds)
                                        : 0;
                    }
                }
                require(bool(pub.publish(t)), "publish failed");
                trace.record(t.seq(), time, now(), t.velocity_mask());
                int interval = hand_interval_ms;
                if (mode == "split") {
                    const bool slow = (r.name == left.name) == (seconds < duration / 2);
                    interval = slow ? 50 : 10;
                } else if (!r.hand) {
                    interval = t.seq() % 8 == 1   ? 10
                               : t.seq() % 8 == 2 ? 50
                                                  : std::uniform_int_distribution<int>(13, 47)(rng);
                }
                next += interval * ms;
                if (next <= time)
                    next = time + interval * ms;
            }
            std::this_thread::sleep_for(500us);
        }
        if (heartbeat.valid())
            require(bool(heartbeat.get()), "renew failed");
        if (mode == "partial" || mode == "expire") {
            until([&] { return state.phase() == Phase::STOPPED; }, 1500ms);
            const std::string expected = mode == "partial" ? "device_error" : "target_expired";
            require(!state.normal() && state.reason().c_str() == expected, "wrong stop reason");
            if (mode == "partial")
                require(state.attempted() > state.applied() &&
                            state.written_mask() == (1U << (r.dof / 2)) - 1,
                        "partial write recorded as complete");
        } else {
            until([&] { return state.applied() == t.seq() && state.valid(); }, 100ms);
            key.final_seq(t.seq());
            call(Operation::FINISH);
            until([&] { return state.phase() == Phase::STOPPED; }, 3500ms);
            require(state.normal() && state.applied() == t.seq(), "final sequence not confirmed");
        }
        call(Operation::RELEASE);
        acquired = false;
        trace.finish();
        std::cout << "DONE sent=" << t.seq() << " accepted=" << state.accepted()
                  << " applied=" << state.applied() << " selected=" << state.accepted_count()
                  << " ticks=" << state.ticks() << " missed=" << state.missed()
                  << " rejected=" << state.rejected() << " samples=" << samples
                  << " normal=" << state.normal() << " reason=" << state.reason() << std::endl;
    }
};

void watch(comm::Node &node, const Route &route, double seconds) {
    auto sub = node.subscriber<StatePubSubType>(route.state(), comm::Qos::state());
    Inspector inspector(node, route.inspect());
    Inspect query;
    query.resource(route.name);
    require(bool(inspector.wait_for_service(5s)), "inspection unavailable");
    auto info = inspector.async_call(query, 500ms).get();
    require(info && (route.hand ? info.value->snapshot().dof() > 0 && info.value->snapshot().dof() <= 32
                                : info.value->snapshot().dof() == route.dof) &&
                info.value->velocity_bits() == route.velocity_bits(),
            "incompatible resource");
    std::cout << "DEVICE " << info.value->model() << " period_us=" << info.value->period_us() << std::endl;
    auto end = now() + int64_t(seconds * 1e9);
    uint64_t valid = 0, last = 0;
    int64_t max_age = 0;
    std::cout << "WATCHING" << std::endl;
    while (now() < end && running()) {
        auto x = sub.take();
        if (x && x.value->valid() && x.value->applied()) {
            max_age = std::max(max_age, now() - x.value->stamp_ns());
            last = x.value->applied();
            ++valid;
        }
        std::this_thread::sleep_for(1ms);
    }
    std::cout << "READ samples=" << valid << " last=" << last << " max_age_ns=" << max_age << std::endl;
    require(valid > 0, "no live feedback");
}
} // namespace devices

int main(int argc, char **argv) try {
    using namespace devices;
    if (argc < 5 || argc > 6)
        throw std::invalid_argument("usage: rocos_device_client DOMAIN NAMESPACE RESOURCE SECONDS "
                                    "[run|position|split|watch|busy|expire|partial|yaml-sim]");
    const auto &r = route(argv[3]);
    const double seconds = std::stod(argv[4]);
    require(seconds > 0 && seconds <= 86400, "invalid duration");
    const std::string mode = argc == 6 ? argv[5] : "run";
    install_signals();
    comm::Node node(config(argv[1], argv[2], "test_client"));
    if (mode == "watch")
        watch(node, r, seconds);
    else {
        require(mode == "run" || (mode == "yaml-sim" && r.hand) || mode == "busy" || mode == "expire" ||
                    (mode == "partial" && r.hand) || (mode == "position" && !r.hand) ||
                    (mode == "split" && !r.hand && r.dof == 7),
                "unsupported mode for this resource");
        Stream(node, r).run(seconds, mode);
    }
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
