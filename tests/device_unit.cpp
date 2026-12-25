#include "device.hpp"
#include <iostream>
#include <limits>

namespace {
using namespace devices;
const Route g20{"hands/left", 16, 4, true, 255}, rh56{"hands/right", 6, 8, true, 1000};
void check(bool ok, const std::string &what) {
    if (!ok)
        throw std::runtime_error(what);
}
void validation() {
    for (auto r : {g20, rh56, left, right, pair}) {
        State s;
        s.instance("current");
        s.generation(4);
        s.session(123);
        s.phase(Phase::RUNNING);
        s.accepted(5);
        Target t;
        t.instance(s.instance());
        t.generation(4);
        t.session(123);
        t.lease("key");
        t.dof(r.dof);
        t.seq(6);
        t.sampled_ns(100 * ms);
        t.expires_ns(300 * ms);
        auto valid = [&](const Target &x) { return valid_target(r, s, "key", 80 * ms, x, 110 * ms); };
        check(valid(t), "good target");
        auto reject = [&](auto change) {
            auto bad = t;
            change(bad);
            check(!valid(bad), "accepted illegal target on " + r.name);
        };
        reject([](Target &x) { x.instance("old"); });
        reject([](Target &x) { x.lease("wrong"); });
        reject([](Target &x) { x.generation(3); });
        reject([](Target &x) { x.session(124); });
        reject([](Target &x) { x.seq(0); });
        reject([](Target &x) { x.seq(5); });
        reject([](Target &x) { x.dof(x.dof() - 1); });
        reject([](Target &x) { x.expires_ns(110 * ms); });
        reject([](Target &x) { x.expires_ns(351 * ms); });
        reject([](Target &x) { x.sampled_ns(111 * ms); });
        reject([](Target &x) { x.sampled_ns(80 * ms); });
        reject([](Target &x) { x.q()[x.dof() - 1] = std::numeric_limits<double>::quiet_NaN(); });
        reject([&](Target &x) { x.velocity_mask(r.hand ? 1 : r.dof == 14 ? 4 : 2); });
        if (r.hand) {
            reject([](Target &x) { x.q()[0] = .5; });
            reject([](Target &x) { x.q()[0] = -1; });
            reject([&](Target &x) { x.q()[0] = r.dof == 16 ? 256 : 1001; });
        } else {
            reject([](Target &x) { x.dq()[x.dof() - 1] = std::numeric_limits<double>::infinity(); });
            t.velocity_mask(r.dof == 14 ? 3 : 1);
            check(valid(t), "velocity flags");
        }
        s.phase(Phase::STOPPING);
        check(!valid(t), "write after stop");
    }
}

struct Fake : Backend {
    bool failed_stop = false;
    void start(State &s) override { s.session(s.generation()); }
    void sample(State &s) override {
        s.valid(true);
        s.stamp_ns(now());
    }
    void send(const Target &t, State &s) override { s.applied(t.seq()); }
    bool stop(bool finish, State &s) override {
        s.normal(finish);
        return !failed_stop;
    }
};

struct Peer {
    Route r;
    Client control, stop;
    comm::Subscriber<StatePubSubType> states;
    comm::Publisher<TargetPubSubType> targets;
    Control key;
    State latest;
    Peer(comm::Node &n, const Route &route)
        : r(route), control(n, r.control()), stop(n, r.stop()),
          states(n.subscriber<StatePubSubType>(r.state(), comm::Qos::state())),
          targets(n.publisher<TargetPubSubType>(r.target(), target_qos())) {
        check(control.wait_for_service(5s) && stop.wait_for_service(5s) && targets.wait_for_subscribers(3s),
              "discovery");
        wait([](const State &s) { return s.phase() == Phase::IDLE; });
        key.instance(latest.instance());
        key.owner(r.name);
    }
    template <class F> void wait(F predicate) {
        auto end = Clock::now() + 3s;
        while (Clock::now() < end) {
            if (auto x = states.take()) {
                latest = *x.value;
                if (predicate(latest))
                    return;
            }
            std::this_thread::sleep_for(1ms);
        }
        throw std::runtime_error("timeout " + r.name + " phase=" + std::to_string(int(latest.phase())));
    }
    Reply invoke(Operation op) {
        key.op(op);
        key.deadline_ns(now() + 500 * ms);
        auto &c = (op == Operation::ABORT || op == Operation::FINISH) ? stop : control;
        return c.async_call(key, 500ms).get();
    }
    void acquire() {
        auto result = invoke(Operation::ACQUIRE);
        check(bool(result), "acquire " + result.status.detail);
        key.generation(result.value->generation());
        key.lease(result.value->lease());
        wait([&](auto &s) { return s.phase() == Phase::READY && s.generation() == key.generation(); });
    }
    Target target(uint64_t seq) {
        Target t;
        t.seq(seq);
        t.generation(key.generation());
        t.session(latest.session());
        t.instance(key.instance());
        t.lease(key.lease());
        t.sampled_ns(now());
        t.expires_ns(t.sampled_ns() + 240 * ms);
        t.dof(r.dof);
        return t;
    }
    void abort_release() {
        check(bool(invoke(Operation::ABORT)), "abort");
        wait([](auto &s) { return s.phase() == Phase::STOPPED && !s.normal(); });
        check(bool(invoke(Operation::RELEASE)), "release");
    }
};

void arbitration() {
    auto ns = comm::detail::new_identity();
    comm::Node server(config("185", ns.c_str(), "server")), client(config("185", ns.c_str(), "client"));
    Resources pool;
    Endpoint a(server, left, pool, std::make_unique<Fake>());
    Endpoint b(server, right, pool, std::make_unique<Fake>());
    auto failing = std::make_unique<Fake>();
    failing->failed_stop = true;
    Endpoint p(server, pair, pool, std::move(failing));
    Peer first(client, left), second(client, right), both(client, pair);
    Inspector reader(client, pair.inspect());
    check(bool(reader.wait_for_service(3s)), "inspection unavailable");
    Inspect query;
    query.resource(left.name);
    check(reader.async_call(query, 500ms).get().status.code == comm::Error::rejected, "query route mismatch");
    query.resource(pair.name);
    first.acquire();
    second.acquire();
    auto description = reader.async_call(query, 500ms).get();
    check(description && description.value->first_owner().c_str() == left.name &&
              description.value->peer_owner().c_str() == right.name &&
              description.value->snapshot().phase() == Phase::IDLE,
          "incorrect independent owners");
    first.key.owner("other");
    check(first.invoke(Operation::ABORT).status.code == comm::Error::rejected, "abort from wrong owner");
    first.key.owner(left.name);
    check(both.invoke(Operation::ACQUIRE).status.code == comm::Error::busy, "pair overlaps independent");
    auto old = first.target(1);
    first.abort_release();
    check(both.invoke(Operation::ACQUIRE).status.code == comm::Error::busy, "pair partially occupied");
    second.abort_release();
    first.key.generation(0);
    check(first.invoke(Operation::ACQUIRE).status.code == comm::Error::conflict, "old acquire replayed");
    first.key.generation(1);
    first.acquire();
    check(bool(first.targets.publish(old)), "publish old");
    first.wait([](auto &s) { return s.rejected() == 1 && !s.applied(); });
    auto stale = first.target(1);
    stale.sampled_ns(now() - 100 * ms);
    stale.expires_ns(now() - ms);
    check(bool(first.targets.publish(stale)), "publish stale");
    first.wait([](auto &s) { return s.rejected() == 2 && !s.applied(); });
    auto good = first.target(1);
    check(bool(first.targets.publish(good)), "publish");
    first.wait([](auto &s) { return s.applied() == 1; });
    first.key.final_seq(2);
    check(first.invoke(Operation::FINISH).status.code == comm::Error::rejected, "wrong last seq");
    first.key.final_seq(1);
    check(bool(first.invoke(Operation::FINISH)), "finish");
    first.wait([](auto &s) { return s.phase() == Phase::STOPPED && s.normal(); });
    check(bool(first.invoke(Operation::RELEASE)), "release stopped");
    // The first-target deadline is independent of lease renewals.
    first.acquire();
    std::this_thread::sleep_for(400ms);
    check(bool(first.invoke(Operation::RENEW)), "first-target heartbeat");
    first.wait([](auto &s) {
        return s.phase() == Phase::STOPPED && !s.normal() &&
               std::string(s.reason().c_str()) == "target_expired";
    });
    check(bool(first.invoke(Operation::RELEASE)), "release after first-target timeout");
    // Keep targets fresh without renewing control. The lease must still expire.
    second.acquire();
    const auto end = Clock::now() + 1150ms;
    uint64_t n = 0;
    while (Clock::now() < end) {
        check(bool(second.targets.publish(second.target(++n))), "send without heartbeat");
        std::this_thread::sleep_for(20ms);
    }
    second.wait([](auto &s) {
        return s.phase() == Phase::IDLE && std::string(s.reason().c_str()) == "lease_expired";
    });
    check(second.invoke(Operation::RENEW).status.code == comm::Error::rejected, "expired renewal");
    both.acquire();
    check(first.invoke(Operation::ACQUIRE).status.code == comm::Error::busy, "independent overlaps pair");
    check(bool(both.invoke(Operation::ABORT)), "pair abort");
    both.wait([](auto &s) { return s.phase() == Phase::FAULT; });
    check(both.invoke(Operation::RELEASE).status.code == comm::Error::rejected, "unconfirmed stop released");
    check(second.invoke(Operation::ACQUIRE).status.code == comm::Error::busy, "fault unlocked arm");
}

void latest_hand_target() {
    auto ns = comm::detail::new_identity();
    comm::Node server(config("185", ns.c_str(), "server")), client(config("185", ns.c_str(), "client"));
    Resources pool;
    Endpoint hand(server, g20, pool, std::make_unique<Fake>());
    Peer writer(client, g20);
    writer.acquire();
    for (unsigned i = 1; i <= 100; ++i) {
        check(bool(writer.targets.publish(writer.target(i))), "hand burst");
        std::this_thread::sleep_for(200us);
    }
    writer.wait([](auto &s) { return s.applied() == 100; });
    check(writer.latest.accepted_count() > 0 && writer.latest.accepted_count() < 100,
          "hand replayed superseded targets");
    writer.abort_release();
}
} // namespace
int main() try {
    validation();
    arbitration();
    latest_hand_target();
    std::cout << "validation, arbitration, expiration, replay and stop isolation passed\n";
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
