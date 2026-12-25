#include <rocos/hands.hpp>
#include "device.hpp"
namespace rocos::hands {
using namespace devices;
namespace {
void require(bool ok, const std::string &what) {
    if (!ok)
        throw std::runtime_error(what);
}
} // namespace
struct Hand::Impl {
    Route r;
    comm::Subscriber<StatePubSubType> sub;
    comm::Publisher<TargetPubSubType> pub;
    Inspector inspector;
    Client control, stop;
    Control key;
    State latest;
    bool held = false;
    uint64_t sequence = 0;
    int64_t last_sample = 0, expires = 0;
    Impl(comm::Node &node, Side side)
        : r(side == Side::left ? left_hand : right_hand),
          sub(node.subscriber<StatePubSubType>(r.state(), comm::Qos::state())),
          pub(node.publisher<TargetPubSubType>(r.target(), target_qos())), inspector(node, r.inspect()),
          control(node, r.control()), stop(node, r.stop()) {
        key.owner(comm::detail::new_identity());
    }
    Grant call(Operation op) {
        key.op(op);
        key.deadline_ns(now() + 400 * ms);
        auto &service = (op == Operation::FINISH || op == Operation::ABORT) ? stop : control;
        auto response = service.async_call(key, 400ms).get();
        require(bool(response), "control: " + response.status.detail);
        expires = response.value->lease_until_ns();
        return *response.value;
    }
    void update(const State &s) {
        require(s.resource().c_str() == r.name && s.dof() == r.dof, "incompatible state");
        require(s.instance() == key.instance(), "hand restarted");
        if (s.generation() < key.generation())
            return;
        if (held)
            require(s.generation() == key.generation(), "lease replaced");
        latest = s;
    }
    State poll() {
        auto sample = sub.take();
        if (sample)
            update(*sample.value);
        return latest;
    }
    template <class F> State wait(F predicate, std::chrono::milliseconds timeout) {
        auto until = Clock::now() + timeout;
        do {
            auto s = poll();
            require(s.phase() != Phase::FAULT, std::string("hand fault: ") + s.reason().c_str());
            if (s.generation() == key.generation() && predicate(s))
                return s;
            std::this_thread::sleep_for(1ms);
        } while (Clock::now() < until);
        throw std::runtime_error(std::string("hand state timeout: ") + latest.reason().c_str());
    }
    State end(bool finish) {
        require(held, "no lease");
        if (finish) {
            require(sequence != 0, "no command to finish");
            wait(
                [&](const State &s) {
                    return s.valid() && s.applied() == sequence && s.accepted() == sequence;
                },
                150ms);
        }
        key.final_seq(finish ? sequence : 0);
        call(finish ? Operation::FINISH : Operation::ABORT);
        auto terminal = wait([](const State &s) { return s.phase() == Phase::STOPPED; }, 600ms);
        call(Operation::RELEASE);
        held = false;
        require(!finish || (terminal.normal() && terminal.applied() == sequence), "finish not confirmed");
        return terminal;
    }
};
Hand::Hand(comm::Node &node, Side side) : impl_(std::make_unique<Impl>(node, side)) {
    auto &i = *impl_;
    require(bool(i.inspector.wait_for_service(5s)), "inspection unavailable");
    inspect();
}
Hand::~Hand() {
    if (impl_->held)
        try {
            impl_->call(Operation::ABORT);
        } catch (...) {
        }
}
Description Hand::inspect() {
    auto &i = *impl_;
    Inspect q;
    q.resource(i.r.name);
    auto result = i.inspector.async_call(q, 500ms).get();
    require(bool(result), "inspect: " + result.status.detail);
    auto d = *result.value;
    if (!i.key.instance().size()) {
        require(d.snapshot().dof() && d.snapshot().dof() <= 32 && d.snapshot().maximum(), "bad hand profile");
        i.r.dof = d.snapshot().dof();
        i.r.maximum = d.snapshot().maximum();
        i.key.instance(d.snapshot().instance());
    }
    i.update(d.snapshot());
    return d;
}
State Hand::read() {
    auto s = impl_->poll();
    const auto t = now();
    if (s.stamp_ns() > t || s.stamp_ns() <= t - 150 * ms)
        s.valid(false);
    if (!s.valid() || s.auxiliary_ns() > t || s.auxiliary_ns() <= t - 600 * ms) {
        s.current_valid(false);
        s.force_valid(false);
        s.tactile_valid(false);
    }
    return s;
}
State Hand::acquire() {
    auto &i = *impl_;
    require(!i.held, "already acquired");
    require(i.control.wait_for_service(3s) && i.stop.wait_for_service(3s) && i.pub.wait_for_subscribers(3s),
            "hand services unavailable");
    auto d = inspect();
    i.key.generation(d.snapshot().generation());
    i.key.lease("");
    i.key.final_seq(0);
    auto g = i.call(Operation::ACQUIRE);
    i.held = true;
    i.key.generation(g.generation());
    i.key.lease(g.lease());
    i.sequence = 0;
    i.last_sample = 0;
    return i.wait([](const State &s) { return s.phase() == Phase::READY && s.session() && s.valid(); },
                  700ms);
}
void Hand::renew() {
    require(impl_->held, "no lease");
    impl_->call(Operation::RENEW);
}
uint64_t Hand::send(const std::vector<int> &q, Clock::time_point sampled) {
    auto &i = *impl_;
    auto s = i.poll();
    int64_t stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(sampled.time_since_epoch()).count() +
                    clock_offset();
    auto time = now();
    require(i.held && time < i.expires && s.valid() &&
                (s.phase() == Phase::READY || s.phase() == Phase::RUNNING) &&
                s.stamp_ns() <= time && s.stamp_ns() > time - 150 * ms,
            "inactive lease or stale feedback");
    require(q.size() == i.r.dof && stamp > i.last_sample && stamp <= time && stamp > time - 200 * ms,
            "invalid target length or time");
    Target t;
    t.instance(i.key.instance());
    t.lease(i.key.lease());
    t.generation(i.key.generation());
    t.session(s.session());
    t.dof(i.r.dof);
    t.seq(i.sequence + 1);
    t.sampled_ns(stamp);
    t.expires_ns(stamp + 200 * ms);
    for (unsigned j = 0; j < q.size(); ++j) {
        require(q[j] >= 0 && q[j] <= int(i.r.maximum), "position outside range");
        t.q()[j] = q[j];
    }
    require(bool(i.pub.publish(t)), "publish failed");
    i.last_sample = stamp;
    return ++i.sequence;
}
State Hand::finish() {
    return impl_->end(true);
}
State Hand::abort() {
    return impl_->end(false);
}
} // namespace rocos::hands
