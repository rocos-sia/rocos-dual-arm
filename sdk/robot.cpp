#include <rocos/robot.hpp>
#include "wire.hpp"
namespace rocos::robot {
using namespace whole;
using namespace std::chrono_literals;
struct RobotClient::Impl {
    comm::Node node;
    comm::Subscriber<RobotStatePubSubType> sub;
    whole::Client rpc;
    Request key;
    RobotState latest;
    bool held = false;
    std::atomic<bool> stop{false}, lost{false};
    std::thread heartbeat;
    explicit Impl(unsigned domain, const std::string &ns)
        : node(devices::config(std::to_string(domain).c_str(), ns.c_str(), "robot_client")),
          sub(node.subscriber<RobotStatePubSubType>(topic, comm::Qos::state())), rpc(node, service) {
        key.owner(comm::detail::new_identity());
        require(bool(rpc.wait_for_service(4s)), "coordinator unavailable");
        wait([](const RobotState &s) { return s.instance().size() > 0; }, 2000);
        key.instance(latest.instance());
    }
    Response call(Request req, Operation op) {
        req.op(op);
        req.deadline_ns(now() + 300 * devices::ms);
        auto result = rpc.async_call(req, 300ms).get();
        if (!result && result.status.code != comm::Error::rejected &&
            (op == Operation::POINT || op == Operation::APPEND || op == Operation::REPLACE)) {
            // The request may already be executing. Never reuse its sequence or keep
            // a rolling plan alive after an ambiguous response.
            lost = true;
            stop = true;
            try {
                call(key, Operation::ABORT);
            } catch (...) {
                // Lease expiry remains the fallback. The caller must verify the stop.
            }
        }
        require(bool(result), "robot: " + result.status.detail);
        return *result.value;
    }
    RobotState poll() {
        if (auto sample = sub.take()) {
            auto &s = *sample.value;
            require(!key.instance().size() || s.instance() == key.instance(), "coordinator restarted");
            if (held)
                require(s.generation() <= key.generation(), "robot session replaced");
            if (!held || s.generation() == key.generation())
                latest = s;
        }
        auto s = latest;
        auto time = now();
        if (s.stamp_ns() <= 0 || s.stamp_ns() > time || time - s.stamp_ns() >= s.freshness_ns())
            s.valid_mask(0);
        for (unsigned i = 0; i < 4; ++i)
            if (s.source_ns()[i] <= 0 || s.source_ns()[i] > time ||
                time - s.source_ns()[i] >= s.freshness_ns())
                s.valid_mask(s.valid_mask() & ~(1U << i));
        unsigned aux = s.valid_mask();
        for (unsigned i = 0; i < 2; ++i)
            if (s.auxiliary_ns()[i] <= 0 || s.auxiliary_ns()[i] > time ||
                time - s.auxiliary_ns()[i] >= s.auxiliary_timeout_ns())
                aux &= ~(4U << i);
        s.current_mask(s.current_mask() & aux);
        s.force_mask(s.force_mask() & aux);
        s.tactile_mask(s.tactile_mask() & aux);
        s.velocity_mask(s.velocity_mask() & s.valid_mask());
        s.torque_mask(s.torque_mask() & s.valid_mask());
        return s;
    }
    template <class F> RobotState wait(F done, int timeout_ms) {
        auto end = now() + timeout_ms * devices::ms;
        do {
            auto s = poll();
            if ((!held || s.generation() == key.generation()) && done(s))
                return s;
            std::this_thread::sleep_for(1ms);
        } while (now() < end);
        throw std::runtime_error("coordinator state timeout");
    }
    void beat() {
        stop = false;
        lost = false;
        heartbeat = std::thread([this, auth = key] {
            while (!stop) {
                for (int i = 0; i < 20 && !stop; ++i)
                    std::this_thread::sleep_for(10ms);
                if (stop)
                    return;
                try {
                    call(auth, Operation::RENEW);
                } catch (...) {
                    lost = true;
                    return;
                }
            }
        });
    }
    void clear() {
        stop = true;
        if (heartbeat.joinable())
            heartbeat.join();
        held = false;
    }
    void cancel() noexcept {
        if (held)
            try {
                call(key, Operation::ABORT);
            } catch (...) {
            }
        clear();
    }
    ~Impl() { cancel(); }
    Receipt submit(const std::vector<RobotAction> &a, Operation op, int64_t step, int64_t start,
                   int64_t sampled) {
        require(held && !lost, "no live lease");
        require(!a.empty() && a.size() <= 64, "expected 1..64 actions");
        auto req = key;
        req.actions(a);
        req.step_ns(step);
        const auto offset = devices::clock_offset();
        require(devices::running() && start >= 0 && sampled >= 0 && start <= INT64_MAX - offset &&
                    sampled <= INT64_MAX - offset,
                "invalid clock or timestamp");
        req.start_ns(start ? start + offset : 0);
        req.seq(key.seq() + 1);
        req.sampled_ns(sampled ? sampled + offset : now());
        auto ack = call(req, op);
        require(ack.seq() == req.seq() && ack.generation() == key.generation(), "stale action receipt");
        key.seq(ack.seq());
        return {ack.seq(), ack.skipped()};
    }
    RobotState end(bool finish) {
        require(held, "no lease");
        try {
            auto done = [](const auto &s) {
                return s.phase() == Phase::STOPPED || s.phase() == Phase::FAULT;
            };
            if (!done(poll()))
                call(key, finish ? Operation::FINISH : Operation::ABORT);
            auto result = wait(done, finish ? 11500 : 4600);
            clear();
            require(result.phase() != Phase::FAULT && (!finish || result.normal()),
                    std::string("stop not confirmed: ") + result.reason().c_str());
            return result;
        } catch (...) {
            cancel();
            throw;
        }
    }
};
RobotClient::RobotClient(unsigned d, const std::string &ns) : impl_(std::make_unique<Impl>(d, ns)) {}
RobotClient::~RobotClient() = default;
RobotState RobotClient::get_observation() {
    return impl_->poll();
}
RobotState RobotClient::acquire(unsigned mask) {
    auto &i = *impl_;
    require(!i.held && mask && mask <= 15, "already acquired or invalid resource mask");
    i.key.mask(mask);
    i.key.seq(0);
    i.key.lease("");
    i.key.generation(i.poll().generation());
    auto grant = i.call(i.key, Operation::ACQUIRE);
    i.key.generation(grant.generation());
    i.key.lease(grant.lease());
    i.held = true;
    try {
        i.beat();
        auto s = i.wait([](auto &x) { return x.phase() != Phase::STARTING && x.phase() != Phase::STOPPING; },
                        5000);
        require(s.phase() == Phase::READY && s.valid_mask() == mask,
                std::string("start failed: ") + s.reason().c_str());
        return s;
    } catch (...) {
        i.cancel();
        throw;
    }
}
Receipt RobotClient::send_action(const RobotAction &a, int64_t sampled) {
    return impl_->submit({a}, Operation::POINT, 0, 0, sampled);
}
Receipt RobotClient::send_action_chunk(const std::vector<RobotAction> &a, int64_t step, int64_t start,
                                       bool append, int64_t sampled) {
    return impl_->submit(a, append ? Operation::APPEND : Operation::REPLACE, step, start, sampled);
}
RobotState RobotClient::finish() {
    return impl_->end(true);
}
RobotState RobotClient::abort() {
    return impl_->end(false);
}
} // namespace rocos::robot
