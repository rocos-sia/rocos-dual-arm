#include "link.hpp"
#include <algorithm>
#include <iostream>
namespace whole {
using Op = device_v2::Operation;
using P = device_v2::Phase;
Link::Link(comm::Node &node, const devices::Route &r, const Settings &cfg)
    : route_(r), cfg_(cfg), inspector_(node, r.inspect()), control_(node, r.control()), stop_(node, r.stop()),
      sub_(node.subscriber<device_v2::StatePubSubType>(r.state(), comm::Qos::state())),
      pub_(node.publisher<device_v2::TargetPubSubType>(r.target(), devices::target_qos())) {
    if (route_.hand)
        route_.dof = cfg_.hands[mask() == 8].dof;
}
bool Link::matches(const device_v2::State &s) const {
    if (s.resource().c_str() != route_.name || s.dof() != route_.dof)
        return false;
    if (!route_.hand)
        return true;
    const auto &p = cfg_.hands[mask() == 8];
    return s.profile().c_str() == p.model && p.maximum == s.maximum() && s.channel_order() == p.order;
}
std::future<devices::Reply> Link::request(Op op) {
    key_.op(op);
    key_.deadline_ns(now() + 250 * ms);
    auto &client = (op == Op::ABORT || op == Op::FINISH) ? stop_ : control_;
    return client.async_call(key_, 250ms);
}
void Link::prepare(const std::string &owner) {
    require(!held(), "device still held");
    require(inspector_.wait_for_service(1200ms) && control_.wait_for_service(600ms) &&
                stop_.wait_for_service(600ms) && pub_.wait_for_subscribers(600ms),
            "missing " + route_.name);
    device_v2::Inspect q;
    q.resource(route_.name);
    auto res = inspector_.async_call(q, 300ms).get();
    require(bool(res), "inspect " + route_.name);
    const auto &info = *res.value;
    state_ = info.snapshot();
    const std::string expected = route_.hand ? cfg_.hands[mask() == 8].model : "streaming_servo";
    require(info.model().c_str() == expected && matches(state_) && state_.instance().size() &&
                info.velocity_bits() == route_.velocity_bits(),
            "unsupported simulation profile " + route_.name);
    require(state_.phase() == P::IDLE && !info.first_owner().size() && !info.peer_owner().size(),
            "CONTROL_BUSY " + route_.name);
    key_ = {};
    key_.owner(owner);
    key_.instance(state_.instance());
    key_.generation(state_.generation());
    heartbeat_ = {};
    unconfirmed_since_ = 0;
}
void Link::acquire() {
    auto res = request(Op::ACQUIRE).get();
    if (!res) {
        uncertain_ = res.status.code != comm::Error::busy && res.status.code != comm::Error::rejected &&
                     res.status.code != comm::Error::conflict;
        throw std::runtime_error("acquire " + route_.name + " " + res.status.detail);
    }
    held_ = true;
    key_.lease(res.value->lease());
    key_.generation(res.value->generation());
    expires_ = res.value->lease_until_ns();
    renew_at_ = now() + cfg_.renew;
}
void Link::poll() {
    auto res = sub_.take();
    if (!res)
        return;
    auto &s = *res.value;
    require(s.instance() == key_.instance() && s.resource().c_str() == route_.name && s.dof() == route_.dof,
            "device_restarted " + route_.name);
    if (s.generation() < key_.generation())
        return;
    require(s.generation() == key_.generation(), "lease_replaced " + route_.name);
    if (state_.generation() == s.generation() && state_.session())
        require(state_.session() == s.session(), "device_session " + route_.name);
    if (s.applied() > state_.applied() || s.generation() != state_.generation())
        unconfirmed_since_ = 0;
    state_ = s;
}
void Link::renew() {
    if (heartbeat_.valid() && heartbeat_.wait_for(0ms) == std::future_status::ready) {
        auto res = heartbeat_.get();
        require(bool(res), "lost_lease " + route_.name);
        expires_ = res.value->lease_until_ns();
    }
    require(now() < expires_, "lease_expired " + route_.name);
    if (!heartbeat_.valid() && now() >= renew_at_) {
        heartbeat_ = request(Op::RENEW);
        renew_at_ = now() + cfg_.renew;
    }
}
bool Link::ready() {
    poll();
    if (state_.generation() != key_.generation() || state_.phase() == P::STARTING)
        return false;
    require(state_.phase() == P::READY && state_.session() && state_.valid(), "start_failed " + route_.name);
    return true;
}
void Link::aggregate(RobotState &out) {
    poll();
    require((state_.phase() == P::READY || state_.phase() == P::RUNNING) && state_.valid(),
            "device_error " + route_.name + " " + state_.reason().c_str());
    renew();
    if (state_.applied() < out.dispatched()) {
        if (!unconfirmed_since_)
            unconfirmed_since_ = now();
        require(now() - unconfirmed_since_ < cfg_.feedback, "no_progress " + route_.name);
    }
    copy(out, state_, true);
}
void Link::observe(RobotState &out) {
    if (auto sample = sub_.take())
        idle_ = *sample.value;
    if (!matches(idle_) || !idle_.valid())
        return;
    auto t = now();
    auto fresh = [&](int64_t stamp) { return stamp > 0 && stamp <= t && t - stamp < cfg_.feedback; };
    if (!fresh(idle_.stamp_ns()) || (mask() == 3 && !fresh(idle_.peer_stamp_ns())))
        return;
    copy(out, idle_, false);
}
void Link::copy(RobotState &out, const device_v2::State &s, bool active) const {
    const unsigned offset = cfg_.offset(mask());
    std::copy_n(s.actual().begin(), route_.dof, out.actual().begin() + offset);
    std::copy_n(s.reference().begin(), route_.dof, out.reference().begin() + offset);
    if (!route_.hand && s.dynamics_valid()) {
        std::copy_n(s.velocity().begin(), route_.dof, out.velocity().begin() + offset);
        std::copy_n(s.torque().begin(), route_.dof, out.torque().begin() + offset);
        out.velocity_mask(out.velocity_mask() | mask());
        out.torque_mask(out.torque_mask() | mask());
    }
    if (route_.hand) {
        const unsigned side = mask() == 8;
        out.auxiliary_ns()[side] = s.auxiliary_ns();
        auto t = now();
        if (s.auxiliary_ns() > 0 && s.auxiliary_ns() <= t && t - s.auxiliary_ns() < cfg_.aux) {
            if (s.current_valid()) {
                out.current_mask(out.current_mask() | mask());
                std::copy_n(s.current().begin(), route_.dof, out.current().begin() + offset);
            }
            if (s.force_valid()) {
                out.force_mask(out.force_mask() | mask());
                std::copy_n(s.force().begin(), route_.dof, out.force().begin() + offset);
            }
            if (s.tactile_valid() && s.tactile_count() > 0 && s.tactile_count() <= 6) {
                out.tactile_mask(out.tactile_mask() | mask());
                out.tactile_count()[side] = s.tactile_count();
                std::copy_n(s.tactile().begin(), s.tactile_count(), out.tactile().begin() + 6 * side);
            }
        }
    }
    for (unsigned i = 0; i < 4; ++i)
        if (mask() & (1U << i)) {
            out.source_ns()[i] = mask() == 3 && i == 1 ? s.peer_stamp_ns() : s.stamp_ns();
            if (active)
                out.applied()[i] = mask() == 3 ? (i ? s.peer_applied() : s.first_applied()) : s.applied();
        }
    out.valid_mask(out.valid_mask() | mask());
}
void Link::send(const Step &step, uint64_t id) {
    device_v2::Target t;
    t.instance(key_.instance());
    t.generation(key_.generation());
    t.session(state_.session());
    t.lease(key_.lease());
    t.seq(id);
    t.dof(route_.dof);
    t.sampled_ns(step.due);
    t.expires_ns(step.due + cfg_.ttl);
    unsigned offset = cfg_.offset(mask());
    std::copy_n(step.action.q().begin() + offset, route_.dof, t.q().begin());
    if (!route_.hand) {
        t.velocity_mask((step.action.velocity_mask() & mask()) >> (mask() == 2 ? 1 : 0));
        std::copy_n(step.action.dq().begin() + offset, route_.dof, t.dq().begin());
    }
    require(bool(pub_.publish(t)), "publish_failed " + route_.name);
}
Link::Result Link::close(bool finish, uint64_t final) {
    if (!held_)
        return {};
    try {
        key_.final_seq(finish ? final : 0);
        auto stopped = request(finish ? Op::FINISH : Op::ABORT).get();
        if (!stopped && finish)
            request(Op::ABORT).get();
        auto until = now() + cfg_.stop;
        while (now() < until) {
            poll();
            if (state_.generation() == key_.generation()) {
                if (state_.phase() == P::FAULT)
                    break;
                if (state_.phase() == P::STOPPED) {
                    bool normal = stopped && finish && state_.normal() && state_.applied() == final;
                    require(bool(request(Op::RELEASE).get()), "release_failed");
                    held_ = false;
                    return {true, normal};
                }
            }
            if (now() >= renew_at_ && state_.phase() == P::STOPPING)
                renew();
            std::this_thread::sleep_for(2ms);
        }
    } catch (const std::exception &e) {
        std::cerr << route_.name << " stop " << e.what() << '\n';
    }
    return {};
}
} // namespace whole
