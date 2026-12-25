#include "device.hpp"
#include <cmath>
#include <ifaddrs.h>
#include <arpa/inet.h>
#include <cstdlib>
#include <net/if.h>
#include <csignal>
#include <iostream>

namespace devices {
namespace {
volatile std::sig_atomic_t alive = 1;
void end(int) {
    alive = 0;
}
bool active(Phase p) {
    return p == Phase::STARTING || p == Phase::READY || p == Phase::RUNNING;
}
} // namespace
void install_signals() {
    std::signal(SIGINT, end);
    std::signal(SIGTERM, end);
}
static int64_t unix_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}
int64_t clock_offset() {
    static const int64_t offset = []() -> int64_t {
        const char *addr = std::getenv("ROCOS_DDS_IPV4");
        if (!addr || std::string(addr) == "127.0.0.1")
            return 0;
        const char *mode = std::getenv("ROCOS_DDS_CLOCK");
        if (!mode || std::string(mode) != "unix")
            throw std::invalid_argument("LAN needs ROCOS_DDS_CLOCK=unix and synchronized hosts");
        return unix_ns() - local_now();
    }();
    return offset;
}
bool running() {
    static std::atomic<bool> synchronized{true};
    if (clock_offset() && std::abs(unix_ns() - now()) > 20 * ms)
        synchronized = false;
    return alive && synchronized;
}

comm::NodeConfig config(const char *domain, const char *ns, const std::string &name) {
    const auto id = std::stoul(domain);
    if (id > 232)
        throw std::invalid_argument("domain must be 0..232");
    const char *ip = std::getenv("ROCOS_DDS_IPV4");
    if (!ip)
        ip = "127.0.0.1";
    in_addr addr{};
    if (inet_pton(AF_INET, ip, &addr) != 1)
        throw std::invalid_argument("invalid ROCOS_DDS_IPV4");
    ifaddrs *all = nullptr;
    if (getifaddrs(&all) != 0)
        throw std::runtime_error("cannot read interfaces");
    bool found = false;
    for (auto *i = all; i; i = i->ifa_next)
        if (i->ifa_addr && i->ifa_addr->sa_family == AF_INET && (i->ifa_flags & IFF_UP) &&
            reinterpret_cast<sockaddr_in *>(i->ifa_addr)->sin_addr.s_addr == addr.s_addr)
            found = true;
    freeifaddrs(all);
    if (!found)
        throw std::invalid_argument("DDS IPv4 must be assigned to an up local interface");
    clock_offset();
    return {static_cast<unsigned>(id), name, ns, {ip}, 2000ms, 300ms};
}
const Route &route(const std::string &name) {
    for (auto *r : {&left, &right, &pair, &left_hand, &right_hand})
        if (r->name == name)
            return *r;
    throw std::invalid_argument("unknown device resource");
}

bool valid_target(const Route &r, const State &s, const std::string &lease, int64_t last, const Target &t,
                  int64_t time) {
    if ((s.phase() != Phase::READY && s.phase() != Phase::RUNNING) || t.instance() != s.instance() ||
        lease.empty() || t.lease().c_str() != lease || t.generation() != s.generation() || !s.session() ||
        t.session() != s.session() || t.seq() <= s.accepted() || t.dof() != r.dof || t.sampled_ns() <= last ||
        t.sampled_ns() > time || t.expires_ns() <= time || t.expires_ns() - t.sampled_ns() > 250 * ms ||
        t.velocity_mask() > r.velocity_bits())
        return false;
    for (unsigned i = 0; i < r.dof; ++i) {
        const double q = t.q()[i];
        if (!std::isfinite(q))
            return false;
        if (r.hand) {
            if (q != std::floor(q) || q < 0 || q > r.maximum)
                return false;
        } else if (!std::isfinite(t.dq()[i]))
            return false;
    }
    return true;
}

Endpoint::Endpoint(comm::Node &node, const Route &r, Resources &pool, std::unique_ptr<Backend> b,
                   Schedule schedule)
    : route_(r), resources_(pool), driver_(std::move(b)), schedule_(std::move(schedule)),
      targets_(node.subscriber<TargetPubSubType>(r.target(), target_qos())),
      states_(node.publisher<StatePubSubType>(r.state(), comm::Qos::state())),
      service_(node, r.control(), [this](const Control &c) { return manage(c, false); }),
      stop_(node, r.stop(), [this](const Control &c) { return manage(c, true); }),
      inspector_(node, r.inspect(), [this](const Inspect &q) { return inspect(q); }) {
    {
        std::lock_guard lock(resources_.mutex);
        state_.instance(comm::detail::new_identity());
        state_.resource(r.name);
        state_.dof(r.dof);
        state_.profile(schedule_.model);
        state_.maximum(r.maximum);
        state_.channel_order(schedule_.order);
    }
    worker_ = std::thread(&Endpoint::run, this);
}
Endpoint::~Endpoint() {
    quitting_ = true;
    worker_.join();
}

void Endpoint::halt(const char *why, bool finish) {
    state_.phase(Phase::STOPPING);
    state_.reason(why);
    finish_ = finish;
}
void Endpoint::release() {
    resources_.assign(route_.mask, {});
    lease_.clear();
    owner_.clear();
    state_.phase(Phase::IDLE);
    state_.valid(false);
}

comm::Result<Description> Endpoint::inspect(const Inspect &q) {
    using Result = comm::Result<Description>;
    std::lock_guard lock(resources_.mutex);
    if (q.resource().c_str() != route_.name || !state_.instance().size())
        return Result::failure(comm::Error::rejected, "unknown resource");
    Description info;
    info.snapshot(state_);
    if (!schedule_.model.empty())
        info.model(schedule_.model);
    else
        info.model(route_.hand ? "unconfigured_hand" : "streaming_servo");
    info.period_us(schedule_.command_hz
                       ? 1000000 / schedule_.command_hz
                       : std::chrono::duration_cast<std::chrono::microseconds>(route_.period()).count());
    info.velocity_bits(route_.velocity_bits());
    info.lease_duration_ns(lease_ns);
    bool first = true;
    for (unsigned i = 0; i < resources_.owners.size(); ++i) {
        if (!(route_.mask & (1U << i)))
            continue;
        if (first)
            info.first_owner(resources_.owners[i]);
        else
            info.peer_owner(resources_.owners[i]);
        first = false;
    }
    return Result::success(info);
}

Reply Endpoint::manage(const Control &c, bool stop_path) {
    using comm::Error;
    std::lock_guard lock(resources_.mutex);
    const auto time = now();
    const auto op = c.op();
    if (quitting_ || !running() || !state_.instance().size() || c.instance() != state_.instance() ||
        !c.owner().size() || c.deadline_ns() <= time || c.deadline_ns() - time > 2000 * ms ||
        stop_path != (op == Operation::ABORT || op == Operation::FINISH))
        return Reply::failure(Error::rejected, "wrong endpoint, instance or request deadline");
    if (op == Operation::ACQUIRE) {
        if (schedule_.read_only)
            return Reply::failure(Error::rejected, "read-only hand");
        if (state_.phase() != Phase::IDLE || (resources_.held & route_.mask))
            return Reply::failure(Error::busy, "CONTROL_BUSY");
        if (c.generation() != state_.generation())
            return Reply::failure(Error::conflict, "stale generation");
        const auto instance = state_.instance();
        lease_ = comm::detail::new_identity();
        owner_ = c.owner().c_str();
        resources_.assign(route_.mask, owner_);
        state_ = State{};
        state_.instance(instance);
        state_.resource(route_.name);
        state_.dof(route_.dof);
        state_.profile(schedule_.model);
        state_.maximum(route_.maximum);
        state_.channel_order(schedule_.order);
        state_.generation(c.generation() + 1);
        state_.phase(Phase::STARTING);
        last_sample_ = final_seq_ = 0;
        finish_ = false;
        expires_ = time + lease_ns;
        command_deadline_ = time + 800 * ms;
    } else {
        if (lease_.empty() || lease_ != c.lease().c_str() || owner_ != c.owner().c_str() ||
            c.generation() != state_.generation() || time >= expires_)
            return Reply::failure(Error::rejected, "invalid or expired lease");
        if (op == Operation::RENEW && (active(state_.phase()) || state_.phase() == Phase::STOPPING)) {
            expires_ = time + lease_ns;
        } else if (op == Operation::RELEASE && state_.phase() == Phase::STOPPED) {
            release();
        } else if (stop_path && active(state_.phase())) {
            if (op == Operation::FINISH && (!c.final_seq() || c.final_seq() != state_.accepted() ||
                                            c.final_seq() != state_.applied() || time >= command_deadline_))
                return Reply::failure(Error::rejected, "unmatched final sequence");
            final_seq_ = c.final_seq();
            halt(op == Operation::FINISH ? "finish" : "abort", op == Operation::FINISH);
        } else if (op == Operation::ABORT && state_.phase() == Phase::STOPPING) {
            halt("abort");
        } else {
            return Reply::failure(Error::rejected, "invalid transition");
        }
    }
    Grant result;
    result.lease(lease_);
    result.generation(state_.generation());
    result.lease_until_ns(expires_);
    return Reply::success(result);
}

void Endpoint::step(bool shutdown, bool command, bool feedback) {
    std::unique_lock lock(resources_.mutex);
    auto check = [&] {
        const auto time = now();
        if (active(state_.phase())) {
            if (shutdown)
                halt("shutdown");
            else if (time >= expires_)
                halt("lease_expired");
            else if (time >= command_deadline_)
                halt("target_expired");
        }
    };
    check();
    if (!shutdown && feedback && state_.phase() == Phase::IDLE && !route_.hand)
        driver_->idle(state_);
    if (!shutdown && feedback && schedule_.feedback_hz && state_.phase() == Phase::IDLE) {
        try {
            driver_->sample(state_);
            state_.reference(state_.actual());
        } catch (const std::exception &e) {
            std::cerr << route_.name << " idle: " << e.what() << '\n';
            state_.valid(false);
            state_.reason("feedback_error");
            state_.phase(Phase::FAULT);
        }
    }
    if (state_.phase() == Phase::STARTING) {
        auto initial = state_;
        lock.unlock();
        bool started = true;
        try {
            driver_->start(initial);
        } catch (const std::exception &e) {
            std::cerr << route_.name << " start: " << e.what() << '\n';
            started = false;
        }
        lock.lock();
        if (state_.phase() == Phase::STARTING) {
            if (started) {
                state_ = initial;
                if (schedule_.feedback_hz)
                    feedback = false;
                state_.phase(Phase::READY);
            } else
                halt("start_failed");
        }
        check();
    }
    if (active(state_.phase())) {
        try {
            if (feedback)
                driver_->sample(state_);
            if (!state_.valid() || (schedule_.feedback_hz && now() - state_.stamp_ns() > 150 * ms))
                halt("invalid_feedback");
            if (command) {
                auto incoming = targets_.take();
                check();
                if (incoming && active(state_.phase())) {
                    const auto &t = *incoming.value;
                    if (valid_target(route_, state_, lease_, last_sample_, t, now())) {
                        auto accepted = now();
                        // A physical hand transaction can span several CAN frames.
                        if (schedule_.feedback_hz && t.expires_ns() > expires_) {
                            Target bounded = t;
                            bounded.expires_ns(expires_);
                            driver_->send(bounded, state_);
                        } else
                            driver_->send(t, state_);
                        state_.accepted_ns(accepted);
                        state_.accepted_count(state_.accepted_count() + 1);
                        last_sample_ = t.sampled_ns();
                        command_deadline_ = t.expires_ns();
                        state_.accepted(t.seq());
                        state_.phase(Phase::RUNNING);
                    } else
                        state_.rejected(state_.rejected() + 1);
                }
            }
        } catch (const std::exception &e) {
            std::cerr << route_.name << " stream: " << e.what() << '\n';
            halt("device_error");
        }
    }
    if (state_.phase() == Phase::STOPPING) {
        State terminal = state_;
        const bool finish = finish_ && now() < expires_ && !shutdown;
        lock.unlock();
        bool stopped = false;
        try {
            stopped = driver_->stop(finish, terminal);
        } catch (const std::exception &e) {
            std::cerr << route_.name << " stop: " << e.what() << '\n';
        }
        lock.lock();
        terminal.reason(state_.reason());
        terminal.valid(false);
        terminal.normal(finish && finish_ && stopped && terminal.normal() &&
                        terminal.applied() == final_seq_);
        terminal.phase(stopped ? Phase::STOPPED : Phase::FAULT);
        state_ = terminal;
    }
    if (state_.phase() == Phase::STOPPED && now() >= expires_)
        release();
}

void Endpoint::run() {
    using Ns = std::chrono::nanoseconds;
    const Ns period = schedule_.command_hz ? Ns(1000000000 / schedule_.command_hz) : Ns(route_.period());
    const Ns sampling = schedule_.feedback_hz ? Ns(1000000000 / schedule_.feedback_hz) : period;
    auto next = Clock::now(), read = next, publish = next;
    for (;;) {
        auto before = Clock::now();
        const bool command = before >= next, feedback = before >= read;
        const auto skipped = command ? (before - next) / period : 0;
        if (command)
            next += (skipped + 1) * period;
        if (feedback)
            read += ((before - read) / sampling + 1) * sampling;
        const bool done = quitting_ || !running();
        step(done, command, feedback);
        State snapshot;
        {
            std::lock_guard lock(resources_.mutex);
            if (command && active(state_.phase())) {
                state_.ticks(state_.ticks() + 1);
                state_.missed(state_.missed() + skipped);
            }
            snapshot = state_;
        }
        if (done || route_.hand || before >= publish) {
            states_.publish(snapshot);
            const auto interval = active(snapshot.phase()) ? 4ms : 20ms;
            publish += ((before - publish) / interval + 1) * interval;
        }
        if (done)
            return;
        std::this_thread::sleep_until(std::min(next, read));
    }
}
} // namespace devices
