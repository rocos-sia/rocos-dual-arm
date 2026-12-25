#include "link.hpp"
#include <algorithm>
#include <condition_variable>
#include <iostream>
#include <filesystem>
namespace whole {
namespace {
bool active(Phase p) {
    return p == Phase::READY || p == Phase::RUNNING || p == Phase::DRAINING;
}
bool terminal(Phase p) {
    return p == Phase::STOPPED || p == Phase::FAULT || p == Phase::IDLE;
}
} // namespace
class Coordinator {
    const Settings cfg_;
    std::vector<std::unique_ptr<Link>> links_;
    std::vector<Link *> group_;
    ActionScheduler plan_;
    std::mutex mutex_;
    std::condition_variable wake_;
    bool event_ = false;
    RobotState state_;
    std::string owner_, token_;
    int64_t expires_ = 0, first_deadline_ = 0;
    unsigned last_row_ = 0;
    bool cancel_ = false;
    comm::Publisher<RobotStatePubSubType> publisher_;
    std::unique_ptr<Server> server_;

    Reply handle(const Request &r) {
        std::lock_guard guard(mutex_);
        auto time = now();
        try {
            require(devices::running() && r.instance() == state_.instance() && r.deadline_ns() > time &&
                        r.deadline_ns() - time <= 1000 * ms && r.owner().size(),
                    "wrong instance or deadline");
            Response result;
            if (r.op() == Operation::ACQUIRE) {
                if (state_.phase() != Phase::IDLE && state_.phase() != Phase::STOPPED)
                    return Reply::failure(comm::Error::busy, "CONTROL_BUSY");
                require(r.generation() == state_.generation() && r.mask() && r.mask() <= 15,
                        "invalid generation or mask");
                RobotState next;
                cfg_.describe(next);
                next.instance(state_.instance());
                next.generation(state_.generation() + 1);
                next.mask(r.mask());
                next.phase(Phase::STARTING);
                state_ = next;
                owner_ = r.owner().c_str();
                token_ = comm::detail::new_identity();
                expires_ = time + cfg_.lease;
                cancel_ = false;
                last_row_ = 0;
            } else {
                require(r.owner().c_str() == owner_ && !token_.empty() && r.lease().c_str() == token_ &&
                            r.generation() == state_.generation() && time < expires_ &&
                            r.mask() == state_.mask(),
                        "invalid lease");
                if (r.op() == Operation::RENEW)
                    expires_ = time + cfg_.lease;
                else if (r.op() == Operation::ABORT)
                    cancel_ = true;
                else {
                    require(!cancel_ && (state_.phase() == Phase::READY || state_.phase() == Phase::RUNNING),
                            "not accepting actions");
                    if (r.op() == Operation::FINISH) {
                        require(state_.accepted() && r.seq() == state_.accepted(), "missing final action");
                        state_.phase(Phase::DRAINING);
                    } else {
                        result.skipped(plan_.submit(r, time));
                        last_row_ = r.actions().size() - 1;
                        plan_.describe(state_);
                    }
                }
            }
            result.generation(state_.generation());
            result.lease(token_);
            result.seq(state_.accepted());
            // Remember notifications delivered while the worker publishes or starts a session.
            // Renewals only extend the deadline, so an existing earlier wake is safe.
            if (r.op() != Operation::RENEW) {
                event_ = true;
                wake_.notify_one();
            }
            return Reply::success(result);
        } catch (const std::exception &e) {
            return Reply::failure(comm::Error::rejected, e.what());
        }
    }
    void checkOwner() {
        require(devices::running(), "shutdown");
        require(!cancel_, "abort");
        require(now() < expires_, "client_lease_expired");
    }
    void invalidate() {
        state_.valid_mask(0);
        state_.velocity_mask(0);
        state_.torque_mask(0);
        state_.current_mask(0);
        state_.force_mask(0);
        state_.tactile_mask(0);
    }
    void sample() {
        invalidate();
        for (auto *link : group_)
            link->aggregate(state_);
        SafetyManager::feedback(state_, now(), cfg_);
    }
    void start(unsigned mask) {
        group_.clear();
        for (auto &p : links_) {
            // Exactly one arm route: single side or the paired StreamingServo session.
            const auto route = p->mask();
            if (route <= 3 ? route == (mask & 3) : (route & mask) != 0)
                group_.push_back(p.get());
        }
        // Discover first. Never hold a subset of leases while waiting for DDS discovery.
        for (auto *link : group_)
            link->prepare("coordinator-" + std::to_string(state_.generation()));
        auto deadline = now() + cfg_.start;
        for (auto *link : group_) {
            {
                std::lock_guard guard(mutex_);
                checkOwner();
            }
            link->acquire();
        }
        for (auto *link : group_)
            while (!link->ready()) {
                require(now() < deadline, "start_timeout");
                std::this_thread::sleep_for(1ms);
            }
        std::lock_guard guard(mutex_);
        checkOwner();
        sample();
        plan_.reset(mask, state_.reference());
        first_deadline_ = now() + cfg_.first;
        state_.phase(Phase::READY);
    }
    int64_t nextWake(int64_t maintenance) const {
        if (!active(state_.phase()))
            return maintenance;
        const auto input = plan_.last_due() ? plan_.last_due() + cfg_.input : first_deadline_;
        auto deadline = std::min({maintenance, expires_, input});
        for (unsigned i = 0; i < 4; ++i)
            if (state_.mask() & (1U << i))
                deadline = std::min(deadline, state_.source_ns()[i] + cfg_.feedback);
        if (auto due = plan_.next_due())
            deadline = std::min(deadline, *due);
        // After the final interval, check outstanding device acknowledgements on maintenance
        // wakes. Waiting on an already expired interval would otherwise spin.
        if (state_.phase() == Phase::DRAINING && plan_.end() > now())
            deadline = std::min(deadline, plan_.end());
        return deadline;
    }
    bool step() {
        checkOwner();
        sample();
        const auto time = now();
        if (!plan_.last_due())
            require(time < first_deadline_, "first_action_timeout");
        else
            require(time - plan_.last_due() < cfg_.input, "input_timeout");
        if (auto due = plan_.next_due(); due && *due <= time) {
            if (auto s = plan_.take(time)) {
                auto id = state_.dispatched() + 1;
                for (auto *link : group_)
                    link->send(*s, id);
                state_.dispatched(id);
                state_.source_seq(s->seq);
                state_.source_row(s->row);
                if (state_.phase() == Phase::READY)
                    state_.phase(Phase::RUNNING);
            }
            plan_.describe(state_);
        }
        if (state_.phase() != Phase::DRAINING || !plan_.empty() || time < plan_.end())
            return false;
        require(state_.dispatched() && state_.source_seq() == state_.accepted() &&
                    state_.source_row() == last_row_,
                "missed_final_row");
        for (unsigned i = 0; i < 4; ++i)
            if ((state_.mask() & (1U << i)) && state_.applied()[i] != state_.dispatched())
                return false;
        return true;
    }
    void publish() {
        RobotState snapshot;
        {
            std::lock_guard guard(mutex_);
            state_.stamp_ns(now());
            snapshot = state_;
        }
        publisher_.publish(snapshot);
    }
    void close(bool finish, std::string why) {
        uint64_t final;
        {
            std::lock_guard guard(mutex_);
            if (finish && (cancel_ || !devices::running() || now() >= expires_)) {
                finish = false;
                why = cancel_ ? "abort" : (!devices::running() ? "shutdown" : "client_lease_expired");
            }
            state_.phase(Phase::STOPPING);
            invalidate();
            state_.pending(0);
            state_.reason(why.substr(0, 128));
            final = state_.dispatched();
        }
        publish();
        // Fan out stops before waiting for any one device's braking or release.
        std::vector<std::pair<unsigned, std::future<Link::Result>>> pending;
        unsigned held = 0, stopped = 0, normal = 0;
        for (auto *link : group_)
            if (link->held()) {
                held |= link->mask();
                pending.emplace_back(link->mask(),
                                     std::async(std::launch::async, &Link::close, link, finish, final));
            }
        for (auto &job : pending) {
            auto result = job.second.get();
            if (result.stopped)
                stopped |= job.first;
            if (result.normal)
                normal |= job.first;
        }
        std::lock_guard guard(mutex_);
        state_.normal_mask(normal);
        state_.stopped_mask(stopped);
        state_.normal(finish && normal == state_.mask() && !cancel_);
        state_.phase(held == stopped ? Phase::STOPPED : Phase::FAULT);
        if (finish && !state_.normal())
            state_.reason("finish_unconfirmed");
        token_.clear();
        owner_.clear();
        std::cout << "terminal generation=" << state_.generation() << " reason=" << state_.reason()
                  << " stopped=" << stopped << " dispatched=" << final << " normal=" << state_.normal()
                  << std::endl;
    }

  public:
    Coordinator(comm::Node &node, Settings cfg)
        : cfg_(std::move(cfg)), plan_(cfg_),
          publisher_(node.publisher<RobotStatePubSubType>(topic, comm::Qos::state())) {
        cfg_.describe(state_);
        state_.instance(comm::detail::new_identity());
        for (auto *route : {&devices::left, &devices::right, &devices::pair, &devices::left_hand,
                            &devices::right_hand})
            links_.push_back(std::make_unique<Link>(node, *route, cfg_));
        server_ = std::make_unique<Server>(node, service, [this](const Request &r) { return handle(r); });
    }
    void run() {
        auto maintenance = now();
        while (true) {
            Phase phase;
            unsigned mask;
            bool finish = false, transition = false;
            {
                std::unique_lock lock(mutex_);
                // DDS deadlines use the session clock. Sleep on steady_clock even in LAN mode.
                const auto deadline = nextWake(maintenance) - devices::clock_offset();
                wake_.wait_until(lock, devices::Clock::time_point(std::chrono::nanoseconds(deadline)),
                                 [this] { return event_; });
                event_ = false;
                phase = state_.phase();
                mask = state_.mask();
                if (!devices::running() && terminal(phase))
                    break;
            }
            try {
                if (phase == Phase::STARTING) {
                    start(mask);
                    transition = true;
                } else if (active(phase)) {
                    std::lock_guard guard(mutex_);
                    finish = step();
                }
                if (terminal(phase)) {
                    std::lock_guard guard(mutex_);
                    if (terminal(state_.phase())) {
                        invalidate();
                        for (auto &p : links_)
                            p->observe(state_);
                    }
                }
                if (finish) {
                    close(true, "finish");
                    transition = true;
                }
            } catch (const std::exception &e) {
                close(false, e.what());
                transition = true;
            }
            // Keep the state grid anchored even under a burst of single-point updates.
            const auto time = now();
            if (transition || time >= maintenance)
                publish();
            if (time >= maintenance)
                maintenance += ((time - maintenance) / cfg_.tick + 1) * cfg_.tick;
        }
    }
};
} // namespace whole
int main(int argc, char **argv) try {
    if ((argc != 4 && argc != 5) || std::string(argv[3]) != "--sim")
        throw std::invalid_argument("usage: rocos_coordinator DOMAIN NAMESPACE --sim [coordinator.yaml]");
    devices::install_signals();
    devices::comm::Node node(devices::config(argv[1], argv[2], "coordinator"));
    auto path = argc == 5 ? std::filesystem::path(argv[4])
                          : std::filesystem::canonical("/proc/self/exe").parent_path().parent_path() /
                                "share/rocos_robot/coordinator.yaml";
    whole::Coordinator coordinator(node, whole::load_settings(path));
    std::cout << "ready coordinator simulation only" << std::endl;
    coordinator.run();
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
