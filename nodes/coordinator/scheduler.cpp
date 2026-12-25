#include "scheduler.hpp"
#include <cmath>
#include <stdexcept>
namespace whole {
namespace {
void check(bool ok, const char *what) {
    if (!ok)
        throw std::invalid_argument(what);
}
unsigned group(unsigned j, const Settings &cfg) {
    return j < 7 ? 1 : j < 14 ? 2 : j < cfg.offset(8) ? 4 : 8;
}
} // namespace
void SafetyManager::validate(const RobotAction &a, unsigned mask, const Settings &cfg) {
    check(a.q().size() == cfg.size(), "target length");
    check(mask && mask <= 15 && a.mask() == mask && !(a.velocity_mask() & ~(mask & 3U)), "resource mask");
    for (unsigned i = 0; i < cfg.size(); ++i) {
        double x = a.q()[i];
        check(std::isfinite(x), "nonfinite target");
        if (i < 14)
            check(std::isfinite(a.dq()[i]) && std::abs(a.dq()[i]) <= cfg.speed, "invalid velocity");
        if (!(mask & group(i, cfg)))
            continue;
        if (i < 14)
            check(std::abs(x) <= cfg.range, "arm range");
        else
            check(x == std::floor(x) && x >= 0 && x <= cfg.hands[i >= cfg.offset(8)].maximum, "hand range");
    }
}
void SafetyManager::transition(const Positions &from, const RobotAction &next, bool first,
                               const Settings &cfg) {
    check(from.size() == cfg.size() && next.q().size() == cfg.size(), "transition length");
    for (unsigned i = 0; i < cfg.size(); ++i)
        if (next.mask() & group(i, cfg)) {
            const double limit = i < 14 ? cfg.jump : cfg.hand_jump[i >= cfg.offset(8)];
            check(std::isfinite(from[i]) && std::abs(next.q()[i] - from[i]) <= limit, "target jump");
            if (first && i < 14 && (next.velocity_mask() & group(i, cfg)))
                check(std::abs(next.dq()[i]) <= cfg.initial, "initial velocity");
        }
}
void SafetyManager::feedback(const RobotState &s, int64_t now, const Settings &cfg) {
    check(s.actual().size() == cfg.size() && s.reference().size() == cfg.size(), "feedback length");
    check(s.mask() && s.valid_mask() == s.mask(), "invalid_feedback");
    for (int i = 0; i < 4; ++i)
        if (s.mask() & (1U << i)) {
            auto stamp = s.source_ns()[i];
            check(stamp > 0 && stamp <= now && now - stamp < cfg.feedback, "stale_feedback");
        }
    for (unsigned i = 0; i < cfg.size(); ++i)
        if (s.mask() & group(i, cfg))
            check(std::isfinite(s.actual()[i]) && std::isfinite(s.reference()[i]), "invalid_feedback");
}
void ActionScheduler::reset(unsigned mask, const Positions &origin) {
    *this = ActionScheduler{cfg_};
    mask_ = mask;
    previous_ = origin;
    if (previous_.empty())
        previous_.resize(cfg_.size());
    check(previous_.size() == cfg_.size(), "origin length");
}
unsigned ActionScheduler::submit(const Request &r, int64_t now) {
    const auto &actions = r.actions();
    bool point = r.op() == Operation::POINT, append = r.op() == Operation::APPEND;
    check(point || append || r.op() == Operation::REPLACE, "invalid action operation");
    check(r.seq() > seq_ && r.sampled_ns() > last_sample_ && r.sampled_ns() <= now &&
              now - r.sampled_ns() < cfg_.input,
          "stale input");
    check(r.mask() == mask_ && !actions.empty() && actions.size() <= 64, "invalid plan size or mask");
    if (point)
        check(actions.size() == 1 && !r.start_ns() && !r.step_ns(), "point shape");
    else
        check(r.step_ns() >= cfg_.min_step && r.step_ns() <= cfg_.max_step, "step outside configured limits");
    for (const auto &a : actions)
        SafetyManager::validate(a, mask_, cfg_);
    if (last_due_)
        check(now < last_due_ + cfg_.input, "input_timeout");
    int64_t start = point ? r.sampled_ns() : r.start_ns();
    if (append) {
        check(end_ >= now && end_ && (!start || start == end_), "append gap");
        start = end_;
    } else if (!start)
        start = now;
    check(start > 0 && start <= now + cfg_.horizon, "invalid start");
    int64_t interval = point ? 0 : r.step_ns();
    auto end = start + interval * static_cast<int64_t>(actions.size());
    check(end <= now + cfg_.horizon, "plan horizon");
    unsigned first = 0;
    if (!point)
        while (first < actions.size() && start + interval * first < now)
            ++first;
    check(first < actions.size(), "expired chunk");
    int64_t cut = start + first * interval;
    auto candidate = plan_;
    if (!append)
        while (!candidate.empty() && (point || candidate.back().due >= cut))
            candidate.pop_back();
    int64_t prior = candidate.empty() ? last_due_ : candidate.back().due;
    check(!prior ? cut <= now + cfg_.max_step : cut > prior && cut - prior < cfg_.input,
          "plan gap or reordering");
    check(candidate.size() + actions.size() - first <= 64, "queue capacity");
    for (unsigned i = first; i < actions.size(); ++i) {
        SafetyManager::transition(candidate.empty() ? previous_ : candidate.back().action.q(), actions[i],
                                  !last_due_ && candidate.empty(), cfg_);
        candidate.push_back(
            {actions[i], start + interval * i, start + interval * (i + 1), r.seq(), i, point});
    }
    unsigned dropped = first + plan_.size() + (actions.size() - first) - candidate.size();
    plan_.swap(candidate);
    seq_ = r.seq();
    last_sample_ = r.sampled_ns();
    end_ = end;
    skipped_ += dropped;
    return dropped;
}
std::optional<Step> ActionScheduler::take(int64_t now) {
    if (plan_.empty() || plan_.front().due > now)
        return {};
    while (plan_.size() > 1 && plan_[1].due <= now) {
        plan_.pop_front();
        ++skipped_;
    }
    auto step = plan_.front();
    if (!step.point && now >= step.end) {
        plan_.pop_front();
        ++skipped_;
        return {};
    }
    check(now - step.due < cfg_.input, "expired action");
    SafetyManager::transition(previous_, step.action, !last_due_, cfg_);
    plan_.pop_front();
    previous_ = step.action.q();
    last_due_ = step.due;
    return step;
}
void ActionScheduler::describe(RobotState &s) const {
    s.pending(plan_.size());
    s.skipped(skipped_);
    s.accepted(seq_);
    s.plan_end_ns(end_);
}
} // namespace whole
