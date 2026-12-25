#include "scheduler.hpp"
#include <iostream>
#include <limits>
using namespace whole;
namespace {
void check(bool ok, const char *why) {
    if (!ok)
        throw std::runtime_error(why);
}
template <class F> void reject(F f) {
    try {
        f();
    } catch (const std::invalid_argument &) {
        return;
    }
    throw std::runtime_error("invalid plan accepted");
}
Request chunk(uint64_t seq, int64_t now, int n) {
    Request r;
    r.op(Operation::REPLACE);
    r.seq(seq);
    r.mask(15);
    r.sampled_ns(now);
    r.step_ns(50 * ms);
    for (int i = 0; i < n; ++i) {
        RobotAction a;
        a.mask(15);
        a.q().resize(36);
        a.q()[0] = .001 * (i + 1);
        a.q()[14] = i;
        a.q()[35] = i;
        r.actions().push_back(a);
    }
    return r;
}
void test(const Settings &cfg) {
    constexpr int64_t t = 1000 * ms;
    ActionScheduler scheduler(cfg);
    scheduler.reset(15, {});
    check(!scheduler.next_due(), "new session has work");
    auto a = chunk(1, t, 4);
    check(!scheduler.submit(a, t), "first plan");
    check(scheduler.next_due() == t && !scheduler.take(t - 1), "premature dispatch");
    check(scheduler.take(t)->row == 0, "first row");
    check(scheduler.next_due() == t + 50 * ms, "next deadline");
    check(!scheduler.take(t + 10 * ms), "replayed old command");
    reject([&] { scheduler.submit(a, t + 1); });
    auto invalid = [&](auto change) {
        auto b = chunk(2, t + ms, 4);
        change(b);
        reject([&] { scheduler.submit(b, t + ms); });
        RobotState state;
        scheduler.describe(state);
        check(state.accepted() == 1 && state.pending() == 3, "rejection destroyed active plan");
    };
    invalid([](Request &r) { r.actions()[1].q()[2] = std::numeric_limits<double>::infinity(); });
    invalid([](Request &r) { r.actions()[0].q()[14] = .2; });
    invalid([](Request &r) { r.actions()[1].q()[30] = 1001; });
    invalid([](Request &r) { r.actions()[1].q()[3] = .6; });
    invalid([](Request &r) { r.actions()[0].mask(12); });
    invalid([](Request &r) { r.actions()[0].velocity_mask(4); });
    invalid([](Request &r) { r.actions()[1].dq()[7] = 3; });
    invalid([](Request &r) { r.step_ns(0); });
    invalid([](Request &r) { r.sampled_ns(t + 2 * ms); });
    invalid([](Request &r) { r.start_ns(t - 300 * ms); });
    invalid([](Request &r) { r.start_ns(t + 400 * ms); });
    invalid([](Request &r) {
        r.op(Operation::APPEND);
        r.start_ns(t + 201 * ms);
    });
    invalid([](Request &r) { r.actions().resize(65); });
    auto b = chunk(2, t + 80 * ms, 5);
    b.start_ns(t);
    check(scheduler.submit(b, t + 80 * ms) == 4, "rolling skip count");
    auto row = scheduler.take(t + 80 * ms);
    check(row && row->seq == 1 && row->row == 1, "preserve current interval");
    auto c = chunk(3, t + 81 * ms, 2);
    c.op(Operation::APPEND);
    check(!scheduler.submit(c, t + 81 * ms) && scheduler.end() == t + 350 * ms, "append");
    row = scheduler.take(t + 165 * ms);
    check(row && row->seq == 2 && row->row == 3, "skip overdue rows");
    check(!scheduler.take(t + 165 * ms), "burst");
    auto p = chunk(4, t + 170 * ms, 1);
    p.op(Operation::POINT);
    p.step_ns(0);
    check(scheduler.submit(p, t + 170 * ms) == 3, "point replacement");
    check(scheduler.next_due() == p.sampled_ns(), "point did not preempt chunk deadline");
    check(scheduler.take(t + 171 * ms)->seq == 4 && !scheduler.next_due(), "point");
    reject([&] { scheduler.submit(chunk(5, t + 340 * ms, 1), t + 340 * ms); });
    scheduler.reset(15, {});
    auto fast = chunk(1, t, 64);
    fast.step_ns(10 * ms);
    scheduler.submit(fast, t);
    auto overflow = chunk(2, t + ms, 1);
    overflow.op(Operation::APPEND);
    reject([&] { scheduler.submit(overflow, t + ms); });
    for (unsigned i = 0; i < 64; ++i) {
        auto due = scheduler.take(t + i * 10 * ms + ms);
        check(due && due->row == i, "100 Hz grid");
    }
    scheduler.reset(15, {});
    auto bad_start = chunk(1, t, 1);
    bad_start.actions()[0].velocity_mask(1);
    bad_start.actions()[0].dq()[0] = .2;
    reject([&] { scheduler.submit(bad_start, t); });
    auto jump = chunk(1, t, 3);
    jump.actions()[1].q()[0] = .025;
    jump.actions()[2].q()[0] = .05;
    scheduler.submit(jump, t);
    scheduler.take(t);
    reject([&] { scheduler.take(t + 100 * ms); });
    RobotState s;
    s.mask(15);
    s.actual().resize(36);
    s.reference().resize(36);
    s.valid_mask(15);
    s.source_ns().fill(t);
    SafetyManager::feedback(s, t, cfg);
    s.source_ns()[2] = t - 150 * ms;
    reject([&] { SafetyManager::feedback(s, t, cfg); });
}
} // namespace
int main(int argc, char **argv) try {
    check(argc == 2, "expected coordinator YAML");
    test(load_settings(argv[1]));
    std::cout << "scheduler and safety passed\n";
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
