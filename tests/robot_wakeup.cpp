// Observe the coordinator's device target topic, before the 50 Hz simulated hand samples it.
#include "device.hpp"
#include <rocos/robot.hpp>
#include <algorithm>
#include <iostream>

namespace {
using namespace std::chrono_literals;
using devices::ms;
using devices::now;
void check(bool ok, const char *why) {
    if (!ok)
        throw std::runtime_error(why);
}
int64_t median(std::vector<int64_t> samples) {
    std::sort(samples.begin(), samples.end());
    return samples.at(samples.size() / 2);
}
void test(const char *domain, const char *ns) {
    rocos::comm::Node observer(devices::config(domain, ns, "target_observer"));
    auto targets = observer.subscriber<device_v2::TargetPubSubType>(devices::left_hand.target(),
                                                                   devices::target_qos());
    rocos::robot::RobotClient robot(std::stoul(domain), ns);
    // Matching is asynchronous on the two DDS participants. Verify delivery on the
    // actual volatile topic in a separate simulated hold session before timing points.
    rocos::robot::RobotAction action;
    action.mask(4);
    action.q(robot.acquire(4).reference());
    constexpr int warmup = 10;
    robot.send_action_chunk(std::vector<rocos::robot::RobotAction>(warmup, action), 30 * ms);
    const auto discovery = now() + 400 * ms;
    for (;;) {
        auto t = targets.take();
        if (t && t.value->seq() == warmup)
            break;
        check(now() < discovery, "target observer did not receive final warmup row");
        std::this_thread::sleep_for(1ms);
    }
    const auto held = robot.finish();
    check(held.normal() && held.applied()[2] == warmup, "simulated hold not confirmed");
    action.q(robot.acquire(4).reference());

    // Interrupt a future plan. Waiting for each published point makes it impossible for
    // latest-only coalescing to explain a missing sample.
    const auto future = now() + 80 * ms;
    robot.send_action_chunk({action, action}, 50 * ms, future);
    std::vector<int64_t> points, rows;
    uint64_t seq = 0;
    for (int i = 0; i < 32; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(3 + i % 6));
        const auto sample = now();
        auto ack = robot.send_action(action, sample);
        check(ack.skipped == (i == 0 ? 2u : 0u), "unexpected replacement");
        for (;;) {
            if (auto t = targets.take()) {
                const auto received = now();
                check(t.value->seq() == ++seq && t.value->sampled_ns() == sample, "wrong point");
                points.push_back(received - sample);
                break;
            }
            check(now() - sample < 100 * ms, "point missing");
            std::this_thread::sleep_for(100us);
        }
    }
    // A 12.5 ms interval is shorter than, and incommensurate with, the 20 ms state grid.
    constexpr int64_t step = 12500000;
    constexpr int action_count = 20;
    const auto start = now() + 55 * ms;
    robot.send_action_chunk(std::vector<rocos::robot::RobotAction>(action_count, action), step, start);
    robot.send_action_chunk(std::vector<rocos::robot::RobotAction>(action_count, action), step, 0, true);
    int64_t stamp = 0;
    unsigned states = 0;
    while (rows.size() < 2 * action_count && now() < start + 2 * action_count * step + 70 * ms) {
        if (auto t = targets.take()) {
            const auto received = now();
            const int64_t due = start + int64_t(rows.size()) * step;
            check(t.value->seq() == ++seq && t.value->sampled_ns() == due, "unexpected row or drift");
            check(received >= due, "early row");
            rows.push_back(received - due);
        }
        const auto s = robot.get_observation();
        if (s.stamp_ns() >= start && s.stamp_ns() != stamp) {
            ++states;
            stamp = s.stamp_ns();
        }
        std::this_thread::sleep_for(150us);
    }
    check(rows.size() == 2 * action_count, "missing timed row");
    auto done = robot.finish();
    check(done.normal() && done.dispatched() == seq && done.applied()[2] == seq &&
              done.skipped() == 2 && done.source_row() == action_count - 1,
          "wrong final confirmation");
    std::cout << "point_count=" << points.size() << " point_median_ms=" << median(points) / 1e6
              << " rows=" << rows.size() << " row_median_ms=" << median(rows) / 1e6
              << " state_samples=" << states << std::endl;
    check(median(points) < 6 * ms && median(rows) < 6 * ms, "actions gated by maintenance");
    check(states >= 18 && states <= 29, "state publication followed action arrivals");

    // ABORT must invalidate the outstanding wake even if no more commands arrive.
    action.q(robot.acquire(4).reference());
    robot.send_action_chunk({action}, 50 * ms, now() + 90 * ms);
    auto cancelled = robot.abort();
    check(!cancelled.normal() && cancelled.reason() == "abort" && !cancelled.dispatched(),
          "future action escaped abort");
    std::this_thread::sleep_for(110ms);
    check(!targets.take(), "stale command after abort");
}
} // namespace

int main(int argc, char **argv) try {
    check(argc == 3, "expected DOMAIN NAMESPACE");
    test(argv[1], argv[2]);
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
