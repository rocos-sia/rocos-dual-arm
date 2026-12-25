// Simulated motion only. Watch mode also works with physical hands.
#include <rocos/hands.hpp>
#include "device.hpp"
#include <cmath>
#include <iostream>
#include <sstream>
namespace {
using namespace devices;
using namespace rocos::hands;
std::mutex output;
void log(const std::string &line) {
    std::lock_guard guard(output);
    std::cout << line << std::endl;
}
void run(Hand &hand, Side side, double seconds, bool watch) {
    auto d = hand.inspect();
    bool l = side == Side::left;
    std::string tag = l ? "left" : "right";
    const std::string model = d.model().c_str();
    if (!watch && model != "l20_sim" && model != "rh56e2_sim" && model != "generic_sim")
        throw std::runtime_error("simulation-only motion example");
    auto s = watch ? hand.read() : hand.acquire();
    std::vector<int> q(s.actual().begin(), s.actual().begin() + s.dof());
    const auto start = now(), end = start + int64_t(seconds * 1e9);
    int64_t next = start, renew = start + 250 * ms, report = start + 10000 * ms;
    int64_t stamp = 0, gap = 0, age = 0;
    uint64_t samples = 0, sent = 0;
    log("READY " + tag + " model=" + d.model().c_str() + " period_us=" + std::to_string(d.period_us()));
    auto stats = [&](const std::string &label) {
        std::ostringstream out;
        out << label << " " << tag << " seconds=" << (now() - start) / 1e9 << " sent=" << sent
            << " applied=" << s.applied() << " selected=" << s.accepted_count() << " samples=" << samples
            << " ticks=" << s.ticks() << " missed=" << s.missed() << " max_gap_ms=" << gap / 1e6
            << " max_age_ms=" << age / 1e6 << " normal=" << s.normal() << " rejected=" << s.rejected();
        log(out.str());
    };
    while (running() && now() < end) {
        s = hand.read();
        const auto time = now();
        if (s.phase() == Phase::FAULT || (!watch && !s.valid()))
            throw std::runtime_error("invalid feedback " + tag);
        if (s.valid()) {
            age = std::max(age, time - s.stamp_ns());
            if (s.stamp_ns() > stamp) {
                if (stamp)
                    gap = std::max(gap, s.stamp_ns() - stamp);
                stamp = s.stamp_ns();
                ++samples;
            }
        }
        if (time - (stamp ? stamp : start) > 150 * ms)
            throw std::runtime_error("stale feedback " + tag);
        if (!watch && time >= renew) {
            hand.renew();
            renew = time + 250 * ms;
        }
        if (!watch && time >= next) {
            auto sampled = Clock::now();
            double t = (time - start) / 1e9;
            for (unsigned j = 0; j < q.size(); ++j)
                q[j] = std::lround(s.maximum() / 2 + std::min(30u, s.maximum() / 2) *
                                         std::sin((1 + .1 * j) * t));
            sent = hand.send(q, sampled);
            int64_t period = int64_t(d.period_us()) * 1000;
            next += ((time - next) / period + 1) * period;
        }
        if (time >= report) {
            stats("LIVE");
            report += 10000 * ms;
        }
        std::this_thread::sleep_for(1ms);
    }
    if (!watch)
        s = running() ? hand.finish() : hand.abort();
    if (!samples || !running())
        throw std::runtime_error("interrupted or no samples");
    stats("DONE");
}
} // namespace
int main(int argc, char **argv) try {
    if (argc != 6)
        throw std::invalid_argument("usage: rocos_hands DOMAIN NAMESPACE left|right|both SECONDS watch|sim");
    const std::string side = argv[3], mode = argv[5];
    double seconds = std::stod(argv[4]);
    if (!(seconds > 0 && seconds <= 86400) || (side != "left" && side != "right" && side != "both") ||
        (mode != "watch" && mode != "sim"))
        throw std::invalid_argument("invalid arguments");
    install_signals();
    comm::Node node(config(argv[1], argv[2], "hands_client"));
    std::unique_ptr<Hand> l, r;
    if (side != "right")
        l = std::make_unique<Hand>(node, Side::left);
    if (side != "left")
        r = std::make_unique<Hand>(node, Side::right);
    std::vector<std::future<void>> jobs;
    if (l)
        jobs.push_back(
            std::async(std::launch::async, run, std::ref(*l), Side::left, seconds, mode == "watch"));
    if (r)
        jobs.push_back(
            std::async(std::launch::async, run, std::ref(*r), Side::right, seconds, mode == "watch"));
    for (auto &job : jobs)
        job.get();
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
