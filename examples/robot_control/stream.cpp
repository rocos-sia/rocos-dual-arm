#include <rocos/robot.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>
using namespace std::chrono_literals;
int main(int argc, char **argv) try {
    using namespace rocos::robot;
    if (argc != 5)
        throw std::invalid_argument("DOMAIN NAMESPACE MASK SECONDS");
    RobotClient robot(std::stoul(argv[1]), argv[2]);
    const auto mask = std::stoul(argv[3]);
    auto seconds = std::stod(argv[4]);
    if (!(seconds >= .2 && seconds <= 600))
        throw std::invalid_argument("duration");
    auto initial = robot.acquire(mask);
    const auto origin = initial.reference();
    RobotAction a;
    a.mask(mask);
    std::cout << "READY mask=" << mask << std::endl;
    auto start = std::chrono::steady_clock::now();
    int count = 0;
    while (true) {
        double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        if (t >= seconds)
            break;
        a.q(origin);
        a.velocity_mask(count % 4 & mask);
        for (unsigned i = 0; i < 14; ++i) {
            a.q()[i] += .01 * std::sin(t);
            a.dq()[i] = .01 * std::cos(t);
        }
        for (unsigned side = 0; side < 2; ++side) {
            if (!(mask & (4u << side)))
                continue;
            const auto offset = 14 + (side ? initial.hand_dof()[0] : 0);
            const auto index = offset + std::min(1u + side, initial.hand_dof()[side] - 1u);
            const auto delta = std::round((side ? 15 : 5) * (1 - std::cos(t)));
            a.q()[index] = std::max(0.0, origin[index] - delta);
        }
        robot.send_action(a);
        if (robot.get_observation().valid_mask() != mask)
            throw std::runtime_error("invalid observation");
        std::this_thread::sleep_for(count++ % 2 ? 10ms : 45ms);
    }
    auto s = robot.finish();
    std::cout << "DONE accepted=" << s.accepted() << " dispatched=" << s.dispatched()
              << " skipped=" << s.skipped() << " normal=" << s.normal() << " stopped=" << s.stopped_mask()
              << std::endl;
    return s.normal() && s.normal_mask() == mask && s.accepted() == unsigned(count) ? 0 : 1;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
