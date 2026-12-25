#include "hand.hpp"
#include <iostream>
int main(int argc, char **argv) try {
    using namespace devices;
    if (argc != 5)
        throw std::invalid_argument(
            "usage: rocos_hand_node DOMAIN NAMESPACE YAML --sim|--read-only|--index-only|--full-hand");
    auto c = hands::load(argv[3], argv[4]);
    install_signals();
    auto network = config(argv[1], argv[2], "hand_" + c.resource.side());
    auto backend = hands::make_backend(c, hands::open_bus(c));
    comm::Node node(network);
    Resources pool;
    Endpoint hand(node, c.resource, pool, std::move(backend), c.schedule);
    std::cout << "ready " << c.resource.name << " " << c.schedule.model
              << " command_hz=" << c.schedule.command_hz << " feedback_hz=" << c.schedule.feedback_hz
              << std::endl;
    while (running())
        std::this_thread::sleep_for(20ms);
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
