#include "hand.hpp"
#include "socket_bus.hpp"
#include <filesystem>
#include <fstream>
#include <cstdio>
#include <iostream>
#include <regex>
namespace devices::hands {
namespace {
namespace fs = std::filesystem;
std::string read_line(const fs::path &path) {
    std::ifstream file(path);
    std::string value;
    std::getline(file, value);
    return value;
}
} // namespace
std::string resolve_adapter(const Config &c, const std::filesystem::path &sysfs) {
    std::string match;
    for (const auto &entry : fs::directory_iterator(sysfs)) {
        auto path = entry.path();
        if (read_line(path / "type") != "280" || read_line(path / "dev_port") != std::to_string(c.port) ||
            read_line(path / "device/../product") != c.product ||
            (!c.serial.empty() && read_line(path / "device/../serial") != c.serial))
            continue;
        if (!match.empty())
            throw std::runtime_error("ambiguous CAN adapter");
        match = path.filename().string();
    }
    if (!std::regex_match(match, std::regex("can[0-9]+")))
        throw std::runtime_error("matching CAN adapter not found");
    return match;
}
namespace {
std::string resolve(const Config &c) {
    auto match = resolve_adapter(c, "/sys/class/net");
    std::string cmd = "/usr/sbin/ip -details link show dev " + match;
    auto *f = popen(cmd.c_str(), "r");
    if (!f)
        throw std::runtime_error("cannot check bitrate");
    std::string details;
    char line[512];
    while (fgets(line, sizeof(line), f))
        details += line;
    if (pclose(f) != 0 || details.find("bitrate " + std::to_string(c.bitrate) + " ") == std::string::npos ||
        details.find("can state ERROR-ACTIVE") == std::string::npos)
        throw std::runtime_error("check CAN interface state and bitrate");
    std::clog << "CAN " << match << " configured hint=" << c.interface << " product=" << c.product << '\n';
    return match;
}
} // namespace
std::unique_ptr<Bus> open_bus(const Config &c) {
    if (c.generic())
        return {};
    if (c.mode == Mode::sim)
        return simulated_bus(c);
    auto interface = resolve(c);
    auto bus = std::make_unique<SocketBus>(interface, c);
    if (resolve_adapter(c, "/sys/class/net") != interface)
        throw std::runtime_error("adapter changed during open");
    return bus;
}
} // namespace devices::hands
