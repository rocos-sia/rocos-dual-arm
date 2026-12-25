#include "hand.hpp"
#include <yaml-cpp/yaml.h>
#include <set>
namespace devices::hands {
Config load(const std::string &path, const std::string &mode) {
    auto root = YAML::LoadFile(path);
    const auto hands = root["hands"];
    if (!root.IsMap() || root.size() != 1 || !hands.IsMap() || hands.size() != 1)
        throw std::invalid_argument("exactly one hand per file");
    auto side = hands.begin()->first.as<std::string>();
    const auto y = hands[side];
    Config c{};
    c.resource = route("hands/" + side);
    if (!y.IsMap() || (y["mount"] && y["mount"].as<std::string>() != side))
        throw std::invalid_argument("mount mismatch");
    if (mode == "--sim")
        c.mode = Mode::sim;
    else if (mode == "--read-only")
        c.mode = Mode::read_only;
    else if (mode == "--index-only")
        c.mode = Mode::index;
    else if (mode == "--full-hand")
        c.mode = Mode::full;
    else
        throw std::invalid_argument("unknown mode");
    auto driver = y["driver"].as<std::string>();
    auto &s = c.schedule;
    auto n = y["active_channels"].as<unsigned>();
    if (!n || n > 32)
        throw std::invalid_argument("invalid channel count");
    std::set<std::string> keys{"driver", "active_channels", "requested_command_hz", "requested_feedback_hz",
                               "mount",  "channel_order"};
    if (driver == "simulated_hand") {
        if (c.mode != Mode::sim)
            throw std::invalid_argument("simulation only");
        c.driver = Config::Driver::simulated;
        keys.insert("maximum");
        c.resource.maximum = y["maximum"].as<unsigned>();
        if (!c.resource.maximum || c.resource.maximum > 65535)
            throw std::invalid_argument("invalid maximum");
        s.model = "generic_sim";
    } else {
        keys.insert({"interface", "usb_product", "usb_port", "bitrate", "can_id", "read_aux"});
        c.interface = y["interface"].as<std::string>();
        c.product = y["usb_product"].as<std::string>();
        c.port = y["usb_port"].as<unsigned>();
        c.bitrate = y["bitrate"].as<unsigned>();
        c.id = y["can_id"].as<unsigned>();
        if (c.interface.empty() || c.product.empty() || c.bitrate != 1000000)
            throw std::invalid_argument("invalid CAN");
        c.read_aux = y["read_aux"] ? y["read_aux"].as<bool>() : c.mode == Mode::sim;
        if (driver == "linkerhand_g20") {
            c.driver = Config::Driver::l20;
            keys.insert({"confirm_positions", "touch_type"});
            c.touch_type = y["touch_type"] ? y["touch_type"].as<unsigned>() : (c.mode == Mode::sim ? 7 : 0);
            if (n != 16 || c.id != 0x28 || !y["confirm_positions"].as<bool>() ||
                (c.touch_type && c.touch_type != 5 && c.touch_type != 7))
                throw std::invalid_argument("invalid L20 profile");
            c.resource.maximum = 255;
            s.model = "l20_" + mode.substr(2);
        } else if (driver == "inspire_rh56e2") {
            c.driver = Config::Driver::rh56;
            keys.insert({"speed", "usb_serial"});
            c.speed = y["speed"].as<unsigned>();
            c.serial = y["usb_serial"].as<std::string>();
            if (n != 6 || !c.id || c.id > 0x3fff || c.speed > 1000 || c.serial.empty())
                throw std::invalid_argument("invalid RH56E2 profile");
            c.resource.maximum = 1000;
            s.model = "rh56e2_" + mode.substr(2);
        } else
            throw std::invalid_argument("unknown driver");
    }
    for (const auto &kv : y)
        if (!keys.erase(kv.first.as<std::string>()))
            throw std::invalid_argument("unknown or duplicate key");
    c.resource.dof = n;
    s.command_hz = y["requested_command_hz"].as<unsigned>();
    s.feedback_hz = y["requested_feedback_hz"].as<unsigned>();
    s.read_only = c.mode == Mode::read_only;
    if (s.command_hz < 10 || s.command_hz > 100 || s.feedback_hz < 10 || s.feedback_hz > 100)
        throw std::invalid_argument("invalid hand rates");
    auto order = y["channel_order"];
    if (order && (!order.IsSequence() || order.size() != n))
        throw std::invalid_argument("invalid channel_order size");
    std::set<unsigned> seen;
    for (unsigned i = 0; i < n; ++i) {
        unsigned k = order ? order[i].as<unsigned>() : i;
        if (k >= n || !seen.insert(k).second)
            throw std::invalid_argument("channel_order must be a permutation");
        s.order[i] = k;
        c.native_to_public[k] = i;
    }
    return c;
}
} // namespace devices::hands
