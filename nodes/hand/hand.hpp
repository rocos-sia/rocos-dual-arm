#pragma once
#include "device.hpp"
#include <linux/can.h>
#include <filesystem>

namespace devices::hands {
enum class Mode { sim, read_only, index, full };
struct Config {
    Route resource;
    Schedule schedule;
    Mode mode;
    std::string interface, product, serial;
    unsigned port, bitrate, id, speed;
    enum class Driver { l20, rh56, simulated } driver;
    bool l20() const { return driver == Driver::l20; }
    bool generic() const { return driver == Driver::simulated; }
    unsigned touch_type = 0;
    bool read_aux = false;
    std::array<unsigned, 32> native_to_public{};
};
Config load(const std::string &path, const std::string &mode);

// The configured canN is diagnostic only. Never fall back to a different adapter.
std::string resolve_adapter(const Config &, const std::filesystem::path &sysfs);
class Bus {
  public:
    virtual ~Bus() = default;
    virtual unsigned touch(unsigned, unsigned, unsigned) { throw std::runtime_error("touch unsupported"); }
    virtual can_frame exchange(const can_frame &, unsigned reply_size) = 0;
};
std::unique_ptr<Backend> generic_simulation(const Config &);
std::unique_ptr<Bus> simulated_bus(const Config &);
std::unique_ptr<Bus> open_bus(const Config &);
std::unique_ptr<Backend> make_backend(const Config &, std::unique_ptr<Bus>);
} // namespace devices::hands
