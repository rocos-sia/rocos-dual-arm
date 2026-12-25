#pragma once
#include <DevicePubSubTypes.hpp>
#include <rocos/comm/service.hpp>
#include <atomic>
#include <array>
#include <memory>
#include <mutex>
#include <thread>

namespace devices {
using namespace device_v2;
using namespace std::chrono_literals;
namespace comm = rocos::comm;
using Clock = std::chrono::steady_clock;
using Client = comm::ServiceClient<ControlPubSubType, GrantPubSubType>;
using Server = comm::ServiceServer<ControlPubSubType, GrantPubSubType>;
using Reply = comm::Result<Grant>;
using Inspector = comm::ServiceClient<InspectPubSubType, DescriptionPubSubType>;
using InspectionServer = comm::ServiceServer<InspectPubSubType, DescriptionPubSubType>;
inline int64_t local_now() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
// LAN transport uses a fixed projection of steady time onto synchronized Unix time.
int64_t clock_offset();
inline int64_t now() {
    return local_now() + clock_offset();
}
inline constexpr int64_t ms = 1000000;
inline constexpr int64_t lease_ns = 1000 * ms;

struct Route {
    std::string name;
    unsigned dof;
    unsigned mask;
    bool hand;
    unsigned maximum = 0;
    std::string inspect() const { return name + "/inspect/v2"; }
    unsigned velocity_bits() const { return hand ? 0U : dof == 14 ? 3U : 1U; }
    auto period() const { return hand ? 10ms : 1ms; }
    std::string target() const { return "topics/" + name + "/target/v2"; }
    std::string state() const { return "topics/" + name + "/state/v2"; }
    std::string control() const { return name + "/control/v2"; }
    std::string stop() const { return name + "/stop/v2"; }
    std::string side() const { return name.substr(name.find('/') + 1); }
};
inline const Route left{"arms/left", 7, 1, false}, right{"arms/right", 7, 2, false},
    pair{"arms/pair", 14, 3, false}, left_hand{"hands/left", 0, 4, true},
    right_hand{"hands/right", 0, 8, true};
const Route &route(const std::string &name);
comm::NodeConfig config(const char *domain, const char *ns, const std::string &name);
inline comm::Qos target_qos() {
    return comm::Qos::state();
}
void install_signals();
bool running();

struct Resources {
    std::mutex mutex;
    unsigned held = 0;
    std::array<std::string, 4> owners;
    void assign(unsigned mask, const std::string &who) {
        for (unsigned i = 0; i < owners.size(); ++i)
            if (mask & (1U << i))
                owners[i] = who;
        if (who.empty())
            held &= ~mask;
        else
            held |= mask;
    }
};

// Only the device worker touches the driver. start/stop may block on the local SDK.
class Backend {
  public:
    virtual ~Backend() = default;
    virtual void idle(State &) {}
    virtual void start(State &) = 0;
    virtual void sample(State &) = 0;
    virtual void send(const Target &, State &) = 0;
    virtual bool stop(bool finish, State &) = 0;
};

bool valid_target(const Route &, const State &, const std::string &lease, int64_t last_sample, const Target &,
                  int64_t time);

struct Schedule {
    std::string model;
    unsigned command_hz = 0, feedback_hz = 0;
    bool read_only = false;
    std::array<unsigned, 32> order{};
};

class Endpoint {
  public:
    Endpoint(comm::Node &, const Route &, Resources &, std::unique_ptr<Backend>, Schedule = {});
    ~Endpoint();
    Endpoint(const Endpoint &) = delete;
    Endpoint &operator=(const Endpoint &) = delete;

  private:
    void run();
    void step(bool shutdown, bool command, bool feedback);
    void halt(const char *why, bool finish = false);
    void release();
    Reply manage(const Control &, bool stop_path);
    comm::Result<Description> inspect(const Inspect &);
    const Route route_;
    Resources &resources_;
    std::unique_ptr<Backend> driver_;
    const Schedule schedule_;
    State state_;
    std::string owner_, lease_;
    int64_t expires_ = 0, command_deadline_ = 0, last_sample_ = 0;
    uint64_t final_seq_ = 0;
    bool finish_ = false;
    comm::Subscriber<TargetPubSubType> targets_;
    comm::Publisher<StatePubSubType> states_;
    std::atomic<bool> quitting_{false};
    Server service_, stop_;
    InspectionServer inspector_;
    std::thread worker_;
};
} // namespace devices
