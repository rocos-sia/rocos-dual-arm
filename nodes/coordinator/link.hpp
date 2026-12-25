#pragma once
#include "wire.hpp"
#include "scheduler.hpp"

namespace whole {
// A single worker owns all device links. The DDS service handler never calls a device.
class Link {
    devices::Route route_;
    const Settings &cfg_;
    device_v2::State idle_;
    bool matches(const device_v2::State &) const;
    void copy(RobotState &, const device_v2::State &, bool active) const;
    devices::Inspector inspector_;
    devices::Client control_, stop_;
    comm::Subscriber<device_v2::StatePubSubType> sub_;
    comm::Publisher<device_v2::TargetPubSubType> pub_;
    device_v2::Control key_;
    device_v2::State state_;
    std::future<devices::Reply> heartbeat_;
    int64_t renew_at_ = 0, expires_ = 0, unconfirmed_since_ = 0;
    bool held_ = false, uncertain_ = false;
    std::future<devices::Reply> request(device_v2::Operation);
    void poll();
    void renew();

  public:
    Link(comm::Node &, const devices::Route &, const Settings &);
    void observe(RobotState &);
    unsigned mask() const { return route_.mask; }
    bool held() const { return held_ || uncertain_; }
    void prepare(const std::string &owner);
    void acquire();
    bool ready();
    void aggregate(RobotState &);
    void send(const Step &, uint64_t id);
    struct Result {
        bool stopped = false, normal = false;
    };
    Result close(bool finish, uint64_t final);
};
} // namespace whole
