#pragma once
#include "device.hpp"
#include <WholeBodyPubSubTypes.hpp>
namespace whole {
namespace comm = rocos::comm;
using namespace robot_v2;
using namespace std::chrono_literals;
using devices::now;
inline constexpr auto service = "robot/control/v2";
inline constexpr auto topic = "topics/robot/state/v2";
using Server = comm::ServiceServer<RequestPubSubType, ResponsePubSubType>;
using Client = comm::ServiceClient<RequestPubSubType, ResponsePubSubType>;
using Reply = comm::Result<Response>;
inline void require(bool ok, const std::string &why) {
    if (!ok)
        throw std::runtime_error(why);
}
} // namespace whole
