#pragma once
#include <WholeBody.hpp>
#include <memory>
#include <vector>
namespace rocos::robot {
using robot_v2::Phase;
using robot_v2::RobotAction;
using robot_v2::RobotState;
struct Receipt {
    uint64_t seq;
    unsigned skipped;
};
// One application thread per handle. Heartbeats run independently of action submission.
class RobotClient {
  public:
    RobotClient(unsigned domain, const std::string &name_space);
    ~RobotClient();
    RobotClient(const RobotClient &) = delete;
    RobotClient &operator=(const RobotClient &) = delete;
    RobotState get_observation();
    RobotState acquire(unsigned mask = 15);
    Receipt send_action(const RobotAction &, int64_t sampled_ns = 0);
    Receipt send_action_chunk(const std::vector<RobotAction> &, int64_t step_ns, int64_t start_ns = 0,
                              bool append = false, int64_t sampled_ns = 0);
    RobotState finish();
    RobotState abort();

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace rocos::robot
