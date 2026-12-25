#pragma once
#include <Device.hpp>
#include <rocos/comm/node.hpp>
#include <memory>
#include <vector>

namespace rocos::hands {
enum class Side { left, right };
using State = device_v2::State;
using Description = device_v2::Description;
// One caller per handle. Node must outlive every handle. Distinct hands have independent leases.
class Hand {
  public:
    Hand(comm::Node &, Side);
    ~Hand();
    Hand(const Hand &) = delete;
    Hand &operator=(const Hand &) = delete;
    Description inspect();
    State read();
    State acquire();
    void renew();
    uint64_t send(const std::vector<int> &positions, std::chrono::steady_clock::time_point sampled);
    State finish();
    State abort();

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace rocos::hands
