#pragma once
#include "settings.hpp"
#include <deque>
#include <optional>
namespace whole {
using namespace robot_v2;
using Positions = std::vector<double>;
struct Step {
    RobotAction action;
    int64_t due, end;
    uint64_t seq;
    unsigned row;
    bool point;
};
struct SafetyManager {
    static void validate(const RobotAction &, unsigned mask, const Settings &cfg);
    static void transition(const Positions &from, const RobotAction &next, bool first,
                           const Settings &cfg);
    static void feedback(const RobotState &, int64_t now, const Settings &cfg);
};

class ActionScheduler {
    Settings cfg_;
    std::deque<Step> plan_;
    Positions previous_{};
    int64_t last_sample_ = 0, last_due_ = 0, end_ = 0;
    uint64_t seq_ = 0, skipped_ = 0;
    unsigned mask_ = 0;

  public:
    explicit ActionScheduler(Settings cfg) : cfg_(std::move(cfg)) {}
    void reset(unsigned mask, const Positions &origin);
    unsigned submit(const Request &, int64_t now);
    std::optional<Step> take(int64_t now);
    void describe(RobotState &) const;
    bool empty() const { return plan_.empty(); }
    std::optional<int64_t> next_due() const {
        if (plan_.empty())
            return std::nullopt;
        return plan_.front().due;
    }
    int64_t end() const { return end_; }
    int64_t last_due() const { return last_due_; }
};
} // namespace whole
