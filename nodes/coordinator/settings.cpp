#include "settings.hpp"
#include "hand.hpp"
#include <yaml-cpp/yaml.h>
#include <set>
#include <cmath>
namespace whole {
void Settings::describe(robot_v2::RobotState &s) const {
    s.left_model(hands[0].model);
    s.right_model(hands[1].model);
    s.freshness_ns(feedback);
    s.auxiliary_timeout_ns(aux);
    for (unsigned i = 0; i < 2; ++i) {
        s.hand_dof()[i] = hands[i].dof;
        s.maximum()[i] = hands[i].maximum;
        std::copy(hands[i].order.begin(), hands[i].order.end(), s.channel_order().begin() + 32 * i);
    }
    for (auto *v : {&s.actual(), &s.reference(), &s.current(), &s.force()})
        v->resize(size());
}
Settings load_settings(const std::string &path) {
    auto root = YAML::LoadFile(path);
    Settings c;
    if (!root.IsMap())
        throw std::invalid_argument("expected coordinator mapping");
    std::set<std::string> keys;
    for (auto kv : root)
        if (!keys.insert(kv.first.as<std::string>()).second)
            throw std::invalid_argument("duplicate setting");
    auto field = [&](const std::string &k) {
        if (!keys.erase(k))
            throw std::invalid_argument("missing " + k);
        return root[k];
    };
    auto time = [&](const std::string &k, int low, int high) {
        auto v = field(k + "_ms").as<int>();
        if (v < low || v > high)
            throw std::invalid_argument("invalid " + k);
        return v * ms;
    };
    auto limit = [&](const std::string &k, double bound) {
        auto x = field(k).as<double>();
        if (!std::isfinite(x) || x <= 0 || x > bound)
            throw std::invalid_argument("invalid " + k);
        return x;
    };
    for (unsigned i = 0; i < 2; ++i) {
        std::string side = i ? "right" : "left";
        auto file = std::filesystem::path(path).parent_path() / field(side + "_hand").as<std::string>();
        auto h = devices::hands::load(file, "--sim");
        if (h.resource.side() != side)
            throw std::invalid_argument("wrong side " + side);
        c.hands[i] = {h.schedule.model, h.resource.dof, h.resource.maximum, h.schedule.order};
        c.hand_jump[i] = limit(side + "_jump", h.resource.maximum);
    }
    c.tick = time("tick", 2, 20);
    c.first = time("first_action", 50, 650);
    c.input = time("input_timeout", 40, 220);
    c.feedback = time("feedback_timeout", 30, 150);
    c.aux = time("auxiliary_timeout", 50, 2000);
    c.ttl = time("target_ttl", 50, 250);
    c.lease = time("lease", 500, 2000);
    c.renew = time("device_renew", 50, 400);
    c.start = time("start_timeout", 100, 700);
    c.stop = time("stop_timeout", 100, 3600);
    c.min_step = time("step_min", 2, 100);
    c.max_step = time("step_max", 10, 150);
    c.horizon = time("horizon", 100, 6500);
    c.range = limit("arm_range_rad", 6.284);
    c.jump = limit("arm_jump_rad", .25);
    c.speed = limit("arm_speed_rad_s", 5);
    c.initial = limit("initial_speed_rad_s", c.speed);
    if (!keys.empty() || c.min_step > c.max_step || c.max_step + c.tick >= c.input ||
        c.input + c.tick >= c.ttl || c.horizon < c.max_step || c.first < c.max_step + c.tick ||
        c.jump > c.range)
        throw std::invalid_argument("unknown setting or inconsistent timing/limits");
    return c;
}
} // namespace whole
