#pragma once
#include <WholeBody.hpp>
#include <string>
namespace whole {
constexpr int64_t ms = 1000000;
struct Profile {
    std::string model;
    unsigned dof, maximum;
    std::array<unsigned, 32> order{};
};
struct Settings {
    Profile hands[2]{};
    int64_t tick{}, first{}, input{}, feedback{}, aux{}, ttl{}, lease{}, renew{}, start{}, stop{},
            min_step{}, max_step{}, horizon{};
    double range{}, jump{}, speed{}, initial{}, hand_jump[2]{};
    unsigned offset(unsigned mask) const {
        return mask == 2 ? 7 : mask == 4 ? 14 : mask == 8 ? 14 + hands[0].dof : 0;
    }
    unsigned size() const { return 14 + hands[0].dof + hands[1].dof; }
    void describe(robot_v2::RobotState &s) const;
};
Settings load_settings(const std::string &path);
} // namespace whole
