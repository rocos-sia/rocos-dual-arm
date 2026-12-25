#pragma once

#include <linux/can.h>

#include <array>
#include <cstddef>
#include <optional>
#include <string_view>

namespace rh56e2 {

inline constexpr std::array<std::string_view, 6> channels{
    "thumb-rot", "thumb", "index", "middle", "ring", "pinky"
};

enum class Setting { position, speed, force };

enum class Register {
    target_position, speed, force_threshold, position, force, current,
    error, status, temperature, mode
};

can_frame make_write(int hand_id, Setting setting, std::size_t channel, int value);
bool is_write_ack(const can_frame& request, const can_frame& reply);
can_frame make_read_request(int hand_id, Register reg, std::optional<std::size_t> channel);
can_frame make_write_readback_request(const can_frame& write);
can_frame make_position_request(int hand_id, std::size_t channel);
int word_value(const can_frame& frame, bool signed_value = false);
bool valid_position_payload(const can_frame& frame);
std::optional<int> decode_position_reply(const can_frame& request, const can_frame& reply);

}  // namespace rh56e2
