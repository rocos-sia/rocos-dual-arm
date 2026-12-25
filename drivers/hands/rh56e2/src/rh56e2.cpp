#include "rh56e2.hpp"

#include <cstdint>
#include <stdexcept>
#include <string>

namespace rh56e2 {
namespace {

constexpr int max_position = 1000;
constexpr canid_t write_flag = 1U << 26;

struct SettingSpec {
    Register reg;
    int max_value;
    std::string_view name;
};

SettingSpec setting_spec(Setting setting) {
    switch (setting) {
    case Setting::position: return {Register::target_position, max_position, "position"};
    case Setting::speed: return {Register::speed, 1000, "speed"};
    case Setting::force: return {Register::force_threshold, 3000, "force"};
    }
    throw std::invalid_argument("unknown register bank");
}

struct RegisterSpec {
    canid_t base;
    bool words;
};

RegisterSpec register_spec(Register reg) {
    switch (reg) {
    case Register::target_position: return {1486, true};
    case Register::speed: return {1522, true};
    case Register::force_threshold: return {1498, true};
    case Register::position: return {1546, true};
    case Register::force: return {1582, true};
    case Register::current: return {1594, true};
    case Register::error: return {1606, false};
    case Register::status: return {1612, false};
    case Register::temperature: return {1618, false};
    case Register::mode: return {1625, false};
    }
    throw std::invalid_argument("unknown register");
}

canid_t channel_word_address(canid_t base, std::size_t channel) {
    if (channel >= channels.size()) {
        throw std::invalid_argument("invalid channel index");
    }
    // Device register order runs from pinky to thumb rotation.
    return base + static_cast<canid_t>(2 * (channels.size() - 1 - channel));
}

canid_t register_id(int hand_id, canid_t address, bool write) {
    if (hand_id < 1 || hand_id > 0x3fff) {
        throw std::invalid_argument("hand ID must be in 1..16383");
    }
    // PRJ-02-TS-U-005 uses a 29-bit extended ID and offsets in bytes.
    return CAN_EFF_FLAG | (write ? write_flag : 0U) | (address << 14) |
           static_cast<canid_t>(hand_id);
}

can_frame read_request(canid_t id, std::uint8_t size) {
    can_frame frame{};
    frame.can_id = id;
    frame.len = 1;
    frame.data[0] = size;
    return frame;
}

}  // namespace

can_frame make_write(int hand_id, Setting setting, std::size_t channel, int value) {
    const auto bank = setting_spec(setting);
    if (value < 0 || value > bank.max_value) {
        throw std::invalid_argument(std::string(bank.name) + " must be in 0.." +
                                    std::to_string(bank.max_value));
    }

    can_frame frame{};
    const auto address = channel_word_address(register_spec(bank.reg).base, channel);
    frame.can_id = register_id(hand_id, address, true);
    frame.len = 2;
    frame.data[0] = static_cast<std::uint8_t>(value & 0xff);
    frame.data[1] = static_cast<std::uint8_t>(value >> 8);
    return frame;
}

bool is_write_ack(const can_frame& request, const can_frame& reply) {
    constexpr auto flags = CAN_EFF_FLAG | CAN_ERR_FLAG | CAN_RTR_FLAG | (7U << 26);
    if ((request.can_id & flags) != (CAN_EFF_FLAG | write_flag) ||
        request.len != 2 || reply.can_id != request.can_id) {
        return false;
    }
    // Legacy hands reply with DLC 0. The tested RH56E2 returns one byte
    // containing 0x02 for a two-byte write. A write echo is not an ACK.
    return reply.len == 0 || (reply.len == 1 && reply.data[0] == 0x02);
}

can_frame make_read_request(int hand_id, Register reg, std::optional<std::size_t> channel) {
    const auto spec = register_spec(reg);
    if (spec.words != channel.has_value()) {
        throw std::invalid_argument("word reads require one channel; byte reads require the whole hand");
    }
    const auto address = channel ? channel_word_address(spec.base, *channel) : spec.base;
    const auto size = static_cast<std::uint8_t>(spec.words ? 2 : channels.size());
    return read_request(register_id(hand_id, address, false), size);
}

can_frame make_write_readback_request(const can_frame& write) {
    return read_request(write.can_id & ~write_flag, write.len);
}

can_frame make_position_request(int hand_id, std::size_t channel) {
    return make_read_request(hand_id, Register::position, channel);
}

int word_value(const can_frame& frame, bool signed_value) {
    const int value = frame.data[0] | (frame.data[1] << 8);
    return signed_value && value >= 0x8000 ? value - 0x10000 : value;
}

bool valid_position_payload(const can_frame& frame) {
    return frame.len == 2 && word_value(frame) <= max_position;
}

std::optional<int> decode_position_reply(const can_frame& request, const can_frame& reply) {
    // The matching ID includes EFF, so standard, RTR and error frames are rejected.
    // A read request echo has DLC 1 and is not a position sample.
    if (reply.can_id != request.can_id || !valid_position_payload(reply)) {
        return std::nullopt;
    }
    return word_value(reply);
}

}  // namespace rh56e2
