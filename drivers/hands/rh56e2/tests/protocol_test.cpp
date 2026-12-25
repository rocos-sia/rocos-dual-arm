#include "rh56e2.hpp"

#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace {

using rh56e2::Setting;

void check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(1);
    }
}

template<class Action>
void rejects(Action action, const char* message) {
    try {
        action();
    } catch (const std::invalid_argument&) {
        return;
    }
    check(false, message);
}

}  // namespace

int main() {
    const auto position = rh56e2::make_write(1, Setting::position, 2, 800);
    check(position.can_id == (CAN_EFF_FLAG | 0x05750001), "wrong index finger address or ID");
    check(position.len == 2 && position.data[0] == 0x20 && position.data[1] == 0x03,
          "wrong little-endian position payload");

    can_frame ack{};
    ack.can_id = position.can_id;
    check(rh56e2::is_write_ack(position, ack), "legacy empty ACK rejected");
    ack.len = 1;
    ack.data[0] = 2;
    check(rh56e2::is_write_ack(position, ack), "one-byte ACK rejected");
    check(!rh56e2::is_write_ack(position, position), "write echo counted as ACK");
    for (auto bit : {1U, 1U << 14, CAN_EFF_FLAG, CAN_RTR_FLAG, CAN_ERR_FLAG}) {
        auto wrong = ack;
        wrong.can_id ^= bit;
        check(!rh56e2::is_write_ack(position, wrong), "wrong ACK ID or frame flags");
    }
    for (int value : {0, 1, 3, 255}) {
        ack.data[0] = static_cast<unsigned char>(value);
        check(!rh56e2::is_write_ack(position, ack), "invalid ACK byte accepted");
    }
    const auto read = rh56e2::make_position_request(1, 2);
    check(!rh56e2::is_write_ack(read, read), "read request counted as ACK");

    const auto speed = rh56e2::make_write(2, Setting::speed, 5, 500);
    check(speed.can_id == (CAN_EFF_FLAG | 0x057c8002), "wrong pinky speed address or ID");
    check(speed.len == 2 && speed.data[0] == 0xf4 && speed.data[1] == 0x01,
          "wrong speed payload");

    const auto force = rh56e2::make_write(16383, Setting::force, 0, 3000);
    check(force.can_id == (CAN_EFF_FLAG | 0x05793fff), "wrong force address or hand ID mask");
    check(force.len == 2 && force.data[0] == 0xb8 && force.data[1] == 0x0b,
          "wrong force payload or limit");
    rejects([] { rh56e2::make_write(1, Setting::force, 0, 3001); }, "invalid force accepted");
    rejects([] { rh56e2::make_write(1, Setting::speed, 0, 1001); }, "invalid speed accepted");
    rejects([] { rh56e2::make_write(1, Setting::position, 0, -1); }, "invalid position accepted");
    rejects([] { rh56e2::make_position_request(0, 0); }, "invalid hand ID accepted");

    const auto readback = rh56e2::make_write_readback_request(position);
    check(readback.can_id == (CAN_EFF_FLAG | 0x01750001) &&
          readback.len == 1 && readback.data[0] == 2, "write read-back uses wrong register or length");
    const auto errors = rh56e2::make_read_request(1, rh56e2::Register::error, std::nullopt);
    check(errors.can_id == (CAN_EFF_FLAG | 0x01918001) &&
          errors.len == 1 && errors.data[0] == 6, "wrong grouped error register request");
    const auto side_current = rh56e2::make_read_request(1, rh56e2::Register::current, 0);
    check(side_current.can_id == (CAN_EFF_FLAG | 0x01910001), "wrong thumb rotation current register");
    rejects([] { rh56e2::make_read_request(1, rh56e2::Register::speed, std::nullopt); },
            "word read without a channel accepted");
    rejects([] { rh56e2::make_read_request(1, rh56e2::Register::mode, 5); },
            "grouped read with a channel accepted");

    const auto request = rh56e2::make_position_request(1, 2);
    check(request.can_id == (CAN_EFF_FLAG | 0x01840001), "wrong read request ID");
    check(request.len == 1 && request.data[0] == 2, "wrong read request length");
    check(!rh56e2::decode_position_reply(request, request), "request echo accepted");

    auto reply = request;
    reply.len = 2;
    reply.data[0] = 0xe8;
    reply.data[1] = 0x03;
    check(rh56e2::decode_position_reply(request, reply) == 1000, "valid position rejected");
    reply.data[0] = 0;
    reply.data[1] = 0;
    check(rh56e2::decode_position_reply(request, reply) == 0, "zero position rejected");

    reply.can_id |= CAN_RTR_FLAG;
    check(!rh56e2::decode_position_reply(request, reply), "remote frame accepted");
    reply.can_id = request.can_id ^ 1;
    check(!rh56e2::decode_position_reply(request, reply), "other hand accepted");
    reply.can_id = request.can_id & ~CAN_EFF_FLAG;
    check(!rh56e2::decode_position_reply(request, reply), "standard CAN frame accepted");
    reply.can_id = request.can_id;
    reply.data[0] = 0xff;
    reply.data[1] = 0xff;
    check(!rh56e2::decode_position_reply(request, reply), "invalid feedback value accepted");
    check(rh56e2::word_value(reply) == 65535 && rh56e2::word_value(reply, true) == -1,
          "wrong unsigned or signed word decoding");
}
