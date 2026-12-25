#include "rh56e2.hpp"
#include "socket_can.hpp"

#include <net/if.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace {

using Arguments = std::vector<std::string_view>;
using rh56e2::channels;
using rh56e2::Clock;
using rh56e2::Deadline;
using rh56e2::Register;
using rh56e2::Setting;

constexpr char usage[] = R"(Usage: rh56e2 --interface IFACE --id ID [OPTIONS] COMMAND

  read [CHANNEL]            Read the actual positions or one channel
  status                    Read per-channel position, settings and diagnostics
  finger CHANNEL VALUE      Set one position
  position V1 V2 V3 V4 V5 V6
                            Set all six positions
  open | close              Open or close five fingers, leaving thumb rotation alone
  speed CHANNEL VALUE | VALUE | V1 V2 V3 V4 V5 V6
                            Set speed (0..1000)
  force CHANNEL VALUE | VALUE | V1 V2 V3 V4 V5 V6
                            Set force threshold (0..3000)

--timeout-ms N              Limit each CAN transaction, default 100 ms
--total-timeout-ms N        Limit the whole command including lock wait, default 2000 ms
--queue-only                Send writes without device confirmation
--dry-run                   Show CAN frames without opening the interface

CHANNEL: thumb-rot thumb index middle ring pinky
Positions: 0..1000, with 1000 open for the five bending channels.
ID: 1..16383. Writes normally require a device ACK or matching register read-back.
)";

struct Options {
    std::string interface;
    int id = 0;
    std::chrono::milliseconds timeout{100};
    std::chrono::milliseconds total_timeout{2000};
    bool dry_run = false;
    bool queue_only = false;
};

struct Transfer {
    std::size_t channel;
    can_frame frame;
};

enum class OperationKind { write, read, status };

struct Operation {
    OperationKind kind = OperationKind::write;
    std::vector<Transfer> transfers;
};

int parse_integer(std::string_view name, std::string_view text) {
    int value = 0;
    const auto end = text.data() + text.size();
    const auto result = std::from_chars(text.data(), end, value);
    if (result.ec != std::errc{} || result.ptr != end) {
        throw std::invalid_argument(std::string(name) + " must be a decimal integer");
    }
    return value;
}

std::size_t channel_index(std::string_view name) {
    const auto found = std::find(channels.begin(), channels.end(), name);
    if (found == channels.end()) {
        throw std::invalid_argument("unknown channel: " + std::string(name));
    }
    return static_cast<std::size_t>(found - channels.begin());
}

Options parse_options(const Arguments& args, std::size_t& index) {
    Options options;
    while (index < args.size() && args[index].substr(0, 2) == "--") {
        const auto option = args[index++];
        if (option == "--dry-run") {
            options.dry_run = true;
            continue;
        }
        if (option == "--queue-only") {
            options.queue_only = true;
            continue;
        }
        if (option != "--interface" && option != "--id" && option != "--timeout-ms" &&
            option != "--total-timeout-ms") {
            throw std::invalid_argument("unknown option: " + std::string(option));
        }
        if (index == args.size() || args[index].substr(0, 2) == "--") {
            throw std::invalid_argument("missing value for " + std::string(option));
        }
        const auto value = args[index++];
        if (option == "--interface") {
            options.interface = value;
        } else if (option == "--id") {
            options.id = parse_integer(option, value);
        } else if (option == "--timeout-ms") {
            options.timeout = std::chrono::milliseconds(parse_integer(option, value));
        } else {
            options.total_timeout = std::chrono::milliseconds(parse_integer(option, value));
        }
    }

    if (options.interface.empty() || options.interface.size() >= IFNAMSIZ) {
        throw std::invalid_argument("provide a valid CAN interface with --interface");
    }
    if (options.id < 1 || options.id > 16383) {
        throw std::invalid_argument("provide a hand ID in 1..16383 with --id");
    }
    if (options.timeout.count() < 1 || options.timeout.count() > 10000) {
        throw std::invalid_argument("--timeout-ms must be in 1..10000");
    }
    if (options.total_timeout.count() < 1 || options.total_timeout.count() > 60000) {
        throw std::invalid_argument("--total-timeout-ms must be in 1..60000");
    }
    return options;
}

Operation make_operation(const Arguments& args, std::size_t index, int id) {
    if (index == args.size()) {
        throw std::invalid_argument("missing command");
    }
    const auto command = args[index++];
    const auto count = args.size() - index;
    Operation operation;

    if (command == "status") {
        if (count != 0) {
            throw std::invalid_argument("status takes no arguments");
        }
        operation.kind = OperationKind::status;
        return operation;
    }

    if (command == "read") {
        if (count > 1) {
            throw std::invalid_argument("read takes zero or one channel");
        }
        operation.kind = OperationKind::read;
        const std::size_t first = count == 0 ? 0 : channel_index(args[index]);
        const std::size_t end = count == 0 ? channels.size() : first + 1;
        for (auto channel = first; channel < end; ++channel) {
            operation.transfers.push_back({channel, rh56e2::make_position_request(id, channel)});
        }
        return operation;
    }

    if (command == "finger") {
        if (count != 2) {
            throw std::invalid_argument("finger requires a channel and a position");
        }
        const auto channel = channel_index(args[index]);
        const int value = parse_integer("position", args[index + 1]);
        operation.transfers.push_back({channel, rh56e2::make_write(id, Setting::position, channel, value)});
        return operation;
    }

    if (command == "open" || command == "close") {
        if (count != 0) {
            throw std::invalid_argument(std::string(command) + " takes no arguments");
        }
        const int value = command == "open" ? 1000 : 0;
        for (std::size_t channel = 1; channel < channels.size(); ++channel) {
            operation.transfers.push_back({channel, rh56e2::make_write(id, Setting::position, channel, value)});
        }
        return operation;
    }

    Setting setting;
    if (command == "position") {
        setting = Setting::position;
    } else if (command == "speed") {
        setting = Setting::speed;
    } else if (command == "force") {
        setting = Setting::force;
    } else {
        throw std::invalid_argument("unknown command: " + std::string(command));
    }
    if (setting != Setting::position && count == 2) {
        const auto channel = channel_index(args[index]);
        const auto value = parse_integer(command, args[index + 1]);
        operation.transfers.push_back({channel, rh56e2::make_write(id, setting, channel, value)});
        return operation;
    }
    if (count != channels.size() && (setting == Setting::position || count != 1)) {
        throw std::invalid_argument(std::string(command) +
            (setting == Setting::position ? " requires six values" :
             " requires a channel and value, one value, or six values"));
    }
    for (std::size_t channel = 0; channel < channels.size(); ++channel) {
        const int value = parse_integer(command, args[index + (count == 1 ? 0 : channel)]);
        operation.transfers.push_back({channel, rh56e2::make_write(id, setting, channel, value)});
    }
    return operation;
}

void print_frame(const std::string& interface, const can_frame& frame, std::string_view label) {
    std::cout << interface << ' ' << std::hex << std::uppercase << std::setfill('0')
              << std::setw(8) << (frame.can_id & CAN_EFF_MASK) << '#';
    for (unsigned i = 0; i < frame.len; ++i) {
        std::cout << std::setw(2) << static_cast<unsigned>(frame.data[i]);
    }
    std::cout << std::dec << ' ' << label << '\n';
}

Deadline transaction_deadline(const Options& options, Deadline total) {
    return std::min(total, Clock::now() + options.timeout);
}

void read_positions(const Options& options, const Operation& operation,
                    const rh56e2::SocketCan& can, Deadline total) {
    std::array<int, channels.size()> positions{};
    for (const auto& transfer : operation.transfers) {
        const auto deadline = transaction_deadline(options, total);
        try {
            if (const auto reply = can.exchange(transfer.frame, 2, deadline, rh56e2::valid_position_payload)) {
                positions[transfer.channel] = rh56e2::word_value(*reply);
                continue;
            }
        } catch (const std::system_error& error) {
            if (error.code() != std::errc::timed_out) {
                throw;
            }
        }
        const auto channel = std::string(channels[transfer.channel]);
        if (deadline == total) {
            throw std::runtime_error("total timeout while reading position from " + channel);
        }
        throw std::runtime_error("no valid position reply from " + channel + " within " +
                                 std::to_string(options.timeout.count()) + " ms");
    }
    for (const auto& transfer : operation.transfers) {
        std::cout << channels[transfer.channel] << '=' << positions[transfer.channel] << '\n';
    }
}

enum class FieldFormat { word, signed_word, bytes };

struct StatusField {
    Register reg;
    std::string_view name;
    FieldFormat format;
};

constexpr StatusField status_fields[]{
    {Register::position, "position", FieldFormat::word},
    {Register::error, "error", FieldFormat::bytes},
    {Register::status, "device-status", FieldFormat::bytes},
    {Register::mode, "mode", FieldFormat::bytes},
    {Register::temperature, "temperature-c", FieldFormat::bytes},
    {Register::target_position, "target", FieldFormat::word},
    {Register::speed, "speed", FieldFormat::word},
    {Register::force_threshold, "force-threshold", FieldFormat::word},
    {Register::force, "force-raw", FieldFormat::signed_word},
    {Register::current, "current-raw", FieldFormat::signed_word}
};

std::string status_value(Register reg, int value) {
    if (reg == Register::target_position && value == 0xffff) {
        return "0xFFFF";
    }
    if ((reg == Register::mode && value > 2) ||
        ((reg == Register::status || reg == Register::temperature) && value == 0xff)) {
        return "unknown(" + std::to_string(value) + ")";
    }
    return std::to_string(value);
}

void preview_status(const Options& options) {
    for (const auto& field : status_fields) {
        if (field.format == FieldFormat::bytes) {
            print_frame(options.interface, rh56e2::make_read_request(options.id, field.reg, std::nullopt),
                        field.name);
            continue;
        }
        for (std::size_t channel = 0; channel < channels.size(); ++channel) {
            print_frame(options.interface, rh56e2::make_read_request(options.id, field.reg, channel),
                        std::string(field.name) + "." + std::string(channels[channel]));
        }
    }
}

struct StatusReply {
    std::optional<can_frame> frame;
    std::string_view missing;
};

StatusReply status_reply(const Options& options, const rh56e2::SocketCan& can, Deadline total,
                         const StatusField& field, std::optional<std::size_t> channel,
                         std::string& transport_error) {
    if (!transport_error.empty()) {
        return {std::nullopt, "io-error"};
    }
    if (Clock::now() >= total) {
        return {std::nullopt, "deadline"};
    }
    const auto request = rh56e2::make_read_request(options.id, field.reg, channel);
    const auto deadline = transaction_deadline(options, total);
    const auto valid = field.reg == Register::position ? rh56e2::valid_position_payload : nullptr;
    try {
        if (const auto reply = can.exchange(request, request.data[0], deadline, valid)) {
            return {reply, {}};
        }
    } catch (const std::system_error& error) {
        if (error.code() != std::errc::timed_out) {
            transport_error = error.what();
            return {std::nullopt, "io-error"};
        }
    } catch (const std::runtime_error& error) {
        transport_error = error.what();
        return {std::nullopt, "io-error"};
    }
    return {std::nullopt, deadline == total ? "deadline" : "timeout"};
}

int read_status(const Options& options, const rh56e2::SocketCan& can, Deadline total) {
    std::string transport_error;
    bool incomplete = false;
    for (const auto& field : status_fields) {
        const bool group = field.format == FieldFormat::bytes;
        const auto group_reply = group ? status_reply(options, can, total, field, std::nullopt,
                                                       transport_error) : StatusReply{};
        std::cout << field.name;
        for (std::size_t channel = 0; channel < channels.size(); ++channel) {
            const auto result = group ? group_reply : status_reply(options, can, total, field, channel,
                                                                    transport_error);
            std::cout << ' ' << channels[channel] << '=';
            if (!result.frame) {
                incomplete = true;
                std::cout << result.missing;
                continue;
            }
            const auto value = group ? result.frame->data[channels.size() - 1 - channel] :
                rh56e2::word_value(*result.frame, field.format == FieldFormat::signed_word);
            std::cout << status_value(field.reg, value);
        }
        std::cout << '\n';
    }
    if (incomplete) {
        std::cerr << "rh56e2: status is partial";
        if (!transport_error.empty()) {
            std::cerr << " (" << transport_error << ')';
        }
        std::cerr << '\n';
    }
    return incomplete ? 1 : 0;
}

void write_settings(const Options& options, const Operation& operation,
                    const rh56e2::SocketCan& can, Deadline total) {
    std::size_t acked = 0;
    std::size_t verified_by_read = 0;
    for (std::size_t sent = 0; sent < operation.transfers.size(); ++sent) {
        const auto& transfer = operation.transfers[sent];
        const auto deadline = transaction_deadline(options, total);
        try {
            if (options.queue_only) {
                can.send(transfer.frame, deadline);
                continue;
            }
            if (can.exchange(transfer.frame, 0, deadline)) {
                ++acked;
                continue;
            }
            // A lost ACK is ambiguous. Read the written register without resending the motion.
            if (Clock::now() >= total) {
                throw std::runtime_error("total timeout before the write could be confirmed");
            }
            const auto request = rh56e2::make_write_readback_request(transfer.frame);
            const auto reply = can.exchange(request, request.data[0], transaction_deadline(options, total));
            if (!reply) {
                throw std::runtime_error("device ACK and register read-back both timed out");
            }
            const int expected = rh56e2::word_value(transfer.frame);
            const int observed = rh56e2::word_value(*reply);
            if (observed != expected) {
                throw std::runtime_error("register read-back is " + std::to_string(observed) +
                                         ", expected " + std::to_string(expected));
            }
            ++verified_by_read;
        } catch (const std::runtime_error& error) {
            throw std::runtime_error("write failed at " + std::string(channels[transfer.channel]) +
                " after " + std::to_string(sent) + (options.queue_only ? " frame(s) queued: " :
                " frame(s) confirmed: ") + error.what());
        }
    }
    if (options.queue_only) {
        std::cout << "Queued " << operation.transfers.size() << " frame(s)";
    } else {
        std::cout << "Confirmed " << operation.transfers.size() << " frame(s) ("
                  << acked << " ACK, " << verified_by_read << " register read-back)";
    }
    std::cout << " on " << options.interface << " for hand " << options.id
              << ". Use read to check actual positions.\n";
}

int run(const Options& options, const Operation& operation) {
    if (options.queue_only && operation.kind != OperationKind::write) {
        throw std::invalid_argument("--queue-only applies to write commands");
    }
    if (options.dry_run) {
        if (operation.kind == OperationKind::status) {
            preview_status(options);
        } else {
            for (const auto& transfer : operation.transfers) {
                print_frame(options.interface, transfer.frame, channels[transfer.channel]);
            }
        }
        return 0;
    }

    const auto total = Clock::now() + options.total_timeout;
    const rh56e2::SocketCan can(options.interface, options.id, total);
    switch (operation.kind) {
    case OperationKind::read:
        read_positions(options, operation, can, total);
        return 0;
    case OperationKind::status:
        return read_status(options, can, total);
    case OperationKind::write:
        write_settings(options, operation, can, total);
        return 0;
    }
    throw std::runtime_error("unexpected operation");
}

}  // namespace

int main(int argc, char* argv[]) {
    const Arguments args(argv + 1, argv + argc);
    if (args.size() == 1 && args.front() == "--help") {
        std::cout << usage;
        return 0;
    }

    try {
        std::size_t index = 0;
        const auto options = parse_options(args, index);
        const auto operation = make_operation(args, index, options.id);
        return run(options, operation);
    } catch (const std::invalid_argument& error) {
        std::cerr << "rh56e2: " << error.what() << " (see --help)\n";
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "rh56e2: " << error.what() << '\n';
        return 1;
    }
}
