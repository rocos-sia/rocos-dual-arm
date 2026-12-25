// Run inside a private network namespace only, via hand_vcan.py.
#include "socket_bus.hpp"
#include <net/if.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
#include <unistd.h>
#include <future>
#include <iostream>
#include <cstdlib>

namespace {
using namespace devices;
using namespace devices::hands;
void check(bool ok, const char *what) {
    if (!ok)
        throw std::runtime_error(what);
}
class Peer {
    int fd = -1;
    std::unique_ptr<Bus> registers;
    std::atomic<bool> done{false};
    std::future<void> loop;
    void respond() {
        while (!done) {
            can_frame f{};
            auto n = recv(fd, &f, sizeof(f), 0);
            if (n < 0 && (errno == EAGAIN || errno == EINTR || errno == ENETDOWN))
                continue;
            check(n == sizeof(f), "request");
            if (f.can_id == 0x28 && f.len == 4 && f.data[0] >= 0xb1 && f.data[0] <= 0xb6) {
                // Return the mass frame first, then a matrix with one repeated fragment.
                can_frame part{};
                part.can_id = f.can_id;
                part.len = 4;
                part.data[0] = f.data[0];
                part.data[1] = 0xff;
                check(write(fd, &part, sizeof(part)) == sizeof(part), "touch mass");
                const unsigned size = f.data[1] * f.data[2];
                for (unsigned j = 0; j < size; j += 5) {
                    if (drop_touch && j == 5)
                        continue;
                    part.data[1] = j / f.data[2];
                    part.data[2] = j % f.data[2];
                    part.len = 3 + std::min(5U, size - j);
                    std::fill(part.data + 3, part.data + part.len, 2);
                    check(write(fd, &part, sizeof(part)) == sizeof(part), "matrix");
                    if (!j)
                        check(write(fd, &part, sizeof(part)) == sizeof(part), "duplicate");
                }
                continue;
            }
            auto reply = registers->exchange(f, 0);
            if (f.len > 1) {
                ++writes;
                if (f.len == 2) {
                    // A write echo must not be mistaken for the RH56E2 ACK.
                    check(write(fd, &f, sizeof(f)) == sizeof(f), "echo");
                }
                if (writes == drop)
                    continue;
            }
            std::this_thread::sleep_for(350us);
            check(write(fd, &reply, sizeof(reply)) == sizeof(reply), "response");
        }
    }

  public:
    std::atomic<bool> drop_touch{false};
    std::atomic<unsigned> writes{0}, drop{0};
    Peer(const Config &c, const char *name) : registers(simulated_bus(c)) {
        fd = socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
        check(fd >= 0, "socket");
        sockaddr_can addr{};
        addr.can_family = AF_CAN;
        addr.can_ifindex = if_nametoindex(name);
        timeval tv{0, 20000};
        check(addr.can_ifindex && bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0 &&
                  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) == 0,
              "bind");
        loop = std::async(std::launch::async, [this] { respond(); });
    }
    void finish() {
        done = true;
        loop.get();
    }
    ~Peer() {
        done = true;
        if (loop.valid())
            loop.wait();
        close(fd);
    }
};

void exercise(const Config &c, const char *name) {
    Peer peer(c, name);
    if (c.l20()) {
        SocketBus bus(name, c);
        check(bus.touch(0, 12, 6) == 144, "matrix aggregate");
        peer.drop_touch = true;
        bool missing = false;
        try {
            bus.touch(1, 12, 6);
        } catch (const std::runtime_error &) {
            missing = true;
        }
        check(missing, "incomplete matrix accepted");
    }
    auto connect = [&] { return make_backend(c, std::make_unique<SocketBus>(name, c)); };
    auto hand = connect();
    State state;
    state.generation(1);
    hand->start(state);
    Target target;
    target.dof(c.resource.dof);
    const unsigned count = c.l20() ? 5 : 6;
    auto next = Clock::now(), read = next;
    auto start = next;
    unsigned samples = 0, commands = 0;
    while (commands < 150) {
        std::this_thread::sleep_until(std::min(next, read));
        auto time = Clock::now();
        if (time >= read) {
            hand->sample(state);
            check(state.valid() && (!commands || state.actual() == target.q()), "register feedback");
            ++samples;
            read += 33333333ns;
        }
        if (time >= next) {
            target.seq(++commands);
            target.expires_ns(now() + 200 * ms);
            for (unsigned j = 0; j < target.dof(); ++j)
                target.q()[j] = (commands + j) % 200;
            hand->send(target, state);
            check(state.applied() == commands, "ACK count");
            next += 20ms;
        }
    }
    auto elapsed = std::chrono::duration<double>(Clock::now() - start).count();
    check(samples == 90 && peer.writes == commands * count && elapsed < 3.2, "50/30 Hz mixed traffic");
    peer.drop = peer.writes + 3;
    target.seq(151);
    target.expires_ns(now() + 200 * ms);
    bool timeout = false;
    try {
        hand->send(target, state);
    } catch (const std::runtime_error &e) {
        timeout = std::string(e.what()) == "CAN response timeout";
    }
    check(timeout && state.applied() == 150 && state.attempted() == 151 &&
              state.written_mask() == (c.l20() ? 0x1c63U : 3U) && !hand->stop(false, state) &&
              peer.writes == peer.drop,
          "missing ACK or partial retry");
    hand.reset();
    hand = connect();
    State fresh;
    hand->sample(fresh);
    check(fresh.valid() && !fresh.applied() && peer.writes == peer.drop, "reconnect replay");
    // The launcher owns both virtual links in a fresh namespace.
    check(std::system(c.l20() ? "/usr/sbin/ip link set vcan0 down" : "/usr/sbin/ip link set vcan1 down") == 0,
          "vcan down");
    bool link_lost = false;
    try {
        hand->sample(fresh);
    } catch (const std::runtime_error &) {
        link_lost = true;
    }
    check(link_lost && !hand->stop(false, fresh), "link down not detected");
    hand.reset();
    check(std::system(c.l20() ? "/usr/sbin/ip link set vcan0 up" : "/usr/sbin/ip link set vcan1 up") == 0,
          "vcan up");
    hand = connect();
    hand->sample(fresh);
    check(fresh.valid() && peer.writes == peer.drop, "reconnect after link down");
    peer.finish();
    bool offline = false;
    try {
        hand->sample(fresh);
    } catch (const std::runtime_error &) {
        offline = true;
    }
    check(offline && !hand->stop(false, fresh), "silent peer");
    std::cout << name << " commands=" << commands << " samples=" << samples << " seconds=" << elapsed
              << " timeout, link cycle, reconnect and peer loss passed\n";
}
} // namespace
int main(int argc, char **argv) try {
    check(argc == 3, "YAML required");
    const auto *outer = std::getenv("ROCOS_TEST_PARENT_NETNS");
    check(outer && std::filesystem::read_symlink("/proc/self/ns/net").string() != outer,
          "private namespace required");
    check(!std::system("/usr/sbin/ip -details link show vcan0 | grep -qw vcan && /usr/sbin/ip -details link "
                       "show vcan1 | grep -qw vcan"),
          "private vcan interfaces required");
    auto a = std::async(std::launch::async, exercise, load(argv[1], "--full-hand"), "vcan0");
    auto b = std::async(std::launch::async, exercise, load(argv[2], "--full-hand"), "vcan1");
    a.get();
    b.get();
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
