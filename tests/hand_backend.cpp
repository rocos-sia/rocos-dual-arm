#include "hand.hpp"
#include "rh56e2.hpp"
#include <iostream>
#include <vector>
#include <fstream>
#include <rocos/hands.hpp>
#include <algorithm>

namespace {
using namespace devices;
using namespace devices::hands;
void check(bool ok, const char *what) {
    if (!ok)
        throw std::runtime_error(what);
}
template <class F> void reject(F f) {
    try {
        f();
    } catch (const std::exception &) {
        return;
    }
    throw std::runtime_error("unsafe request succeeded");
}
struct Probe : Bus {
    std::unique_ptr<Bus> model;
    std::vector<can_frame> writes;
    bool disconnected = false, wrong_id = false, hot = false, bad_ack = false, bad_version = false;
    unsigned fail_at = 0;
    explicit Probe(const Config &c) : model(simulated_bus(c)) {}
    can_frame exchange(const can_frame &f, unsigned len) override {
        if (disconnected)
            throw std::runtime_error("bus off");
        if (f.len != 1) {
            writes.push_back(f);
            if (writes.size() == fail_at)
                throw std::runtime_error("missing ACK");
        }
        auto reply = model->exchange(f, len);
        if (wrong_id)
            reply.can_id++;
        if (hot && f.can_id == 40 && f.data[0] == 0x61)
            reply.data[3] = 40;
        if (bad_version && f.data[0] == 0xc4)
            reply.data[1] = 9;
        if (bad_ack && f.len != 1)
            reply.data[0] = 0;
        return reply;
    }
};
struct Fixture {
    Config cfg;
    Probe *probe;
    std::unique_ptr<Backend> hand;
    State state;
    Target target;
    explicit Fixture(const Config &c) : cfg(c) {
        auto b = std::make_unique<Probe>(c);
        probe = b.get();
        hand = make_backend(c, std::move(b));
        state.generation(8);
        hand->sample(state);
        check(state.valid() && probe->writes.empty(), "idle write");
        if (!c.schedule.read_only)
            hand->start(state);
        target.q(state.actual());
        target.dof(c.resource.dof);
        target.seq(1);
        target.expires_ns(now() + 200 * ms);
    }
    void send() { hand->send(target, state); }
};

void adapter_test(const Config &cfg) {
    namespace fs = std::filesystem;
    const auto tmp = fs::temp_directory_path() / ("hand-" + comm::detail::new_identity());
    check(fs::create_directory(tmp), "temporary directory");
    struct Clean {
        fs::path dir;
        ~Clean() {
            std::error_code e;
            fs::remove_all(dir, e);
        }
    } cleanup{tmp};
    auto fake = [&](const char *name, const std::string &product, int port, const std::string &serial) {
        const auto dir = tmp / name;
        fs::create_directories(dir / "device");
        std::ofstream(dir / "type") << 280;
        std::ofstream(dir / "dev_port") << port;
        std::ofstream(dir / "product") << product;
        std::ofstream(dir / "serial") << serial;
    };
    fake("can0", "unknown", 0, "");
    fake("can1", cfg.product, 1, cfg.serial);
    if (!cfg.l20())
        fake("can2", cfg.product, 0, "different");
    reject([&] { resolve_adapter(cfg, tmp); });
    fake("can7", cfg.product, 0, cfg.serial);
    check(resolve_adapter(cfg, tmp) == "can7", "USB renumbering");
    fake("can8", cfg.product, 0, cfg.serial);
    reject([&] { resolve_adapter(cfg, tmp); });
}

void dds_failure(Config c) {
    c.read_aux = false;
    const auto ns = comm::detail::new_identity();
    comm::Node server(config("174", ns.c_str(), "server")), cli(config("174", ns.c_str(), "client"));
    Resources pool;
    auto bus = std::make_unique<Probe>(c);
    bus->fail_at = 3;
    Endpoint node(server, c.resource, pool, make_backend(c, std::move(bus)), c.schedule);
    rocos::hands::Hand writer(cli, rocos::hands::Side::left);
    auto initial = writer.acquire();
    std::vector<int> q(initial.actual().begin(), initial.actual().begin() + initial.dof());
    reject([&] { writer.send(q, Clock::now() - 1s); });
    reject([&] { writer.send({1}, Clock::now()); });
    writer.send(q, Clock::now());
    reject([&] { writer.finish(); });
    auto end = writer.inspect().snapshot();
    check(end.phase() == Phase::FAULT && !end.valid() && !end.normal() && end.written_mask() == 0x1c63 &&
              end.attempted() == 1 && !end.applied() && !end.accepted(),
          "partial write must lock resource");
    rocos::hands::Hand second(cli, rocos::hands::Side::left);
    reject([&] { second.acquire(); });
}
void dds_read_only(Config c) {
    const auto ns = comm::detail::new_identity();
    comm::Node server(config("175", ns.c_str(), "server")), cli(config("175", ns.c_str(), "client"));
    Resources pool;
    Endpoint node(server, c.resource, pool, make_backend(c, simulated_bus(c)), c.schedule);
    rocos::hands::Hand observer(cli, rocos::hands::Side::right);
    reject([&] { observer.acquire(); });
    auto s = observer.inspect().snapshot();
    check(s.phase() == Phase::IDLE && s.valid() && s.actual()[2] == 999, "read-only state");
}

void test(const std::string &path, bool l) {
    adapter_test(load(path, "--sim"));
    auto c = load(path, "--full-hand");
    check(c.l20() == l && c.schedule.command_hz == 50 && c.schedule.feedback_hz == 30, "YAML rates");
    Fixture f(c);
    for (unsigned i = 0; i < f.target.dof(); ++i)
        f.target.q()[i] = i + 100;
    auto initial = f.state.actual();
    f.send();
    check(f.state.applied() == 1 && f.state.written_mask() == (l ? 65535U : 63U), "complete write");
    check(f.state.actual() == initial, "write forged new observation");
    f.hand->sample(f.state);
    check(f.state.actual() == f.target.q(), "round trip");
    auto &frames = f.probe->writes;
    check(frames.size() == (l ? 5U : 6U), "frame count");
    if (l) {
        const uint8_t expected[5][7] = {{65, 110, 105, 100, 0, 0, 111},
                                        {66, 106, 0, 101, 0, 0, 112},
                                        {67, 107, 0, 102, 0, 0, 113},
                                        {68, 108, 0, 103, 0, 0, 114},
                                        {69, 109, 0, 104, 0, 0, 115}};
        for (int i = 0; i < 5; ++i)
            check(frames[i].can_id == 40 && frames[i].len == 7 &&
                      std::equal(expected[i], expected[i] + 7, frames[i].data),
                  "L20 frame layout");
    } else {
        for (int i = 0; i < 6; ++i)
            check(frames[i].can_id == (CAN_EFF_FLAG | (1U << 26) | ((1496U - 2 * i) << 14) | 2U) &&
                      frames[i].len == 2 && frames[i].data[0] == 100 + i && !frames[i].data[1],
                  "RH frame layout");
    }
    f.probe->fail_at = frames.size() + 3;
    f.target.seq(2);
    reject([&] { f.send(); });
    check(f.state.attempted() == 2 && f.state.applied() == 1 && f.state.written_mask() == (l ? 0x1c63U : 3U),
          "partial write mask");
    check(!f.hand->stop(false, f.state) && frames.size() == f.probe->fail_at, "retry after failed write");
    Fixture bad(c);
    bad.probe->bad_ack = true;
    reject([&] { bad.send(); });
    check(!bad.state.applied() && !bad.state.written_mask(), "bad ACK");
    Fixture gone(c);
    gone.probe->disconnected = true;
    reject([&] { gone.hand->sample(gone.state); });
    check(!gone.hand->stop(false, gone.state), "lost feedback");
    Fixture mismatch(c);
    mismatch.probe->wrong_id = true;
    reject([&] { mismatch.hand->sample(mismatch.state); });
    Fixture stale(c);
    stale.target.expires_ns(now() - 1);
    reject([&] { stale.send(); });
    check(stale.probe->writes.empty(), "late send");
    Fixture ro(load(path, "--read-only"));
    reject([&] { ro.hand->start(ro.state); });
    reject([&] { ro.send(); });
    check(ro.probe->writes.empty(), "read-only wrote");
    Fixture limited(load(path, "--index-only"));
    limited.target.q()[l ? 1 : 2] = l ? 230 : 950;
    limited.send();
    check(limited.probe->writes.size() == 1 && limited.state.written_mask() == (l ? 0x1042U : 4U),
          "restricted channel");
    limited.target.q()[0]--;
    reject([&] { limited.send(); });
    check(limited.probe->writes.size() == 1, "unrelated channel written");
    if (l) {
        auto hot = std::make_unique<Probe>(c);
        hot->hot = true;
        reject([&] { make_backend(c, std::move(hot)); });
        auto old = std::make_unique<Probe>(c);
        old->bad_version = true;
        reject([&] { make_backend(c, std::move(old)); });
    } else {
        auto b = std::make_unique<Probe>(c);
        auto *probe = b.get();
        c.speed = 200;
        auto hand = make_backend(c, std::move(b));
        State s;
        reject([&] { hand->start(s); });
        check(probe->writes.empty(), "speed silently changed");
    }
}
} // namespace
int main(int argc, char **argv) try {
    check(argc == 3, "YAML arguments");
    test(argv[1], true);
    test(argv[2], false);
    dds_failure(load(argv[1], "--sim"));
    dds_read_only(load(argv[2], "--read-only"));
    std::cout << "both hand protocols passed\n";
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
