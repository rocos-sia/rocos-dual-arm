#pragma once
#include "device.hpp"
#include <rocos_robot/json.hpp>
#include <curl/curl.h>
#include <cmath>

namespace devices {
// The non-streaming state endpoint requires no motion lease. Keep HTTP off the
// device workers and bound both payload and request time.
class ArmMonitor {
    struct Snapshot {
        std::array<double, 14> q{}, v{}, tau{};
        int64_t stamp = 0;
    } latest_;
    std::string url_;
    std::mutex mutex_;
    std::atomic<bool> done_{false};
    std::thread reader_;

    static size_t receive(char *data, size_t size, size_t n, void *ctx) noexcept {
        auto &s = *static_cast<std::string *>(ctx);
        if (size * n > 131072 - s.size())
            return 0;
        try {
            s.append(data, size * n);
            return size * n;
        } catch (...) {
            return 0;
        }
    }
    void read() {
        std::unique_ptr<CURL, decltype(&curl_easy_cleanup)> h(curl_easy_init(), curl_easy_cleanup);
        if (!h)
            return;
        auto *c = h.get();
        curl_easy_setopt(c, CURLOPT_URL, url_.c_str());
        curl_easy_setopt(c, CURLOPT_PROXY, "");
        curl_easy_setopt(c, CURLOPT_TIMEOUT_MS, 40L);
        curl_easy_setopt(c, CURLOPT_NOSIGNAL, 1L);
        curl_easy_setopt(c, CURLOPT_FAILONERROR, 1L);
        curl_easy_setopt(c, CURLOPT_WRITEFUNCTION, &receive);
        std::string body;
        curl_easy_setopt(c, CURLOPT_WRITEDATA, &body);
        while (!done_) {
            auto next = Clock::now() + 50ms;
            body.clear();
            Snapshot value;
            const auto stamp = now();
            if (curl_easy_perform(c) == CURLE_OK)
                try {
                    auto reply = nlohmann::json::parse(body);
                    if (!reply.at("success").get<bool>())
                        throw std::runtime_error("arm read");
                    for (unsigned i = 0; i < 14; ++i) {
                        const auto &joints = reply.at("data").at(i < 7 ? "left" : "right").at("joint_states");
                        if (joints.size() != 7)
                            throw std::runtime_error("arm size");
                        const auto &j = joints.at(i % 7);
                        value.q[i] = j.at("position").get<double>();
                        value.v[i] = j.at("velocity").get<double>();
                        value.tau[i] = j.at("torque").get<double>();
                        if (j.at("id").get<unsigned>() != i % 7 ||
                            !std::isfinite(value.q[i] + value.v[i] + value.tau[i]))
                            throw std::runtime_error("arm observation");
                    }
                    value.stamp = stamp;
                } catch (const std::exception &) {
                    value.stamp = 0;
                }
            {
                std::lock_guard lock(mutex_);
                latest_ = value;
            }
            std::this_thread::sleep_until(next);
        }
    }

  public:
    explicit ArmMonitor(int port)
        : url_("http://127.0.0.1:" + std::to_string(port) + "/api/arms/pair/robot/state"),
          reader_(&ArmMonitor::read, this) {}
    ~ArmMonitor() {
        done_ = true;
        reader_.join();
    }
    void sample(State &out, const Route &route) {
        std::lock_guard lock(mutex_);
        const auto &s = latest_;
        out.valid(s.stamp > 0 && now() - s.stamp < 150 * ms);
        out.dynamics_valid(out.valid());
        if (!out.valid())
            return;
        const unsigned offset = route.mask == 2 ? 7 : 0;
        for (unsigned j = 0; j < route.dof; ++j) {
            out.actual()[j] = out.reference()[j] = s.q[offset + j];
            out.velocity()[j] = s.v[offset + j];
            out.torque()[j] = s.tau[offset + j];
        }
        out.stamp_ns(s.stamp);
        if (route.mask == 3)
            out.peer_stamp_ns(s.stamp);
    }
};
} // namespace devices
