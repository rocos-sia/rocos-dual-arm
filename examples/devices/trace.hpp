#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <thread>

namespace devices {
// Single producer. A blocked filesystem must not stall the heartbeat or the feedback checks.
// Overflow fails the experiment instead of losing rows or blocking the writer.
class Trace {
    struct Row {
        unsigned columns;
        std::array<uint64_t, 11> data;
    };
    std::ofstream feedback_{"feedback.csv"}, sent_{"send.csv"};
    std::array<Row, 4096> rows_{};
    std::atomic<size_t> next_{0}, consumed_{0};
    std::atomic<bool> closing_{false};
    std::thread worker_;

    void drain() {
        for (;;) {
            const bool done = closing_.load();
            const auto end = next_.load();
            for (auto i = consumed_.load(); i < end; ++i) {
                const auto &row = rows_[i % rows_.size()];
                auto &file = row.columns == 4 ? sent_ : feedback_;
                for (unsigned j = 0; j < row.columns; ++j)
                    file << row.data[j] << (j + 1 == row.columns ? '\n' : ',');
                consumed_.store(i + 1);
            }
            if (done)
                return;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    void join() {
        closing_ = true;
        if (worker_.joinable())
            worker_.join();
    }

  public:
    Trace() {
        if (!feedback_ || !sent_)
            throw std::runtime_error("cannot open CSV trace");
        worker_ = std::thread(&Trace::drain, this);
    }
    ~Trace() { join(); }
    template <class... T> void record(T... fields) {
        static_assert(sizeof...(T) == 4 || sizeof...(T) == 11);
        auto index = next_.load();
        if (index - consumed_.load() >= rows_.size())
            throw std::runtime_error("CSV queue full");
        rows_[index % rows_.size()] = {sizeof...(T), {static_cast<uint64_t>(fields)...}};
        next_.store(index + 1);
    }
    void finish() {
        join();
        feedback_.close();
        sent_.close();
        if (!feedback_ || !sent_)
            throw std::runtime_error("CSV trace incomplete");
    }
};
} // namespace devices
