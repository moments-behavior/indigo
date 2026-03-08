#ifndef UTILITY
#define UTILITY
// C++ implementation of the above approach
#include "spdlog/pattern_formatter.h"
#include "spdlog/spdlog.h"
#include <condition_variable>
#include <fstream>
#include <iostream>
#include <mutex>
#include <queue>
#include <string>

std::vector<std::string> string_split(std::string s, std::string delimiter);
void current_date_time(char *buf);
void my_spdlog_custom_flags();

template <typename T> T clamp(T v, T lo, T hi) {
    return std::max(lo, std::min(v, hi));
}

// Thread-safe queue
template <typename T> class TSQueue {
  private:
    std::vector<T> m_queue;
    mutable std::mutex m_mutex; // mutable allows const functions to lock
    std::condition_variable m_cond;

  public:
    // Push an element
    void push(T item) {
        {
            std::unique_lock<std::mutex> lock(m_mutex);
            m_queue.push_back(std::move(item));
        }
        m_cond.notify_one();
    }

    // Blocking pop
    T pop() {
        std::unique_lock<std::mutex> lock(m_mutex);
        m_cond.wait(lock, [this]() { return !m_queue.empty(); });

        T item = std::move(m_queue.front());
        m_queue.erase(m_queue.begin());
        return item;
    }

    // Non-blocking pop
    bool try_pop(T &out) {
        std::unique_lock<std::mutex> lock(m_mutex);
        if (m_queue.empty())
            return false;

        out = std::move(m_queue.front());
        m_queue.erase(m_queue.begin());
        return true;
    }

    // Utility accessors
    size_t size() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_queue.size();
    }

    bool empty() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_queue.empty();
    }

    T front() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_queue.front();
    }

    T at(size_t idx) const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_queue.at(idx);
    }
};

inline float tick() {
    struct timespec ts;
    uint32_t res = clock_gettime(CLOCK_MONOTONIC, &ts);
    if (res == -1) {
        return 0;
    }
    return ((float)((ts.tv_sec * 1e9) + ts.tv_nsec)) / (float)1.0e9;
}

class MyLogger {
  public:
    std::ofstream *metadata;
    struct timespec ts_rt1;
    uint64_t real_time;

    MyLogger(std::string file_name) {
        metadata = new std::ofstream();
        metadata->open(file_name.c_str());
        if (!(*metadata)) {
            std::cout << "File did not open!";
            return;
        }
    }

    void write(std::string message) {
        clock_gettime(CLOCK_MONOTONIC_RAW, &ts_rt1);
        real_time = (ts_rt1.tv_sec * 1000000000LL) + ts_rt1.tv_nsec;
        *metadata << real_time << "," << message << std::endl;
    }

    void close() { metadata->close(); }
};

class my_formatter_flag : public spdlog::custom_flag_formatter {
  public:
    struct timespec ts_rt1;
    uint64_t real_time;

    void format(const spdlog::details::log_msg &, const std::tm &,
                spdlog::memory_buf_t &dest) override {
        clock_gettime(CLOCK_MONOTONIC_RAW, &ts_rt1);
        real_time = (ts_rt1.tv_sec * 1000000000LL) + ts_rt1.tv_nsec;
        auto real_time_string = std::to_string(real_time);
        dest.append(real_time_string.data(),
                    real_time_string.data() + real_time_string.size());
    }

    std::unique_ptr<custom_flag_formatter> clone() const override {
        return spdlog::details::make_unique<my_formatter_flag>();
    }
};

#endif
