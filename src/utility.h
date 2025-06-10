#ifndef UTILITY
#define UTILITY
// C++ implementation of the above approach
#include <condition_variable>
#include <string>
#include <iostream>
#include <mutex>
#include <queue>
#include <fstream>
#include "spdlog/pattern_formatter.h"
#include "spdlog/spdlog.h"

std::vector<std::string> string_split(std::string s, std::string delimiter);
void current_date_time(char* buf);
void my_spdlog_custom_flags();


// Thread-safe queue
template <typename T>
class TSQueue {
private:
    // Underlying queue
    std::vector<T> m_queue;
  
    // mutex for thread synchronization
    std::mutex m_mutex;
  
    // Condition variable for signaling
    std::condition_variable m_cond;
  
public:
    // Pushes an element to the queue
    void push(T item)
    {
  
        // Acquire lock
        std::unique_lock<std::mutex> lock(m_mutex);
  
        // Add item
        m_queue.push_back(item);
  
        // Notify one thread that
        // is waiting
        m_cond.notify_one();
    }
  
    // Pops an element off the queue
    T pop()
    {
  
        // acquire lock
        std::unique_lock<std::mutex> lock(m_mutex);
  
        // wait until queue is not empty
        m_cond.wait(lock,
                    [this]() { return !m_queue.empty(); });
  
        // retrieve item
        T item = m_queue.front();
        m_queue.erase(m_queue.begin());
        // return item
        return item;
    }
    T size()
    {
        return m_queue.size();
    }
    bool empty()
    {
        return m_queue.empty();
    }
    T front()
    {
        return m_queue.front();
    }
    T at(int idx) 
    {
        return m_queue[idx];
    }
};

inline float tick()
{
    struct timespec ts;
    uint32_t res = clock_gettime(CLOCK_MONOTONIC, &ts);
    if (res == -1)
    {
        return 0;
    }
    return ((float)((ts.tv_sec * 1e9) + ts.tv_nsec)) / (float)1.0e9;
}


class MyLogger
{
public:
    std::ofstream* metadata;
    struct timespec ts_rt1;
    uint64_t real_time;
    
    MyLogger(std::string file_name) {
        metadata = new std::ofstream();
        metadata->open(file_name.c_str());
        if (!(*metadata))
        {
            std::cout << "File did not open!";
            return;
        }
    }

    void write(std::string message) {
        clock_gettime(CLOCK_REALTIME, &ts_rt1);
        real_time = (ts_rt1.tv_sec * 1000000000LL) + ts_rt1.tv_nsec;
        *metadata << real_time << "," << message << std::endl;
    }

    void close() {
        metadata->close();
    }
};


class my_formatter_flag : public spdlog::custom_flag_formatter
{
public:
    struct timespec ts_rt1;
    uint64_t real_time;

    void format(const spdlog::details::log_msg &, const std::tm &, spdlog::memory_buf_t &dest) override
    {
        clock_gettime(CLOCK_REALTIME, &ts_rt1);
        real_time = (ts_rt1.tv_sec * 1000000000LL) + ts_rt1.tv_nsec;
        auto real_time_string = std::to_string(real_time);
        dest.append(real_time_string.data(), real_time_string.data() + real_time_string.size());
    }

    std::unique_ptr<custom_flag_formatter> clone() const override
    {
        return spdlog::details::make_unique<my_formatter_flag>();
    }
};

#endif
