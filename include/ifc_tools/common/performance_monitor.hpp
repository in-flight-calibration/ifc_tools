#pragma once

#include <ifc_msgs/msg/performance.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <string>

namespace ifc_tools
{

class PerformanceMonitor : public rclcpp::Node
{
public:
    explicit PerformanceMonitor(const std::string& name)
        : rclcpp::Node(name + "_performance"),
          _name(name)
    {
    }

    void setTopic(const std::string& topic)
    {
        std::scoped_lock<std::mutex> lock(_mutex);

        _publisher = create_publisher<ifc_msgs::msg::Performance>(topic, rclcpp::SensorDataQoS());
        _window_start = std::chrono::steady_clock::now();
        _timer = create_wall_timer(std::chrono::seconds(1), [this]() { update(); });
    }

    void start()
    {
        std::scoped_lock<std::mutex> lock(_mutex);
        _start_time = std::chrono::steady_clock::now();
    }

    void stop()
    {
        std::scoped_lock<std::mutex> lock(_mutex);

        if (!_start_time)
        {
            return;
        }

        const int64_t duration_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - *_start_time).count();
        _start_time.reset();

        _count++;
        _sum_ns += static_cast<double>(duration_ns);
        _sum_squares_ns += static_cast<double>(duration_ns) * static_cast<double>(duration_ns);
        _min_ns = std::min(_min_ns, duration_ns);
        _max_ns = std::max(_max_ns, duration_ns);
    }

private:
    std::string _name;
    std::mutex _mutex;

    rclcpp::Publisher<ifc_msgs::msg::Performance>::SharedPtr _publisher;
    rclcpp::TimerBase::SharedPtr _timer;

    std::optional<std::chrono::steady_clock::time_point> _start_time;
    std::chrono::steady_clock::time_point _window_start;

    uint64_t _count = 0;
    double _sum_ns = 0.0;
    double _sum_squares_ns = 0.0;
    int64_t _min_ns = std::numeric_limits<int64_t>::max();
    int64_t _max_ns = 0;

    void update()
    {
        std::scoped_lock<std::mutex> lock(_mutex);
        publish();
        reset();
    }

    void publish()
    {
        const auto now = std::chrono::steady_clock::now();
        const double elapsed = std::chrono::duration<double>(now - _window_start).count();

        ifc_msgs::msg::Performance message;
        message.header.stamp = get_clock()->now();
        message.name = _name;

        message.rate = static_cast<float>(_count / elapsed);
        message.count = _count;

        message.min_ns = _count ? _min_ns : 0;
        message.max_ns = _count ? _max_ns : 0;

        const double count = static_cast<double>(_count);
        const double mean = _count ? _sum_ns / count : 0.0;
        const double variance = _count ? std::max(0.0, _sum_squares_ns / count - mean * mean) : 0.0;
        message.mean_ns = static_cast<int64_t>(std::llround(mean));
        message.sd_ns = static_cast<int64_t>(std::llround(std::sqrt(variance)));

        _publisher->publish(message);
    }

    void reset()
    {
        _count = 0;
        _sum_ns = 0.0;
        _sum_squares_ns = 0.0;
        _min_ns = std::numeric_limits<int64_t>::max();
        _max_ns = 0;
        _window_start = std::chrono::steady_clock::now();
    }
};

}
