#pragma once

#include <cmath>
#include <cstdint>

static constexpr double kPi = 3.14159265358979323846;

struct Parameters {
    double wheel_radius = 0.0;  //[m]
    double wheel_base = 0.0;    //[m]
    double ticks_per_rev = 0.0; //[ticks/rev]
};

struct Pose {
    double x = 0;     //[m]
    double y = 0;     //[m]
    double delta = 0; //[rad]
};

class AsyncFusion {
public:
    // constructors
    AsyncFusion() = default;
    explicit AsyncFusion(const Parameters &param) : _param(param) {
        _meters_per_tick = (2 * kPi * _param.wheel_radius) / _param.ticks_per_rev;
    }
    // reset the state to 0 and current counter becomes the new reference
    void reset(const double time, const std::int64_t l_counter, const std::int64_t r_counter) {
        _pose = Pose{};
        _last_l_counter = l_counter;
        _last_r_counter = r_counter;
        _t = time;
        _d_s = 0.0;
        _d_delta = 0.0;
    }
    // odometry step from driver message
    void onDriver(const double time, const std::int64_t l_counter, const std::int64_t r_counter) {
        // ticks increment
        double l_increment = static_cast<double>(l_counter - _last_l_counter);
        double r_increment = static_cast<double>(r_counter - _last_r_counter);
        // s increment
        double s_l = l_increment * _meters_per_tick;
        double s_r = r_increment * _meters_per_tick;

        _d_delta = (s_r - s_l) / _param.wheel_base;
        _d_s = (s_r + s_l) / 2;
        // update the pose with odometry
        double heading_mid = _pose.delta + _d_delta / 2;
        _pose.x += std::cos(heading_mid) * _d_s;
        _pose.y += std::sin(heading_mid) * _d_s;
        _pose.delta += _d_delta;
        _last_l_counter = l_counter;
        _last_r_counter = r_counter;
        _t = time;
    }
    // current pose (read-only)
    const Pose &getPose() const {
        return _pose;
    }

    double getDS() const {
        return _d_s;
    }

    double getDDelta() const {
        return _d_delta;
    }

    // encoder counts of the last reset/onDriver: the reference of the next step
    // (the plugin uses them to reject implausible tick jumps before onDriver)
    std::int64_t getLastLCounter() const {
        return _last_l_counter;
    }

    std::int64_t getLastRCounter() const {
        return _last_r_counter;
    }

private:
    double _meters_per_tick = 0;
    Parameters _param;
    Pose _pose;
    std::int64_t _last_l_counter = 0, _last_r_counter = 0;
    double _t = 0.0;
    double _d_s = 0.0;
    double _d_delta = 0.0;
};
