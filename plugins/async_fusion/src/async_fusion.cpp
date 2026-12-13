/*

     _                           _____          _
    / \   ___ _   _ _ __   ___  |  ___|   _ ___(_) ___  _ __
   / _ \ / __| | | | '_ \ / __| | |_ | | | / __| |/ _ \| '_ \
  / ___ \\__ \ |_| | | | | (__  |  _|| |_| \__ \ | (_) | | | |
 /_/   \_\___/\__, |_| |_|\___| |_|   \__,_|___/_|\___/|_| |_|
              |___/

# Creation date: 2026-12-09T16:36:17.281+0100
# NOTICE: MADS Version 3.0.0
*/

// Mandatory included headers
#include <filter.hpp>
#include <nlohmann/json.hpp>
#include <pugg/Kernel.h>

// other includes as needed here
#include "async_fusion.hpp"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <sstream>

// Define the name of the plugin
#ifndef PLUGIN_NAME
#define PLUGIN_NAME "async_fusion"
#endif

// Load the namespaces
using namespace std;
using json = nlohmann::json;

// static constants

static constexpr double kMaxGap = 1.0; // [s] larger |dt| between drivers = time jump
// [ticks] larger |increment| in one driver step = counter reset or corrupted data
// (1/4 wheel turn in ~8 ms, about 17 m/s)
static constexpr std::int64_t kMaxTicksStep = 1024;

//   _____                 _   _
//  |  ___|   _ _ __   ___| |_(_) ___  _ __  ___
//  | |_ | | | | '_ \ / __| __| |/ _ \| '_ \/ __|
//  |  _|| |_| | | | | (__| |_| | (_) | | | \__ \
//  |_|   \__,_|_| |_|\___|\__|_|\___/|_| |_|___/

// Seconds since local midnight of the publisher, from timestamp.$date
// ("2026-10-08T08:29:49.126+0200"). nullopt if missing or malformed. Never throws.

static std::optional<double> stamp_s(json const &msg) {
    auto iterator = msg.find("timestamp"); // find returns end() if the key is not found
    if (iterator == msg.end() || !iterator->is_object())
        return std::nullopt; // no value in std::optional
    auto d = iterator->find("$date");
    if (d == iterator->end() || !d->is_string())
        return std::nullopt;
    std::string const &s = d->get_ref<std::string const &>();
    int h, m;
    double sec;
    // time zone is ignored (it is at the end)
    // Y-M-D are ignored by the * in %*d
    if (std::sscanf(s.c_str(), "%*d-%*d-%*dT%d:%d:%lf", &h, &m, &sec) != 3)
        return std::nullopt;
    if (h < 0 || h >= 24 || m < 0 || m >= 60 || sec < 0 || sec >= 61)
        return std::nullopt;
    return 3600.0 * h + 60.0 * m + sec;
}

// numeric value > 0 of obj[key], nullopt otherwise. Never throws.
static std::optional<double> positive(json const &obj, char const *key) {
    auto it = obj.find(key);
    if (it == obj.end())
        return std::nullopt;
    if (!it->is_number())
        return std::nullopt;
    double value = it->get<double>();
    if (!(value > 0) || !std::isfinite(value))
        return std::nullopt;
    return value;
}

// finite numeric value of obj[key] (any sign), nullopt otherwise. Never throws.
static std::optional<double> finite(json const &obj, char const *key) {
    auto it = obj.find(key);
    if (it == obj.end() || !it->is_number())
        return std::nullopt;
    double const value = it->get<double>();
    if (!std::isfinite(value))
        return std::nullopt;
    return value;
}

/*
integer encoders[key] of a driver message as int64, nullopt if missing or not an integer. Never
throws.
*/
static std::optional<std::int64_t> encoder_ticks(json const &msg, char const *key) {
    auto it = msg.find("encoders");
    if (it == msg.end() || !it->is_object()) {
        return std::nullopt;
    }
    auto it2 = it->find(key);
    if (it2 == it->end() || !it2->is_number_integer()) {
        return std::nullopt;
    }
    return it2->get<std::int64_t>();
}

// Htracker pose of an htc message: planar position [m] and the two entries of
// pose.R that give the yaw. nullopt if anything is missing or not numeric. Never throws.
struct HtcPose {
    double x, y, r00, r10;
};
static std::optional<HtcPose> htc_pose(json const &msg) {
    auto tr = msg.find("Htracker"); // the wheel midpoint, NOT Htracker_raw (the tracker)
    if (tr == msg.end() || !tr->is_object())
        return std::nullopt;
    auto pose = tr->find("pose");
    if (pose == tr->end() || !pose->is_object())
        return std::nullopt;
    auto pos = pose->find("position");
    auto R = pose->find("R");
    if (pos == pose->end() || !pos->is_array() || pos->size() < 2 || R == pose->end() ||
        !R->is_array() || R->size() != 3)
        return std::nullopt;
    json const &row0 = (*R)[0], &row1 = (*R)[1];
    if (!row0.is_array() || !row1.is_array() || row0.size() != 3 || row1.size() != 3)
        return std::nullopt;
    json const *v[4] = {&(*pos)[0], &(*pos)[1], &row0[0], &row1[0]};
    for (json const *e : v)
        if (!e->is_number() || !std::isfinite(e->get<double>()))
            return std::nullopt;
    return HtcPose{v[0]->get<double>(), v[1]->get<double>(), v[2]->get<double>(),
                   v[3]->get<double>()};
}

// shortest readable text of a double, e.g. 0.088 -> "0.088"
static std::string fmt(double v) {
    std::ostringstream os;
    os << v;
    return os.str();
}

//   ____  _             _              _
//  |  _ \| |_   _  __ _(_)_ __     ___| | __ _ ___ ___
//  | |_) | | | | |/ _` | | '_ \   / __| |/ _` / __/ __|
//  |  __/| | |_| | (_| | | | | | | (__| | (_| \__ \__ \_
//  |_|   |_|\__,_|\__, |_|_| |_|  \___|_|\__,_|___/___(_)
//                 |___/

class Async_fusionPlugin : public Filter<json, json> {

public:
    using Filter::Filter; // inherit constructors

    string kind() override {
        return PLUGIN_NAME;
    } // used by the plugin loader

    /*
    Parameters:
    - input message payload
    - topic of the message
    - binary data (e.g. images) unuseful for this plugin
    */
    return_type load_data(json const &input, string topic = "",
                          vector<unsigned char> const *blob = nullptr) override {
        try {
            if (!_configured) {
                _error = _config_error;
                return return_type::critical;
            }
            if (topic != "driver" && topic != "calibrated_imu" && topic != "htc")
                return return_type::retry; // unknown topic: ignore silently

            auto t = stamp_s(input);
            if (!t) {
                _error = "no valid timestamp.$date in '" + topic + "' message";
                return return_type::error;
            }
            if (topic == "htc") {
                auto hp = htc_pose(input);
                if (!hp) {
                    _error = "htc message without a numeric Htracker.pose.position / R";
                    return return_type::error;
                }
                double yaw = 0; // NOT pose.attitude[2]: on the bag it differs by up to pi
                if (!yaw_from_rotation(hp->r00, hp->r10, yaw)) {
                    _error = "htc: tracker x axis almost vertical, yaw undefined: sample ignored";
                    return return_type::error;
                }
                if (!_fusion.onHtc(*t, hp->x, hp->y, yaw)) {
                    _error = "non-increasing htc timestamp: sample ignored";
                    return return_type::error;
                }
                ++_n_htc;
                return return_type::retry; // only the driver should call the process()
            }
            if (topic == "calibrated_imu") {
                auto omega = finite(input, "gyro"); // [rad/s] yaw rate, CCW positive
                if (!omega) {
                    _error = "calibrated_imu message without a numeric gyro";
                    return return_type::error;
                }
                if (!_fusion.onImu(*t, *omega)) {
                    _error = "non-increasing calibrated_imu timestamp: sample ignored";
                    return return_type::error;
                }
                ++_n_imu;
                return return_type::retry; // only the driver should call the process()
            }
            // driver
            std::optional<std::int64_t> l_count = encoder_ticks(input, "left");
            std::optional<std::int64_t> r_count = encoder_ticks(input, "right");
            if (!l_count || !r_count) {
                _error = "driver message without integer encoders.left/right";
                return return_type::error;
            }
            _l_count = *l_count;
            _r_count = *r_count;
            _t_in = *t;
            // copied as they are into the output, so a replay keeps the bag's time
            auto ts = input.find("timestamp"); // present: stamp_s() validated it
            _timestamp = ts != input.end() ? *ts : json(nullptr);
            auto tc = input.find("timecode"); // may be missing
            _timecode = tc != input.end() ? *tc : json(nullptr);
            return return_type::success;
        } catch (std::exception const &e) {
            _error = std::string("async_fusion: load_data: ") + e.what();
            return return_type::error;
        } catch (...) {
            _error = "async_fusion: unknown error in load_data()";
            return return_type::error;
        }
    }

    /*
    Parameters:
    - empty output variable (the one that is published by the filter)
    - binary data (e.g. images) unuseful for this plugin
    */
    return_type process(json &out, vector<unsigned char> *blob = nullptr) override {
        try {
            out.clear();
            if (!_t_prev) {
                restart(); // first driver: time and encoder reference, pose = 0
                return return_type::retry;
            }
            double dt = _t_in - *_t_prev;
            if (dt < -43200) {
                dt += 86400;
            }
            if (dt < -kMaxGap || dt > kMaxGap) {
                _error = "time jump of " + to_string(dt) + " s: re-initialised";
                restart();
                return return_type::error;
            }
            if (-kMaxGap <= dt && dt <= 0) {
                _error = "non-increasing driver timestamp (dt = " + to_string(dt) + " )";
                return return_type::error;
            }
            // encoder plausibility: more than kMaxTicksStep in one step means a
            // counter reset or corrupted data, not motion
            std::int64_t const dl = _l_count - _fusion.getLastLCounter();
            std::int64_t const dr = _r_count - _fusion.getLastRCounter();
            if (std::llabs(dl) > kMaxTicksStep || std::llabs(dr) > kMaxTicksStep) {
                _error = "encoder jump of " + to_string(dl) + " / " + to_string(dr) +
                         " ticks (left / right) in one step: re-initialised";
                restart();
                return return_type::error;
            }

            _fusion.onDriver(_t_in, _l_count, _r_count);
            Pose const &p = _fusion.getPose();

            out["pose"] = {{"x", p.x}, {"y", p.y}, {"yaw", p.delta}}; // [m], [m], [rad] unwrapped
            out["odom"] = {{"ds", _fusion.getDS()},                      // last step [m]
                           {"d_delta", _fusion.getDDelta()}};            // last step, encoders [rad]
            AttitudeStep const &a = _fusion.getStep(); // encoder-gyro fusion of this step
            out["attitude"] = {{"d_delta_E", a.d_delta_E},   // [rad]
                               {"d_delta_G", a.d_delta_G},   // [rad], 0 if !gyro_ok
                               {"d_delta_EG", a.d_delta_EG}, // [rad] used for the pose
                               {"mu", a.mu},
                               {"rho", a.rho},
                               {"xi", a.xi},
                               {"w_gyro", a.w_gyro},
                               {"gyro_ok", a.gyro_ok}};
            if (_fusion.hasHtc()) { // last HTC sample, arena frame (not used by the pose yet)
                HtcSample const &h = _fusion.getHtc();
                double age = _t_in - h.t; // [s] > 0: the sample is older than this driver
                if (age < -43200)
                    age += 86400; // midnight
                out["htc"] = {{"x", h.x}, {"y", h.y}, {"yaw", h.yaw}, {"age", age}};
            }
            out["t"] = _t_in;     // [s] since midnight, of this driver message
            out["dt"] = dt;        // [s] since the previous driver message
            out["n_imu"] = _n_imu; // IMU messages received since the previous driver
            out["n_htc"] = _n_htc; // HTC messages since the previous driver
            // the driver's time, so a bag replay publishes the bag's time, not the PC's
            if (!_timestamp.is_null())
                out["timestamp"] = _timestamp;
            if (!_timecode.is_null())
                out["timecode"] = _timecode;

            _t_prev = _t_in;
            _n_htc = _n_imu = 0;
            if (!_agent_id.empty())
                out["agent_id"] = _agent_id;
            return return_type::success;
        } catch (std::exception const &e) {
            _error = std::string("async_fusion: process: ") + e.what();
            return return_type::error;
        } catch (...) {
            _error = "async_fusion: unknown error in process()";
            return return_type::error;
        }
    }

    /*
    Called once at startup
    Parameters:
    - sections from mads.ini, agent_name, agent_id
    */
    void set_params(const json &params) override {
        try {
            Filter::set_params(params);
            // Defaults for parameters
            _params["ticks_per_rev"] = 4096;
            Parameters const def; // defaults of the encoder-gyro fusion
            _params["imu"]["bias"] = def.gyro_bias;       // nested: merge_patch keeps sigma_gyro
            _params["imu"]["max_age"] = def.gyro_max_age; //   from the INI next to these
            _params["xi_straight"] = def.xi_straight;
            _params["xi_turn"] = def.xi_turn;
            _params["rho_speed_ref"] = def.rho_speed_ref;

            _params.merge_patch(params);

            // Check mandatory parameters
            std::string bad;
            auto add = [&bad](char const *k) { bad += bad.empty() ? k : std::string(", ") + k; };

            auto t = positive(_params, "ticks_per_rev");
            if (!t)
                add("ticks_per_rev");

            auto r = positive(_params, "wheel_radius");
            if (!r)
                add("wheel_radius");

            auto w = positive(_params, "wheel_base");
            if (!w)
                add("wheel_base");

            std::optional<double> s, bias, max_age;
            auto it = _params.find("imu");
            if (it != _params.end() && it->is_object()) {
                s = positive(*it, "sigma_gyro");
                bias = finite(*it, "bias"); // any sign
                max_age = positive(*it, "max_age");
            }
            if (!s)
                add("imu.sigma_gyro");
            if (!bias)
                add("imu.bias (finite number)");
            if (!max_age)
                add("imu.max_age");

            auto xs = finite(_params, "xi_straight");
            if (!xs || *xs < 0)
                add("xi_straight (>= 0)");
            auto xt = finite(_params, "xi_turn");
            if (!xt || *xt < 0)
                add("xi_turn (>= 0)");
            auto vr = positive(_params, "rho_speed_ref");
            if (!vr)
                add("rho_speed_ref");

            if (bad.empty()) {
                _sigma_gyro = *s;
                _configured = true;
                _config_error.clear();
                _fusion_parameters = Parameters{*r, *w, *t, *bias, *max_age, *xs, *xt, *vr};
                _fusion = AsyncFusion(_fusion_parameters);
            } else {
                _configured = false;
                _config_error = "async_fusion: missing or invalid (> 0 unless stated): " + bad;
                _error = _config_error;
            }
            _t_prev.reset();
            _n_imu = _n_htc = 0;

        } catch (std::exception const &e) {
            _configured = false;
            _config_error = std::string("async_fusion: ") + e.what();
            _error = _config_error;
        } catch (...) {
            _configured = false;
            _config_error = "async_fusion: unknown error in set_params";
            _error = _config_error;
        }
    }

    // Information at the startup
    map<string, string> info() override {
        if (!_configured)
            return {{"ERROR", _config_error}};

        return {
            {"wheel_radius [m]", fmt(_fusion_parameters.wheel_radius)},
            {"wheel_base [m]", fmt(_fusion_parameters.wheel_base)},
            {"ticks_per_rev [ticks/rev]", fmt(_fusion_parameters.ticks_per_rev)},
            {"imu.sigma_gyro [rad/s]", fmt(_sigma_gyro)},
            {"imu.bias [rad/s]", fmt(_fusion_parameters.gyro_bias)},
            {"imu.max_age [s]", fmt(_fusion_parameters.gyro_max_age)},
            {"xi_straight / xi_turn", fmt(_fusion_parameters.xi_straight) + " / " +
                                          fmt(_fusion_parameters.xi_turn)},
            {"rho_speed_ref [m/s]", fmt(_fusion_parameters.rho_speed_ref)},
            {"time base", "timestamp.$date (s since midnight)"},
        };
    }

private:
    // the current driver becomes the time and encoder reference; pose back to 0
    void restart() {
        _t_prev = _t_in;
        _n_imu = 0;
        _n_htc = 0;
        _fusion.reset(_t_in, _l_count, _r_count);
    }

    bool _configured = false;
    std::string _config_error;
    // validated parameters, also shown by info()
    Parameters _fusion_parameters;
    double _sigma_gyro = 0;        // [rad/s]
    std::optional<double> _t_prev; // previous driver time [s]
    double _t_in = 0;              // current driver time [s]
    unsigned _n_imu = 0, _n_htc = 0;
    std::int64_t _l_count = 0, _r_count = 0; // encoder counts of the current driver [ticks]
    json _timestamp, _timecode;               // of the current driver, copied to the output
    AsyncFusion _fusion;
};

/*
  ____  _             _             _      _
 |  _ \| |_   _  __ _(_)_ __     __| |_ __(_)_   _____ _ __
 | |_) | | | | |/ _` | | '_ \   / _` | '__| \ \ / / _ \ '__|
 |  __/| | |_| | (_| | | | | | | (_| | |  | |\ V /  __/ |
 |_|   |_|\__,_|\__, |_|_| |_|  \__,_|_|  |_| \_/ \___|_|
                |___/
Enable the class as plugin
*/
MADS_REGISTER_PLUGINS(Async_fusionPlugin);

/*
                  _
  _ __ ___   __ _(_)_ __
 | '_ ` _ \ / _` | | '_ \
 | | | | | | (_| | | | | |
 |_| |_| |_|\__,_|_|_| |_|

*/

namespace {
int failures = 0;

void check(bool ok, std::string const &what) {
    std::cout << (ok ? "OK  :" : "FAIL:") << what << endl;
    if (!ok) {
        ++failures;
    }
}

// fake message with timestamp.$date = 2026-10-08 08:00:00 + s seconds
json msg(double s) {
    int whole = static_cast<int>(s); // integer part of s
    int h = 8 + whole / 3600;
    int m = (whole % 3600) / 60;
    double sec = s - 3600.0 * (h - 8) - 60.0 * m; // seconds incl. fraction

    char buf[64];
    std::snprintf(buf, sizeof buf, "2026-10-08T%02d:%02d:%06.3f+0200", h, m, sec);

    return {{"timestamp", {{"$date", buf}}}};
}
// driver message: m plus encoders (left, right) and a timecode, as sent by the walker
json drv(json m, std::int64_t left = 37000, std::int64_t right = 34000) {
    m["encoders"] = {{"left", left}, {"right", right}};
    m["timecode"] = 30631.4;
    return m;
}
// calibrated_imu message: m plus the gyro yaw rate [rad/s]
json imu(json m, double gyro = 0.0) {
    m["gyro"] = gyro;
    return m;
}
// htc message: m plus Htracker at (x, y) with R = Rz(yaw) * Ry(pitch), as the tracker
// sends it (attitude[2] deliberately wrong, so a test fails if it is ever used)
json htcm(json m, double x = 0, double y = 0, double yaw = 0, double pitch = 0) {
    double const cz = std::cos(yaw), sz = std::sin(yaw), cy = std::cos(pitch), sy = std::sin(pitch);
    json R = {{cz * cy, -sz, cz * sy}, {sz * cy, cz, sz * sy}, {-sy, 0, cy}};
    json pose = {{"R", R}, {"position", {x, y, -0.45}}, {"attitude", {0, pitch, yaw + kPi}}};
    m["Htracker"] = {{"pose", pose}};
    m["Htracker_raw"] = {{"pose", pose}}; // not used: same here, offset on the walker
    m["n_lighthouses"] = 4;
    return m;
}

// valid configuration, as in mads.ini [async_fusion]
json good_params() {
    return {{"wheel_radius", 0.088}, {"wheel_base", 0.88}, {"imu", {{"sigma_gyro", 0.01}}}};
}

// message with a hand-written timestamp.$date (for dates msg() cannot build)
json msg_date(char const *date) {
    return {{"timestamp", {{"$date", date}}}};
}

bool close_to(double a, double b, double tol) {
    return std::fabs(a - b) <= tol;
}

// true if the plugin's error text mentions `what`
bool error_has(Async_fusionPlugin &f, char const *what) {
    return f.error().find(what) != std::string::npos;
}
} // namespace

int main(int argc, char const *argv[]) {
    using rt = return_type;
    json out;

    // ---- 1. stamp_s ----------------------------------------------------------
    {
        auto t = stamp_s(msg_date("2026-10-08T08:29:49.126+0200"));
        check(t && close_to(*t, 30589.126, 1e-6), "stamp_s: sample date -> 30589.126 s");
        check(!stamp_s(json{{"x", 1}}), "stamp_s: no timestamp -> nullopt");
        check(!stamp_s(json{{"timestamp", "2026-10-08T08:00:00.000+0200"}}),
              "stamp_s: timestamp is a string, not an object -> nullopt");
        check(!stamp_s(msg_date("garbage")), "stamp_s: garbage $date -> nullopt");
        check(!stamp_s(json{{"timecode", 30589.126}}), "stamp_s: timecode only -> nullopt");
        auto t0 = stamp_s(msg(0.008));
        check(t0 && close_to(*t0, 28800.008, 1e-6), "stamp_s(msg(0.008)) -> 28800.008 s");
    }

    // ---- 2. configuration ----------------------------------------------------
    {
        Async_fusionPlugin f;
        json p = good_params();
        (void)p.erase("wheel_base");
        f.set_params(p);
        check(f.load_data(drv(msg(0)), "driver") == rt::critical,
              "config: missing wheel_base -> critical");
        check(error_has(f, "wheel_base"), "config: error names wheel_base");
        check(f.info().count("ERROR") == 1, "config: info() shows ERROR");
    }
    {
        Async_fusionPlugin f;
        json p = good_params();
        (void)p["imu"].erase("sigma_gyro");
        f.set_params(p);
        check(f.load_data(drv(msg(0)), "driver") == rt::critical,
              "config: imu without sigma_gyro -> critical");
        check(error_has(f, "imu.sigma_gyro"), "config: error names imu.sigma_gyro");
    }
    {
        Async_fusionPlugin f;
        json p = good_params();
        p["wheel_radius"] = -1;
        f.set_params(p);
        check(f.load_data(drv(msg(0)), "driver") == rt::critical,
              "config: wheel_radius = -1 -> critical");
    }
    {
        Async_fusionPlugin f;
        json p = good_params();
        p["wheel_base"] = "0.88";
        f.set_params(p);
        check(f.load_data(drv(msg(0)), "driver") == rt::critical,
              "config: wheel_base as string -> critical");
    }
    {
        Async_fusionPlugin f;
        json p = good_params();
        p["wheel_base"] = 1; // TOML integer
        f.set_params(p);
        check(f.load_data(drv(msg(0)), "driver") == rt::success, "config: integer wheel_base accepted");
    }
    {
        Async_fusionPlugin f;
        f.set_params(good_params());
        auto i = f.info();
        check(i.count("ERROR") == 0, "config: valid params -> no ERROR");
        check(i["wheel_base [m]"] == "0.88", "config: info() wheel_base [m] = 0.88");
        check(i["wheel_radius [m]"] == "0.088", "config: info() wheel_radius [m] = 0.088");
    }

    // ---- 3. normal sequence --------------------------------------------------
    Async_fusionPlugin f;
    f.set_params(good_params());
    check(f.load_data(imu(msg(0)), "calibrated_imu") == rt::retry, "seq: imu -> retry");
    check(f.load_data(htcm(msg(0)), "htc") == rt::retry, "seq: htc -> retry");
    check(f.load_data(drv(msg(0)), "driver") == rt::success, "seq: first driver load_data -> success");
    check(f.process(out) == rt::retry, "seq: first driver process -> retry (no dt yet)");
    f.load_data(imu(msg(0.002)), "calibrated_imu");
    f.load_data(imu(msg(0.004)), "calibrated_imu");
    f.load_data(htcm(msg(0.005)), "htc");
    check(f.load_data(drv(msg(0.008)), "driver") == rt::success,
          "seq: second driver load_data -> success");
    check(f.process(out) == rt::success, "seq: second driver process -> success");
    check(close_to(out.value("dt", -1.0), 0.008, 1e-9), "seq: dt = 0.008 s");
    check(out.value("n_imu", 99u) == 2, "seq: n_imu = 2");
    check(out.value("n_htc", 99u) == 1, "seq: n_htc = 1");
    check(close_to(out.value("t", -1.0), 28800.008, 1e-6), "seq: t = 28800.008 s");

    // ---- 4. anomalies --------------------------------------------------------
    check(f.load_data(json{{"x", 1}}, "driver") == rt::error,
          "bad: driver without timestamp -> error");
    check(error_has(f, "timestamp"), "bad: error mentions timestamp");
    check(f.load_data(drv(msg(0.016)), "driver") == rt::success, "bad: next valid driver -> success");
    check(f.process(out) == rt::success, "bad: next valid driver process -> success");
    check(close_to(out.value("dt", -1.0), 0.008, 1e-9),
          "bad: dt = 0.008 s (bad message left no trace)");
    check(out.value("n_imu", 99u) == 0, "bad: counters reset after publish");

    check(f.load_data(drv(msg(0.016)), "driver") == rt::success,
          "dup: duplicate driver load_data -> success");
    check(f.process(out) == rt::error, "dup: duplicate driver process -> error");
    check(f.load_data(drv(msg(0.024)), "driver") == rt::success, "dup: following driver -> success");
    check(f.process(out) == rt::success && close_to(out.value("dt", -1.0), 0.008, 1e-9),
          "dup: dt = 0.008 s after the duplicate");

    check(f.load_data(json{{"x", 1}}, "something_else") == rt::retry,
          "unknown topic -> retry, silently");

    {
        Async_fusionPlugin g;
        g.set_params(good_params());
        g.load_data(drv(msg_date("2026-10-08T23:59:59.995+0200")), "driver");
        g.process(out);
        g.load_data(drv(msg_date("2026-10-09T00:00:00.003+0200")), "driver");
        check(g.process(out) == rt::success && close_to(out.value("dt", -1.0), 0.008, 1e-9),
              "midnight: dt = 0.008 s across 00:00");
    }

    // ---- 5. time jumps (kMaxGap) --------------------------------------------
    // f's last published driver is at 08:00:00.024.
    {
        // small out-of-order message: error, reference kept
        check(f.load_data(drv(msg(0.020)), "driver") == rt::success, "order: older driver load_data");
        check(f.process(out) == rt::error && error_has(f, "non-increasing"),
              "order: 4 ms in the past -> error, not a jump");
        check(f.load_data(drv(msg(0.032)), "driver") == rt::success && f.process(out) == rt::success &&
                  close_to(out.value("dt", -1.0), 0.008, 1e-9),
              "order: next dt measured from the kept reference (0.008 s)");
    }
    {
        // bag restarted while the plugin runs: 50 s back in time
        f.load_data(imu(msg(0.036)), "calibrated_imu"); // counted before the jump...
        check(f.load_data(drv(msg_date("2026-10-08T07:59:10.000+0200")), "driver") == rt::success,
              "replay: restarted driver load_data -> success");
        check(f.process(out) == rt::error && error_has(f, "jump"),
              "replay: 50 s back -> error 'time jump'");
        check(f.load_data(drv(msg_date("2026-10-08T07:59:10.008+0200")), "driver") == rt::success &&
                  f.process(out) == rt::success,
              "replay: next driver -> success (re-initialised)");
        check(close_to(out.value("dt", -1.0), 0.008, 1e-9), "replay: dt = 0.008 s");
        check(out.value("n_imu", 99u) == 0, "replay: ...and discarded by the re-init");
    }
    {
        // forward gap: the driver was silent for 5 s
        Async_fusionPlugin g;
        g.set_params(good_params());
        g.load_data(drv(msg(0)), "driver");
        g.process(out);
        g.load_data(drv(msg(5)), "driver");
        check(g.process(out) == rt::error && error_has(g, "jump"), "gap: 5 s forward -> error");
        g.load_data(drv(msg(5.008)), "driver");
        check(g.process(out) == rt::success && close_to(out.value("dt", -1.0), 0.008, 1e-9),
              "gap: next driver -> dt = 0.008 s");
    }
    {
        // midnight wrap that is also a jump (23:00 -> 00:30) must not be published
        Async_fusionPlugin g;
        g.set_params(good_params());
        g.load_data(drv(msg_date("2026-10-08T23:00:00.000+0200")), "driver");
        g.process(out);
        g.load_data(drv(msg_date("2026-10-09T00:30:00.000+0200")), "driver");
        check(g.process(out) == rt::error && error_has(g, "jump"),
              "midnight + 90 min gap -> error 'time jump'");
    }

    // ---- 5b. driver encoders (load_data) -------------------------------------
    {
        Async_fusionPlugin g;
        g.set_params(good_params());
        check(g.load_data(msg(0), "driver") == rt::error && error_has(g, "encoders"),
              "enc: driver without encoders -> error");
        json m = drv(msg(0));
        m["encoders"].erase("right");
        check(g.load_data(m, "driver") == rt::error, "enc: encoders without right -> error");
        m = drv(msg(0));
        m["encoders"]["left"] = "abc";
        check(g.load_data(m, "driver") == rt::error, "enc: encoders.left is a string -> error");
        m = drv(msg(0));
        m["encoders"]["left"] = 76034.7;
        check(g.load_data(m, "driver") == rt::error, "enc: encoders.left not an integer -> error");
        m = drv(msg(0));
        m["encoders"] = 5;
        check(g.load_data(m, "driver") == rt::error, "enc: encoders not an object -> error");
        m = drv(msg(0));
        m.erase("timecode");
        check(g.load_data(m, "driver") == rt::success, "enc: driver without timecode -> success");
    }

    // ---- 5c. pose output (process) -------------------------------------------
    {
        double const k = 2 * kPi * 0.088 / 4096; // [m/tick]
        Async_fusionPlugin g;
        g.set_params(good_params());
        g.load_data(drv(msg(0), 37000, 34000), "driver");
        g.process(out); // first driver: reference
        json in = drv(msg(0.008), 37100, 34100);
        g.load_data(in, "driver");
        check(g.process(out) == rt::success && out.contains("pose") && out.contains("odom"),
              "pose: +100 ticks on both wheels -> success with pose and odom");
        check(close_to(out["pose"].value("x", -1.0), 100 * k, 1e-12) &&
                  close_to(out["pose"].value("y", -1.0), 0, 1e-12) &&
                  close_to(out["pose"].value("yaw", -1.0), 0, 1e-12),
              "pose: x = 100*k, y = yaw = 0");
        check(close_to(out["odom"].value("ds", -1.0), 100 * k, 1e-12) &&
                  close_to(out["odom"].value("d_delta", -1.0), 0, 1e-12),
              "pose: odom.ds = 100*k, odom.d_delta = 0");
        check(out["timestamp"] == in["timestamp"] && out["timecode"] == in["timecode"],
              "pose: timestamp and timecode copied from the driver");

        g.load_data(drv(msg(0.016), 37100 + 2000, 34200), "driver");
        check(g.process(out) == rt::error && error_has(g, "encoder jump"),
              "pose: +2000 ticks in one step -> error 'encoder jump'");
        g.load_data(drv(msg(0.024), 39100, 34200), "driver"); // no motion since the reset
        check(g.process(out) == rt::success && close_to(out["pose"].value("x", -1.0), 0, 1e-12),
              "pose: after the encoder jump the pose restarts from 0");

        g.load_data(drv(msg(5), 39100, 34200), "driver");
        g.process(out); // time jump -> re-initialised
        g.load_data(drv(msg(5.008), 39150, 34250), "driver");
        check(g.process(out) == rt::success &&
                  close_to(out["pose"].value("x", -1.0), 50 * k, 1e-12),
              "pose: after a time jump the pose restarts from 0");
    }

    // ---- 6. AsyncFusion (pure math, no plugin) ------------------------------
    {
        Parameters const prm{0.088, 0.88, 4096};
        double const k = 2 * kPi * prm.wheel_radius / prm.ticks_per_rev; // [m/tick]
        double const circ = 2 * kPi * prm.wheel_radius;                  // [m]
        std::int64_t const L0 = 37000, R0 = 34000; // non-zero reference, as in the bag

        {
            AsyncFusion a(prm);
            a.reset(0, L0, R0);
            a.onDriver(0.008, L0 + 4096, R0 + 4096);
            Pose const &p = a.getPose();
            check(close_to(p.x, circ, 1e-12) && close_to(p.y, 0, 1e-12) &&
                      close_to(p.delta, 0, 1e-12),
                  "fusion: straight, one wheel turn -> x = 2*pi*r, y = delta = 0");
            check(close_to(a.getDS(), circ, 1e-12) && close_to(a.getDDelta(), 0, 1e-12),
                  "fusion: straight -> ds = 2*pi*r, d_delta = 0");
        }
        {
            AsyncFusion a(prm);
            a.reset(0, L0, R0);
            a.onDriver(0.008, L0 - 1024, R0 + 1024);
            Pose const &p = a.getPose();
            double const expected = 2 * 1024 * k / prm.wheel_base; // = pi*r/b
            check(close_to(p.x, 0, 1e-12) && close_to(p.y, 0, 1e-12) &&
                      close_to(p.delta, expected, 1e-12),
                  "fusion: spin in place -> x = y = 0, delta = 2*1024*k/b = " +
                      std::to_string(expected));
            check(close_to(a.getDDelta(), expected, 1e-12) && close_to(a.getDS(), 0, 1e-12),
                  "fusion: spin in place -> d_delta = delta, ds = 0");
            check(p.delta > 0, "fusion: right wheel faster -> delta > 0 (counter-clockwise)");
        }
        {
            AsyncFusion a(prm);
            a.reset(0, L0, R0);
            a.onDriver(0.008, L0 - 4096, R0 - 4096);
            check(close_to(a.getPose().x, -circ, 1e-12) && close_to(a.getPose().y, 0, 1e-12),
                  "fusion: reverse, one wheel turn -> x = -2*pi*r");
        }
        {
            // arc: +10 ticks left, +30 right per step -> circle of radius
            // R = b/2 * (30+10)/(30-10), centred at (0, R) (left turn)
            AsyncFusion a(prm);
            a.reset(0, L0, R0);
            double const R = prm.wheel_base / 2 * (30.0 + 10.0) / (30.0 - 10.0);
            int off_circle = 0;
            double worst = 0;
            for (int i = 1; i <= 100; ++i) {
                a.onDriver(0.008 * i, L0 + 10 * i, R0 + 30 * i);
                double const err =
                    std::fabs(std::hypot(a.getPose().x - 0.0, a.getPose().y - R) - R);
                worst = std::max(worst, err);
                if (err > 1e-4)
                    ++off_circle;
            }
            check(off_circle == 0, "fusion: arc, 100 steps on the circle R = " + std::to_string(R) +
                                       " m (worst error " + std::to_string(worst) + " m)");
            check(close_to(a.getPose().delta, 100 * 20 * k / prm.wheel_base, 1e-12),
                  "fusion: arc, delta = sum of the step rotations");
        }
        {
            AsyncFusion a(prm);
            a.reset(0, L0, R0);
            a.onDriver(0.008, L0 + 500, R0 + 700); // some motion
            a.reset(1.0, 50000, 60000);
            a.onDriver(1.008, 50000, 60000); // zero increment
            Pose const &p = a.getPose();
            check(p.x == 0 && p.y == 0 && p.delta == 0 && a.getDS() == 0 && a.getDDelta() == 0,
                  "fusion: reset -> pose, ds and d_delta back to 0");
        }
    }

    // ---- 7. encoder-gyro attitude (pure math, no plugin) --------------------
    // Times in integer ms (t = ms / 1000), IMU every 20 ms, driver every 8 ms,
    // as in the bag. At an instant with both, the IMU is processed first.
    {
        Parameters const prm{0.088, 0.88, 4096}; // fusion parameters at their defaults
        double const k = 2 * kPi * prm.wheel_radius / prm.ticks_per_rev; // [m/tick]
        std::int64_t const L0 = 37000, R0 = 34000;
        auto ms = [](int i) { return i / 1000.0; };

        {
            // constant rate 0.5 rad/s, robot standing: every driver step sees exactly
            // 0.5 * 8 ms from the gyro, and the pose ignores it (rho = 0)
            AsyncFusion a(prm);
            a.onImu(0, 0.5);
            a.onImu(ms(20), 0.5);
            a.reset(ms(20), L0, R0);
            int bad_g = 0, bad_eg = 0;
            for (int i = 21; i <= 220; ++i) {
                if (i % 20 == 0)
                    a.onImu(ms(i), 0.5);
                if ((i - 20) % 8 == 0) {
                    a.onDriver(ms(i), L0, R0);
                    AttitudeStep const &s = a.getStep();
                    if (!s.gyro_ok || !close_to(s.d_delta_G, 0.5 * 0.008, 1e-12))
                        ++bad_g;
                    if (s.rho != 0 || s.d_delta_EG != 0)
                        ++bad_eg;
                }
            }
            check(bad_g == 0, "gyro: constant 0.5 rad/s -> d_delta_G = 0.004 rad in every 8 ms step");
            check(bad_eg == 0 && a.getPose().delta == 0,
                  "gyro: standing still -> rho = 0, the gyro is ignored, delta stays 0");
        }
        {
            // ramp omega = 2t: the per-step increments hold the last rate (error), but
            // their sum telescopes to the exact integral t1^2 - t0^2 when the last
            // driver coincides with an IMU sample
            AsyncFusion a(prm);
            a.onImu(0, 0);
            a.onImu(ms(20), 2 * ms(20));
            a.reset(ms(20), L0, R0);
            double sum = 0;
            for (int i = 21; i <= 220; ++i) {
                if (i % 20 == 0)
                    a.onImu(ms(i), 2 * ms(i));
                if ((i - 20) % 8 == 0) {
                    a.onDriver(ms(i), L0, R0);
                    sum += a.getStep().d_delta_G;
                }
            }
            double const exact = ms(220) * ms(220) - ms(20) * ms(20);
            check(close_to(sum, exact, 1e-12),
                  "gyro: ramp 2t, sum of the steps = exact integral " + std::to_string(exact));
        }
        {
            // driver older than the last IMU sample: trapezoid on the interpolated rate
            AsyncFusion a(prm);
            a.onImu(0, 0);
            a.reset(0, L0, R0);
            a.onImu(ms(20), 1.0);
            a.onDriver(ms(10), L0, R0);
            check(a.getStep().gyro_ok && close_to(a.getStep().d_delta_G, 0.0025, 1e-12),
                  "gyro: driver between two samples -> interpolated, 0.0025 rad");
        }
        {
            // bias: omega = b_G -> no rotation
            Parameters p = prm;
            p.gyro_bias = 0.5;
            AsyncFusion a(p);
            a.onImu(0, 0.5);
            a.reset(0, L0, R0);
            a.onImu(ms(20), 0.5);
            a.onDriver(ms(16), L0, R0);
            check(close_to(a.getStep().d_delta_G, 0, 1e-12), "gyro: omega = bias -> d_delta_G = 0");
        }
        {
            // the weights, with the gyro saying 1 rad/s and the encoders something else
            auto step = [&](std::int64_t dl, std::int64_t dr) {
                AsyncFusion a(prm);
                a.onImu(0, 1.0);
                a.reset(0, L0, R0);
                a.onImu(ms(20), 1.0);
                a.onDriver(ms(8), L0 + dl, R0 + dr);
                return a.getStep();
            };
            auto consistent = [](AttitudeStep const &s) {
                return close_to(s.w_gyro, s.xi * s.xi / (1 + s.xi * s.xi), 1e-12) &&
                       close_to(s.d_delta_EG,
                                (1 - s.w_gyro) * s.d_delta_E + s.w_gyro * s.d_delta_G, 1e-15);
            };
            AttitudeStep const spin = step(-10, +10); // turning on the spot at 0.17 m/s
            check(spin.gyro_ok && close_to(spin.d_delta_G, 0.008, 1e-12) && spin.mu > 0.999 &&
                      spin.rho > 0.99 && spin.w_gyro > 0.93 && consistent(spin),
                  "weights: spin on the spot -> mu ~ 1, xi ~ 4, gyro weight " +
                      std::to_string(spin.w_gyro));
            check(close_to(spin.d_delta_E, 20 * k / prm.wheel_base, 1e-15),
                  "weights: spin -> d_delta_E from the encoders unchanged");
            AttitudeStep const straight = step(+10, +10);
            check(straight.mu < 1e-6 && straight.w_gyro > 0.05 && straight.w_gyro < 0.06 &&
                      consistent(straight),
                  "weights: straight -> mu = 0, xi ~ 0.25, gyro weight " +
                      std::to_string(straight.w_gyro));
            AttitudeStep const rest = step(0, 0);
            check(rest.rho == 0 && rest.xi == 0 && rest.w_gyro == 0 && rest.d_delta_EG == 0,
                  "weights: standing -> rho = xi = 0, encoders only (no gyro drift)");
            AttitudeStep const slow = step(+1, +2); // 1-2 ticks: mu is noisy, rho small
            check(slow.rho > 0.3 && slow.rho < 0.5 && slow.w_gyro < spin.w_gyro && consistent(slow),
                  "weights: 1-2 ticks per step -> rho " + std::to_string(slow.rho) +
                      " (2.5 cm/s) damps the noisy mu");
        }
        {
            // gyro lost: no sample, or older than gyro_max_age -> encoders only
            AsyncFusion a(prm);
            a.reset(0, L0, R0);
            a.onDriver(ms(8), L0 - 10, R0 + 10);
            check(!a.getStep().gyro_ok && a.getStep().d_delta_EG == a.getStep().d_delta_E,
                  "gyro lost: no IMU at all -> d_delta_EG = d_delta_E");
            AsyncFusion b(prm);
            b.onImu(0, 1.0);
            b.reset(0, L0, R0);
            b.onDriver(ms(200), L0 - 10, R0 + 10);
            check(!b.getStep().gyro_ok && b.getStep().d_delta_EG == b.getStep().d_delta_E,
                  "gyro lost: last sample 200 ms old -> encoders only");
        }
        {
            // IMU timestamps: duplicate / out of order rejected, a jump restarts the integral
            AsyncFusion a(prm);
            check(a.onImu(ms(20), 1.0), "imu time: first sample accepted");
            check(!a.onImu(ms(20), 1.0), "imu time: duplicate rejected");
            check(!a.onImu(ms(10), 1.0), "imu time: 10 ms in the past rejected");
            a.reset(ms(20), L0, R0);
            check(a.onImu(-50.0, 1.0), "imu time: 50 s back (bag restarted) -> accepted, restart");
            a.onDriver(ms(28), L0, R0); // driver still in the old time: gyro sample too far
            check(!a.getStep().gyro_ok, "imu time: after the restart, no gyro reference");
            AsyncFusion b(prm);
            b.onImu(0, 1.0);
            b.reset(0, L0, R0);
            b.onImu(ms(500), 1.0); // 0.5 s of silence -> restart
            b.onDriver(ms(504), L0, R0);
            check(!b.getStep().gyro_ok, "imu time: after a 0.5 s gap, one step without gyro...");
            b.onImu(ms(520), 1.0);
            b.onDriver(ms(512), L0, R0);
            check(b.getStep().gyro_ok && close_to(b.getStep().d_delta_G, 0.008, 1e-12),
                  "imu time: ...then the gyro is back");
        }
    }

    // ---- 8. calibrated_imu in the plugin ------------------------------------
    {
        Async_fusionPlugin g;
        g.set_params(good_params());
        check(g.load_data(msg(0), "calibrated_imu") == rt::error && error_has(g, "gyro"),
              "imu msg: without gyro -> error");
        json m = imu(msg(0));
        m["gyro"] = "fast";
        check(g.load_data(m, "calibrated_imu") == rt::error, "imu msg: gyro is a string -> error");
        check(g.load_data(imu(msg(0), 1.0), "calibrated_imu") == rt::retry, "imu msg: valid -> retry");
        check(g.load_data(imu(msg(0), 1.0), "calibrated_imu") == rt::error,
              "imu msg: duplicate timestamp -> error");

        g.load_data(drv(msg(0.008)), "driver");
        g.process(out);                                         // reference
        g.load_data(imu(msg(0.020), 1.0), "calibrated_imu");
        g.load_data(drv(msg(0.016), 37000 - 10, 34000 + 10), "driver"); // spinning
        check(g.process(out) == rt::success && out.contains("attitude") &&
                  out["attitude"].value("gyro_ok", false),
              "imu msg: driver output has attitude with gyro_ok = true");
        check(close_to(out["attitude"].value("d_delta_G", -1.0), 0.008, 1e-9) && // t ~ 28800 s: double resolution ~4e-12 s
                  close_to(out["pose"].value("yaw", -1.0),
                           out["attitude"].value("d_delta_EG", -2.0), 1e-15),
              "imu msg: d_delta_G = 1 rad/s * 8 ms, yaw = d_delta_EG");
    }
    {
        Async_fusionPlugin g;
        json p = good_params();
        p["xi_turn"] = -1;
        g.set_params(p);
        check(g.load_data(drv(msg(0)), "driver") == rt::critical && error_has(g, "xi_turn"),
              "config: xi_turn < 0 -> critical");
        p = good_params();
        p["imu"]["bias"] = 0.0004;
        g.set_params(p);
        check(g.info()["imu.bias [rad/s]"] == "0.0004" && g.info()["imu.sigma_gyro [rad/s]"] == "0.01",
              "config: imu.bias override kept next to imu.sigma_gyro (merge_patch)");
    }

    // ---- 9. HTC: yaw from R and unwrap (pure math) ---------------------------
    {
        double const deg = kPi / 180;
        double yaw = 0;
        check(yaw_from_rotation(std::cos(30 * deg), std::sin(30 * deg), yaw) &&
                  close_to(yaw, 30 * deg, 1e-15),
              "htc yaw: R = Rz(30 deg) -> 30 deg");
        // R = Rz(30) Ry(20): R00 = cos30 cos20, R10 = sin30 cos20 -> still 30 deg
        check(yaw_from_rotation(std::cos(30 * deg) * std::cos(20 * deg),
                                std::sin(30 * deg) * std::cos(20 * deg), yaw) &&
                  close_to(yaw, 30 * deg, 1e-15),
              "htc yaw: tracker pitched 20 deg -> yaw still 30 deg");
        yaw = 1.0;
        check(!yaw_from_rotation(0.1, 0.2, yaw) && yaw == 1.0,
              "htc yaw: x axis almost vertical -> rejected, yaw untouched");
        check(!yaw_from_rotation(std::nan(""), 0.5, yaw), "htc yaw: NaN -> rejected");

        Parameters const prm{0.088, 0.88, 4096};
        AsyncFusion a(prm);
        check(!a.hasHtc(), "htc unwrap: no sample yet");
        a.onHtc(0.0, 1, 2, 170 * deg);
        a.onHtc(0.1, 1, 2, -170 * deg); // +20 deg across +pi
        check(close_to(a.getHtc().yaw, 190 * deg, 1e-12), "htc unwrap: 170 -> -170 deg = 190 deg");
        a.onHtc(0.2, 1, 2, -150 * deg);
        check(close_to(a.getHtc().yaw, 210 * deg, 1e-12), "htc unwrap: -150 deg = 210 deg");
        for (int i = 3; i <= 40; ++i) // 38 more turns of +20 deg: 3 full turns more
            a.onHtc(0.1 * i, 1, 2, wrap_pi((170 + 20 * i) * deg));
        check(close_to(a.getHtc().yaw, (170 + 20 * 40) * deg, 1e-9),
              "htc unwrap: 2.7 turns counter-clockwise -> " + std::to_string(970) + " deg");
        for (int i = 41; i <= 120; ++i) // back clockwise, -20 deg per sample
            a.onHtc(0.1 * i, 1, 2, wrap_pi((170 + 20 * 40 - 20 * (i - 40)) * deg));
        check(close_to(a.getHtc().yaw, (170 - 20 * 40) * deg, 1e-9),
              "htc unwrap: back clockwise past -pi -> -630 deg");
        check(a.getHtc().x == 1 && a.getHtc().y == 2 && close_to(a.getHtc().t, 12.0, 1e-12),
              "htc: position and time of the last sample");

        check(!a.onHtc(12.0, 0, 0, 0) && !a.onHtc(11.9, 0, 0, 0) && a.getHtc().x == 1,
              "htc time: duplicate and 0.1 s in the past rejected");
        check(a.onHtc(-50, 5, 6, 0.1), "htc time: 50 s back (bag restarted) -> accepted");
        check(a.getHtc().x == 5 && a.getHtc().t == -50, "htc time: ...and it is the new sample");

        a.reset(0, 37000, 34000);
        check(a.hasHtc() && a.getHtc().x == 5, "htc: reset() of the pose keeps the HTC sample");
    }

    // ---- 10. htc messages in the plugin -------------------------------------
    {
        double const deg = kPi / 180;
        Async_fusionPlugin g;
        g.set_params(good_params());
        g.load_data(drv(msg(0)), "driver");
        g.process(out); // reference
        g.load_data(drv(msg(0.008)), "driver");
        check(g.process(out) == rt::success && !out.contains("htc"),
              "htc msg: no HTC yet -> no 'htc' in the output");

        check(g.load_data(msg(0.010), "htc") == rt::error && error_has(g, "Htracker"),
              "htc msg: without Htracker -> error");
        json m = htcm(msg(0.010));
        m["Htracker"]["pose"]["R"] = {{1, 0}, {0, 1}};
        check(g.load_data(m, "htc") == rt::error, "htc msg: R is 2x2 -> error");
        m = htcm(msg(0.010));
        m["Htracker"]["pose"]["R"][1][0] = "0.5";
        check(g.load_data(m, "htc") == rt::error, "htc msg: R entry is a string -> error");
        m = htcm(msg(0.010));
        m["Htracker"]["pose"].erase("position");
        check(g.load_data(m, "htc") == rt::error, "htc msg: no position -> error");
        check(g.load_data(htcm(msg(0.010), 0, 0, 0, 80 * deg), "htc") == rt::error &&
                  error_has(g, "vertical"),
              "htc msg: tracker pitched 80 deg -> error, yaw undefined");

        check(g.load_data(htcm(msg(0.010), -1.28, 0.78, 179 * deg, 10 * deg), "htc") == rt::retry,
              "htc msg: valid (pitched 10 deg) -> retry");
        check(g.load_data(htcm(msg(0.010), -1.28, 0.78, 179 * deg), "htc") == rt::error,
              "htc msg: duplicate timestamp -> error");
        g.load_data(htcm(msg(0.110), -1.27, 0.79, -179 * deg), "htc");
        g.load_data(drv(msg(0.120)), "driver");
        check(g.process(out) == rt::success && out.contains("htc") &&
                  out["n_htc"].get<unsigned>() == 2,
              "htc msg: driver output has 'htc', n_htc = 2 valid samples");
        check(close_to(out["htc"].value("x", 0.0), -1.27, 1e-12) &&
                  close_to(out["htc"].value("y", 0.0), 0.79, 1e-12) &&
                  close_to(out["htc"].value("yaw", 0.0), 181 * deg, 1e-12),
              "htc msg: x, y of the last sample, yaw unwrapped to 181 deg (not attitude[2])");
        check(close_to(out["htc"].value("age", -1.0), 0.010, 1e-9),
              "htc msg: age = driver time - htc time = 0.010 s");
    }

    // ---- result --------------------------------------------------------------
    cout << (failures ? "TESTS FAILED: " + to_string(failures) : string("ALL TESTS PASSED"))
         << endl;
    return failures ? 1 : 0;
}
