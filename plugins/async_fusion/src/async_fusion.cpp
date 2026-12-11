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
#include <cmath>
#include <cstdio>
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

static constexpr double kMaxGap = 1.0; // [s];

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
                ++_n_htc;
                return return_type::retry; // only the driver should call the process()
            }
            if (topic == "calibrated_imu") {
                ++_n_imu;
                return return_type::retry; // only the driver should call the process()
            }
            _t_in = *t; // driver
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
                _t_prev = _t_in;
                _n_imu = 0;
                _n_htc = 0;
                return return_type::retry;
            }
            double dt = _t_in - *_t_prev;
            if (dt < -43200) {
                dt += 86400;
            }
            if (dt < -kMaxGap || dt > kMaxGap) {
                _error = "time jump of " + to_string(dt) + " s: re-initialised";
                _t_prev = _t_in;
                _n_imu = 0;
                _n_htc = 0;
                return return_type::error;
            }
            if (-kMaxGap <= dt && dt <= 0) {
                _error = "non-increasing driver timestamp (dt = " + to_string(dt) + " )";
                return return_type::error;
            }

            out["t"] = _t_in;      // [s] since midnight, of this driver message
            out["dt"] = dt;        // [s] since the previous driver message
            out["n_imu"] = _n_imu; // IMU messages received since the previous driver
            out["n_htc"] = _n_htc; // HTC messages since the previous driver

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

            // provide sensible defaults for the parameters by setting e.g.
            //_params["some_field"] = "default_value";
            // more here...

            // then merge the defaults with the actually provided parameters
            // params needs to be cast to json
            _params.merge_patch(params);

            // Check mandatory parameters
            std::string bad;
            auto add = [&bad](char const *k) { bad += bad.empty() ? k : std::string(", ") + k; };

            auto r = positive(_params, "wheel_radius");
            if (!r)
                add("wheel_radius");

            auto w = positive(_params, "wheel_base");
            if (!w)
                add("wheel_base");

            std::optional<double> s;
            auto it = _params.find("imu");
            if (it != _params.end() && it->is_object())
                s = positive(*it, "sigma_gyro");
            if (!s)
                add("imu.sigma_gyro");

            if (bad.empty()) {
                _wheel_radius = *r;
                _wheel_base = *w;
                _sigma_gyro = *s;
                _configured = true;
                _config_error.clear();
            } else {
                _configured = false;
                _config_error = "async_fusion: missing or not > 0: " + bad;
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
            {"wheel_radius [m]", fmt(_wheel_radius)},
            {"wheel_base [m]", fmt(_wheel_base)},
            {"imu.sigma_gyro [rad/s]", fmt(_sigma_gyro)},
            {"time base", "timestamp.$date (s since midnight)"},
        };
    }

private:
    // Define the fields that are used to store internal resources

    // configuration (set_params)
    bool _configured = false;
    std::string _config_error;
    double _wheel_radius = 0;      // [m]
    double _wheel_base = 0;        // [m]
    double _sigma_gyro = 0;        // [rad/s]
    std::optional<double> _t_prev; // previous driver time [s]
    double _t_in = 0;              // current driver time [s]
    unsigned _n_imu = 0, _n_htc = 0;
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
        check(f.load_data(msg(0), "driver") == rt::critical,
              "config: missing wheel_base -> critical");
        check(error_has(f, "wheel_base"), "config: error names wheel_base");
        check(f.info().count("ERROR") == 1, "config: info() shows ERROR");
    }
    {
        Async_fusionPlugin f;
        json p = good_params();
        (void)p["imu"].erase("sigma_gyro");
        f.set_params(p);
        check(f.load_data(msg(0), "driver") == rt::critical,
              "config: imu without sigma_gyro -> critical");
        check(error_has(f, "imu.sigma_gyro"), "config: error names imu.sigma_gyro");
    }
    {
        Async_fusionPlugin f;
        json p = good_params();
        p["wheel_radius"] = -1;
        f.set_params(p);
        check(f.load_data(msg(0), "driver") == rt::critical,
              "config: wheel_radius = -1 -> critical");
    }
    {
        Async_fusionPlugin f;
        json p = good_params();
        p["wheel_base"] = "0.88";
        f.set_params(p);
        check(f.load_data(msg(0), "driver") == rt::critical,
              "config: wheel_base as string -> critical");
    }
    {
        Async_fusionPlugin f;
        json p = good_params();
        p["wheel_base"] = 1; // TOML integer
        f.set_params(p);
        check(f.load_data(msg(0), "driver") == rt::success, "config: integer wheel_base accepted");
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
    check(f.load_data(msg(0), "calibrated_imu") == rt::retry, "seq: imu -> retry");
    check(f.load_data(msg(0), "htc") == rt::retry, "seq: htc -> retry");
    check(f.load_data(msg(0), "driver") == rt::success, "seq: first driver load_data -> success");
    check(f.process(out) == rt::retry, "seq: first driver process -> retry (no dt yet)");
    f.load_data(msg(0.002), "calibrated_imu");
    f.load_data(msg(0.004), "calibrated_imu");
    f.load_data(msg(0.005), "htc");
    check(f.load_data(msg(0.008), "driver") == rt::success,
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
    check(f.load_data(msg(0.016), "driver") == rt::success, "bad: next valid driver -> success");
    check(f.process(out) == rt::success, "bad: next valid driver process -> success");
    check(close_to(out.value("dt", -1.0), 0.008, 1e-9),
          "bad: dt = 0.008 s (bad message left no trace)");
    check(out.value("n_imu", 99u) == 0, "bad: counters reset after publish");

    check(f.load_data(msg(0.016), "driver") == rt::success,
          "dup: duplicate driver load_data -> success");
    check(f.process(out) == rt::error, "dup: duplicate driver process -> error");
    check(f.load_data(msg(0.024), "driver") == rt::success, "dup: following driver -> success");
    check(f.process(out) == rt::success && close_to(out.value("dt", -1.0), 0.008, 1e-9),
          "dup: dt = 0.008 s after the duplicate");

    check(f.load_data(json{{"x", 1}}, "something_else") == rt::retry,
          "unknown topic -> retry, silently");

    {
        Async_fusionPlugin g;
        g.set_params(good_params());
        g.load_data(msg_date("2026-10-08T23:59:59.995+0200"), "driver");
        g.process(out);
        g.load_data(msg_date("2026-10-09T00:00:00.003+0200"), "driver");
        check(g.process(out) == rt::success && close_to(out.value("dt", -1.0), 0.008, 1e-9),
              "midnight: dt = 0.008 s across 00:00");
    }

    // ---- 5. time jumps (kMaxGap) --------------------------------------------
    // f's last published driver is at 08:00:00.024.
    {
        // small out-of-order message: error, reference kept
        check(f.load_data(msg(0.020), "driver") == rt::success, "order: older driver load_data");
        check(f.process(out) == rt::error && error_has(f, "non-increasing"),
              "order: 4 ms in the past -> error, not a jump");
        check(f.load_data(msg(0.032), "driver") == rt::success && f.process(out) == rt::success &&
                  close_to(out.value("dt", -1.0), 0.008, 1e-9),
              "order: next dt measured from the kept reference (0.008 s)");
    }
    {
        // bag restarted while the plugin runs: 50 s back in time
        f.load_data(msg(0.036), "calibrated_imu"); // counted before the jump...
        check(f.load_data(msg_date("2026-10-08T07:59:10.000+0200"), "driver") == rt::success,
              "replay: restarted driver load_data -> success");
        check(f.process(out) == rt::error && error_has(f, "jump"),
              "replay: 50 s back -> error 'time jump'");
        check(f.load_data(msg_date("2026-10-08T07:59:10.008+0200"), "driver") == rt::success &&
                  f.process(out) == rt::success,
              "replay: next driver -> success (re-initialised)");
        check(close_to(out.value("dt", -1.0), 0.008, 1e-9), "replay: dt = 0.008 s");
        check(out.value("n_imu", 99u) == 0, "replay: ...and discarded by the re-init");
    }
    {
        // forward gap: the driver was silent for 5 s
        Async_fusionPlugin g;
        g.set_params(good_params());
        g.load_data(msg(0), "driver");
        g.process(out);
        g.load_data(msg(5), "driver");
        check(g.process(out) == rt::error && error_has(g, "jump"), "gap: 5 s forward -> error");
        g.load_data(msg(5.008), "driver");
        check(g.process(out) == rt::success && close_to(out.value("dt", -1.0), 0.008, 1e-9),
              "gap: next driver -> dt = 0.008 s");
    }
    {
        // midnight wrap that is also a jump (23:00 -> 00:30) must not be published
        Async_fusionPlugin g;
        g.set_params(good_params());
        g.load_data(msg_date("2026-10-08T23:00:00.000+0200"), "driver");
        g.process(out);
        g.load_data(msg_date("2026-10-09T00:30:00.000+0200"), "driver");
        check(g.process(out) == rt::error && error_has(g, "jump"),
              "midnight + 90 min gap -> error 'time jump'");
    }

    // ---- result --------------------------------------------------------------
    cout << (failures ? "TESTS FAILED: " + to_string(failures) : string("ALL TESTS PASSED"))
         << endl;
    return failures ? 1 : 0;
}
