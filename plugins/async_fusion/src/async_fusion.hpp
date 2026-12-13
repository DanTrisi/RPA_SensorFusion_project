#pragma once

// Pose estimation of the walker, without MADS and without JSON: the plugin
// (async_fusion.cpp) parses the messages and calls onImu / onDriver.
//
// Step 3: attitude from encoders + gyro (slides 20-26), position from the
// encoders with the fused attitude.
// Step 4: HTC samples parsed, yaw from R, unwrapped and stored.
// Step 6: robustness of the HTC branch: the chain is buffered so the innovation
// is taken at the HTC sample time, an outlier gate, a timeout (the correction
// coasts on its drift-rate state) and an initialisation on consistent samples.
// Step 5: complementary filter in "chain + correction" form (slides 27-35):
//   estimate = chain + c,   c = H_LP{ HTC - chain }
// for delta, x and y. The chain is the encoder-gyro dead reckoning; H_LP is the
// low-pass branch of a 3rd-order Butterworth pair, H_LP = 1 - H_HP, written in
// state variables and integrated with the real dt (see LowPass3).

#include <cmath>
#include <cstdint>
#include <deque>

static constexpr double kPi = 3.14159265358979323846;

struct Parameters {
    double wheel_radius = 0.0;  // [m]
    double wheel_base = 0.0;    // [m]
    double ticks_per_rev = 0.0; // [ticks/rev]
    // encoder-gyro fusion (slide 22-26)
    double gyro_bias = 0.0;     // b_G [rad/s], subtracted from every gyro sample
    double gyro_max_age = 0.1;  // [s] a gyro sample farther than this from the driver
                                //     instant is lost: that step uses the encoders only
    double xi_straight = 0.25;  // xi_R on a straight path (mu = 0): encoders better
    double xi_turn = 4.0;       // xi_R turning on the spot (mu = 1): gyro better
    double rho_speed_ref = 0.05; // [m/s] mean wheel speed at which rho = tanh(1) = 0.76
    // HTC
    double htc_timeout = 0.25; // [s] no accepted HTC sample for this long (2 missed samples
                               //     at 10 Hz): coast. Also: a sample farther back than this
                               //     is a time jump, not a duplicate
    // complementary filter cutoffs (slides 31, 34): below fc the HTC wins, above it
    // the encoder-gyro chain wins
    double fc_delta = 0.2; // [Hz] attitude (tuned on test_3, step 7)
    double fc_p = 0.2;     // [Hz] position (x and y)
    // HTC outlier gate (step 6). A sample is accepted when its innovation d = HTC - chain
    // differs from the last accepted one by less than
    //   yaw: gate_yaw + 3 * sigma_gyro * T      position: gate_pos + gate_pos_rate * T
    // T = time since the last accepted sample: the allowed chain drift grows with it.
    double sigma_gyro = 0.01;    // [rad/s] gyro uncertainty (the assignment's imu.sigma_gyro)
    double gate_yaw = 0.15;      // [rad]
    double gate_pos = 0.15;      // [m]
    double gate_pos_rate = 0.05; // [m/s]
    double gate_resync = 2.0;    // [s] rejected for this long -> the next sample is accepted
    int init_samples = 3;        // consecutive consistent samples before the first correction
    int coast_order = 0;         // HTC lost: 0 hold c, 1 extrapolate with z2, 2 with z2 and z3.
                                 // 0 by default: on test_3 z2 learns the slow HTC wander, and
                                 // extrapolating it for 5 s is 4x worse than holding c
};

// Low-pass branch of the 3rd-order Butterworth complementary pair, in state variables.
//
// High-pass: H_HP = s^3 / A,  A = s^3 + 2wc s^2 + 2wc^2 s + wc^3  (butter(3, wc, 'high'))
// Low-pass:  H_LP = 1 - H_HP = (2wc s^2 + 2wc^2 s + wc^3) / A
// H_LP is the closed loop of a triple integrator driven by the error e = d - c:
//   dc/dt  = k1 e + z2
//   dz2/dt = k2 e + z3          k1 = 2wc, k2 = 2wc^2, k3 = wc^3
//   dz3/dt = k3 e
// (c = (k1 s^2 + k2 s + k3)/s^3 * e  ->  c/d = H_LP). Written this way the filter
// has no fixed Tc: each driver step integrates it over its own dt, with d held
// constant (the last innovation). RK4, with sub-steps so that wc*h <= 0.05.
// Three integrators: a constant, a ramp and a parabola in d are followed with zero
// steady-state error, i.e. the chain drift is rejected up to 1/s^3.
struct LowPass3 {
    double c = 0, z2 = 0, z3 = 0;

    // HTC lost: e = d - c = 0, the integrators keep their state and c extrapolates the
    // drift the filter has learnt (exact solution of the equations with e = 0)
    void coast(double dt, int order = 2) {
        if (!(dt > 0) || order <= 0)
            return;
        if (order == 1) {
            c += z2 * dt;
            return;
        }
        c += z2 * dt + z3 * dt * dt / 2;
        z2 += z3 * dt;
    }

    void init(double d) {
        c = d;
        z2 = z3 = 0;
    }

    void step(double d, double dt, double wc) {
        if (!(dt > 0) || !(wc > 0))
            return;
        double const k1 = 2 * wc, k2 = 2 * wc * wc, k3 = wc * wc * wc;
        int const n = static_cast<int>(std::ceil(wc * dt / 0.05));
        double const h = dt / (n > 0 ? n : 1);
        auto f = [&](double c_, double z2_, double z3_, double out[3]) {
            double const e = d - c_;
            out[0] = k1 * e + z2_;
            out[1] = k2 * e + z3_;
            out[2] = k3 * e;
        };
        for (int i = 0; i < (n > 0 ? n : 1); ++i) {
            double a[3], b[3], g[3], q[3];
            f(c, z2, z3, a);
            f(c + h / 2 * a[0], z2 + h / 2 * a[1], z3 + h / 2 * a[2], b);
            f(c + h / 2 * b[0], z2 + h / 2 * b[1], z3 + h / 2 * b[2], g);
            f(c + h * g[0], z2 + h * g[1], z3 + h * g[2], q);
            c += h / 6 * (a[0] + 2 * b[0] + 2 * g[0] + q[0]);
            z2 += h / 6 * (a[1] + 2 * b[1] + 2 * g[1] + q[1]);
            z3 += h / 6 * (a[2] + 2 * b[2] + 2 * g[2] + q[2]);
        }
    }
};

struct Pose {
    double x = 0;     // [m]
    double y = 0;     // [m]
    double delta = 0; // [rad] heading, counter-clockwise positive, NOT wrapped
};

// angle wrapped to (-pi, pi]
inline double wrap_pi(double a) {
    return std::atan2(std::sin(a), std::cos(a));
}

// Yaw [rad] of a rotation matrix: heading of its x axis projected on the floor,
// atan2(R10, R00). It is the exact yaw of any R = Rz(yaw) Ry(pitch) Rx(roll), so a
// tilted tracker does not bias it. Returns false (yaw untouched) when the x axis is
// almost vertical (|projection| < 0.5, tilt > 60 deg): the heading is undefined.
inline bool yaw_from_rotation(double r00, double r10, double &yaw) {
    if (!std::isfinite(r00) || !std::isfinite(r10) || std::hypot(r00, r10) < 0.5)
        return false;
    yaw = std::atan2(r10, r00);
    return true;
}

// What happened to the HTC samples: for the output and for debugging.
struct HtcStatus {
    bool stale = false;      // no accepted sample for more than htc_timeout: coasting
    double age = 0;          // [s] driver time - time of the last accepted sample
    bool last_accepted = false;
    unsigned accepted = 0;   // totals since the last reset
    unsigned rejected = 0;   // by the gate (or older than the chain buffer)
    unsigned resyncs = 0;    // accepted although outside the gate, after gate_resync
};

// Last received HTC sample (Htracker = wheel midpoint, arena frame).
struct HtcSample {
    double t = 0;   // [s] since midnight
    double x = 0;   // [m]
    double y = 0;   // [m]
    double yaw = 0; // [rad] UNWRAPPED: continuous across +-pi
};

// What one driver step did to the attitude: for the output and for debugging.
struct AttitudeStep {
    double d_delta_E = 0;  // encoder increment [rad]
    double d_delta_G = 0;  // gyro increment, bias removed [rad] (0 if !gyro_ok)
    double d_delta_EG = 0; // fused increment [rad]
    double mu = 0;         // maneuver index: 0 straight, 1 turning on the spot
    double rho = 0;        // motion index: 0 standing, -> 1 moving
    double xi = 0;         // xi_R = sigma_E / sigma_G
    double w_gyro = 0;     // weight of the gyro = xi^2 / (1 + xi^2)
    bool gyro_ok = false;  // a valid gyro increment was available for this step
};

class AsyncFusion {
public:
    AsyncFusion() = default;
    explicit AsyncFusion(const Parameters &param) : _param(param) {
        _meters_per_tick = (2 * kPi * _param.wheel_radius) / _param.ticks_per_rev;
    }

    // Chain and estimate back to 0, correction off until the next HTC sample; the
    // given time and encoder counts become the reference.
    // The gyro integral is kept (it is not tied to the pose), only re-referenced. The
    // last HTC sample is kept too, but it is not used again: it belongs to the time
    // before the reset (a bag restart, a counter reset).
    void reset(const double time, const std::int64_t l_counter, const std::int64_t r_counter) {
        _chain = Pose{};
        _est = Pose{};
        _corr_on = false;
        _htc_new = false;
        _lp_delta = _lp_x = _lp_y = LowPass3{};
        _inn = Pose{};
        _buf.clear();
        _buf.push_back({time, 0, 0, 0}); // the chain starts here
        _cand_n = 0;
        _have_acc = false;
        _hs = HtcStatus{};
        _last_l_counter = l_counter;
        _last_r_counter = r_counter;
        _t = time;
        _d_s = 0.0;
        _d_delta = 0.0;
        _step = AttitudeStep{};
        take_gyro_reference(time);
    }

    // Gyro sample omega [rad/s] taken at time t [s].
    // The gyro is integrated like an encoder: _g_angle is the trapezoidal integral
    // of omega over the IMU sample times (a cumulative "gyro counter"). The value
    // at the driver instant is interpolated from it (gyro_angle_at), so the IMU and
    // driver clocks never need to be aligned.
    // Returns false if the sample is rejected (duplicate or slightly out of order).
    bool onImu(const double t, const double omega) {
        if (!_have_g) {
            restart_gyro(t, omega);
            return true;
        }
        double const h = t - _g_t;
        if (h > _param.gyro_max_age || h < -_param.gyro_max_age) {
            // silence longer than gyro_max_age, or a time jump (bag restarted,
            // midnight): the trapezoid over that interval would be meaningless.
            restart_gyro(t, omega);
            return true;
        }
        if (h <= 0)
            return false; // duplicate or out of order: keep the previous sample
        _gp_t = _g_t;
        _gp_omega = _g_omega;
        _gp_angle = _g_angle;
        _have_gp = true;
        _g_angle += h * (_g_omega + omega) / 2; // trapezoid
        _g_t = t;
        _g_omega = omega;
        return true;
    }

    // HTC sample at time t [s]: Htracker position [m] and yaw [rad] in (-pi, pi].
    // The yaw is unwrapped: each sample adds the wrapped difference from the previous
    // raw yaw, so it stays continuous across +-pi (the walker turns < pi between two
    // samples: 0.1 s apart, |omega| < 1 rad/s on the bag).
    // The next driver step turns it into the innovation of the correction filter.
    // Returns false if the sample is rejected (duplicate or slightly out of order).
    bool onHtc(const double t, const double x, const double y, const double yaw) {
        if (_have_htc) {
            double const h = t - _htc.t;
            if (h <= 0 && h >= -_param.htc_timeout)
                return false; // duplicate or out of order
            _htc.yaw += wrap_pi(yaw - _htc_raw_yaw);
        } else {
            _htc.yaw = yaw;
            _have_htc = true;
        }
        _htc_raw_yaw = yaw;
        _htc.t = t;
        _htc.x = x;
        _htc.y = y;
        _htc_new = true;
        return true;
    }

    bool hasHtc() const {
        return _have_htc;
    }
    const HtcSample &getHtc() const {
        return _htc;
    }

    // Driver step at time t [s] with cumulative encoder counts.
    void onDriver(const double time, const std::int64_t l_counter, const std::int64_t r_counter) {
        double const dt = time - _t; // [s] the plugin guarantees 0 < dt <= max gap

        // 1. encoder increments (slide 20)
        double const s_l = static_cast<double>(l_counter - _last_l_counter) * _meters_per_tick;
        double const s_r = static_cast<double>(r_counter - _last_r_counter) * _meters_per_tick;
        _d_s = (s_r + s_l) / 2;
        _d_delta = (s_r - s_l) / _param.wheel_base;

        AttitudeStep st;
        st.d_delta_E = _d_delta;

        // 2. gyro increment over (previous driver, this driver] (slide 21):
        //    integral of (omega - b_G) between the two driver instants
        double g_now = 0;
        bool const gyro_now = gyro_angle_at(time, g_now);
        if (gyro_now && _g_ref_ok) {
            st.gyro_ok = true;
            st.d_delta_G = (g_now - _g_ref) - _param.gyro_bias * (time - _g_ref_t);
        }

        // 3. continuous maneuver index (slide 22), smooth functions (slide 26 note)
        double const sum = std::fabs(s_r) + std::fabs(s_l);
        st.mu = std::fabs(s_r - s_l) / (sum + kEps);
        double const v = dt > 0 ? sum / (2 * dt) : 0; // mean wheel speed [m/s]
        st.rho = std::tanh(v / _param.rho_speed_ref);
        st.xi = st.rho * (_param.xi_straight + (_param.xi_turn - _param.xi_straight) * st.mu);

        // 4. encoder-gyro attitude fusion (slide 26); encoders only without gyro
        if (st.gyro_ok) {
            double const xi2 = st.xi * st.xi;
            st.w_gyro = xi2 / (1 + xi2);
            st.d_delta_EG = (1 - st.w_gyro) * st.d_delta_E + st.w_gyro * st.d_delta_G;
        } else {
            st.d_delta_EG = st.d_delta_E;
        }

        // 5. chain: attitude delta^EG, position integrated with the mean CORRECTED
        //    heading delta^EG + c_delta, so that the position chain lives in the HTC
        //    (arena) frame and x^H - x^chain varies slowly, as H_LP expects
        double const heading_mid = _chain.delta + _lp_delta.c + st.d_delta_EG / 2;
        _chain.x += std::cos(heading_mid) * _d_s;
        _chain.y += std::sin(heading_mid) * _d_s;
        _chain.delta += st.d_delta_EG;

        // the chain at this instant, for the HTC samples that arrive later
        _buf.push_back({time, _chain.x, _chain.y, _chain.delta});
        while (_buf.size() > 2 && _buf.front().t < time - kBufferSpan)
            _buf.pop_front();

        // 6. correction c = H_LP{HTC - chain} (slides 29-35)
        //    A new HTC sample sets the innovation d = HTC - chain, then held until the
        //    next sample: what is held is the slowly varying offset, not the HTC pose,
        //    so the estimate keeps moving with the chain between HTC samples.
        bool just_initialised = false;
        if (_htc_new) {
            _htc_new = false;
            just_initialised = take_htc_sample();
        }
        _hs.age = _have_acc ? time - _t_acc : 0;
        _hs.stale = _corr_on && _hs.age > _param.htc_timeout;
        if (_corr_on && !just_initialised) {
            if (_hs.stale) { // HTC lost: coast, d - c = 0
                _lp_delta.coast(dt, _param.coast_order);
                _lp_x.coast(dt, _param.coast_order);
                _lp_y.coast(dt, _param.coast_order);
            } else {
                _lp_delta.step(_inn.delta, dt, 2 * kPi * _param.fc_delta);
                _lp_x.step(_inn.x, dt, 2 * kPi * _param.fc_p);
                _lp_y.step(_inn.y, dt, 2 * kPi * _param.fc_p);
            }
        }

        // 7. estimate = chain + correction (= chain until the first HTC sample)
        _est.x = _chain.x + _lp_x.c;
        _est.y = _chain.y + _lp_y.c;
        _est.delta = _chain.delta + _lp_delta.c;

        _step = st;
        _last_l_counter = l_counter;
        _last_r_counter = r_counter;
        _t = time;
        if (gyro_now) {
            _g_ref = g_now;
            _g_ref_t = time;
            _g_ref_ok = true;
        } else {
            _g_ref_ok = false;
        }
    }

    // fused estimate: chain + correction
    const Pose &getPose() const {
        return _est;
    }
    // encoder-gyro dead reckoning (the chain)
    const Pose &getChain() const {
        return _chain;
    }
    // correction c of delta, x, y (0 until the first HTC sample)
    Pose getCorrection() const {
        return Pose{_lp_x.c, _lp_y.c, _lp_delta.c};
    }
    // innovation d = HTC - chain held by the correction filter
    const Pose &getInnovation() const {
        return _inn;
    }
    const HtcStatus &getHtcStatus() const {
        return _hs;
    }
    bool correctionOn() const {
        return _corr_on;
    }
    double getDS() const {
        return _d_s;
    }
    // encoder attitude increment of the last step [rad]
    double getDDelta() const {
        return _d_delta;
    }
    const AttitudeStep &getStep() const {
        return _step;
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
    static constexpr double kEps = 1e-9;       // [m] avoids 0/0 in mu when standing
    static constexpr double kBufferSpan = 1.0; // [s] chain history kept for late HTC samples

    struct ChainSample {
        double t, x, y, delta;
    };

    // Chain at time t, linearly interpolated in the buffer (the HTC sample is
    // timestamped at its own instant, the chain only at driver instants). A t after
    // the last driver gets the last chain (at most one driver step, ~8 ms, too early).
    // false if t is older than the buffer.
    bool chain_at(double t, ChainSample &out) const {
        if (_buf.empty() || t < _buf.front().t)
            return false;
        if (t >= _buf.back().t) {
            out = _buf.back();
            return true;
        }
        for (std::size_t i = _buf.size() - 1; i > 0; --i) {
            ChainSample const &a = _buf[i - 1], &b = _buf[i];
            if (t >= a.t) {
                double const u = (t - a.t) / (b.t - a.t);
                out = {t, a.x + u * (b.x - a.x), a.y + u * (b.y - a.y),
                       a.delta + u * (b.delta - a.delta)};
                return true;
            }
        }
        return false;
    }

    // A new HTC sample: innovation at its own time, gate, initialisation.
    // Returns true if it initialised the correction (no filter step this time).
    bool take_htc_sample() {
        ChainSample ch;
        if (!chain_at(_htc.t, ch)) {
            ++_hs.rejected; // older than the chain history: cannot be compared
            _hs.last_accepted = false;
            return false;
        }
        // yaw innovation taken within +-pi of a reference: robust to the 2*pi*k between
        // the unwrapped HTC yaw and a chain that restarted at 0
        double const ref = _corr_on ? _lp_delta.c : (_cand_n > 0 ? _inn.delta : 0.0);
        Pose d;
        d.delta = ref + wrap_pi(_htc.yaw - ch.delta - ref);
        d.x = _htc.x - ch.x;
        d.y = _htc.y - ch.y;

        // gate against the last accepted (or candidate) innovation
        bool const have_ref = _corr_on || _cand_n > 0;
        double const T = _have_acc ? _htc.t - _t_acc : 0;
        bool inside = true;
        if (have_ref && T >= 0) {
            double const lim_yaw = _param.gate_yaw + 3 * _param.sigma_gyro * T;
            double const lim_pos = _param.gate_pos + _param.gate_pos_rate * T;
            inside = std::fabs(d.delta - _inn.delta) <= lim_yaw &&
                     std::hypot(d.x - _inn.x, d.y - _inn.y) <= lim_pos;
        }

        if (!_corr_on) {
            // initialisation: wait for init_samples consecutive consistent samples, so
            // that the estimate does not jump onto an outlier
            _cand_n = inside ? _cand_n + 1 : 1;
            accept(d);
            if (_cand_n < _param.init_samples)
                return false;
            _lp_delta.init(d.delta);
            _lp_x.init(d.x);
            _lp_y.init(d.y);
            _corr_on = true;
            return true;
        }
        if (!inside) {
            if (T <= _param.gate_resync) {
                ++_hs.rejected;
                _hs.last_accepted = false;
                return false;
            }
            ++_hs.resyncs; // rejected for too long: the chain is more likely wrong
        }
        accept(d);
        return false;
    }

    void accept(Pose const &d) {
        _inn = d;
        _t_acc = _htc.t;
        _have_acc = true;
        ++_hs.accepted;
        _hs.last_accepted = true;
    }

    // first sample, or after a gap / time jump: the integral starts again from 0,
    // so the next driver step cannot use the gyro (no reference)
    void restart_gyro(double t, double omega) {
        _have_g = true;
        _have_gp = false;
        _g_t = t;
        _g_omega = omega;
        _g_angle = 0;
        _g_ref_ok = false;
    }

    // Gyro integral at time t, from the last two samples:
    //  - t after the last sample: hold the last rate (the next sample is not here yet;
    //    the error is given back in the next step, because the integral itself is exact)
    //  - t between the last two samples: trapezoid on the linearly interpolated rate
    // false if no sample, or the nearest one is farther than gyro_max_age.
    bool gyro_angle_at(double t, double &angle) const {
        if (!_have_g)
            return false;
        double const age = t - _g_t;
        if (age >= 0) {
            if (age > _param.gyro_max_age)
                return false;
            angle = _g_angle + _g_omega * age;
            return true;
        }
        if (_have_gp && t >= _gp_t) {
            double const h = t - _gp_t;
            double const omega_t = _gp_omega + (_g_omega - _gp_omega) * h / (_g_t - _gp_t);
            angle = _gp_angle + h * (_gp_omega + omega_t) / 2;
            return true;
        }
        // before the oldest sample we have: hold its rate backwards
        double const t0 = _have_gp ? _gp_t : _g_t;
        if (t0 - t > _param.gyro_max_age)
            return false;
        angle = _have_gp ? _gp_angle + _gp_omega * (t - _gp_t) : _g_angle + _g_omega * age;
        return true;
    }

    void take_gyro_reference(double t) {
        _g_ref_ok = gyro_angle_at(t, _g_ref);
        _g_ref_t = t;
    }

    double _meters_per_tick = 0;
    Parameters _param;
    Pose _chain; // encoder-gyro dead reckoning
    Pose _est;   // chain + correction, the published pose
    std::int64_t _last_l_counter = 0, _last_r_counter = 0;
    double _t = 0.0;       // time of the last driver step [s]
    double _d_s = 0.0;     // last step [m]
    double _d_delta = 0.0; // last step, encoders [rad]
    AttitudeStep _step;

    // gyro: last sample (g), the one before (gp), integral at each [rad]
    bool _have_g = false, _have_gp = false;
    double _g_t = 0, _g_omega = 0, _g_angle = 0;
    double _gp_t = 0, _gp_omega = 0, _gp_angle = 0;
    // gyro integral at the last driver instant: the reference of the next step
    double _g_ref = 0, _g_ref_t = 0;
    bool _g_ref_ok = false;

    // HTC: last accepted sample (yaw unwrapped) and its raw yaw, for the next unwrap.
    // Not cleared by reset(): the arena frame does not move when the pose restarts.
    bool _have_htc = false;
    HtcSample _htc;
    double _htc_raw_yaw = 0;
    bool _htc_new = false; // a sample arrived since the last driver step

    // correction filters (one per channel), their held innovation, on after the
    // first HTC sample
    LowPass3 _lp_delta, _lp_x, _lp_y;
    Pose _inn;
    bool _corr_on = false;

    // step 6: chain history, accepted samples, initialisation candidates
    std::deque<ChainSample> _buf;
    double _t_acc = 0;  // time of the last accepted HTC sample
    bool _have_acc = false;
    int _cand_n = 0;    // consecutive consistent samples before the correction starts
    HtcStatus _hs;
};
