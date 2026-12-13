# async_fusion plugin for MADS

This is a Filter plugin for [MADS](https://github.com/MADS-NET/MADS). 

Estimates the planar pose (x, y, yaw) of a differential-drive walker with a
complementary filter in "chain + correction" form: the wheel encoders (`driver`)
and the gyro (`calibrated_imu`) are fused into a dead-reckoning chain, and the HTC
Vive tracker (`htc`) corrects its slow drift through a 3rd-order low-pass
c = H_LP{HTC − chain}. It is event-driven: one pose on `ego_state_1` for every
`driver` message, with the real Δt taken from the message timestamps. HTC samples
are compared with the chain at their own time, gated against outliers, and when
the HTC is lost the correction is held and the frame carries a warning.
Details, formulas and every output field: [AGENTS.md](AGENTS.md).

*Required MADS version: 3.0.0.*


## Supported platforms

Currently, the supported platforms are:

* **Linux** 
* **MacOS**
* **Windows**


## Installation

Linux and MacOS:

```bash
cmake -Bbuild -DCMAKE_INSTALL_PREFIX="$(mads -p)"
cmake --build build -j4
sudo cmake --install build
```

Windows:

```powershell
cmake -Bbuild -DCMAKE_INSTALL_PREFIX="$(mads -p)"
cmake --build build --config Release
cmake --install build --config Release
```


## INI settings

The plugin supports the following settings in the INI file:

```ini
[async_fusion]
sub_topic = ["driver", "calibrated_imu", "htc"]
pub_topic = "ego_state_1"
wheel_radius = 0.088            # [m]        required
wheel_base = 0.88               # [m]        required
imu = { sigma_gyro = 0.01 }     # [rad/s]    required; optional: bias [rad/s], max_age [s]
# optional, shown at their defaults:
ticks_per_rev = 4096            # [ticks/rev]
xi_straight = 0.25              # sigma_E / sigma_G going straight
xi_turn = 4.0                   # sigma_E / sigma_G turning on the spot
rho_speed_ref = 0.05            # [m/s]
fc_delta = 0.2                  # [Hz] attitude cutoff
fc_p = 0.2                      # [Hz] position cutoff
htc = { timeout = 0.25, gate_yaw = 0.15, gate_pos = 0.15, gate_pos_rate = 0.05, gate_resync = 2.0, init_samples = 3, coast_order = 0 }
```

`wheel_radius`, `wheel_base` and `imu.sigma_gyro` are required; a missing or
invalid key makes the first `load_data()` return `critical` (the agent stops with
the list of wrong keys). The other settings are optional and fall back to the
defaults above (tuned on test_3.bag).




## Executable demo

`async_fusion.exe` (in `build/Release` on Windows) runs the self-checking tests:
parsing, timing checks, odometry, gyro integration, HTC yaw and unwrap, the
low-pass, the complementary filter, latency, gate, timeout and initialisation.
It prints one `OK`/`FAIL` line per check and exits non-zero on any failure.

`async_fusion.exe --replay inputs.jsonl [key=value ...] [--drop-htc FROM:TO ...]`
replays a recording made with `mads echo driver calibrated_imu htc --jsonl` through
the plugin, without a broker, and prints every published frame as a JSON line:
used for the offline tuning.

---