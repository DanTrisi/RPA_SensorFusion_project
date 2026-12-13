# async_fusion — working notes for AI coding agents

This is a **MADS filter plugin** written in C++17.

Framework context — the plugin lifecycle, the order in which the host agent
calls each method, what every return value does, how settings reach the plugin,
topics, blobs, testing, deployment and protocol migration — is in the
`mads-plugin` skill under [`.claude/skills/mads-plugin/`](.claude/skills/mads-plugin/SKILL.md).
**Read `SKILL.md` before changing plugin code**, and follow its `reference/`
files rather than inferring host behaviour from the template comments.

Regenerate that skill for a newer MADS with `mads plugin --update`.

## This plugin

This plugin estimates the planar pose of the walker by fusing the wheel
encoders (`driver`), the gyro (`calibrated_imu`) and the HTC Vive tracker
(`htc`). It is event-driven : each `driver` message triggers one step
and one publish on `ego_state_1`; IMU and HTC messages only update internal
state (`load_data` returns `retry`). Time comes from `timestamp.$date` of each
message, never from the arrival time or `timecode`.

Status: step 5 of 7 — complementary filter in "chain + correction" form
(slides 20-35). The chain is the encoder-gyro dead reckoning; the published pose
is chain + c, with c = H_LP{HTC − chain} for yaw, x and y, H_LP the low-pass of a
3rd-order Butterworth pair in state variables, integrated with the real dt.
Not yet (step 6): HTC latency buffer, outlier gate, HTC timeout. The math is in
[`src/async_fusion.hpp`](src/async_fusion.hpp) (class `AsyncFusion`, no MADS, no JSON);
`src/async_fusion.cpp` is the shell: parsing, timing checks, output.

- Behavior: **filter** — host agent `mads filter`
- Class: `Async_fusionPlugin` in [`src/async_fusion.cpp`](src/async_fusion.cpp)
- Driver name: `async_fusion` — must stay equal to the CMake target name, so that `kind()` and the file stem agree
- INI section: `[async_fusion]` (or whatever `-n` selects at run time)

## Parameters

`wheel_radius`, `wheel_base` and `imu.sigma_gyro` are required; the others are
optional. If a required key is missing, or any key is not a number or out of its
range (> 0 unless stated), `info()` shows `ERROR` and the first `load_data()`
returns `critical`.

| Key | Type | Default | Meaning |
|---|---|---|---|
| `wheel_radius` | number | required | wheel radius [m] (0.088) |
| `wheel_base` | number | required | distance between the wheels [m] (0.88) |
| `ticks_per_rev` | number | 4096 | number of encoder ticks per revolution [ticks/rev] (4096) |
| `imu.sigma_gyro` | number | required | gyro noise std dev [rad/s] (0.01); `imu = { sigma_gyro = 0.01 }` in the INI. Validated, **not used yet**: the slides leave f_ξ free and ξ is set by `xi_straight`/`xi_turn` |
| `imu.bias` | number, any sign | 0 | gyro zero-rate bias b_G [rad/s], subtracted from every sample (≈ 4e-4 at rest on test_3) |
| `imu.max_age` | number | 0.1 | [s] a gyro sample farther than this from the driver instant is lost: that step uses the encoders only; a gap or jump larger than this between IMU samples restarts the gyro integral |
| `xi_straight` | number ≥ 0 | 0.25 | ξ_R = σ_E/σ_G on a straight path (μ = 0): encoders weigh 94 % |
| `xi_turn` | number ≥ 0 | 4 | ξ_R turning on the spot (μ = 1): gyro weighs 94 % |
| `fc_delta` | number | 0.05 | [Hz] cutoff of the attitude correction: below it the HTC yaw wins, above it the chain |
| `fc_p` | number | 0.05 | [Hz] cutoff of the position correction (x and y) |
| `rho_speed_ref` | number | 0.05 | [m/s] mean wheel speed v at which ρ = tanh(v / v_ref) = 0.76; ρ → 0 standing, so the gyro is ignored at rest |

Attitude fusion of one driver step: μ = |Δs_R − Δs_L| / (|Δs_R| + |Δs_L| + ε),
ρ = tanh(v / rho_speed_ref), ξ = ρ·(xi_straight + (xi_turn − xi_straight)·μ),
Δδ^EG = Δδ^E/(1+ξ²) + ξ²·Δδ^G/(1+ξ²). Δδ^G is the trapezoidal integral of
(ω − b_G) between the two driver instants, interpolated on the IMU sample times.

Also set in `[async_fusion]`: `sub_topic = ["driver", "calibrated_imu", "htc"]`,
`pub_topic = "ego_state_1"`. No `period` (free run).

## Output frames

Topic: `ego_state_1`, one frame per valid `driver` message. No frame (and the
pose restarts from 0) on the first driver, after a time jump (|dt| > 1 s) and
after an encoder jump (> 1024 ticks in one step); the last two also emit an
`error` on `agent_event`. An `htc` or `calibrated_imu` message that is malformed,
duplicated or out of order (or an HTC sample whose x axis is within 30° of vertical)
is ignored with an `error` event. The pose is in the odometry frame: it starts at
(0, 0, 0) and is not yet aligned with the HTC arena frame.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pose.x`, `pose.y` | number | m | fused position of the wheel midpoint: arena (HTC) frame from the first HTC sample on, odometry frame (starting at 0) before it |
| `pose.yaw` | number | rad | fused heading δ̂ = δ^EG + c_δ, counter-clockwise positive, **not wrapped** |
| `chain.x`, `.y`, `.yaw` | number | m, rad | encoder-gyro dead reckoning; its position is integrated with the corrected heading, so it lives in the arena frame too |
| `correction.on` | bool | — | false until the first HTC sample (after a start or a reset) |
| `correction.x`, `.y`, `.yaw` | number | m, rad | c = pose − chain |
| `odom.ds` | number | m | displacement of the wheel midpoint in the last step |
| `odom.d_delta` | number | rad | heading change in the last step, from the encoders |
| `attitude.d_delta_E`, `.d_delta_G`, `.d_delta_EG` | number | rad | encoder, gyro (bias removed, 0 without gyro) and fused heading change of the last step; `pose.yaw` integrates `d_delta_EG` |
| `attitude.mu`, `.rho`, `.xi`, `.w_gyro` | number | — | maneuver index, motion index, ξ_R and gyro weight ξ²/(1+ξ²) of the last step |
| `attitude.gyro_ok` | bool | — | a valid gyro increment was used in the last step |
| `htc.x`, `htc.y` | number | m | last accepted HTC sample, `Htracker` (wheel midpoint), arena frame. Absent until the first sample |
| `htc.yaw` | number | rad | its yaw atan2(R10, R00), **unwrapped** (continuous across ±π); never `attitude[2]` |
| `htc.age` | number | s | this driver's time minus the HTC sample's time (0–0.1 s on the bag) |
| `t` | number | s | time of this driver message, seconds since local midnight |
| `dt` | number | s | time since the previous driver message (midnight wrap handled) |
| `n_imu` | integer | — | valid IMU messages received since the previous driver |
| `n_htc` | integer | — | valid HTC messages received since the previous driver |
| `agent_id` | string | — | present when the agent has an id |
| `timestamp`, `timecode` | object, number | — | copied from the driver message, so a bag replay keeps the bag's time |

## Conventions for this project

- C++17, built with CMake; LLVM formatting, two-space indent.
- `CamelCase` for classes and namespaces, `snake_case` for methods and
  variables, `_leading_underscore` for private members, declared last.
- Do not add third-party dependencies without asking. `nlohmann/json` is
  already available, and the plugin base classes also provide a `SerialPort`
  helper in `serialport.hpp`.
- All plugin logic must be reachable from the test `main()` at the bottom of
  the source file, and that test must be deterministic and self-checking:
  assert on both the returned status and the payload, and exit non-zero on
  failure.
- An exception must never escape a plugin method: catch it, set `_error` and
  return `return_type::error`.
- Never block, sleep or busy-wait inside a plugin method.

## Build and test

Windows (multi-config generator, so `--config Release`):

```powershell
cmake -Bbuild -DCMAKE_INSTALL_PREFIX="$(mads -p)"
cmake --build build --config Release
.\build\Release\async_fusion.exe            # the standalone test driver
mads inspect_plugin build/Release/async_fusion.plugin
mads filter build/Release/async_fusion.plugin -n async_fusion
```
