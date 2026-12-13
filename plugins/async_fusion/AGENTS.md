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

Status: step 2 of 7 — encoder-only odometry (no gyro, no HTC yet). The math is in
[`src/async_fusion.hpp`](src/async_fusion.hpp) (class `AsyncFusion`, no MADS, no JSON);
`src/async_fusion.cpp` is the shell: parsing, timing checks, output.

- Behavior: **filter** — host agent `mads filter`
- Class: `Async_fusionPlugin` in [`src/async_fusion.cpp`](src/async_fusion.cpp)
- Driver name: `async_fusion` — must stay equal to the CMake target name, so that `kind()` and the file stem agree
- INI section: `[async_fusion]` (or whatever `-n` selects at run time)

## Parameters

`wheel_radius`, `wheel_base` and `imu.sigma_gyro` are required; `ticks_per_rev`
is optional (default 4096). If a required key is missing, or any key is not a
number or not > 0, `info()` shows `ERROR` and the first `load_data()` returns
`critical`.

| Key | Type | Default | Meaning |
|---|---|---|---|
| `wheel_radius` | number | required | wheel radius [m] (0.088) |
| `wheel_base` | number | required | distance between the wheels [m] (0.88) |
| `ticks_per_rev` | number | 4096 | number of encoder ticks per revolution [ticks/rev] (4096) |
| `imu.sigma_gyro` | number | required | gyro noise std dev [rad/s] (0.01); `imu = { sigma_gyro = 0.01 }` in the INI |

Also set in `[async_fusion]`: `sub_topic = ["driver", "calibrated_imu", "htc"]`,
`pub_topic = "ego_state_1"`. No `period` (free run).

## Output frames

Topic: `ego_state_1`, one frame per valid `driver` message. No frame (and the
pose restarts from 0) on the first driver, after a time jump (|dt| > 1 s) and
after an encoder jump (> 1024 ticks in one step); the last two also emit an
`error` on `agent_event`. The pose is in the odometry frame: it starts at
(0, 0, 0) and is not yet aligned with the HTC arena frame.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pose.x`, `pose.y` | number | m | position of the wheel midpoint |
| `pose.yaw` | number | rad | heading δ, counter-clockwise positive, **not wrapped** |
| `odom.ds` | number | m | displacement of the wheel midpoint in the last step |
| `odom.d_delta` | number | rad | heading change in the last step |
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
