
# 08 Robot Message Fields

Reference of every field in the messages of the RPA De Cecco robot. One sample per topic is in the project folder `RPA_De_Cecco_MADS_Project\messages\` (`driver.json`, `ego_state.json`, `htc.json`, `calibrated_imu.json`). Observed ranges come from `bags\test_3.bag`, which holds 16569 messages over 68.2 s.

Legend: ✅ checked on the data · 📖 from the MADS source · 📄 from the course slides (`Courses Project - Compl Filtering.pdf`, slides 47–52) · ❓ my interpretation, not confirmed (ask the professor or the robot code).

## 1. Overview

| Topic | Published by | Rate (test_3) | Messages | Content |
| --- | --- | --- | --- | --- |
| `driver` | motor driver (Raspberry Pi) | ~124 Hz | 8441 | encoders, wheel speeds, currents, voltage, temperatures |
| `ego_state` | state estimator on the robot | ~59 Hz | 4049 | estimated pose (x, y, θ), speeds, forces, covariance |
| `calibrated_imu` | IMU (**not** calibrated despite the name) | ~50 Hz | 3397 | 2 accelerations + yaw rate |
| `htc` | HTC Vive tracker | 10 Hz | 682 | tracker pose (ground truth), lighthouse poses |

All topics are **flat** names, with no `/` levels. `hostname` is always `raspberrypi`.

## 2. Common fields (added by MADS)

Every agent adds these fields to its payload 📖 (`agent.cpp`). They are absent from the `messages\` samples, except `timecode` and `timestamp`.

| Field | Type | Example | Meaning |
| --- | --- | --- | --- |
| `timecode` | float [s] | `30591.6` | robot time, **seconds since midnight**, rounded to a grid of 1/`timecode_fps`. On the robot the grid is 0.05 s (20 fps), so several messages share a timecode ✅. A timecode already in the payload is kept 📖 |
| `timestamp.$date` | ISO string | `"2026-10-08T08:29:51.619+0200"` | wall-clock time of publication, in ms; the `$date` wrapper is MongoDB format |
| `hostname` | string | `"raspberrypi"` | machine running the agent |
| `agent_id` | string | `""` | agent instance id (`-i`); empty if not set |

> [!tip] Which time to use
>
> - **`timecode`** is the time axis to plot against. It is the robot clock, so it does not change when the bag is replayed (as in `rerun_sink.py`).
> - **`timestamp`** is finer (ms). Use it when you need precise `dt` between messages on the same topic, because many messages share the same `timecode` value.

## 3. `driver`: motor driver

| Field | Type | Range (test_3) | Unit | Meaning |
| --- | --- | --- | --- | --- |
| `encoders.left` | int | 37317 → 104 400 | ticks | left wheel encoder, **cumulative** count (it never resets) ✅ |
| `encoders.right` | int | 34400 → 115 900 | ticks | right wheel encoder, cumulative ✅ |
| `speeds.left` | int | −50 … 88 | driver units ❓ | left wheel speed, as measured or commanded by the driver ❓ |
| `speeds.right` | int | −62 … 103 | driver units ❓ | right wheel speed |
| `currents.left` | int | −2 … 2 | A ❓ (coarse) | left motor current; only 5 distinct values, so it is heavily quantized |
| `currents.right` | int | −2 … 2 | A ❓ | right motor current |
| `voltage` | float | 46.9 … 47.0 | V | battery voltage (48 V pack) |
| `issue` | string | always `"no issue"` | – | driver fault or status message |
| `temperature MCU` | int | 39 … 40 | °C | driver microcontroller temperature |
| `temperature motor 1` | int | 35 … 36 | °C | motor 1 temperature |
| `temperature motor 2` | int | 35 … 36 | °C | motor 2 temperature |

> [!warning] Key names with spaces
> In Python this is `d["temperature MCU"]`, which works fine. In a Rerun/rerunner keypath or in a JSON pointer it must stay a single, quoted token: `/temperature MCU`.

| Derived quantity | Formula | Use |
| --- | --- | --- |
| ticks per step | `Δticks = enc[k] − enc[k−1]` | wheel rotation between two messages |
| wheel speed from encoders | `Δticks / Δt · (2πr / ticks_per_rev)` | compare with `speeds` and `ego_state.speed`; `ticks_per_rev` = 4096 📄 (slide 48); wheel radius `r` and wheel base `b` ❓ are not given (parameters `wheel_radius`, `wheel_base`) |

## 4. `ego_state`: robot state estimate

The pose is in the **arena frame** (the same frame as `Htracker`, see §5).

### 4.1 Top level

| Field | Type | Meaning |
| --- | --- | --- |
| `H` | 4×4 list | planar homogeneous transform of the robot: `[[cosθ, −sinθ, 0, x], [sinθ, cosθ, 0, y], [0,0,1,0], [0,0,0,1]]`. Identical to `x`, `y`, `theta` (difference ≤ 4e−16) ✅ |
| `ego_state` | object | the state itself (§4.2) |
| `slipping_detection` | bool | wheel-slip flag; always `false` in test_3 |

### 4.2 `ego_state.*`

| Field | Range (test_3) | Unit | Meaning |
| --- | --- | --- | --- |
| `x` | −1.28 … 1.65 | m | estimated position x |
| `y` | −1.73 … 0.78 | m | estimated position y |
| `theta` | −1.03 … 3.43 | rad | heading. It is **not wrapped** to ±π, so it can grow past π ✅; use `atan2(sin θ, cos θ)` to compare it with the Vive yaw |
| `speed` | −0.32 … 0.71 | m/s | longitudinal speed (negative when reversing) |
| `angular_speed` | −0.84 … 0.62 | rad/s | yaw rate, counter-clockwise positive; matches `calibrated_imu.gyro` (correlation 1.00) ✅ |
| `acceleration` | −0.89 … 0.67 | m/s² | longitudinal acceleration |
| `angular_acceleration` | −1.02 … 0.81 | rad/s² | yaw acceleration |
| `space_linear` | 0 → 9.17 | m | distance travelled, cumulative ❓ (it is monotonic in test_3) |
| `F_x` | −67.6 … 64.1 | N ❓ | longitudinal force (model input or estimate) ❓ |
| `T` | −39.3 … 14.9 | N·m ❓ | yaw torque ❓ |
| `time_interval` | 0, 0.1, 0.15 | s | time since the previous estimator update. It is 0 in 83 % of messages ❓ (probably messages with no new update) |
| `encoder_left`, `encoder_right` | always 0 | – | unused in this bag ❓ |
| `k_delta_ref`, `k_theta_ref` | always 0 | – | controller references, unused in this bag ❓ |

### 4.3 `ego_state.uncertainty.*`

| Field | Example | Unit | Meaning |
| --- | --- | --- | --- |
| `x` | 0.00287 | m | **standard deviation** σx |
| `y` | 0.00430 | m | standard deviation σy |
| `theta` | 0.00511 | rad | standard deviation σθ |
| `xy_covariance` | −1.145e−5 | m² | covariance σxy |
| `xy_correlation` | −0.929 | – | ρ = σxy / (σx σy). This identity holds on the data, which shows that `x` and `y` are σ and not variances ✅ |

Position covariance matrix, for example to draw an error ellipse:

$$
\Sigma_{xy} = \begin{bmatrix} \sigma_x^2 & \sigma_{xy} \\ \sigma_{xy} & \sigma_y^2 \end{bmatrix}
$$

## 5. `htc`: HTC Vive tracker (ground truth)

### 5.1 Top level

| Field | Presence | Meaning |
| --- | --- | --- |
| `Htracker` | every message | pose of the **midpoint between the wheels** 📄 (slide 49), in the arena frame (HTC RF at the centre of the room, slide 51), the same frame as `ego_state`. **Use this one** ✅ |
| `Htracker_raw` | every message | pose of the **actual tracker** 📄 (slide 49): same `R`, translation shifted by a lever arm fixed to the walker (see §5.3) |
| `n_lighthouses` | every message | number of base stations seen: 3 or 4 |
| `LH0` … `LH3` | **7 messages only** out of 682 | poses of the 4 lighthouses, roughly at the corners (±2.5 m, ±2.7 m) ✅. Check with `"LH0" in d` before reading them |

### 5.2 `pose` object (same in `Htracker`, `Htracker_raw` and `LHn`)

| Field | Shape | Unit | Meaning |
| --- | --- | --- | --- |
| `pose.H` | 4×4 | m | full homogeneous transform: `R` in the top-left block, `position` in the last column |
| `pose.R` | 3×3 | – | rotation matrix (rows) |
| `pose.position` | [x, y, z] | m | position; z ≈ −0.45 m is the tracker height in the Vive frame ❓ |
| `pose.attitude` | [3] | rad 📄 | Euler angles, probably roll, pitch, yaw ❓. **Do not use `attitude[2]` as yaw**: across the bag it differs from the yaw computed from R by up to π ✅ |

| Quantity | Formula | Notes |
| --- | --- | --- |
| planar position | `position[0]`, `position[1]` | from `Htracker` |
| yaw | `atan2(R[1][0], R[0][0])` | heading of the tracker x axis projected on the floor ✅ (used in `rerun_sink.py`). Near ±π in the sample → **unwrap** it before filtering |
| lever arm | – | already compensated in `Htracker` (wheel midpoint) 📄, so no correction is needed (§5.3) |

### 5.3 `Htracker` vs `Htracker_raw`

Difference of the two positions, expressed in the tracker frame: `Rᵀ · (p_raw − p)`. On the `messages\htc.json` sample it is **[0.670, 0.317, 0.000] m** ✅ (one message only).

- The tracker sits about 67 cm forward and 32 cm sideways of the wheel midpoint, consistent with the ~70 cm quote in slide 51
- `p_raw = p + R · [0.670, 0.317, 0]ᵀ` → a rigid lever arm, not a frame offset
- To confirm: the vector must stay constant over the whole `test_3.bag` ❓

## 6. `calibrated_imu`: inertial sensor

| Field | Range (test_3) | Unit | Axis on the robot |
| --- | --- | --- | --- |
| `acc_x` | −0.99 … 1.12 | m/s² 📄 | **lateral**, positive to the **left** (correlation +0.40 with v·ω, the centripetal term) ✅ |
| `acc_y` | −1.57 … 0.84 | m/s² 📄 | **longitudinal**, the direction of travel ✅ |
| `gyro` | −0.93 … 0.66 | rad/s 📄 | yaw rate around the vertical axis, counter-clockwise positive, given in the **walker RF** 📄 (slide 51); matches `ego_state.angular_speed` ✅ |

> [!warning] Not calibrated
> Despite the topic name, the IMU data are said to be raw, so the filter should estimate or reject a gyro zero-rate bias. On `test_3.bag` the bias at rest is small: mean gyro ≈ 4e-4 rad/s over the first 1.5 s, while the encoders do not move ✅. The 0.255 rad/s in `calibrated_imu.json` is a sample taken while turning, not a bias.

> [!note] Axis convention
> Lateral x, forward y and up z make a left-handed triad. Together with the missing `acc_z`, this suggests the axes were remapped by the publisher ❓. Gravity is already removed or absent: both accelerations are ≈ 0 at rest.

## 7. Cross-reference between topics

| Physical quantity | `driver` | `ego_state` | `calibrated_imu` | `htc` |
| --- | --- | --- | --- | --- |
| position x, y | – | `ego_state.x`, `.y` | – | `Htracker.pose.position[0..1]` |
| heading | – | `ego_state.theta` (not wrapped) | – | `atan2(R[1][0], R[0][0])` |
| forward speed | from Δ`encoders` | `ego_state.speed` | ∫ `acc_y` (drifts) | Δposition / Δt |
| yaw rate | from Δticks R−L | `ego_state.angular_speed` | `gyro` | Δyaw / Δt |
| uncertainty | – | `ego_state.uncertainty.*` | – | (ground truth) |
| homogeneous matrix | – | `H` (planar) | – | `Htracker.pose.H` (3D) |

## 8. Reading topics and fields in code

### 8.1 Topic names and `sub_topic` 📖

A topic is a string. It can have levels separated by `/` (such as `signal/raw`), but the robot's topics have none. The subscription filter is `sub_topic` in the agent's `mads.ini` section:

| `sub_topic` entry | Matches | Does not match |
| --- | --- | --- |
| `"htc"` (no wildcard) | `htc`, `htc_2`, `htcXYZ`: a **byte prefix** ✅ | `driver` |
| `"signal/+"` | `signal/raw`, `signal/filtered` (exactly one level) | `signal/a/b` |
| `"signal/#"` | `signal/raw`, `signal/a/b` (any number of levels, `#` only at the end) | `sensors/raw` |
| `""` | everything | – |
| `["ego_state", "htc"]` | the union of the entries | – |

> [!warning]
> Because plain entries are prefixes, the **code** must still compare the exact topic (`topic == "htc"`) when names share a prefix.

"Subfields", the nested keys of a payload such as `ego_state.uncertainty.x`, are **not** part of the topic. The receiver navigates them as nested JSON objects.

### 8.2 Python

**A. `mads python` module** (as in `scripts/rerun_sink.py`): MADS calls your function and fills the globals.

| Variable | Content |
| --- | --- |
| `mads.topic` | topic of the current message (str) |
| `mads.data` | payload as a `dict` |
| `mads.params` | `dict` of the agent's `mads.ini` section (`sub_topic` included) |
| `mads.state` | `dict` that persists between calls |

```python
mads.agent_type = "sink"

def deal_with_data():
    d = mads.data
    if mads.topic == "ego_state":
        x = d["ego_state"]["x"]                       # nested field
        sx = d["ego_state"]["uncertainty"]["x"]       # deeper
    elif mads.topic == "htc":
        R = d["Htracker"]["pose"]["R"]                # list of lists
        yaw = math.atan2(R[1][0], R[0][0])
        if "LH0" in d:                                # optional key: check first
            lh0 = d["LH0"]["pose"]["position"]
    elif mads.topic == "driver":
        t_mcu = d["temperature MCU"]                  # key with a space
        v = d.get("voltage", float("nan"))            # default if missing
```

**B. Your own program with `mads_agent.py`** 📖: you do the receive loop yourself.

```python
from mads_agent import Agent, MessageType
agent = Agent("my_agent", "tcp://localhost:9092")
agent.init(); agent.connect()
agent.set_sub_topics(["ego_state", "htc"])   # optional: overrides sub_topic from the ini
while True:
    if agent.receive() == MessageType.JSON:
        topic, d = agent.last_message()      # (str, dict): already json.loads'ed
        if topic == "htc":
            p = d["Htracker"]["pose"]["position"]
```

### 8.3 C++

The JSON type is `nlohmann::json`. There are two cases.

**A. Plugin (sink or filter)** 📖 `mads_plugin/src/sink.hpp`: the loader passes payload **and** topic.

```cpp
return_type load_data(json const &d, std::string topic = "",
                      std::vector<unsigned char> const *blob = nullptr) override {
  if (topic == "ego_state") {
    double x  = d["ego_state"]["x"].get<double>();
    double sx = d["ego_state"]["uncertainty"]["x"].get<double>();
  } else if (topic == "htc") {
    auto const &R = d["Htracker"]["pose"]["R"];             // json array
    double yaw = std::atan2(R[1][0].get<double>(), R[0][0].get<double>());
    if (d.contains("LH0")) { /* lighthouse poses */ }
  } else if (topic == "driver") {
    double v = d.value("voltage", 0.0);                     // default if missing
    int t    = d["temperature MCU"].get<int>();             // key with a space
    int enc  = d["/encoders/left"_json_pointer].get<int>(); // JSON pointer
  }
  return return_type::success;
}
```

**B. Monolithic agent** 📖 `MADS/src/agent.hpp`:

```cpp
agent.set_sub_topic({"ego_state", "htc"});          // optional, before connect_sub()
agent.loop([&]() {
  if (agent.receive() == message_type::json) {       // none / json / blob / error
    auto [topic, d] = agent.last_json();             // {topic, parsed nlohmann::json}
    if (topic == "htc") { /* d["Htracker"]["pose"]["position"][0] ... */ }
  }
});
// also: agent.last_topic(); agent.last_message() -> {topic, payload as a JSON string}
//       agent.status() -> map topic -> last message string
```

| Access | Python | C++ (`nlohmann::json`) |
| --- | --- | --- |
| nested field | `d["a"]["b"]` | `d["a"]["b"].get<double>()` |
| with a default | `d.get("a", 0)` | `d.value("a", 0.0)` |
| does it exist? | `"a" in d` | `d.contains("a")` |
| array element | `d["R"][1][0]` | `d["R"][1][0].get<double>()` |
| path as a string | – | `d["/a/b"_json_pointer]` |
| a missing key | raises `KeyError` | `operator[]` on a const json is undefined behaviour → use `.at("a")` (throws) or `contains` first |

>[!next] [[00 MADS Study Plan]]
