import json
from datetime import datetime
import numpy as np

mads.agent_type = "filter"

# Max plausible tick increment between two driver messages; larger jumps
# (counter reset/overflow) are discarded instead of integrated.
MAX_DELTA_TICKS = 10000


def setup():
    mads.state["wheel_radius"] = float(mads.params.get("wheel_radius", 0.088))
    mads.state["wheel_distance"] = float(mads.params.get("wheel_distance", 0.9))
    mads.state["encoder_ticks"] = float(mads.params.get("encoder_ticks", 4096))
    # mads.state starts as an empty dict: nested dicts must be created explicitly
    mads.state["position"] = {
        "x": float(mads.params.get("initial_pos_x", 0)),
        "y": float(mads.params.get("initial_pos_y", 0)),
        "theta": float(mads.params.get("initial_pos_theta", 0)),
    }
    mads.state["initialized"] = False
    mads.state["prev_ticks_R"] = None
    mads.state["prev_ticks_L"] = None
    mads.state["prev_time"] = None


def output(speed=0.0, angular_speed=0.0):
    p = mads.state["position"]
    return json.dumps(
        {
            "position": {"x": p["x"], "y": p["y"], "theta": p["theta"]},
            "speed": speed,                  # [m/s]
            "angular_speed": angular_speed,  # [rad/s]
            "timestamp": mads.data["timestamp"],
            "timecode": mads.data["timecode"],
        }
    )


def process():
    d = mads.data
    ticks_R = d["encoders"]["right"]
    ticks_L = d["encoders"]["left"]
    time = datetime.fromisoformat(d["timestamp"]["$date"]).timestamp()

    if not mads.state["initialized"]:
        mads.state["prev_ticks_R"] = ticks_R
        mads.state["prev_ticks_L"] = ticks_L
        mads.state["prev_time"] = time
        mads.state["initialized"] = True
        return output()

    # Encoder increments since the previous message (counters are cumulative)
    dR = ticks_R - mads.state["prev_ticks_R"]
    dL = ticks_L - mads.state["prev_ticks_L"]
    dt = time - mads.state["prev_time"]
    mads.state["prev_ticks_R"] = ticks_R
    mads.state["prev_ticks_L"] = ticks_L
    mads.state["prev_time"] = time

    if abs(dR) > MAX_DELTA_TICKS or abs(dL) > MAX_DELTA_TICKS:
        print(f"[odometry] tick jump discarded: dR={dR}, dL={dL}")
        return output()

    R = mads.state["wheel_radius"]
    D = mads.state["wheel_distance"]
    T = mads.state["encoder_ticks"]
    p = mads.state["position"]

    k = 2 * np.pi * R / T            # meters per tick
    dsR = k * dR                     # right wheel displacement [m]
    dsL = k * dL                     # left wheel displacement [m]
    ds = (dsR + dsL) / 2             # forward displacement [m]
    dtheta = (dsR - dsL) / D         # heading increment [rad], > 0 if vR > vL

    th_mid = p["theta"] + dtheta / 2  # midpoint integration
    p["x"] += ds * np.cos(th_mid)
    p["y"] += ds * np.sin(th_mid)
    p["theta"] += dtheta

    if dt > 0:
        return output(ds / dt, dtheta / dt)
    return output()
