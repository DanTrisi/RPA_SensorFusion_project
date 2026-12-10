"""FILTER: encoder odometry, driver -> odom_path.

Run (MADS v3):  python scripts/mads_run.py -n odometry_to_path_filter -m odometry_to_path_filter
(with MADS v2.5: mads python -n odometry_to_path_filter -m odometry_to_path_filter)

Subscribes to `driver` (cumulative encoder ticks) and, if init_from_htc is
true, to `htc`: the initial pose is taken from the FIRST htc message
(Htracker = wheel midpoint, room frame), so the odometry is drawn in the same
frame as ego_state and the Vive. Later htc messages are ignored. Until that
first htc arrives, driver messages are not published (only the tick counters
are tracked, so integration starts exactly from the initialization instant).
With init_from_htc = false the initial pose is initial_pos_x/y/theta.
"""

import json
import math
from datetime import datetime

mads.agent_type = "filter"

# Max plausible tick increment between two driver messages; larger jumps
# (counter reset/overflow) are discarded instead of integrated.
MAX_DELTA_TICKS = 10000

SKIP = "{}"  # returned by process() to publish nothing


# MADS PYTHON Setup function (called once at plugin startup)
def setup():
    p = mads.params
    mads.state["wheel_radius"] = float(p.get("wheel_radius", 0.088))
    mads.state["wheel_distance"] = float(p.get("wheel_distance", 0.9))
    mads.state["encoder_ticks"] = float(p.get("encoder_ticks", 4096))
    mads.state["init_from_htc"] = bool(p.get("init_from_htc", True))

    mads.state["position"] = {
        "x": float(p.get("initial_pos_x", 0)),
        "y": float(p.get("initial_pos_y", 0)),
        "theta": float(p.get("initial_pos_theta", 0)),
    }
    # pose is known from the start only when not waiting for htc
    mads.state["pose_ready"] = not mads.state["init_from_htc"]
    mads.state["initialized"] = False  # first driver message seen
    mads.state["prev_ticks_R"] = None
    mads.state["prev_ticks_L"] = None
    mads.state["prev_time"] = None


def output(speed=0.0, angular_speed=0.0):
    p = mads.state["position"]
    return json.dumps(
        {
            "position": {"x": p["x"], "y": p["y"], "theta": p["theta"]},
            "speed": speed,  # [m/s]
            "angular_speed": angular_speed,  # [rad/s]
            "timestamp": mads.data["timestamp"],
            "timecode": mads.data["timecode"],
        }
    )


# Initialize the pose with the HTC
def init_from_htc(d):
    """Set the initial pose from an htc message (same convention as rerun_sink)."""
    pose = d["Htracker"]["pose"]
    R = pose["R"]
    p = mads.state["position"]
    p["x"] = float(pose["position"][0])
    p["y"] = float(pose["position"][1])
    p["theta"] = math.atan2(R[1][0], R[0][0])  # yaw of the wheel midpoint
    mads.state["pose_ready"] = True
    print(
        f"[odometry] initial pose from htc: x={p['x']:+.3f} y={p['y']:+.3f} "
        f"theta={p['theta']:+.3f}",
        flush=True,
    )


def process():
    d = mads.data

    if mads.topic.startswith("htc"):
        if mads.state["init_from_htc"] and not mads.state["pose_ready"]:
            try:
                init_from_htc(d)
            except (KeyError, IndexError, TypeError):
                pass  # htc message without a valid pose: wait for the next one
        return SKIP

    if not mads.topic.startswith("driver"):
        return SKIP

    ticks_R = d["encoders"]["right"]
    ticks_L = d["encoders"]["left"]
    time = datetime.fromisoformat(d["timestamp"]["$date"]).timestamp()

    if not mads.state["initialized"]:
        dR = dL = 0
        dt = 0.0
        mads.state["initialized"] = True
    else:
        # Encoder increments since the previous message (counters are cumulative)
        dR = ticks_R - mads.state["prev_ticks_R"]
        dL = ticks_L - mads.state["prev_ticks_L"]
        dt = time - mads.state["prev_time"]
    mads.state["prev_ticks_R"] = ticks_R
    mads.state["prev_ticks_L"] = ticks_L
    mads.state["prev_time"] = time

    # Waiting for the first htc: track the ticks, but publish nothing
    if not mads.state["pose_ready"]:
        return SKIP

    if abs(dR) > MAX_DELTA_TICKS or abs(dL) > MAX_DELTA_TICKS:
        print(f"[odometry] tick jump discarded: dR={dR}, dL={dL}", flush=True)
        return output()

    R = mads.state["wheel_radius"]
    D = mads.state["wheel_distance"]
    T = mads.state["encoder_ticks"]
    p = mads.state["position"]

    k = 2 * math.pi * R / T  # meters per tick
    dsR = k * dR  # right wheel displacement [m]
    dsL = k * dL  # left wheel displacement [m]
    ds = (dsR + dsL) / 2  # forward displacement [m]
    dtheta = (dsR - dsL) / D  # heading increment [rad], > 0 if vR > vL

    th_mid = p["theta"] + dtheta / 2  # midpoint integration
    p["x"] += ds * math.cos(th_mid)
    p["y"] += ds * math.sin(th_mid)
    p["theta"] += dtheta

    if dt > 0:
        return output(ds / dt, dtheta / dt)
    return output()
