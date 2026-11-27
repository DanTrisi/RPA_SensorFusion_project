"""SINK: robot trajectories + sensor time series, live in Rerun.

Run:  mads python -n rerun_sink -m rerun_sink     (from the project root)

Left, one 3D view seen from above (z up):
  /world/ego/path     blue line      path estimated by the robot (ego_state x, y)
  /world/ego/pos      blue circle    current estimated position
  /world/ego/heading  blue arrow     current heading theta
  /world/vive/...     orange         same for the Vive tracker (htc)
  /world/odom/...     cyan           same for the encoder odometry (odom_path)
  /world/*/start      green square   first position received
  /legend             small 2D view under the 3D one: colour -> trajectory name
                      (Rerun 3D views have no legend)
Right, small time-series plots over a moving window of `window` seconds:
  /sensors/vive       x, y [m], yaw [rad]                    (htc)
  /sensors/ego        x, y [m], theta [rad], v [m/s], w [rad/s]   (ego_state)
  /sensors/odom       x, y [m], theta [rad], v [m/s], w [rad/s]   (odom_path)
  /sensors/ticks      left, right [ticks, cumulative]        (driver.encoders)
  /sensors/wheels     left, right [driver units]             (driver.speeds)
  /sensors/imu        acc_x, acc_y [m/s^2], gyro [rad/s]     (calibrated_imu)

Section [rerun_sink] in mads.ini:
  sub_topic    = ["ego_state", "htc", "driver", "calibrated_imu", "odom_path"]
  rerun_venv   = ".venv"   venv holding rerun-sdk (same version as the viewer),
                           relative to the cwd
  strip_every  = 5         re-log the path line every N messages (lighter viewer)
  window       = 10        width of the moving window of the plots [s]
  arrow_length = 0.3       heading arrow length [m]
  output       = ""        "" -> spawn the viewer; "file.rrd" -> save to file instead

Why rerun_venv: `mads python` uses the PC's Python and puts a venv at the END
of sys.path, so a rerun-sdk installed system-wide would win over the venv one.
Here the venv's site-packages (and the folders its .pth files add, e.g.
site-packages\\rerun_sdk) go FIRST, before importing rerun.
Do not call rr.flush() here: inside `mads python` it hangs.
"""

import math
import sys
from pathlib import Path

mads.agent_type = "sink"

rr = None  # rerun module, imported in setup() after fixing sys.path otw it imports system pytho


# RGB colors in the format accepted by Rerun
BLUE, ORANGE, GREEN = [30, 110, 255], [255, 140, 0], [0, 200, 0]
GREY, RED, PURPLE = [160, 160, 160], [220, 50, 50], [150, 80, 220]
CYAN = [0, 190, 200]


# utility function that extracts the pose from the messages of the topic "ego_state"
def _ego_pose(d):
    s = d["ego_state"]
    return s["x"], s["y"], s["theta"]


# utility function that extracts the pose from the messages of the topic "htc"
def _vive_pose(d):
    pose = d["Htracker"]["pose"]  # already in the ego frame (Htracker_raw is not)
    R = pose["R"]
    return pose["position"][0], pose["position"][1], math.atan2(R[1][0], R[0][0])


# utility function that extracts the pose from the messages of the topic "odom_path"
# (published by scripts/odometry_to_path_filter.py)
def _odom_pose(d):
    p = d["position"]
    return p["x"], p["y"], p["theta"]


# python dictionary of topics to be drawn in the 3D view
TRACKS = {
    "ego_state": {"name": "ego", "color": BLUE, "pose": _ego_pose},
    "htc": {"name": "vive", "color": ORANGE, "pose": _vive_pose},
    "odom_path": {"name": "odom", "color": CYAN, "pose": _odom_pose},
}

# python dictionary of the plots
# topic -> list of (plot entity, series names, colours, values from a message)
SERIES = {
    "htc": [
        (
            "/sensors/vive",
            ["x", "y", "yaw"],
            [RED, PURPLE, ORANGE],
            lambda d: list(_vive_pose(d)),
        ),
    ],
    "ego_state": [
        (
            "/sensors/ego",
            ["x", "y", "theta", "v", "w"],
            [RED, PURPLE, BLUE, GREEN, GREY],
            lambda d: (
                list(_ego_pose(d))
                + [d["ego_state"]["speed"], d["ego_state"]["angular_speed"]]
            ),
        ),
    ],
    "odom_path": [
        (
            "/sensors/odom",
            ["x", "y", "theta", "v", "w"],
            [RED, PURPLE, CYAN, GREEN, GREY],
            lambda d: list(_odom_pose(d)) + [d["speed"], d["angular_speed"]],
        ),
    ],
    "driver": [
        (
            "/sensors/ticks",
            ["left", "right"],
            [RED, BLUE],
            lambda d: [d["encoders"]["left"], d["encoders"]["right"]],
        ),
        (
            "/sensors/wheels",
            ["left", "right"],
            [RED, BLUE],
            lambda d: [d["speeds"]["left"], d["speeds"]["right"]],
        ),
    ],
    "calibrated_imu": [
        (
            "/sensors/imu",
            ["acc_x", "acc_y", "gyro"],
            [RED, PURPLE, GREEN],
            lambda d: [d["acc_x"], d["acc_y"], d["gyro"]],
        ),
    ],
}

PLOT_TITLES = {
    "/sensors/vive": "Vive (htc): x, y [m], yaw [rad]",
    "/sensors/ego": "ego_state: x, y [m], theta [rad], v, w",
    "/sensors/odom": "odom_path: x, y [m], theta [rad], v, w",
    "/sensors/ticks": "Encoders: ticks",
    "/sensors/wheels": "Wheel speeds",
    "/sensors/imu": "IMU: acc [m/s2], gyro [rad/s]",
}


# utility function to import the right rerun version
def _import_rerun(venv):
    import site

    site_dir = (Path(venv) / "Lib" / "site-packages").resolve()
    if not site_dir.is_dir():
        raise FileNotFoundError(f"rerun_venv: {site_dir} not found (cwd {Path.cwd()})")
    # addsitedir also runs the .pth files (rerun-sdk lives in site-packages\rerun_sdk,
    # added by rerun_sdk.pth); then move everything it added to the FRONT
    before = list(sys.path)
    site.addsitedir(str(site_dir))
    added = [p for p in sys.path if p not in before]
    sys.path[:] = added + before
    import rerun

    return rerun, Path(venv).resolve() / "Scripts" / "rerun.exe"


# layout of the viewer (blueprint)
# window is the time window displayed in the time series plots
def _blueprint(window):
    import rerun.blueprint as rrb

    moving = rrb.TimeRange(
        start=rrb.TimeRangeBoundary.cursor_relative(seconds=-window),
        end=rrb.TimeRangeBoundary.cursor_relative(seconds=0.0),
    )
    plots = [
        rrb.TimeSeriesView(
            name=title,
            origin=path,
            time_ranges=rrb.VisibleTimeRange(
                "time", start=moving.start, end=moving.end
            ),
            axis_x=rrb.TimeAxis(view_range=moving),
            plot_legend=rrb.PlotLegend(corner="LeftTop"),
        )
        for path, title in PLOT_TITLES.items()
    ]
    world = rrb.Spatial3DView(
        name="Trajectories",
        origin="/world",
        eye_controls=rrb.EyeControls3D(
            position=(0.0, 0.0, 10.0),  # 10 m above the origin
            look_target=(0.0, 0.0, 0.0),
            eye_up=(0.0, 1.0, 0.0),  # y up on screen
        ),
    )
    # Rerun 3D views have no legend: a small 2D view with coloured markers +
    # names, docked in the bottom corner under the 3D view, acts as one
    n = len(LEGEND)
    legend = rrb.Spatial2DView(
        name="Legend",
        origin="/legend",
        visual_bounds=rrb.VisualBounds2D(x_range=[-0.5, 4.5], y_range=[-0.5, n - 0.5]),
    )
    left = rrb.Vertical(world, legend, row_shares=[8, 1])
    return rrb.Blueprint(
        rrb.Horizontal(left, rrb.Vertical(*plots), column_shares=[1, 3]),
        collapse_panels=True,
    )


# legend entries of the 3D view: (label, colour)
LEGEND = [(f"{t['name']}  ({topic})", t["color"]) for topic, t in TRACKS.items()] + [
    ("start", GREEN)
]


def _log_legend():
    rr.log(
        "/legend",
        rr.Points2D(
            [[0.0, i] for i in range(len(LEGEND))],  # stacked in one column
            colors=[c for _, c in LEGEND],
            radii=0.25,
            labels=[name for name, _ in LEGEND],
            show_labels=True,
        ),
        static=True,
    )


# MADS function imported by the mads python plugin
def setup():
    global rr
    p = mads.params
    rr, viewer = _import_rerun(p.get("rerun_venv", ".venv"))
    s = mads.state
    s["every"] = max(1, int(p.get("strip_every", 5)))
    s["arrow"] = float(p.get("arrow_length", 0.3))
    s["path"] = {t: [] for t in TRACKS}
    s["count"] = 0
    blueprint = _blueprint(float(p.get("window", 10)))

    rr.init("MADS rerun_sink")
    output = p.get("output", "")
    if output:
        rr.save(output, default_blueprint=blueprint)
    else:
        exe = str(viewer) if viewer.is_file() else None  # else `rerun` on PATH
        rr.spawn(executable_path=exe, default_blueprint=blueprint)
        # the viewer remembers the last layout per application id and prefers it
        # to default_blueprint: force ours to be the active one
        rr.send_blueprint(blueprint, make_active=True, make_default=True)
    # x, y on the ground, z up: the 3D grid lies on the XY plane
    rr.log("/world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    _log_legend()
    # names and colours of the plotted series, once
    for specs in SERIES.values():
        for path, names, colors, _ in specs:
            rr.log(path, rr.SeriesLines(names=names, colors=colors), static=True)
    print(
        f"[rerun_sink] rerun-sdk {rr.__version__}, "
        f"{'saving to ' + output if output else 'viewer spawned'}",
        flush=True,
    )


def _draw_track(track, d):
    s = mads.state
    x, y, th = track["pose"](d)
    name, color = track["name"], track["color"]
    path = s["path"][mads.topic]
    path.append([x, y, 0.0])
    if len(path) == 1:  # first sample: start marker
        rr.log(
            f"/world/{name}/start",
            rr.Boxes3D(
                centers=[path[0]],
                half_sizes=[[0.05, 0.05, 0.001]],
                colors=[GREEN],
                fill_mode="solid",
            ),
            static=True,
        )
    rr.log(f"/world/{name}/pos", rr.Points3D([path[-1]], colors=[color], radii=0.05))
    L = s["arrow"]
    rr.log(
        f"/world/{name}/heading",
        rr.Arrows3D(
            origins=[path[-1]],
            vectors=[[L * math.cos(th), L * math.sin(th), 0.0]],
            colors=[color],
            radii=0.015,
        ),
    )
    if len(path) % s["every"] == 0:
        rr.log(
            f"/world/{name}/path", rr.LineStrips3D([path], colors=[color], radii=0.01)
        )


def deal_with_data():
    if rr is None or mads.topic not in SERIES:
        return
    d = mads.data
    if "timecode" in d:  # robot time, seconds since midnight
        rr.set_time("time", duration=d["timecode"])
    try:
        if mads.topic in TRACKS:
            _draw_track(TRACKS[mads.topic], d)
        for path, _, _, values in SERIES[mads.topic]:
            rr.log(path, rr.Scalars(values(d)))
    except (KeyError, IndexError, TypeError):
        return  # message without the expected fields

    s = mads.state
    s["count"] += 1
    if s["count"] % 1000 == 0:  # status line (no rr.flush(): it hangs here)
        counts = ", ".join(
            f"{TRACKS[t]['name']} {len(p)}" for t, p in s["path"].items()
        )
        print(f"[rerun_sink] {s['count']} messages ({counts})", flush=True)
