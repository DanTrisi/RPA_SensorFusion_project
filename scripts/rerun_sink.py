"""SINK: robot trajectories + x, y, heading time series, live in Rerun.

Run (MADS v3):  python scripts/mads_run.py -n rerun_sink -m rerun_sink   (from the project root)
(with MADS v2.5: mads python -n rerun_sink -m rerun_sink)

Left, one 3D view seen from above (z up):
  /world/ego/path     blue line      path estimated by the robot (ego_state x, y)
  /world/ego/pos      blue circle    current estimated position
  /world/ego/heading  blue arrow     current heading theta
  /world/vive/...     orange         same for the Vive tracker (htc): wheel midpoint computed from
                                     Htracker_raw with htc_lever_arm / htc_yaw_offset
  /world/vive_robot/...  brown       same topic htc, but the robot's own Htracker (its hardcoded
                                     lever arm [0.670, 0.31742], no yaw offset): uncorrected HTC
  /world/odom/...     cyan           same for the encoder odometry (odom_path)
  /world/fuse_filter/...   magenta   same for the colleague's fuse_filter plugin (ego_state_2)
  /world/async_fusion/...  red       same for the async_fusion plugin (ego_state_1), drawn only
                                     once its HTC correction is on (correction.on): before,
                                     the pose is the encoder-gyro chain from (0, 0), and the jump
                                     to the arena frame would show as a straight line
  /world/*/start      green square   first position received
  /world/arena/lighthouses  grey points  the 4 Vive base stations LH0..LH3, from the first
                      htc message that carries them (few messages do: needs "htc" in sub_topic)
  /world/arena/coverage     grey line    polygon through the lighthouses: area covered by tracking
  /world/arena/room         dark line    room walls, only if `room` is set in mads.ini
  /legend             small 2D view under the 3D one: colour -> trajectory name
                      (Rerun 3D views have no legend)
Right, three time-series plots over a moving window of `window` seconds, with
one line per trajectory of the 3D view (same colours), to compare them:
  /plots/x/<name>       x [m]
  /plots/y/<name>       y [m]
  /plots/theta/<name>   heading [rad], wrapped to (-pi, pi] for every track
                        (ego_state.theta and the odometry are not wrapped)

Section [rerun_sink] in mads.ini:
  sub_topic    = ["ego_state", "ego_state_1", "ego_state_2"]   any subset of the topics of TRACKS:
                 only these get a track, a legend entry and a plot line
  rerun_venv   = ".venv"   venv holding rerun-sdk (same version as the viewer),
                           relative to the cwd
  strip_every  = 5         re-log the path line every N messages (lighter viewer)
  window       = 10        width of the moving window of the plots [s]
  arrow_length = 0.3       heading arrow length [m]
  output       = ""        "" -> spawn the viewer; "file.rrd" -> save to file instead
  show_vive    = true      false: no orange track (corrected HTC)
  show_vive_robot = true   false: no brown track (robot's Htracker, uncorrected). With both false
                           "htc" is read only for the lighthouses
  htc_lever_arm  = [0.5285, 0.3960]  wheel midpoint of the orange track from Htracker_raw, as in
  htc_yaw_offset = 0.1166            async_fusion (htc.lever_arm, htc.yaw_offset); defaults
                                     [0.670, 0.31742] and 0 = the robot's Htracker
  room         = {x = [-3, 3], y = [-3, 3]}   optional: room walls [m], arena frame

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
BROWN = [150, 90, 30]
CYAN, MAGENTA, RED = [0, 190, 200], [230, 0, 180], [220, 30, 30]


# utility function that extracts the pose from the messages of the topic "ego_state"
def _ego_pose(d):
    s = d["ego_state"]
    return s["x"], s["y"], s["theta"]


# HTC mounting (htc_lever_arm, htc_yaw_offset in [rerun_sink]); defaults = the robot's
# Htracker. Set in setup().
_LEVER = [0.670, 0.31742]
_YAW_OFFSET = 0.0


# utility function that extracts the pose from the messages of the topic "htc":
# wheel midpoint p = p_raw - R d from Htracker_raw (the tracker), heading = yaw + offset,
# the same computation as async_fusion (htc.lever_arm, htc.yaw_offset)
def _vive_pose(d):
    pose = d["Htracker_raw"]["pose"]
    R, p = pose["R"], pose["position"]
    dx, dy = _LEVER
    x = p[0] - (R[0][0] * dx + R[0][1] * dy)
    y = p[1] - (R[1][0] * dx + R[1][1] * dy)
    return x, y, math.atan2(R[1][0], R[0][0]) + _YAW_OFFSET


# utility function that extracts the robot's own Htracker from the messages of the topic
# "htc": wheel midpoint with the lever arm hardcoded on the robot, heading = tracker yaw
def _vive_robot_pose(d):
    pose = d["Htracker"]["pose"]
    R, p = pose["R"], pose["position"]
    return p[0], p[1], math.atan2(R[1][0], R[0][0])


# utility function that extracts the pose from the messages of the topic "odom_path"
# (published by scripts/odometry_to_path_filter.py)
def _odom_pose(d):
    p = d["position"]
    return p["x"], p["y"], p["theta"]


# utility function that extracts the pose from the messages of the topics "ego_state_2"
# (fuse_filter plugin) and "ego_state_1" (async_fusion plugin): both publish pose.{x, y, yaw}
def _fused_pose(d):
    p = d["pose"]
    return p["x"], p["y"], p["yaw"]


# async_fusion publishes from the first driver, but until its HTC correction starts
# (a few HTC samples) the pose is the encoder-gyro chain from (0, 0), not the arena
# frame: those frames are skipped, otherwise the jump shows as a straight line
def _correction_on(d):
    return d.get("correction", {}).get("on", True)


# python dictionary of the tracks drawn in the 3D view, keyed by track; "topic" is the
# topic they are read from (one topic can feed several tracks, e.g. htc)
# optional "valid": the message is drawn only if valid(message) is true
TRACKS = {
    "ego_state": {"topic": "ego_state", "name": "ego", "color": BLUE, "pose": _ego_pose},
    "htc": {"topic": "htc", "name": "vive", "color": ORANGE, "pose": _vive_pose},
    "htc_robot": {"topic": "htc", "name": "vive_robot", "color": BROWN, "pose": _vive_robot_pose},
    "odom_path": {"topic": "odom_path", "name": "odom", "color": CYAN, "pose": _odom_pose},
    "ego_state_2": {"topic": "ego_state_2", "name": "fuse_filter", "color": MAGENTA, "pose": _fused_pose},
    "ego_state_1": {"topic": "ego_state_1", "name": "async_fusion", "color": RED, "pose": _fused_pose,
                    "valid": _correction_on},
}
LABELS = {"htc": "htc, corrected", "htc_robot": "htc, robot Htracker"}

# time-series plots: entity path -> (title, index of the pose component)
# every track of TRACKS logs one line in each plot, at <path>/<track name>
PLOTS = {
    "/plots/x": ("x [m]", 0),
    "/plots/y": ("y [m]", 1),
    "/plots/theta": ("heading [rad], wrapped to (-pi, pi]", 2),
}


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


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
def _blueprint(window, legend):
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
        for path, (title, _) in PLOTS.items()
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
    n = len(legend)
    legend = rrb.Spatial2DView(
        name="Legend",
        origin="/legend",
        visual_bounds=rrb.VisualBounds2D(x_range=[-0.5, 4.5], y_range=[-0.5, n - 0.5]),
    )
    left = rrb.Vertical(world, legend, row_shares=[8, 1])
    return rrb.Blueprint(
        rrb.Horizontal(left, rrb.Vertical(*plots), column_shares=[3, 2]),
        collapse_panels=True,
    )


def _legend(active):
    # legend entries of the 3D view, only for the subscribed tracks: (label, colour)
    return [(f"{TRACKS[t]['name']}  ({LABELS.get(t, t)})", TRACKS[t]["color"]) for t in active] + [("start", GREEN)]


def _log_legend(LEGEND):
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
GREY, DARK = [150, 150, 150], [60, 60, 60]


def _draw_arena(d):
    """Lighthouses LH0..LH3 of an htc message and the polygon through them (static)."""
    lh = {k: d[k]["pose"]["position"] for k in sorted(d) if k.startswith("LH") and k[2:].isdigit()}
    if len(lh) < 3:
        return False
    pts = [[p[0], p[1], 0.0] for p in lh.values()]
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    ring = sorted(pts, key=lambda p: math.atan2(p[1] - cy, p[0] - cx))  # convex order
    rr.log(
        "/world/arena/lighthouses",
        rr.Points3D(pts, colors=[GREY], radii=0.08, labels=list(lh)),
        static=True,
    )
    rr.log(
        "/world/arena/coverage",
        rr.LineStrips3D([ring + ring[:1]], colors=[GREY], radii=0.008),
        static=True,
    )
    print(f"[rerun_sink] arena: {len(lh)} lighthouses " +
          ", ".join(f"{k} ({p[0]:.2f}, {p[1]:.2f})" for k, p in lh.items()), flush=True)
    return True


def _draw_room(room):
    """Room walls from mads.ini: room = {x = [xmin, xmax], y = [ymin, ymax]} [m]."""
    (x0, x1), (y0, y1) = room["x"], room["y"]
    corners = [[x0, y0, 0.0], [x1, y0, 0.0], [x1, y1, 0.0], [x0, y1, 0.0], [x0, y0, 0.0]]
    rr.log("/world/arena/room", rr.LineStrips3D([corners], colors=[DARK], radii=0.02), static=True)


def setup():
    global rr, _LEVER, _YAW_OFFSET
    p = mads.params
    _LEVER = [float(v) for v in p.get("htc_lever_arm", _LEVER)]
    _YAW_OFFSET = float(p.get("htc_yaw_offset", _YAW_OFFSET))
    rr, viewer = _import_rerun(p.get("rerun_venv", ".venv"))
    s = mads.state
    s["every"] = max(1, int(p.get("strip_every", 5)))
    s["arrow"] = float(p.get("arrow_length", 0.3))
    # only the tracks of the topics in sub_topic get a legend entry and a plot line
    topics = p.get("sub_topic", [t["topic"] for t in TRACKS.values()])
    active = [k for k, t in TRACKS.items() if t["topic"] in topics] or list(TRACKS)
    for key, flag in (("htc", "show_vive"), ("htc_robot", "show_vive_robot")):
        if not p.get(flag, True) and key in active:
            active.remove(key)  # htc may still be subscribed for the lighthouses
    s["arena"] = False
    s["path"] = {t: [] for t in active}
    s["count"] = 0
    blueprint = _blueprint(float(p.get("window", 10)), _legend(active))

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
    _log_legend(_legend(active))
    if "room" in p:
        try:
            _draw_room(p["room"])
        except (KeyError, TypeError, ValueError):
            print("[rerun_sink] room: expected {x = [xmin, xmax], y = [ymin, ymax]}", flush=True)
    # name and colour of every line of the plots, once (same colour as the track)
    for path in PLOTS:
        for t in (TRACKS[k] for k in active):
            rr.log(f"{path}/{t['name']}", rr.SeriesLines(names=t["name"], colors=t["color"]), static=True)
    print(
        f"[rerun_sink] rerun-sdk {rr.__version__}, "
        f"{'saving to ' + output if output else 'viewer spawned'}",
        flush=True,
    )


def _draw_track(key, d):
    s = mads.state
    track = TRACKS[key]
    x, y, th = track["pose"](d)
    name, color = track["name"], track["color"]
    for plot, (_, i) in PLOTS.items():
        rr.log(f"{plot}/{name}", rr.Scalars((x, y, _wrap(th))[i]))
    path = s["path"][key]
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
    if rr is None:
        return
    d = mads.data
    if mads.topic == "htc" and not mads.state["arena"] and "LH0" in d:
        try:
            mads.state["arena"] = _draw_arena(d)
        except (KeyError, IndexError, TypeError):
            pass
    keys = [k for k in mads.state["path"] if TRACKS[k]["topic"] == mads.topic]
    if not keys:
        return
    if "timecode" in d:  # robot time, seconds since midnight
        rr.set_time("time", duration=d["timecode"])
    drawn = False
    for key in keys:
        if not TRACKS[key].get("valid", lambda _: True)(d):
            continue  # e.g. async_fusion before its HTC correction starts
        try:
            _draw_track(key, d)
            drawn = True
        except (KeyError, IndexError, TypeError):
            pass  # message without the expected fields
    if not drawn:
        return

    s = mads.state
    s["count"] += 1
    if s["count"] % 1000 == 0:  # status line (no rr.flush(): it hangs here)
        counts = ", ".join(
            f"{TRACKS[t]['name']} {len(p)}" for t, p in s["path"].items()
        )
        print(f"[rerun_sink] {s['count']} messages ({counts})", flush=True)
