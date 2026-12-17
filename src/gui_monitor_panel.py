"""The Monitor: one display for every signal source (0.8.79). The sources are the tabs along the top - each motor, every motor together
("All motors") and every IMU the Sensors page knows (a board's, a VN-100 on USB, the simulated one). The list on the left is the
signals of the source picked, in the groups of its catalog (signals.catalog for a motor, imu_track.catalog for an IMU), and the
buttons above the list keep it short: each lists one group of signals (and ticks the usual set of that group); All lists every one;
Search narrows further. One toolbar serves every source: Stop / Run plot, the X window, Zoom in / out, Newest, the scrollbar through
the two minutes kept, Clear, Save CSV. An IMU source adds Start / Stop recording, Reset track and statistics, Rescan, the 3-D track of
the position estimate beside the chart (drag the sash; Keep previous tracks; the arm mode's lever) and the g-force table under it.

The same panel is the Monitor page of the developer window (it follows the active motor) and the Monitor window of the Test window
(gui_monitor.MonitorWindow, which never touches the running test). An IMU's recording (imu_track.ImuTrack) belongs to the application,
not to a panel: ImuRecorder, in app.imu_recorders, so the page, the window and the test's IMU log / criteria all see one recording,
and it keeps going while another source is shown.

The selection (the source, the group button, the signals ticked, the X window, the track mode and lever) is saved in the system
configuration (Save System Config) and can be written into a test, which applies it when the test is run (Test.monitor)."""
import threading
import time
import math
import os
import sys
import tkinter as tk
from tkinter import ttk

from . import imu_track as IT
from . import sensors as S
from . import signals as SIG
from . import theme as T
from .search import matches

MUTED, OK, BAD = T.MUTED, T.OK, T.BAD
MOTOR_GROUPS = SIG.CATEGORIES                                        # the buttons above a motor's list: one per catalog category
IMU_GROUPS = (("Attitude", ("att_", "cal_", "raw_")), ("Rates", ("rate_", "aacc_")), ("Acceleration", ("acc_", "lin_")),
              ("G force", ("g_", "gl_")), ("Velocity", ("vel_",)), ("Track", ("pos_",)), ("Link", ("link_",)))
DEFAULT_MOTOR_GROUP, DEFAULT_IMU_GROUP = "Physical", "G force"
TRACK_MODES = ("shaker (vibration)", "free (dead reckoning)", "arm (attitude x lever)")


# ------------------------------------------------------------------------------------------------- the IMUs and their recordings
def imu_key(imu):
    """The key an IMU is known by across sessions: its serial number, else its host (the Sensors page's records use the same)."""
    sn = getattr(imu, "serial_no", None) or getattr(imu, "serial", None)
    return ("serial:%s" % sn) if sn else ("host:%s" % getattr(imu, "host", "?"))


def imu_label(imu):
    try:
        from .gui_sensors import SensorsPage
        name = SensorsPage._imu_name(imu); iface = SensorsPage._interface(imu)
    except Exception:
        name, iface = getattr(imu, "kind", "IMU"), getattr(imu, "host", "")
    sn = getattr(imu, "serial_no", None) or getattr(imu, "serial", None)
    return "%s - %s%s" % (name, iface, (" (serial %s)" % sn) if sn else "")


def imu_short(imu):
    """A short name for tables and file labels (0.8.104): what it is and its serial number - "Livox Mid-360 IMU 47MCP370030100"."""
    try:
        from .gui_sensors import SensorsPage
        name = SensorsPage._imu_name(imu)
    except Exception:
        name = getattr(imu, "kind", "IMU")
    sn = getattr(imu, "serial_no", None) or getattr(imu, "serial", None)
    return "%s %s" % (name, sn) if sn else "%s %s" % (name, getattr(imu, "host", ""))


def imu_slug(imu):
    """The IMU's part of a file name (0.8.104): its kind and serial number - livox_47MCP370030100, vn100_100426."""
    kind = {"livox_imu": "livox", "vn100_serial": "vn100", "vn100_sim": "vn100", "spi_imu": "spi"}.get(getattr(imu, "kind", ""), getattr(imu, "kind", "") or "imu")
    sn = getattr(imu, "serial_no", None) or getattr(imu, "serial", None) or getattr(imu, "host", "")
    return "".join(c if c.isalnum() else "_" for c in "%s_%s" % (kind, sn)).strip("_")


def cal_frame_of(imu):
    """The reference frame the accelerometer calibration stored for this IMU, from the Sensors page's records (0.8.69 and on)."""
    try:
        from .gui_sensors import load_records
        rec = load_records().get(imu_key(imu), {}).get("accel", {})
        m = rec.get("ref_frame")
        return m if m and S.is_rotation(m) else None
    except Exception:
        return None


def save_track_file(app, rec, path, fmt, rezero=False, lever_mm=None):
    """Write an IMU recording's track (since its last Reset / clear) to path in trackfile format fmt: the Monitor's Save track and the
    test's imu_track_save step share it (0.8.97). Returns (points written, the simulator's true path rows). rezero: the track's zero at
    the home position instead of the hip axis; lever_mm: the lever the arm mode uses (the Monitor's boxes; the model's mount when None)."""
    from . import trackfile as TF
    from .kinematics import model_for, robot_to_track
    try:
        sysname = os.path.splitext(os.path.basename(getattr(app.syscfg, "path", "") or ""))[0] or "no_system"
    except Exception:
        sysname = "no_system"
    try:
        model = model_for(app, rec.imu)                                              # this IMU's own mount (0.8.103: the Livox IMU has one)
        mount_mm = [float(v) for v in model["imu"]["mount_mm"]]
        mount_note = list(model["imu"].get("mount_rpy_deg", [0, 0, 0]))
    except Exception:
        mount_mm, mount_note = [0.0, 0.0, 0.0], None
    origin = (0.0, 0.0, 0.0) if rezero else tuple(v / 1000.0 for v in robot_to_track(mount_mm))
    rows = rec.track.track_rows_since(rec.t0)
    truth = rec.truth()                                                          # relative to the same zero as the estimate, as the view draws it
    truth_t = [e[0] for e in rec.track.truth_path if rec.t0 is None or e[0] >= rec.t0]   # (0.8.97: the files carried the truth 1200 mm high - the mount added twice)
    if len(truth_t) != len(truth):
        truth_t = truth_t[-len(truth):] if truth else []
    meta = {"system": sysname, "imu": rec.label, "mode": rec.track.mode, "lever_mm": list(lever_mm) if lever_mm is not None else mount_mm, "mount_rpy_deg": mount_note,
            "origin": "home position" if rezero else "hip axis",
            "frame": "robot: X right, Y up, Z out of the back of the torso (right-handed); mm", "axondrive": __import__("src").__version__ if "src" in sys.modules else ""}
    n = TF.save(path, fmt, rows, list(zip(truth_t, truth)), origin, meta)
    return n, truth


class ImuRecorder:
    """An IMU recorded for the Monitor: the imu_track.ImuTrack and the 3-D view's bookkeeping (the tracks kept, where the one being
    drawn started, the Keep previous tracks choice). Owned by the application (recorder_for), shared by every Monitor and the test."""

    def __init__(self, app, imu):
        self.app, self.imu = app, imu
        self.key, self.label = imu_key(imu), imu_label(imu)
        cal = cal_frame_of(imu)
        self.has_cal = cal is not None
        self.track = IT.ImuTrack(imu, cal_frame=cal, log=getattr(app, "log", None))
        from .kinematics import chain_attitude
        self.track.chain_fn = lambda: chain_attitude(app)                          # the arm mode's Reset anchored to the home position (0.8.83)
        self._mount_key = None
        self.sync_model()
        self.truth0 = None                                                          # the simulator's true position when the track started (shaker / free)
        self.kept = []                                                              # earlier tracks, full resolution, oldest first
        self.t0 = None                                                              # when the track being drawn started (None: all kept)
        self.keep = False

    @property
    def running(self):
        return bool(self.track.running)

    def start(self):
        if not self.track.running:
            self.track.start()

    def stop(self):
        if self.track.running:
            self.track.stop()

    def new_track(self, keep=None):
        """The track being drawn ends here: kept behind the next one (dimmer), or dropped - and the earlier ones with it."""
        keep = self.keep if keep is None else bool(keep)
        if keep:
            pts = self.track.track_since(self.t0)
            if len(pts) >= 2:
                self.kept.append(pts); self.kept = self.kept[-12:]
        else:
            self.kept = []
        self.t0 = self.track.hist.newest_t() or time.monotonic()
        self.truth0 = self.track.truth[-1][1] if self.track.truth else None

    def reset(self, keep=None):
        """Reset track and statistics (and the imu_zero test step): the velocity, position and g-force statistics start over; the track
        drawn so far is kept or dropped as Keep previous tracks says."""
        self.new_track(keep); self.track.reset()

    def clear_tracks(self, reset=False):
        """Clear tracks (and the imu_track_clear test step with reset=True): every track goes - the kept ones and the one being drawn;
        with reset the velocity, position and statistics start over as well."""
        self.kept = []
        self.t0 = self.track.hist.newest_t() or time.monotonic()
        self.truth0 = self.track.truth[-1][1] if self.track.truth else None
        if reset:
            self.track.reset()

    def sync_model(self):
        """The tracker's mount follows the system configuration's robot model (0.8.85): called when the Monitor shows the IMU and
        after Align writes a new mount."""
        from .kinematics import model_for, mount_matrix
        try:
            model = model_for(self.app, self.imu); key = repr(model["imu"].get("mount_rpy_deg"))
        except Exception:
            return
        if key != self._mount_key:
            self._mount_key = key; self.track.set_mount(mount_matrix(model))

    def align(self):
        """The Align button: measure the mount from the motion recorded and write it into the system configuration's robot model.
        Returns the solver's result or None."""
        res = self.track.align()
        if res is None:
            return None
        try:
            from .kinematics import set_mount
            model = set_mount(self.app, self.imu, mount_rpy_deg=list(res["mount_rpy_deg"]))   # the robot's IMU, or the Livox IMU's own entry (0.8.103)
            self._mount_key = repr(model["imu"]["mount_rpy_deg"])
        except Exception:
            pass
        self.reset()
        return res

    def points(self):
        return self.track.track_since(self.t0)

    def truth(self):
        """The simulator's true path since the track started (a real IMU: empty): in the arm mode relative to the mount's home position,
        the same origin as the estimate, so the home position is the origin of both; in the other modes relative to where the IMU was
        when the track started, as those modes' estimates are."""
        pts = self.track.truth_since(self.t0)
        if len(pts) < 2:
            return []
        if self.track.mode == "arm":
            from .kinematics import model_for, robot_to_track
            try:
                x0, y0, z0 = [v / 1000.0 for v in robot_to_track(model_for(self.app, self.imu)["imu"]["mount_mm"])]
            except Exception:
                x0, y0, z0 = pts[0]
        else:
            x0, y0, z0 = self.truth0 if self.truth0 is not None else pts[0]
        return [(x - x0, y - y0, z - z0) for x, y, z in pts]


def recorder_for(app, imu, start=True):
    """The application's recorder of this IMU, made (and started) on first use; a rescan that made a new object for the same IMU
    replaces the recorder (the old recording stops)."""
    recs = app.__dict__.get("imu_recorders") if hasattr(app, "__dict__") else None
    if not isinstance(recs, dict):
        recs = {}; app.imu_recorders = recs
    key = imu_key(imu)
    rec = recs.get(key)
    if rec is not None and rec.imu is not imu:
        rec.stop(); rec = None
    if rec is None:
        rec = ImuRecorder(app, imu); recs[key] = rec
    if start:
        rec.start()
    return rec


def recorders(app, running_only=False):
    """Every recorder the application holds (running_only: those recording now)."""
    recs = app.__dict__.get("imu_recorders") if hasattr(app, "__dict__") else None
    out = list(recs.values()) if isinstance(recs, dict) else []
    return [r for r in out if r.running] if running_only else out


def stop_recorders(app):
    for r in recorders(app):
        try:
            r.stop()
        except Exception:
            pass


# ------------------------------------------------------------------------------------------------- the 3-D track
from .kinematics import VIEWS, VIEW_DEFAULT, view_project as _project   # the track view's projection and its six orthogonal views (0.8.83)


def _robot_mm(p):
    from .kinematics import track_to_robot
    return [1000.0 * v for v in track_to_robot(p)]


class Track3D(tk.Canvas):
    """The position estimate as a path, drawn in the robot frame (X right, Y up, Z out of the back of the torso, toward you in the home view).
    The view has a center (a robot-frame point, kept at the middle of the canvas), a half-width (ext, m) and two angles. Auto zoom
    puts the center on the paths and the axes and fits them; Zoom in / out change the half-width about the center; the right mouse
    button (or Ctrl + the left, or the arrow keys) turns the view about the center - so a zoomed-in view turns about what it shows,
    not about the robot's origin; the left mouse button drags the view, the wheel zooms (toward you: in) and the scrollbars under and beside it move it over the
    whole picture (0.8.85). The six orthogonal views (set_view); Home view puts the angles back."""
    DRAW_POINTS = 800                                                   # points drawn per path (0.8.100; 1500 before)

    def __init__(self, parent, width=300, height=300, xscroll=None, yscroll=None):
        from .gui_sensors import CANVAS_BG
        super().__init__(parent, width=width, height=height, bg=CANVAS_BG, highlightthickness=1, highlightbackground=T.EDGE)
        self.auto = True                                                          # Auto zoom: the view fits the path; off, ext holds the half-width shown (m)
        self.ext = None
        self.center = [0.0, 0.0, 0.0]                                             # the robot-frame point at the middle of the canvas (m)
        self.view = list(VIEW_DEFAULT)
        self.xscroll, self.yscroll = xscroll, yscroll                              # the scrollbars' set(lo, hi), told after every draw
        self._region = None                                                       # the picture's extent in screen px about the center: (x0, x1, y0, y1)
        self._last = None                                                         # what draw() last showed, for a redraw when the view turns
        self._drag = None
        self.bind("<ButtonPress-3>", self._drag_start); self.bind("<B3-Motion>", self._drag_move); self.bind("<ButtonRelease-3>", self._drag_end)
        self.bind("<Control-ButtonPress-1>", self._drag_start); self.bind("<Control-B1-Motion>", self._drag_move); self.bind("<Control-ButtonRelease-1>", self._drag_end)
        self.bind("<ButtonPress-1>", self._pan_start); self.bind("<B1-Motion>", self._pan_move); self.bind("<ButtonRelease-1>", self._drag_end)
        self.bind("<Left>", lambda e: self.turn(-5, 0)); self.bind("<Right>", lambda e: self.turn(5, 0))
        self.bind("<Up>", lambda e: self.turn(0, 5)); self.bind("<Down>", lambda e: self.turn(0, -5))
        for ev in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.bind(ev, self._wheel)
        self.bind("<Configure>", lambda e: self.redraw())

    # ---- the view
    def set_view(self, name_or_angles):
        v = VIEWS.get(name_or_angles, name_or_angles) if isinstance(name_or_angles, str) else name_or_angles
        if v == "home" or v is None:
            v = VIEW_DEFAULT
        self.view = [float(v[0]), float(v[1])]; self.redraw()

    def turn(self, d_az, d_el):
        az = (self.view[0] + d_az + 180.0) % 360.0 - 180.0
        el = max(-90.0, min(90.0, self.view[1] + d_el))
        self.view = [az, el]; self.redraw()

    def _drag_start(self, e):
        try:
            self.focus_set()
        except Exception:
            pass
        self._drag = ("turn", e.x, e.y, self.view[0], self.view[1])

    def _drag_move(self, e):
        if self._drag is None or self._drag[0] != "turn":
            return
        _, x0, y0, az0, el0 = self._drag
        az = (az0 + (e.x - x0) * 0.5 + 180.0) % 360.0 - 180.0
        el = max(-90.0, min(90.0, el0 + (e.y - y0) * 0.5))
        self.view = [az, el]; self.redraw()

    def _pan_start(self, e):
        try:
            self.focus_set()
        except Exception:
            pass
        self._drag = ("pan", e.x, e.y, list(self.center))

    def _pan_move(self, e):
        if self._drag is None or self._drag[0] != "pan":
            return
        _, x0, y0, c0 = self._drag
        self.center = list(c0); self.pan_px(-(e.x - x0), -(e.y - y0))

    def _drag_end(self, e):
        self._drag = None

    def _wheel(self, e):
        n = getattr(e, "num", None); d = getattr(e, "delta", 0)
        if n == 5 or d < 0:                                                       # the wheel toward you (clockwise): zoom in
            self.zoom(0.8)
        elif n == 4 or d > 0:
            self.zoom(1.25)
        self.redraw()

    def _scale(self):
        w = int(self.winfo_width() or int(self["width"])); h = int(self.winfo_height() or int(self["height"]))
        if w < 40 or h < 40:
            w, h = 300, 300
        return w, h, min(w, h) * 0.36 / (self.ext or 0.01)

    def pan_px(self, dx, dy):
        """Move the view's center by (dx, dy) screen pixels (right, down); Auto zoom goes off (the view no longer follows the path)."""
        from .kinematics import view_rows
        _, _, scale = self._scale()
        rx, ry, _ = view_rows(tuple(self.view))
        self.center = [self.center[i] + (dx * rx[i] + dy * ry[i]) / scale for i in range(3)]
        self.auto = False
        self.redraw()

    def xview(self, *args):
        """The horizontal scrollbar's command: moveto <fraction> or scroll <n> units|pages, over the picture's extent."""
        self._scroll(0, *args)

    def yview(self, *args):
        self._scroll(1, *args)

    def _scroll(self, axis, *args):
        if self._region is None or not args:
            return
        w, h, _ = self._scale(); size = (w, h)[axis]
        lo, hi = (self._region[0], self._region[1]) if axis == 0 else (self._region[2], self._region[3])
        total = max(hi - lo, 1e-9); vis_lo = -size / 2.0
        if args[0] == "moveto":
            want = lo + float(args[1]) * total; d = want - vis_lo
        elif args[0] == "scroll":
            n = float(args[1]); step = 20.0 if (len(args) < 3 or args[2] == "units") else size * 0.8; d = n * step
        else:
            return
        self.pan_px(d if axis == 0 else 0.0, d if axis == 1 else 0.0)

    def _tell_scrollbars(self, w, h):
        """The scrollbars show the visible part of the picture's extent (the paths and the axes, about the center)."""
        if self._region is None:
            return
        for axis, sb in ((0, self.xscroll), (1, self.yscroll)):
            if sb is None:
                continue
            size = (w, h)[axis]
            lo, hi = (self._region[0], self._region[1]) if axis == 0 else (self._region[2], self._region[3])
            lo = min(lo, -size / 2.0); hi = max(hi, size / 2.0); total = max(hi - lo, 1e-9)
            try:
                sb.set((-size / 2.0 - lo) / total, (size / 2.0 - lo) / total)
            except Exception:
                pass

    def redraw(self):
        if self._last is not None:
            self.draw(*self._last)

    def zoom(self, factor):
        """Zoom in (factor 0.5: half the width across, the path twice as large) or out (2.0) about the view's center; Auto zoom goes off."""
        if self.ext is None:
            self.ext = 0.01
        self.auto = False
        self.ext = max(1e-4, min(10.0, self.ext * factor))

    def set_auto(self, on):
        self.auto = bool(on)

    def _view_name(self):
        for k, v in VIEWS.items():
            if abs(self.view[0] - v[0]) < 1e-6 and abs(self.view[1] - v[1]) < 1e-6:
                return k
        if abs(self.view[0] - VIEW_DEFAULT[0]) < 1e-6 and abs(self.view[1] - VIEW_DEFAULT[1]) < 1e-6:
            return "home"
        return "turn %+.0f deg, tilt %+.0f deg" % (self.view[0], self.view[1])

    def draw(self, points, title="", kept=(), truth=(), origin_shown=True, loaded=(), loaded_label=""):
        """points: the track since the last clear; kept: earlier tracks (one list each), drawn dimmer behind it; truth: the simulator's
        real path over the same time (white, dashed) so the estimate can be judged against it. All in the tracker frame (m). With Auto
        zoom the view centers on the paths and the robot frame's axes - which run from the origin (the hip rotary's center, 0.8.84)
        through the motion's extent along each of them: +X as wide as the path goes, +Y as high, +Z as long, a negative reach dashed -
        and fits them. origin_shown False (Re-zero at home): the origin is the home position. loaded: a track read from a file
        (Load track, 0.8.94), amber, drawn under everything else so the live track can be laid over it; loaded_label names it."""
        from .gui_sensors import AX_COLORS
        from .kinematics import robot_to_track, track_to_robot, view_rows, project_robot
        self._last = (points, title, kept, truth, origin_shown, loaded, loaded_label)
        self.delete("all"); w = int(self.winfo_width() or int(self["width"])); h = int(self.winfo_height() or int(self["height"]))
        if w < 40 or h < 40:
            w, h = 300, 300
        view = tuple(self.view)
        self.create_text(8, 6, anchor="nw", text=title or "3-D track (position estimate)", fill="#adb5bd", font=("TkDefaultFont", 9, "bold"))
        hint = self.create_text(8, 22, anchor="nw", width=max(120, w - 16), text="robot frame: +X right  +Y up  +Z out of the back   view: %s" % self._view_name(), fill="#6c7a89", font=("TkFixedFont", 8))   # 0.8.117: under the title - it ran over it
        try:
            cap_y = int(self.bbox(hint)[3]) + 2                                    # where the next caption goes: under the hint, however many lines it wrapped to
        except Exception:
            cap_y = 36
        kept = [k for k in kept if k]
        if not points and not kept and not loaded:
            self._region = None
            self.create_text(w * 0.5, h * 0.5, text="no track yet", fill="#8a949b"); return
        n_draw = self.DRAW_POINTS                                                 # 0.8.94: thinned once, here, so a long recording costs the
        kept = [IT.thin(k, n_draw) for k in kept]                                 # same per redraw as a short one (the GUI tick starved at 10 000 points: the deadman tripped);
        points = IT.thin(points, n_draw); truth = IT.thin(truth, n_draw); loaded = IT.thin(loaded, n_draw)   # 0.8.100: 800 per path - the canvas is about that wide
        allpts = [p for k in kept for p in k] + list(points) + list(truth) + list(loaded)
        rob = [track_to_robot(p) for p in allpts]                                 # the paths in the robot frame
        reach = [(min(min(r[i] for r in rob), 0.0), max(max(r[i] for r in rob), 0.0)) for i in range(3)]
        span = max(hi - lo for lo, hi in reach) or 1e-3
        for i in range(3):                                                        # every axis at least a fifth of the longest, so all three show
            lo, hi = reach[i]
            if hi - lo < 0.2 * span:
                if hi >= -lo:
                    hi = max(hi, 0.2 * span)
                else:
                    lo = min(lo, -0.2 * span)
            reach[i] = (lo * 1.08 if lo < 0 else lo, hi * 1.08 if hi > 0 else hi)
        ends = [[reach[j][k] if j == i else 0.0 for j in range(3)] for i in range(3) for k in (0, 1)]   # the axes' end points (robot frame)
        scene = rob + ends + [[0.0, 0.0, 0.0]]
        if self.auto or self.ext is None:
            lo3 = [min(q[i] for q in scene) for i in range(3)]; hi3 = [max(q[i] for q in scene) for i in range(3)]
            self.center = [(lo3[i] + hi3[i]) / 2.0 for i in range(3)]
        c = self.center
        rx, ry, rd = view_rows(view)                                              # 0.8.95: the view's rows once, not per point
        def proj(q):
            x0, x1, x2 = q[0] - c[0], q[1] - c[1], q[2] - c[2]
            return (rx[0] * x0 + rx[1] * x1 + rx[2] * x2, ry[0] * x0 + ry[1] * x1 + ry[2] * x2, rd[0] * x0 + rd[1] * x1 + rd[2] * x2)
        pr = [proj(q) for q in scene]                                              # the scene about the center, on the screen (m)
        if self.auto or self.ext is None:
            self.ext = max(max(abs(q[i]) for q in pr for i in range(2)), 5e-4)    # at least a millimeter across: a still IMU shows a dot, not noise blown up
        ext = self.ext
        scale = min(w, h) * 0.36 / ext
        cx, cy = w * 0.5, h * 0.5                                                 # the center of the view
        self._region = (min(q[0] for q in pr) * scale, max(q[0] for q in pr) * scale, min(q[1] for q in pr) * scale, max(q[1] for q in pr) * scale)
        self._tell_scrollbars(w, h)
        def sp(p_track):                                                          # a tracker-frame point to canvas coordinates
            x, y, _ = proj(track_to_robot(p_track))
            return cx + x * scale, cy + y * scale
        def sr(q):                                                                # a robot-frame point to canvas coordinates
            x, y, _ = proj(q)
            return cx + x * scale, cy + y * scale
        if loaded:                                                                # the track loaded from a file: amber, underneath
            coords = []
            for p in IT.thin(loaded):
                coords.extend(sp(p))
            if len(coords) >= 4:
                self.create_line(*coords, fill="#e8a33d", width=2)
            self.create_text(8, h - 8, anchor="sw", text="amber: %s" % (loaded_label or "the track loaded"), fill="#e8a33d", font=("TkFixedFont", 8))
        for k in kept:                                                            # the tracks kept, dimmer, oldest first
            coords = []
            for p in IT.thin(k):
                coords.extend(sp(p))
            if len(coords) >= 4:
                self.create_line(*coords, fill="#2a6f78", width=1)
        if kept:
            self.create_text(w - 8, h - 8, anchor="se", text="%d earlier track%s kept" % (len(kept), "" if len(kept) == 1 else "s"), fill="#8a949b", font=("TkFixedFont", 8))
        if truth:
            coords = []
            for p in IT.thin(truth):
                coords.extend(sp(p))
            if len(coords) >= 4:
                self.create_line(*coords, fill="#c8ced4", width=1, dash=(4, 3))
            self.create_text(8, cap_y, anchor="nw", text="dashed: the simulator's true path", fill="#8a949b", font=("TkFixedFont", 8))
        ox, oy = sr([0.0, 0.0, 0.0])
        for i, name in enumerate("XYZ"):                                         # the axes through the motion's extents, through the origin
            lo_r, hi_r = reach[i]
            x0, y0 = sr([lo_r if j == i else 0.0 for j in range(3)]); x1, y1 = sr([hi_r if j == i else 0.0 for j in range(3)])
            if abs(x1 - x0) < 2 and abs(y1 - y0) < 2:                            # the axis along the line of sight: a ring, toward you or away
                d = project_robot([1.0 if j == i else 0.0 for j in range(3)], view)[2]
                self.create_oval(ox - 5, oy - 5, ox + 5, oy + 5, outline=AX_COLORS[name], width=2)
                self.create_text(ox + 12, oy - 10 - 10 * i, text=("+" if d > 0 else "-") + name + (" toward you" if d > 0 else " away"), fill=AX_COLORS[name], font=("TkDefaultFont", 8, "bold"), anchor="w")
                continue
            if lo_r < 0:
                self.create_line(ox, oy, x0, y0, fill=AX_COLORS[name], width=1, dash=(2, 3))             # the negative reach, thin and dashed
            self.create_line(ox, oy, x1, y1, fill=AX_COLORS[name], width=2, arrow="last", arrowshape=(8, 10, 3))
            ux, uy = (x1 - ox), (y1 - oy); n = math.hypot(ux, uy) or 1.0
            self.create_text(x1 + ux / n * 10, y1 + uy / n * 10, text="+" + name, fill=AX_COLORS[name], font=("TkDefaultFont", 8, "bold"))
        self.create_text(ox + 6, oy + 4, anchor="nw", text="origin: the hip axis" if origin_shown else "origin: the home position", fill="#6c7a89", font=("TkFixedFont", 7))
        if not points:
            return
        coords = []
        for p in IT.thin(points):
            coords.extend(sp(p))
        if len(coords) >= 4:
            self.create_line(*coords, fill="#3bc9db", width=2, smooth=False)
        px, py = sp(points[-1])
        self.create_oval(px - 4, py - 4, px + 4, py + 4, fill="#ffa94d", outline="")
        rx, ry, rz = _robot_mm(points[-1])
        self.create_text(8, h - 8, anchor="sw", text="scale: %.3g mm across%s   now X %+.1f  Y %+.1f  Z %+.1f mm%s" % (2000 * ext, "" if self.auto else " (held)", rx, ry, rz, "" if origin_shown else " (from home)"),
                         fill="#8a949b", font=("TkFixedFont", 8))


# ------------------------------------------------------------------------------------------------- the panel
class MonitorPanel(ttk.Frame):
    STAT_COLS = (("now", "now"), ("min", "min"), ("max", "max"), ("mean", "average"))

    def __init__(self, parent, app, follow_active=False, close_cmd=None):
        super().__init__(parent)
        self.app = app
        self.follow_active = follow_active                      # the developer page: a motor tab picked here is the active motor everywhere, and the other way round
        self.sources = []                                       # [("motor", mo) | ("all", None) | ("imu", imu)], the tabs' order
        self.src = None
        self.rec = None                                         # the ImuRecorder of the IMU shown
        self.loaded_track = None                                # (label, points in the tracker frame, m): a track file shown under the live one (0.8.94)
        self._ticks = 0                                         # the panel's ticks: the 3-D track is redrawn on every other one (0.8.94)
        self.motor_vars = {}; self.imu_vars = {}                # signal name -> BooleanVar of the list: ticked = shown for the source picked
        self.sel = {}                                           # source id -> {"shown": [names], "hidden": [names]}: the selection, per source (0.8.80)
        self._seen = set()                                      # the sources shown so far (the first time starts on the default set)
        self._selpane_shown = False
        self.group_motor = DEFAULT_MOTOR_GROUP; self.group_imu = DEFAULT_IMU_GROUP   # the group button pressed ("": All)
        self.plot_running = True; self.t_end_offset = 0.0; self.frozen_newest = None
        self._closed = False; self._syncing = False; self._motors_key = None; self._imus_seen = None; self._page_key = None
        self._units_shown = None; self.checks = {}; self._names_key = None; self._last_rescan = 0.0; self._last_sources = 0.0
        self.pending = None                                     # a selection to apply once its source is listed (apply_selection)
        self._build(close_cmd)
        self.refresh_sources()
        self.after(100, self._tick)

    # ------------------------------------------------------------------ building
    def _icon(self, name):
        try:
            return self.app._icon(name)
        except Exception:
            return None

    def _ibutton(self, parent, key, icon, text, cmd, style="TButton"):
        """An icon button with its caption underneath, as the Move page's (the icon and caption of a toggle change: _set_ibutton)."""
        f = ttk.Frame(parent)
        img = self._icon(icon)
        b = ttk.Button(f, image=img, text=("" if img else text), command=cmd, style=style, width=3 if img else 9)
        b.pack()
        lbl = ttk.Label(f, text=text, font=("TkDefaultFont", 7)); lbl.pack()
        self.ibuttons[key] = (b, lbl, img)
        return f

    def _set_ibutton(self, key, icon, text, style=None):
        b, lbl, _ = self.ibuttons[key]
        img = self._icon(icon)
        b.configure(image=img, text=("" if img else text)); lbl.configure(text=text)
        if style:
            b.configure(style=style)
        self.ibuttons[key] = (b, lbl, img)

    def _build(self, close_cmd):
        self.ibuttons = {}
        self.strip = ttk.Notebook(self, height=1); self.strip.pack(anchor="w", fill="x", pady=(0, 4))
        self.strip.bind("<<NotebookTabChanged>>", lambda e: self._on_tab())
        row = ttk.Frame(self); row.pack(anchor="w", fill="x")
        self.var_selpane = tk.BooleanVar(value=False)
        sf = ttk.Frame(row); sf.pack(side="left", padx=(0, 8))
        ttk.Checkbutton(sf, text="Selection list", variable=self.var_selpane, command=self._toggle_selpane).pack(anchor="w")
        self.lbl_selcount = ttk.Label(sf, text="", foreground=MUTED, font=("TkDefaultFont", 7)); self.lbl_selcount.pack(anchor="w")
        self._ibutton(row, "run", "pause", "Stop plot", self._toggle_plot).pack(side="left", padx=3)
        self.btn_run = self.ibuttons["run"][0]
        self._ibutton(row, "newest", "newest", "Newest", self._go_live).pack(side="left", padx=3)
        self._ibutton(row, "zoom_in", "zoom_in", "Zoom in", lambda: self._zoom(0.5)).pack(side="left", padx=3)
        self._ibutton(row, "zoom_out", "zoom_out", "Zoom out", lambda: self._zoom(2.0)).pack(side="left", padx=3)
        self._ibutton(row, "auto_zoom", "auto_zoom", "Auto zoom on", self._toggle_autozoom, "Green.TButton").pack(side="left", padx=3)
        self.auto_zoom = True
        wf = ttk.Frame(row); wf.pack(side="left", padx=(6, 3))
        self.var_win = tk.DoubleVar(value=10.0)
        e = ttk.Entry(wf, textvariable=self.var_win, width=7, justify="center"); e.pack()
        e.bind("<Return>", lambda ev: self._window_changed())
        ttk.Label(wf, text="X window (s)", font=("TkDefaultFont", 7)).pack()
        self.var_live = tk.BooleanVar(value=True)
        self._ibutton(row, "clear", "clear", "Clear plots", self.clear_all).pack(side="left", padx=(10, 3))
        self._ibutton(row, "save", "save", "Save CSV", self._save_csv, "Green.TButton").pack(side="left", padx=3)
        self._ibutton(row, "cfg", "cfg", "Save Config", self._save_syscfg, "Green.TButton").pack(side="left", padx=(10, 3))
        self.btn_save_cfg = self.ibuttons["cfg"][0]
        self._ibutton(row, "save_test", "save_test", "Save to Test", self._save_to_test, "Green.TButton").pack(side="left", padx=3)
        self.btn_save_test = self.ibuttons["save_test"][0]
        self._test_enabled = None; self._sync_save_test()
        self.row_save = row
        if close_cmd is not None:
            ttk.Button(row, text="Close", width=7, command=close_cmd).pack(side="right")
        self.lbl_status = ttk.Label(row, text="", foreground=MUTED); self.lbl_status.pack(side="right", padx=8)
        # the IMU's row: shown with an IMU source
        self.row_imu = ttk.Frame(self)
        self._ibutton(self.row_imu, "rec", "stop", "Stop recording", self._toggle_record, "Red.TButton").pack(side="left", padx=3)
        self.btn_rec = self.ibuttons["rec"][0]
        self._ibutton(self.row_imu, "reset", "center", "Reset track", self._reset).pack(side="left", padx=3)
        self._ibutton(self.row_imu, "rescan", "rescan", "Rescan IMUs", self._rescan).pack(side="left", padx=(10, 3))
        self._ibutton(self.row_imu, "align", "align", "Align mount", self._align).pack(side="left", padx=3)
        self.var_track3d = tk.BooleanVar(value=True)
        ttk.Checkbutton(self.row_imu, text="3-D track", variable=self.var_track3d, command=self._track_toggle).pack(side="left", padx=(10, 2))
        self.var_mode = tk.StringVar(value=TRACK_MODES[0])
        self.cmb_mode = ttk.Combobox(self.row_imu, textvariable=self.var_mode, state="readonly", width=24, values=TRACK_MODES)
        self.cmb_mode.set(TRACK_MODES[0]); self.cmb_mode.pack(side="left", padx=(2, 2))
        self.cmb_mode.bind("<<ComboboxSelected>>", lambda e: self._mode_changed())
        ttk.Label(self.row_imu, text="sampled at up to %d Hz; %d s kept" % (IT.RATE_HZ, IT.KEEP_S), foreground=MUTED).pack(side="left", padx=10)
        self.lbl_rec = ttk.Label(self.row_imu, text="", foreground=MUTED); self.lbl_rec.pack(side="left", padx=6)
        self._row_imu_shown = False
        self.lbl_values = ttk.Label(self, text="", font=("TkFixedFont", 9), justify="left"); self.lbl_values.pack(anchor="w", pady=(4, 2))
        # the body: the signal list | the chart (and the 3-D track beside it for an IMU)
        body = ttk.Frame(self); body.pack(fill="both", expand=True)
        self.split = tk.PanedWindow(body, orient="horizontal", sashwidth=8, sashrelief="raised", bd=0); self.split.pack(fill="both", expand=True)
        # the selection list (0.8.80): a pane at the far left while its box is ticked - every source's selected signals by category
        self.selpane = ttk.Frame(self.split, width=300)
        ttk.Label(self.selpane, text="Selected signals, by source", font=("TkDefaultFont", 9, "bold")).pack(anchor="w", padx=4, pady=(2, 2))
        ttk.Label(self.selpane, text="ticked: plotted   unticked: hidden, kept   \u2715: removed", foreground=MUTED, font=("TkDefaultFont", 8)).pack(anchor="w", padx=4)
        self.selcanvas = tk.Canvas(self.selpane, highlightthickness=0, width=300, bg=T.BG)
        ssb = ttk.Scrollbar(self.selpane, orient="vertical", command=self.selcanvas.yview); self.selcanvas.configure(yscrollcommand=ssb.set)
        ssb.pack(side="right", fill="y"); self.selcanvas.pack(side="left", fill="both", expand=True)
        self.selinner = ttk.Frame(self.selcanvas)
        self._selwin = self.selcanvas.create_window((0, 0), window=self.selinner, anchor="nw")
        self.selinner.bind("<Configure>", lambda e: self.selcanvas.configure(scrollregion=self.selcanvas.bbox("all")))
        self.selcanvas.bind("<Configure>", lambda e: self.selcanvas.itemconfigure(self._selwin, width=e.width))
        left = ttk.Frame(self.split, width=300)                           # the signal list: a pane, so its sash gives it more room (0.8.80)
        self.left = left
        self.split.add(left, minsize=180, width=300, stretch="never")
        srow = ttk.Frame(left); srow.pack(fill="x", padx=4)
        ttk.Label(srow, text="Search").pack(side="left")
        self.var_q = tk.StringVar()
        sent = ttk.Entry(srow, textvariable=self.var_q, width=16); sent.pack(side="left", padx=4, fill="x", expand=True)
        sent.bind("<Escape>", lambda e: self.var_q.set(""))
        self.var_q.trace_add("write", lambda *a: self._fill_signals())
        self.lbl_count = ttk.Label(srow, text="", foreground=MUTED); self.lbl_count.pack(side="left")
        self.groups = ttk.Frame(left); self.groups.pack(fill="x", padx=4, pady=(4, 2))        # the group buttons, per source kind
        self.group_buttons = {}
        self.var_raw = tk.BooleanVar(value=False)
        self.canvas = tk.Canvas(left, highlightthickness=0, width=300, bg=T.BG)
        sb = ttk.Scrollbar(left, orient="vertical", command=self.canvas.yview); self.canvas.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y"); self.canvas.pack(side="left", fill="both", expand=True)
        self.inner = ttk.Frame(self.canvas)
        self._win = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.inner.bind("<Configure>", lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(self._win, width=e.width))
        def _wheel(e, c=self.canvas):
            try:
                if not c.winfo_exists():
                    return
                if getattr(e, "num", None) == 4:
                    c.yview_scroll(-1, "units")
                elif getattr(e, "num", None) == 5:
                    c.yview_scroll(1, "units")
                elif getattr(e, "delta", 0):
                    c.yview_scroll(-1 * (e.delta // 120), "units")
            except tk.TclError:
                pass
        for w in (self.canvas, self.inner):
            for ev in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
                w.bind(ev, _wheel)
        from .gui import TimeChart
        mid = ttk.Frame(self.split)
        self.chart = TimeChart(mid, width=700, height=360); self.chart.set_names([])
        self.chart.pack(fill="both", expand=True)
        self.xscroll = ttk.Scrollbar(mid, orient="horizontal", command=self._xscroll); self.xscroll.pack(fill="x")
        self.split.add(mid, minsize=300, stretch="always")
        self.right = ttk.Frame(self.split); self._right_shown = False
        tf = ttk.Frame(self.right); tf.pack(fill="both", expand=True)
        tf.rowconfigure(0, weight=1); tf.columnconfigure(0, weight=1)
        self.track_hbar = ttk.Scrollbar(tf, orient="horizontal"); self.track_vbar = ttk.Scrollbar(tf, orient="vertical")
        self.track3d = Track3D(tf, width=300, height=300, xscroll=self.track_hbar.set, yscroll=self.track_vbar.set)
        self.track_hbar.configure(command=self.track3d.xview); self.track_vbar.configure(command=self.track3d.yview)
        self.track3d.grid(row=0, column=0, sticky="nsew"); self.track_vbar.grid(row=0, column=1, sticky="ns"); self.track_hbar.grid(row=1, column=0, sticky="ew")
        trow = ttk.Frame(self.right); trow.pack(fill="x", pady=(4, 0))
        self.var_keep = tk.BooleanVar(value=False)
        ttk.Checkbutton(trow, text="Keep previous tracks", variable=self.var_keep, command=self._keep_changed).pack(side="left")
        self.var_rezero = tk.BooleanVar(value=False)                                # 0.8.84: off, the track is drawn where the IMU is in the robot frame
        ttk.Checkbutton(trow, text="Re-zero at home", variable=self.var_rezero, command=self._redraw_track).pack(side="left", padx=(8, 0))
        # the track's own buttons, icon buttons like the toolbar's (0.8.80): Clear tracks, Zoom in / out and Auto zoom of the 3-D view
        self._ibutton(trow, "t_clear", "clear", "Clear tracks", self.clear_tracks).pack(side="left", padx=(10, 3))
        self._ibutton(trow, "t_zoom_in", "zoom_in", "Zoom in", lambda: self._track_zoom(0.5)).pack(side="left", padx=3)
        self._ibutton(trow, "t_zoom_out", "zoom_out", "Zoom out", lambda: self._track_zoom(2.0)).pack(side="left", padx=3)
        self._ibutton(trow, "t_auto", "auto_zoom", "Auto zoom on", self._track_autozoom, "Green.TButton").pack(side="left", padx=3)
        self._ibutton(trow, "t_save", "save_track", "Save track", self._save_track).pack(side="left", padx=(10, 3))
        self._ibutton(trow, "t_load", "load_track", "Load track", self._load_track).pack(side="left", padx=3)          # 0.8.94
        self.btn_unload = ttk.Button(trow, text="x", width=2, command=self._unload_track)                               # shown while a track is loaded
        self.trow = trow
        ttk.Separator(trow, orient="vertical").pack(side="left", fill="y", padx=(8, 5), pady=2)
        for name, label in (("front", "Front"), ("back", "Back"), ("left", "Left"), ("right", "Right"), ("top", "Top"), ("bottom", "Bottom"), ("home", "Home view")):
            self._ibutton(trow, "t_view_" + name, "view_" + name, label, lambda n=name: self.track3d.set_view(n)).pack(side="left", padx=3)
        lrow = ttk.Frame(self.right); lrow.pack(fill="x", pady=(2, 0))
        ttk.Label(lrow, text="IMU mount (mm) X").pack(side="left")
        from . import kinematics as K
        mount = K.model_of(self.app)["imu"]["mount_mm"]                                        # the lever of the arm mode: the robot's IMU mount (0.8.81)
        self.v_lever = [tk.StringVar(value="%g" % float(v)) for v in mount]
        for i, lab in enumerate(("", "Y", "Z")):
            if lab:
                ttk.Label(lrow, text=lab).pack(side="left", padx=(4, 0))
            e = ttk.Entry(lrow, textvariable=self.v_lever[i], width=6); e.pack(side="left", padx=2)
            e.bind("<Return>", lambda ev: self._lever_changed()); e.bind("<FocusOut>", lambda ev: self._lever_changed())
        ttk.Label(lrow, text="(robot frame; the arm mode's lever)", foreground=MUTED).pack(side="left", padx=(4, 0))
        # the g-force table: shown for an IMU while a g-force channel is ticked
        bottom = ttk.Frame(self); self.bottom = bottom; self._bottom_shown = False
        self.stat_labels = {}
        from .gui_sensors import AX_COLORS
        for key, title in (("g", "G force, gravity included (as read)"), ("gl", "G force, gravity removed (linear, the shaker's figure)")):
            lf = ttk.LabelFrame(bottom, text=title, padding=(8, 4)); lf.pack(side="left", fill="x", expand=True, padx=(0, 8))
            ttk.Label(lf, text="", width=7).grid(row=0, column=0)
            for j, (_, head) in enumerate(self.STAT_COLS):
                ttk.Label(lf, text=head, foreground=MUTED, width=9, anchor="e").grid(row=0, column=1 + j)
            ttk.Label(lf, text="unit", foreground=MUTED, width=4).grid(row=0, column=5)
            for i, (ax, name) in enumerate(IT.STAT_AXES):
                ttk.Label(lf, text=name, foreground=AX_COLORS.get(ax.upper(), T.TEXT), font=("TkDefaultFont", 9, "bold")).grid(row=1 + i, column=0, sticky="w")
                for j, (col, _) in enumerate(self.STAT_COLS):
                    lbl = ttk.Label(lf, text="-", width=9, anchor="e", font=("TkFixedFont", 10)); lbl.grid(row=1 + i, column=1 + j, sticky="e")
                    self.stat_labels[(key, ax, col)] = lbl
                ttk.Label(lf, text="g", foreground=MUTED).grid(row=1 + i, column=5)
        self.lbl_since = ttk.Label(bottom, text="", foreground=MUTED, justify="left"); self.lbl_since.pack(side="left", anchor="n")

    # ------------------------------------------------------------------ the sources
    @property
    def kind(self):
        return self.src[0] if self.src else None

    @property
    def is_imu(self):
        return self.kind == "imu"

    # ---- the selection, per source: {"shown": [...], "hidden": [...]}; the list's ticks are the shown signals of the source picked
    def _sid(self):
        return self.source_id(self.src) if self.src else None

    def _default_for(self, src):
        """What a source shows the first time: an IMU its g force, a rotary the default plots, a linear motor the same quantities in
        its own unit (position and velocity in m, m/s; the motor current)."""
        if src[0] == "imu":
            return list(IT.preset(DEFAULT_IMU_GROUP))
        base = list(getattr(self.app, "DEFAULT_PLOTS", ()) or ())
        if src[0] == "motor":
            m = src[1]["master"]
            if (getattr(m, "drive_kind", None) or getattr(m, "motor_type", "rotary")) == "linear":
                names = set(getattr(m, "hist", {}).keys()) | set(getattr(m, "telemetry", {}).keys())
                lin = [n for n in ("actuator__position__m__fxp", "actuator__velocity__mps__fxp", "motor__effort__a__fxp") if n in names]
                if lin:
                    return lin
        return base

    def _entry(self, sid=None):
        sid = self._sid() if sid is None else sid
        if sid is None:
            return {"shown": [], "hidden": []}
        e = self.sel.get(sid)
        if e is None:
            e = self.sel[sid] = {"shown": [], "hidden": []}
        return e

    def _order(self, names, sid=None):
        sid = self._sid() if sid is None else sid
        if sid and sid.startswith("imu:"):
            return [k for k in IT.NAMES if k in names] + [k for k in names if k not in IT.NAMES]
        return sorted(names)

    @property
    def selected(self):
        """The signals plotted for the source picked (its shown list)."""
        return list(self._entry()["shown"]) if self.src else []

    @property
    def sel_motor(self):
        return self.selected if self.kind in ("motor", "all") else []

    @property
    def sel_imu(self):
        return self.selected if self.is_imu else []

    def shown_for(self, src):
        """The shown signals of a source (All motors draws every motor's own)."""
        return list(self.sel.get(self.source_id(src), {}).get("shown", []))

    def _vars(self):
        return self.imu_vars if self.is_imu else self.motor_vars

    def _load_vars(self):
        """The list's ticks follow the source picked (a source seen for the first time starts on its default set)."""
        if self.src is None:
            return
        sid = self._sid(); e = self._entry(sid)
        if sid not in self._seen:
            self._seen.add(sid)
            if not e["shown"] and not e["hidden"]:
                e["shown"] = self._default_for(self.src)
        shown = e["shown"]
        for k, v in self._vars().items():
            v.set(k in shown)
        if self.is_imu:
            for k in shown:
                if k in IT.NAMES and k not in self.imu_vars:
                    self.imu_vars[k] = tk.BooleanVar(value=True)

    @property
    def imu(self):
        return self.src[1] if self.is_imu else None

    @property
    def track(self):
        return self.rec.track if (self.is_imu and self.rec is not None) else None

    @staticmethod
    def motor_label(mo):
        return mo["cfg"].label() if mo.get("cfg") else "node %d" % mo.get("node", 0)

    @staticmethod
    def source_id(src):
        """The source as the selection names it: "motor:<id>", "all" or "imu:<key>"."""
        kind, obj = src
        if kind == "motor":
            cfg = obj.get("cfg")
            return "motor:%s" % (cfg.id if cfg is not None and getattr(cfg, "id", "") else "node %d" % obj.get("node", 0))
        if kind == "imu":
            return "imu:%s" % imu_key(obj)
        return "all"

    def source_label(self, src=None):
        src = src or self.src
        if not src:
            return ""
        kind, obj = src
        return self.motor_label(obj) if kind == "motor" else ("All motors" if kind == "all" else imu_label(obj))

    def _sensors_page(self):
        try:
            from . import config_pages as CP
            return self.app.page_widgets.get(CP.PAGE["sensors"])
        except Exception:
            return None

    def _imus(self):
        page = self._sensors_page()
        imus = list(getattr(page, "imus", []) or []) if page is not None else []
        try:
            from . import config_pages as CP
            lp = self.app.page_widgets.get(CP.PAGE["imu_livox"])
            imus += [i for i in (getattr(lp, "imus", []) or []) if i not in imus]        # the Livox Mid-360's own IMU (0.8.101)
            if getattr(self.app, "livox", None) is not None:                               # a lidar a test connected, the page never opened (0.8.103)
                imus += [i for i in self.app.livox.imus() if i not in imus]
        except Exception:
            pass
        if not imus:
            try:
                imus = S.find_imus(getattr(self.app, "motors", []) or [])
            except Exception:
                imus = []
        return imus

    def refresh(self):
        """The panel is shown (or Rescan): the Sensors page lists its IMUs again when the motors changed since it last looked, then
        the tabs follow."""
        page = self._sensors_page()
        key = tuple(id(mo["master"]) for mo in (getattr(self.app, "motors", []) or []))
        if page is not None and (key != self._page_key or not getattr(page, "imus", [])):
            self._page_key = key
            try:
                page.refresh()
            except Exception as e:
                self.app.log("monitor: IMU list: %s" % e)
        self.refresh_sources()

    def _rescan(self):
        page = self._sensors_page()
        if page is not None:
            try:
                page.refresh()
            except Exception as e:
                self.app.log("monitor: IMU rescan: %s" % e)
        self.refresh_sources()

    def refresh_sources(self):
        """The tabs: the motors, All motors (with more than one), the IMUs. The source shown stays if it is still there."""
        motors = list(getattr(self.app, "motors", []) or [])
        imus = self._imus()
        srcs = [("motor", mo) for mo in motors]
        if len(motors) > 1:
            srcs.append(("all", None))
        srcs.extend(("imu", i) for i in imus)
        self._motors_key = tuple(id(mo["master"]) for mo in motors); self._imus_seen = tuple(id(i) for i in imus)
        ids = [self.source_id(s) for s in srcs]
        if ids == [self.source_id(s) for s in self.sources] and all(a[1] is b[1] for a, b in zip(srcs, self.sources)):
            return
        self._syncing = True
        try:
            for t in self.strip.tabs():
                self.strip.forget(t)
            for s in srcs:
                self.strip.add(ttk.Frame(self.strip), text=self.source_label(s))
        finally:
            self._syncing = False
        self.sources = srcs
        if not srcs:
            self.src = None; self.rec = None; self._fill_signals(); self._show_imu_widgets(False)
            self.lbl_status.configure(text="no source: connect motors (Configure > Connection) or an IMU (Configure > Sensors)", foreground=MUTED)
            self.chart.delete("all"); return
        idx = None
        if self.pending:
            idx = next((k for k, s in enumerate(srcs) if self.source_id(s) == self.pending.get("source")), None)
            if idx is not None:
                sel, self.pending = self.pending, None
                self._show(idx, from_app=True); self._apply_rest(sel); return
        if self.src is not None:
            idx = next((k for k, s in enumerate(srcs) if self.source_id(s) == self.source_id(self.src)), None)
        if idx is None and self.follow_active and motors:
            idx = next((k for k, mo in enumerate(motors) if mo["master"] is getattr(self.app, "master_", None)), 0)
        self._show(idx or 0, from_app=True)

    def _on_tab(self):
        if self._syncing or not self.sources:
            return
        try:
            idx = self.strip.index(self.strip.select())
        except Exception:
            return
        if isinstance(idx, int) and 0 <= idx < len(self.sources):
            self._show(idx)

    def _show(self, idx, from_app=False):
        """Show the source of tab idx: the list, the chart and the IMU widgets follow. from_app: the active motor changed elsewhere
        (or the tabs were rebuilt) - the tab is selected here, and the active motor is not touched."""
        if not (0 <= idx < len(self.sources)):
            return
        src = self.sources[idx]
        try:
            if self.strip.index(self.strip.select()) != idx:
                self._syncing = True
                try:
                    self.strip.select(idx)
                finally:
                    self._syncing = False
        except Exception:
            pass
        same = self.src is not None and src[0] == self.src[0] and src[1] is self.src[1]
        self.src = src
        if src[0] == "imu":
            new = self.rec is None or self.rec.imu is not src[1]
            self.rec = recorder_for(self.app, src[1])
            if new:
                self.app.log("monitor: recording the IMU %s%s" % (self.rec.label, "" if self.rec.has_cal else " (no accelerometer calibration frame on record: the calibrated attitude equals the raw one)"))
            self._follow_model_lever()                                                    # the boxes show this IMU's own mount (0.8.103)
            self.rec.track.set_mode(self._mode()); self.rec.track.set_lever(self._lever()); self.var_keep.set(bool(self.rec.keep))
            self._rec_button()
        else:
            self.rec = None
        self._show_imu_widgets(src[0] == "imu")
        if not same:
            self.frozen_newest = None; self.t_end_offset = 0.0; self.var_live.set(True)
            self._load_vars(); self._fill_signals(); self._apply_current()
        if self.follow_active and src[0] == "motor" and not from_app:
            try:
                self.app._motor_chosen = True
                if src[1]["master"] is not getattr(self.app, "master_", None):
                    self.app.node_tabs.select(idx)
            except Exception:
                pass
        self._redraw()

    def active_motor_changed(self, idx):
        """The application's active motor changed (the developer page follows it; All motors and an IMU stay put)."""
        if self.kind == "motor" and 0 <= idx < len(self.sources) and self.sources[idx][0] == "motor":
            self._show(idx, from_app=True)

    def show_imu(self, imu):
        """The Sensors page's Monitor button (and a test's selection): this IMU's tab."""
        idx = next((k for k, s in enumerate(self.sources) if s[0] == "imu" and (s[1] is imu or imu_key(s[1]) == imu_key(imu))), None)
        if idx is None:
            self.refresh_sources()
            idx = next((k for k, s in enumerate(self.sources) if s[0] == "imu" and imu_key(s[1]) == imu_key(imu)), None)
        if idx is not None:
            self._show(idx, from_app=True)
        return idx is not None

    def _show_imu_widgets(self, on):
        if on and not self._row_imu_shown:
            self.row_imu.pack(anchor="w", fill="x", pady=(4, 0), after=self.row_save)
        elif not on and self._row_imu_shown:
            self.row_imu.pack_forget()
        self._row_imu_shown = bool(on)
        want_right = bool(on and self.var_track3d.get())
        if want_right and not self._right_shown:
            self.split.add(self.right, minsize=220, stretch="never", width=320)
        elif not want_right and self._right_shown:
            self.split.forget(self.right)
        self._right_shown = want_right
        self._show_stats(bool(on and any(k.startswith(("g_", "gl_")) for k in self.selected)))

    # ------------------------------------------------------------------ the signal list
    def units(self):
        """The Settings page's units, as the application holds them (the Units button toggles them): angle deg / rad, length mm / in."""
        return {"angle": getattr(self.app, "units", "deg") or "deg", "length": getattr(self.app, "units_linear", "mm") or "mm"}

    def _drive(self):
        kind, obj = self.src or (None, None)
        if kind == "motor":
            m = obj["master"]
            return getattr(m, "drive_kind", None) or getattr(m, "motor_type", "rotary")
        if kind == "all":
            return getattr(getattr(self.app, "master_", None), "motor_type", "rotary") or "rotary"
        return "rotary"

    def _motor_names(self):
        kind, obj = self.src or (None, None)
        mos = [obj] if kind == "motor" else (list(getattr(self.app, "motors", []) or []) if kind == "all" else [])
        names = set()
        for mo in mos:
            m = mo["master"]
            names.update(getattr(m, "hist", {}).keys()); names.update(getattr(m, "telemetry", {}).keys())
        return names

    def register_signals(self, names):
        """New telemetry fields (in every motor's list); the list is rebuilt when one appears."""
        shown = self._entry()["shown"] if self.kind in ("motor", "all") else []
        new = [k for k in names if k not in self.motor_vars]
        for k in new:
            self.motor_vars[k] = tk.BooleanVar(value=k in shown)
        return bool(new)

    def _group_buttons(self):
        for w in self.groups.winfo_children():
            w.destroy()
        self.group_buttons = {}
        names = [g for g, _ in IMU_GROUPS] if self.is_imu else list(MOTOR_GROUPS)
        cur = self.group_imu if self.is_imu else self.group_motor
        cols = 3
        for i, g in enumerate(names + ["All"]):
            key = "" if g == "All" else g
            b = ttk.Button(self.groups, text=g, width=10, command=lambda k=key: self.set_group(k))
            b.grid(row=i // cols, column=i % cols, sticky="ew", padx=1, pady=1)
            if key == cur:
                b.state(["pressed"]) if hasattr(b, "state") else None
            self.group_buttons[key] = b
        if not self.is_imu:
            ttk.Checkbutton(self.groups, text="raw names", variable=self.var_raw, command=self._fill_signals).grid(row=(len(names) + 1) // cols + 1, column=0, columnspan=2, sticky="w", pady=(2, 0))

    def set_group(self, group, tick=False):
        """A group button lists that group's signals of this source ("": every one) - and nothing else: it never ticks or unticks a
        signal (0.8.81; the group's usual set was ticked before). The ticks are the selection list's business."""
        if self.is_imu:
            self.group_imu = group
        else:
            self.group_motor = group
        self._fill_signals()

    def _fill_signals(self):
        for w in self.inner.winfo_children():
            w.destroy()
        self.checks = {}
        q = self.var_q.get() if getattr(self, "var_q", None) is not None else ""
        self._group_buttons()
        if self.src is None:
            self.lbl_count.configure(text=""); return
        shown = 0
        if self.is_imu:
            units = self.units(); prefixes = dict(IMU_GROUPS).get(self.group_imu, None) if self.group_imu else None
            total = 0
            for group, items in IT.catalog().items():
                items = [d for d in items if (prefixes is None or d["name"].startswith(prefixes))]
                total += len(items)
                items = [d for d in items if matches(q, d["label"] + " " + d["name"] + " " + group)]
                if not items:
                    continue
                lf = ttk.LabelFrame(self.inner, text=group, padding=(6, 2)); lf.pack(fill="x", padx=4, pady=2)
                for d in items:
                    v = self.imu_vars.setdefault(d["name"], tk.BooleanVar(value=d["name"] in self.selected))
                    cb = ttk.Checkbutton(lf, text="%s [%s]" % (d["label"], IT.unit_of(d["name"], units)), variable=v, command=self._changed); cb.pack(anchor="w")
                    self.checks[d["name"]] = cb; shown += 1
            self._units_shown = dict(units)
            self.lbl_count.configure(text=("%d of %d" % (shown, total)) if q else "%d channels" % shown)
        else:
            self.register_signals(self._motor_names())
            drive = self._drive(); raw = bool(self.var_raw.get()); mm = self._master()
            cat = SIG.catalog(self.motor_vars.keys(), drive, q)
            if self.group_motor:
                cat = {c: g for c, g in cat.items() if c == self.group_motor}
            total = sum(len(v) for c, g in SIG.catalog(self.motor_vars.keys(), drive).items() if not self.group_motor or c == self.group_motor for v in g.values())
            for c, groups in cat.items():
                box = ttk.LabelFrame(self.inner, text=c, padding=(6, 2)); box.pack(fill="x", padx=4, pady=2)
                for g, items in groups.items():
                    ttk.Label(box, text=g, foreground=MUTED, font=("TkDefaultFont", 9, "bold")).pack(anchor="w", pady=(4, 0))
                    for d in items:
                        unit = self._disp_unit(mm, d["name"], d["unit"]) if mm is not None else d["unit"]
                        text = d["name"] if raw else d["full"] + (("  [%s]" % unit) if unit else "")
                        cb = ttk.Checkbutton(box, text=text, variable=self.motor_vars[d["name"]], command=self._changed); cb.pack(anchor="w", padx=(8, 0))
                        self._tip(cb, d["full"] if raw else d["name"]); self.checks[d["name"]] = cb; shown += 1
            self.lbl_count.configure(text=("%d of %d" % (shown, total)) if q else "%d signals, %s drive" % (shown, drive))
            self._names_key = frozenset(self.motor_vars)
        if not shown:
            ttk.Label(self.inner, text="No signals match.", foreground=MUTED).pack(anchor="w", padx=8, pady=8)

    def _tip(self, widget, text):
        """The raw field name as a tooltip (the plain name when raw names are shown)."""
        def show(e):
            try:
                t = tk.Toplevel(widget); t.overrideredirect(True); t.geometry("+%d+%d" % (e.x_root + 12, e.y_root + 12))
                ttk.Label(t, text=text, relief="solid", borderwidth=1, padding=3).pack(); widget._tip = t
            except Exception:
                pass
        def hide(e):
            t = getattr(widget, "_tip", None)
            if t is not None:
                try:
                    t.destroy()
                except Exception:
                    pass
                widget._tip = None
        widget.bind("<Enter>", show); widget.bind("<Leave>", hide)

    def _apply_units(self):
        """The units changed: the IMU captions, the chart's band labels and the next CSV follow."""
        units = self.units()
        if units == self._units_shown or not self.is_imu:
            return
        self._units_shown = dict(units)
        for name, cb in self.checks.items():
            cb.configure(text="%s [%s]" % (IT.describe(name)["label"], IT.unit_of(name, units)))

    def _changed(self):
        """A tick in the list: the source's shown list follows (a tick off takes the signal out of the selection; the selection list's
        box hides it instead, keeping it)."""
        if self.src is None:
            return
        e = self._entry(); vars_ = self._vars()
        shown = [k for k in vars_ if vars_[k].get()] + [k for k in e["shown"] if k not in vars_]     # a signal not in the list yet (no telemetry) stays
        e["shown"] = self._order(shown)
        e["hidden"] = [k for k in e["hidden"] if k not in e["shown"]]
        self._apply_current()

    def _apply_current(self):
        """The chart, the g-force table and the selection list follow the selection of the source picked."""
        self.chart.set_names(self.selected)
        if self.is_imu:
            self._show_stats(any(k.startswith(("g_", "gl_")) for k in self.selected))
        self._fill_selpane()

    def set_plots(self, names):
        """Exactly these signals shown for the source picked (a signal not in the list yet is kept: the default set before telemetry)."""
        if self.src is None:
            return
        names = [str(n) for n in names]
        e = self._entry()
        e["shown"] = self._order(names); e["hidden"] = [k for k in e["hidden"] if k not in names]
        for k, v in self._vars().items():
            v.set(k in names)
        if self.is_imu:
            for k in names:
                if k in IT.NAMES and k not in self.imu_vars:
                    self.imu_vars[k] = tk.BooleanVar(value=True)
        self._apply_current()

    def clear_all(self):
        """Clear plots: every signal of every source comes off the selection (the list and the chart empty)."""
        for e in self.sel.values():
            e["shown"] = []; e["hidden"] = []
        for d in (self.motor_vars, self.imu_vars):
            for v in d.values():
                v.set(False)
        self._apply_current()

    # ---- the selection list: every source's selected signals, by category, each shown (ticked), hidden (kept, unticked) or removed (x)
    def _toggle_selpane(self):
        on = bool(self.var_selpane.get())
        if on and not self._selpane_shown:
            self.split.add(self.selpane, before=self.left, minsize=200, width=300, stretch="never")
        elif not on and self._selpane_shown:
            self.split.forget(self.selpane)
        self._selpane_shown = on
        self._fill_selpane()

    def _category_of(self, sid, name):
        if sid.startswith("imu:"):
            return IT.describe(name)["group"] if name in IT.NAMES else "other"
        src = next((s for s in self.sources if self.source_id(s) == sid), None)
        drive = "rotary"
        if src is not None and src[0] == "motor":
            m = src[1]["master"]; drive = getattr(m, "drive_kind", None) or getattr(m, "motor_type", "rotary")
        d = SIG.describe(name, drive)
        return "%s / %s" % (d["category"], d["group"]) if d.get("group") else d["category"]

    def _label_of(self, sid, name):
        if sid.startswith("imu:"):
            return IT.describe(name)["label"] if name in IT.NAMES else name
        return SIG.describe(name, "rotary")["full"] or name

    def _fill_selpane(self):
        if not self._selpane_shown:
            return
        for w in self.selinner.winfo_children():
            w.destroy()
        shown_any = False
        for sid, e in self.sel.items():
            names = list(e["shown"]) + [k for k in e["hidden"] if k not in e["shown"]]
            if not names:
                continue
            shown_any = True
            src = next((s for s in self.sources if self.source_id(s) == sid), None)
            title = self.source_label(src) if src is not None else "%s (not connected)" % sid
            lf = ttk.LabelFrame(self.selinner, text=title, padding=(6, 2)); lf.pack(fill="x", padx=4, pady=2)
            cats = {}
            for n in self._order(names, sid):
                cats.setdefault(self._category_of(sid, n), []).append(n)
            for cat, items in cats.items():
                ttk.Label(lf, text=cat, foreground=MUTED, font=("TkDefaultFont", 9, "bold")).pack(anchor="w", pady=(4, 0))
                for n in items:
                    row = ttk.Frame(lf); row.pack(fill="x")
                    v = tk.BooleanVar(value=n in e["shown"])
                    ttk.Checkbutton(row, text=self._label_of(sid, n), variable=v, command=lambda sid=sid, n=n, v=v: self._sel_toggle(sid, n, bool(v.get()))).pack(side="left", padx=(8, 0))
                    ttk.Button(row, text="\u2715", width=2, command=lambda sid=sid, n=n: self._sel_remove(sid, n)).pack(side="right", padx=(0, 2))
        if not shown_any:
            ttk.Label(self.selinner, text="No signals selected.\nTick signals in the list, or press a group button.", foreground=MUTED, justify="left").pack(anchor="w", padx=8, pady=8)
        self.lbl_selcount.configure(text="%d shown, %d hidden" % (sum(len(e["shown"]) for e in self.sel.values()), sum(len(e["hidden"]) for e in self.sel.values())))

    def _sel_toggle(self, sid, name, shown):
        """The selection list's box: ticked, the signal is plotted; unticked, it is hidden - kept in the selection, off the chart."""
        e = self._entry(sid)
        if shown:
            if name not in e["shown"]:
                e["shown"] = self._order(e["shown"] + [name], sid)
            e["hidden"] = [k for k in e["hidden"] if k != name]
        else:
            e["shown"] = [k for k in e["shown"] if k != name]
            if name not in e["hidden"]:
                e["hidden"].append(name)
        if sid == self._sid() and name in self._vars():
            self._vars()[name].set(shown)
        self._apply_current()

    def _sel_remove(self, sid, name):
        """The selection list's x: the signal comes off the selection of that source."""
        e = self._entry(sid)
        e["shown"] = [k for k in e["shown"] if k != name]; e["hidden"] = [k for k in e["hidden"] if k != name]
        if sid == self._sid() and name in self._vars():
            self._vars()[name].set(False)
        self._apply_current()

    def _show_stats(self, on):
        """The g-force table appears with the g-force channels of an IMU and goes when none is plotted."""
        if on and not self._bottom_shown:
            self.bottom.pack(fill="x", pady=(6, 0))
        elif not on and self._bottom_shown:
            self.bottom.pack_forget()
        self._bottom_shown = bool(on)

    # ------------------------------------------------------------------ the IMU's controls
    def _rec_button(self):
        on = self.rec is not None and self.rec.running
        self._set_ibutton("rec", "stop" if on else "record", "Stop recording" if on else "Start recording", "Red.TButton" if on else "Green.TButton")

    def _toggle_record(self):
        if self.rec is None:
            return
        if self.rec.running:
            self.rec.stop()
        else:
            self.rec.start()
        self._rec_button()

    def _reset(self):
        if self.rec is not None:
            self.rec.keep = bool(self.var_keep.get()); self.rec.reset(); self.frozen_newest = None
            self.lbl_since.configure(text="hold the IMU still for half a second: the bias is being measured")

    def _save_track(self):
        """Save track: the track being drawn (and the simulator's true path) to tracks/<date_time>_<system>_track.<ext> in the format the
        Settings page chooses (trackfile.FORMATS), robot frame, mm; a file dialog with that name filled in, so it can be changed (0.8.92)."""
        from . import trackfile as TF
        from . import appsettings as A
        if self.rec is None:
            return
        fmt = A.get("track_format")
        try:
            sysname = os.path.splitext(os.path.basename(getattr(self.app.syscfg, "path", "") or ""))[0] or "no_system"
        except Exception:
            sysname = "no_system"
        d = self.app._data_dir("tracks")
        name = "%s_%s_track.%s" % (time.strftime("%Y%m%d_%H%M%S"), sysname, TF.FORMATS[fmt]["ext"])
        from tkinter import filedialog
        path = filedialog.asksaveasfilename(defaultextension="." + TF.FORMATS[fmt]["ext"], initialdir=d, initialfile=name,
                                            filetypes=[(TF.FORMATS[fmt]["label"], "*." + TF.FORMATS[fmt]["ext"]), ("All files", "*")])   # 0.8.92: the name can be changed
        if not path:
            return
        try:
            n, truth = save_track_file(self.app, self.rec, path, fmt, rezero=bool(self.var_rezero.get()), lever_mm=self._lever_mm())
        except Exception as e:
            self.app.log("track not saved: %s" % e); return
        self.app.log("saved %d track points%s to %s (%s)" % (n, (" + the simulator's true path" if truth else ""), path, TF.FORMATS[fmt]["label"]))
        try:
            self.app._saved_note(self.trow, path)
        except Exception:
            pass

    def _align(self):
        """Align mount: measure how the IMU sits on its link from the motion recorded (Find Home All turns the hip and the bow) and write
        it into the configuration's robot model; the arm mode's track then comes out in the robot frame (0.8.85)."""
        if self.rec is None:
            return
        res = self.rec.align()
        if res is None:
            self.app.log("align: not enough motion yet - run Find Home All (the hip and the bow both turn), then press Align again")
            try:
                self.lbl_rec.configure(text="align: run Find Home All first (two different turns are needed)", foreground=BAD)
            except Exception:
                pass
            return
        self.app.log("align: mount roll %.1f pitch %.1f yaw %.1f deg from turns of %.0f and %.0f deg (spread %.1f deg); written to the robot model - Save System Config to keep it"
                     % (res["mount_rpy_deg"][0], res["mount_rpy_deg"][1], res["mount_rpy_deg"][2], res["turns"][0], res["turns"][1], res["residual_deg"]))
        try:
            self.app._set_cfg_dirty()
        except Exception:
            pass

    def _track_origin(self):
        """Where the track's zero is in the robot frame, tracker-frame meters: the IMU's mount from the kinematic chain, so the track is
        drawn where the IMU is - the origin at the hip rotary's center of rotation (0.8.84); 0 with Re-zero at home ticked."""
        if self.var_rezero.get():
            return (0.0, 0.0, 0.0)
        from .kinematics import robot_to_track
        try:
            return tuple(v / 1000.0 for v in robot_to_track(self._model()["imu"]["mount_mm"]))
        except Exception:
            return (0.0, 0.0, 0.0)

    def _redraw_track(self):
        """The 3-D track from the recorder: the estimate, the kept tracks and the simulator's true path, all shifted to the origin chosen."""
        lname, lpts = self.loaded_track if self.loaded_track else ("", [])
        if self.rec is None:
            self.track3d.draw([], kept=(), loaded=lpts, loaded_label=lname); return
        ox, oy, oz = self._track_origin()
        sh = (lambda pts: [(x + ox, y + oy, z + oz) for x, y, z in pts]) if (ox or oy or oz) else (lambda pts: pts)
        self.track3d.draw(sh(self.rec.points()), kept=[sh(k) for k in self.rec.kept], truth=sh(self.rec.truth()), origin_shown=not self.var_rezero.get(),
                          loaded=lpts, loaded_label=lname)

    def clear_tracks(self, reset=False):
        """Clear tracks: the live tracks go (a loaded file stays until its x is pressed, so a run can be drawn over it again)."""
        if self.rec is not None:
            self.rec.clear_tracks(reset)
        self._redraw_track()

    def _load_track(self):
        """Load track (0.8.94): a saved track file - csv, TUM txt, ply or pcd, as Save track writes them, or one replayed by
        tools/retrack.py - drawn in amber under the live track, as its file has it (the robot frame about the file's origin), so the
        run being drawn can be laid over a saved one: the simulator's Find Home over the rig's. The x beside the button takes it off."""
        import os
        from tkinter import filedialog
        from . import trackfile as TF
        from .kinematics import robot_to_track
        d = self.app._data_dir("tracks")
        path = filedialog.askopenfilename(initialdir=d, filetypes=[("Track files", "*.csv *.txt *.ply *.pcd"), ("All files", "*")])
        if not path:
            return
        try:
            rows, truth, meta = TF.load(path)
        except Exception as e:
            self.app.log("load track: %s: %s" % (os.path.basename(path), e)); return
        pts = [tuple(robot_to_track((x / 1000.0, y / 1000.0, z / 1000.0))) for _, x, y, z in rows]      # the file is the robot frame, mm; the view takes the tracker frame, m
        name = os.path.basename(path)
        self.loaded_track = ("%s (%d points%s)" % (name, len(pts), (", mount %s" % meta["mount_rpy_deg"].split(" (")[0]) if meta.get("mount_rpy_deg") else ""), pts)
        self.app.log("load track: %s: %d points%s%s" % (name, len(pts), (", %d true" % len(truth)) if truth else "", (", " + ", ".join("%s %s" % (k, meta[k]) for k in ("system", "mode", "lever_mm", "mount_rpy_deg") if k in meta)) if meta else ""))
        self._show_loaded(); self.track3d.auto = True; self.track3d.ext = None; self._redraw_track()

    def _unload_track(self):
        self.loaded_track = None; self._show_loaded(); self._redraw_track()

    def _show_loaded(self):
        """The x that takes the loaded track off: shown only while one is loaded."""
        b = getattr(self, "btn_unload", None)
        if b is None:
            return
        if self.loaded_track:
            b.pack(side="left", padx=(0, 3), after=self.ibuttons["t_load"][0].master)
        else:
            b.pack_forget()

    def _track_zoom(self, factor):
        """Zoom in / out of the 3-D track: the view holds that width (Auto zoom goes off) until Auto zoom is pressed again."""
        self.track3d.zoom(factor)
        self._set_ibutton("t_auto", "auto_zoom", "Auto zoom off", "TButton")
        self._redraw_track()

    def _track_autozoom(self):
        on = not self.track3d.auto
        self.track3d.set_auto(on)
        self._set_ibutton("t_auto", "auto_zoom", "Auto zoom on" if on else "Auto zoom off", "Green.TButton" if on else "TButton")
        self._redraw_track()

    def _keep_changed(self):
        if self.rec is not None:
            self.rec.keep = bool(self.var_keep.get())

    def _mode(self):
        return (self.var_mode.get() or "shaker").split(" ")[0]

    def _mode_changed(self):
        if self.rec is not None:
            self.rec.track.set_mode(self._mode()); self._lever_changed()

    def _model(self):
        """The robot model as the IMU shown sees it: its own mount in "imu" (kinematics.model_for; 0.8.103)."""
        from .kinematics import model_for
        rec = getattr(self, "rec", None)
        return model_for(self.app, rec.imu if rec is not None else None)

    def _lever_mm(self):
        """The IMU mount as typed, mm in the robot frame."""
        out = []
        for v in self.v_lever:
            try:
                out.append(float(v.get()))
            except (ValueError, tk.TclError):
                out.append(0.0)
        return out

    def _lever(self):
        """The arm mode's lever for the tracker: the mount in the tracker's world frame, m."""
        from .kinematics import robot_to_track
        return [v / 1000.0 for v in robot_to_track(self._lever_mm())]

    def _lever_changed(self):
        if self.rec is not None and self.rec.track.lever != self._lever():
            self.rec.track.set_lever(self._lever())

    def _follow_model_lever(self):
        """The IMU mount boxes follow the loaded configuration's robot model when it changes (0.8.95: a configuration loaded after the
        Monitor opened, or Align / Save orientation rewriting the model)."""
        try:
            want = [float(v) for v in self._model()["imu"]["mount_mm"]]
        except Exception:
            return
        if want != getattr(self, "_model_lever", None):
            self._model_lever = want
            if any(abs(a - b) > 1e-6 for a, b in zip(self._lever_mm(), want)):
                for v, x in zip(self.v_lever, want):
                    v.set("%g" % x)
                self._lever_changed()

    def _track_toggle(self):
        self._show_imu_widgets(self.is_imu)

    # ------------------------------------------------------------------ the selection (the system configuration, a test)
    def selection(self):
        """The Monitor's choices as the system configuration and a test carry them."""
        if self.src is None:
            return {}
        d = {"source": self.source_id(self.src), "signals": list(self.selected), "group": self.group_imu if self.is_imu else self.group_motor,
             "selections": {sid: {"shown": list(e["shown"]), "hidden": list(e["hidden"])} for sid, e in self.sel.items() if e["shown"] or e["hidden"]},
             "selection_list": bool(self.var_selpane.get())}
        try:
            d["window_s"] = float(self.var_win.get())
        except (ValueError, tk.TclError):
            pass
        if self.is_imu:
            d["track_mode"] = self._mode(); d["lever_mm"] = [round(v, 3) for v in self._lever_mm()]; d["keep_tracks"] = bool(self.var_keep.get()); d["track_3d"] = bool(self.var_track3d.get()); d["track_rezero"] = bool(self.var_rezero.get())
        return d

    def apply_selection(self, d):
        """Show what a selection names; a source not listed yet (a motor before it connects) is applied when it appears."""
        if not d or not isinstance(d, dict):
            return False
        idx = next((k for k, s in enumerate(self.sources) if self.source_id(s) == d.get("source")), None)
        if idx is None:
            self.pending = dict(d); return False
        self._show(idx, from_app=True); self._apply_rest(d); return True

    def _apply_rest(self, d):
        try:
            if d.get("window_s"):
                self.var_win.set(max(0.05, min(IT.KEEP_S, float(d["window_s"]))))
        except (ValueError, TypeError, tk.TclError):
            pass
        if self.is_imu:
            mode = str(d.get("track_mode", "") or "")
            for m in TRACK_MODES:
                if m.startswith(mode):
                    self.cmb_mode.set(m); self.var_mode.set(m)
            lever = d.get("lever_mm")                                                              # 0.8.95: the boxes follow the configuration's robot model;
            if isinstance(lever, (list, tuple)) and len(lever) == 3:                              # a saved lever that differs is not used (a stale +150 mirrored
                try:                                                                               # the hip's arc to +Z)
                    want = [float(v) for v in self._model()["imu"]["mount_mm"]]
                except Exception:
                    want = None
                if want is not None and any(abs(float(a) - b) > 1e-6 for a, b in zip(lever, want)):
                    self.app.log("IMU mount boxes follow the configuration's robot model %s mm; the saved %s is not used" % ([round(v, 1) for v in want], [round(float(v), 1) for v in lever]))
                else:
                    for v, x in zip(self.v_lever, lever):
                        v.set("%g" % float(x))
            if "keep_tracks" in d:
                self.var_keep.set(bool(d["keep_tracks"])); self._keep_changed()
            if "track_3d" in d:
                self.var_track3d.set(bool(d["track_3d"]))
            if "track_rezero" in d:
                self.var_rezero.set(bool(d["track_rezero"]))
            self._mode_changed(); self._track_toggle()
        group = d.get("group")
        if isinstance(group, str):
            self.set_group(group, tick=False)
        sels = d.get("selections")
        if isinstance(sels, dict):                                                  # every source's selection (0.8.80)
            for sid, e in sels.items():
                if isinstance(e, dict):
                    self.sel[str(sid)] = {"shown": [str(k) for k in (e.get("shown") or [])], "hidden": [str(k) for k in (e.get("hidden") or [])]}
            self._load_vars(); self._apply_current()
        sig = d.get("signals")
        if isinstance(sig, (list, tuple)) and not isinstance(sels, dict):
            self.set_plots([str(s) for s in sig])
        if "selection_list" in d:
            self.var_selpane.set(bool(d["selection_list"])); self._toggle_selpane()
        self._redraw()

    def describe_selection(self, d=None):
        """One line for a selection (the test editor, the log)."""
        d = self.selection() if d is None else d
        if not d:
            return "nothing selected"
        src = d.get("source", "")
        label = next((self.source_label(s) for s in self.sources if self.source_id(s) == src), src)
        sig = d.get("signals") or []
        others = [sid for sid, e in (d.get("selections") or {}).items() if sid != src and (e.get("shown") or e.get("hidden"))]
        more = ("; +%d other source%s" % (len(others), "" if len(others) == 1 else "s")) if others else ""
        return "%s: %s%s%s" % (label, ", ".join(sig[:6]) + (" ..." if len(sig) > 6 else "") or "no signals", (", %g s window" % d["window_s"]) if d.get("window_s") else "", more)

    def _selected_test(self):
        """The test chosen in the Test page's list (None when none is)."""
        try:
            return self.app._selected_test()
        except Exception:
            return None

    def _sync_save_test(self):
        """Save to Test is enabled while a test is chosen in the Test page's list, grey otherwise (checked on the tick)."""
        on = self._selected_test() is not None
        if on != self._test_enabled:
            self._test_enabled = on
            try:
                self.btn_save_test.state(["!disabled"] if on else ["disabled"])
                b, lbl, _ = self.ibuttons["save_test"]
                img = self.app._icon("save_test", dim=not on)
                if img is not None:
                    b.configure(image=img)
            except Exception:
                pass

    def _save_to_test(self):
        """Save to Test: the Monitor's selection written into the test chosen in the Test page's list (Test.monitor), so the test
        applies it when it runs."""
        t = self._selected_test()
        if t is None:
            self.lbl_status.configure(text="no test chosen: pick one in the Test page's list", foreground=MUTED); return
        sel = self.selection()
        if not sel:
            self.lbl_status.configure(text="nothing to save: pick a source", foreground=MUTED); return
        try:
            t.monitor = dict(sel); t.save()
        except Exception as e:
            self.app.log("monitor: Save to Test %s: %s" % (t.test_id, e)); self.lbl_status.configure(text="Save to Test: %s" % e, foreground=BAD); return
        self.app.log("monitor: selection saved into test %s - %s" % (t.test_id, self.describe_selection(sel)))
        self.lbl_status.configure(text="saved into test %s" % t.test_id, foreground=OK)
        try:
            self.app._saved_note(self.row_save, t.path())
        except Exception:
            pass

    def _save_syscfg(self):
        """Save System Config here: the Monitor's selection goes into the configuration, then the whole configuration is written."""
        cfg = getattr(self.app, "syscfg", None)
        if cfg is not None and hasattr(cfg, "monitor"):
            cfg.monitor = self.selection()
        if not getattr(self.app, "motors", None):
            self.lbl_status.configure(text="no motors selected: no system configuration to save", foreground=MUTED); return
        self.app._save_syscfg()

    # ------------------------------------------------------------------ the plot
    def _window_changed(self):
        try:
            float(self.var_win.get())
        except (ValueError, tk.TclError):
            self.var_win.set(10.0)
        self._redraw()

    def _toggle_plot(self):
        """Stop freezes the display (the recording goes on); the scrollbar then pans through everything kept. Run returns to the live edge."""
        self.plot_running = not self.plot_running
        self.chart.stopped = not self.plot_running
        self._set_ibutton("run", "pause" if self.plot_running else "play", "Stop plot" if self.plot_running else "Run plot")
        if self.plot_running:
            self.frozen_newest = None; self._go_live()
        else:
            self.frozen_newest = self._newest(); self._redraw()

    def _toggle_autozoom(self):
        """Auto zoom: on (green), every band fits its visible data on each draw; off, each band holds the range it shows now."""
        self.auto_zoom = not self.auto_zoom
        self.chart.set_autoscale(self.auto_zoom)
        self._set_ibutton("auto_zoom", "auto_zoom", "Auto zoom on" if self.auto_zoom else "Auto zoom off", "Green.TButton" if self.auto_zoom else "TButton")
        self._redraw()

    def _go_live(self):
        self.var_live.set(True); self.t_end_offset = 0.0; self._redraw()

    def _zoom(self, factor):
        try:
            win = float(self.var_win.get())
        except (ValueError, tk.TclError):
            win = 10.0
        self.var_win.set(round(max(0.05, min(IT.KEEP_S, win * factor)), 3)); self._redraw()

    def _master(self):
        kind, obj = self.src or (None, None)
        if kind == "motor":
            return obj["master"]
        if kind == "all":
            return getattr(self.app, "master_", None)
        return None

    def _newest(self):
        if self.is_imu:
            return self.rec.track.hist.newest_t() if self.rec is not None else None
        m = self._master()
        ht = getattr(m, "hist_t", None)
        return ht[-1] if ht else None

    def _span(self):
        if self.is_imu:
            return max(self.rec.track.history_span_s(), 1e-6) if self.rec is not None else 1e-6
        m = self._master()
        return max(m.history_span_s(), 1e-6) if m is not None and getattr(m, "running", False) else 1e-6

    def _xscroll(self, *args):
        span = self._span()
        try:
            win = float(self.var_win.get())
        except (ValueError, tk.TclError):
            win = 10.0
        if args[0] == "moveto":
            frac = float(args[1])
        else:
            cur = self.xscroll.get()[0]
            frac = cur + float(args[1]) * (win / span) * (0.1 if args[2] == "units" else 1.0)
        frac = max(0.0, min(1.0 - win / span if span > win else 0.0, frac))
        self.t_end_offset = max(0.0, span - win - frac * span)
        self.var_live.set(False); self._redraw()

    def _redraw(self):
        kind, obj = self.src or (None, None)
        if kind is None:
            self.chart.delete("all"); return
        try:
            win = max(0.05, float(self.var_win.get()))
        except (ValueError, tk.TclError):
            win = 10.0
        if self.var_live.get() and self.plot_running:
            self.t_end_offset = 0.0
        offset = self.t_end_offset
        newest = self._newest()
        if not self.plot_running and self.frozen_newest is not None and newest is not None:
            offset += max(0.0, newest - self.frozen_newest)                   # the recording keeps going; the frozen view stays still
        if kind == "imu":
            if self.rec is None:
                self.chart.delete("all"); return
            sel = self.selected
            if self.chart.names != sel:
                self.chart.set_names(sel)
            units = self.units()
            t_rel, series = self.rec.track.history_window(sel, offset, win, units=units)
            self.chart.display_names = {k: "%s [%s]" % (IT.describe(k)["label"], IT.unit_of(k, units)) for k in sel}
            self.chart.draw(t_rel, series, win, offset)
        elif kind == "all":
            # every motor's selected signals, overlaid by name: one band per (motor, signal), each series on its own clock
            names, series, disp = [], {}, {}
            for mo in getattr(self.app, "motors", []) or []:
                mm = mo["master"]
                if not getattr(mm, "running", False):
                    continue
                lab = self.motor_label(mo)
                wanted = [k for k in self.shown_for(("motor", mo)) if k in mm.hist or k in mm.telemetry]      # each motor's own selection
                tr, ser = mm.history_window(wanted, offset, win)
                for k in wanted:
                    key = "%s: %s" % (lab, k)
                    names.append(key)
                    series[key] = (tr, [self.app._disp_value_for(mm, k, v) for v in ser.get(k, [])])
                    disp[key] = "%s  %s" % (lab, self._caption(mm, k))
            if self.chart.names != names:
                self.chart.set_names(names)
            self.chart.display_names = disp
            self.chart.draw([], series, win, offset)
        else:
            m = obj["master"]
            if not getattr(m, "running", False):
                self.chart.delete("all"); self.lbl_status.configure(text="%s is not running" % self.motor_label(obj), foreground=MUTED); return
            sel = self.selected
            if self.chart.names != sel:
                self.chart.set_names(sel)
            t_rel, series = m.history_window(sel, offset, win)
            series = {k: [self.app._disp_value_for(m, k, v) for v in vals] for k, vals in series.items()}
            self.chart.display_names = {k: self._caption(m, k) for k in sel}
            self.chart.draw(t_rel, series, win, offset)
        span = self._span()
        if span > win:
            lo = (span - win - self.t_end_offset) / span; self.xscroll.set(lo, lo + win / span)
        else:
            self.xscroll.set(0.0, 1.0)

    def _disp_unit(self, m, name, unit):
        """The unit a motor signal is shown in: the Settings page's (deg / rad, mm / in, "from ctr" for a position) for the converted
        quantities, the field's own otherwise."""
        try:
            disp = self.app._disp_name_for(m, name)                              # "name [unit]" for the converted quantities, the name otherwise
        except Exception:
            disp = name
        if disp.startswith(name) and len(disp) > len(name):
            return disp[len(name):].strip().strip("[]")
        return unit or ""

    def _caption(self, m, name):
        """A motor signal's caption on the chart and the values line: its full name (the variant told apart) and the display unit."""
        d = SIG.describe(name, getattr(m, "drive_kind", None) or getattr(m, "motor_type", "rotary"))
        unit = self._disp_unit(m, name, d["unit"])
        return ("%s %s" % (d["full"], ("[%s]" % unit) if unit else "")).strip()

    def _values_line(self):
        kind, obj = self.src or (None, None)
        if kind == "motor":
            m = obj["master"]; t = getattr(m, "telemetry", {}) or {}
            return "   ".join("%s = %s" % (self._caption(m, k), ("%.4f" % self.app._disp_value_for(m, k, t[k])) if isinstance(t.get(k), float) else str(t.get(k, "-"))) for k in self.selected)
        if kind == "imu" and self.rec is not None and self.selected:
            sel = [k for k in self.selected if k in IT.NAMES]
            units = self.units(); last = self.rec.track.hist.last(sel)
            return "   ".join("%s = %s" % (IT.describe(k)["label"], ("%.4f %s" % (last[k] * IT.factor_of(k, units), IT.unit_of(k, units))) if last[k] == last[k] else "-") for k in sel)
        return ""

    def _tick(self):
        if self._closed:
            return
        period = 100
        self._ticks += 1
        try:
            if self.winfo_ismapped():
                now = time.monotonic()
                if now - self._last_sources > 1.0:
                    self._last_sources = now
                    self._sync_save_test()
                    motors = getattr(self.app, "motors", []) or []
                    page = self._sensors_page()
                    imus = tuple(id(i) for i in (getattr(page, "imus", []) or [])) if page is not None else self._imus_seen
                    try:                                                      # 0.8.118: a lidar connected after the Monitor opened (a test's lidar_connect) gets its tab too
                        lx = getattr(self.app, "livox", None)
                        extra = tuple(id(i) for i in lx.imus()) if lx is not None else ()
                        if extra and page is not None:
                            imus = imus + tuple(i for i in extra if i not in imus)
                            if any(i not in (self._imus_seen or ()) for i in extra):
                                self.refresh_sources(); imus = self._imus_seen
                    except Exception:
                        pass
                    if tuple(id(mo["master"]) for mo in motors) != self._motors_key:
                        self.refresh()                                        # the motors changed: the Sensors page lists their IMUs again
                    elif imus != self._imus_seen and imus:
                        self.refresh_sources()
                    elif not any(s[0] == "imu" for s in self.sources) and now - self._last_rescan > 3.0:
                        self._last_rescan = now; self.refresh()
                kind = self.kind
                if kind in ("motor", "all"):
                    period = 50
                    if self.register_signals(self._motor_names()):
                        self._fill_signals()
                elif kind == "imu":
                    self._apply_units()
                self._redraw()
                self.lbl_values.configure(text=self._values_line())
                if kind == "imu" and self.rec is not None:
                    self._follow_model_lever()
                    tr = self.rec.track
                    if self._bottom_shown:
                        tab = tr.stat_table()
                        for key in ("g", "gl"):
                            for ax, _ in IT.STAT_AXES:
                                st = tab[key][ax]
                                for col, _ in self.STAT_COLS:
                                    v = st[col]
                                    self.stat_labels[(key, ax, col)].configure(text=("%+.3f" % v) if v == v else "-")
                    if self._right_shown and (self._ticks % 2 == 1):               # the 3-D track at 5 Hz (0.8.94): half the tick's work
                        self._redraw_track()
                    if tr.reset_t is not None:
                        since = time.monotonic() - tr.reset_t
                        self.lbl_since.configure(text="statistics since Reset, %.0f s ago\n%d samples kept, %.1f s\nvelocity and position: %s" % (since, tr.samples, tr.history_span_s(),
                                                 "the lever turned by the attitude (arm)" if tr.mode == "arm" else ("held, the IMU is still" if tr.still else ("leaky (shaker)" if tr.mode == "shaker" else "integrated: they drift"))))
                    st = ("recording" if tr.running else "stopped") + (", streaming" if tr.ok else ", NO DATA") + (", still" if tr.still else ", moving") + ((" - " + tr.error) if tr.error and not tr.ok else "")
                    bad = not tr.ok
                    if tr.mount_err_deg is not None and tr.ok:                     # the mount check (0.8.85): gravity as the IMU sees it against the model
                        if tr.mount_err_deg > 10.0:
                            st += "; mount MISMATCH %.0f deg: press Align mount (or set mount_rpy_deg)" % tr.mount_err_deg; bad = True
                        else:
                            st += "; mount agrees (%.0f deg)" % tr.mount_err_deg
                    if tr.mode == "arm" and self.app.motors:
                        from .kinematics import unhomed_motors
                        uh = unhomed_motors(self.app)
                        if uh:
                            st += "; not homed: %s (taken as at home - Find Home All)" % ", ".join(uh); bad = True
                    self.rec.sync_model()
                    self.lbl_rec.configure(text=st, foreground=BAD if bad else OK)
                    self.lbl_status.configure(text="%d channel(s)" % len(self.selected), foreground=MUTED)
                elif kind in ("motor", "all"):
                    m = self._master()
                    if m is not None and getattr(m, "running", False):
                        self.lbl_status.configure(text="%s: %d signal(s); 400 Hz, drawn at 20 Hz, 120 s kept" % (self.source_label(), len(self.selected)), foreground=MUTED)
        except Exception as e:
            try:
                self.lbl_status.configure(text="monitor: %s" % e, foreground=BAD)
            except Exception:
                pass
        finally:
            self.after(period, self._tick)

    def _save_csv(self):
        from tkinter import filedialog
        kind, obj = self.src or (None, None)
        if kind == "imu" and self.rec is not None:
            tr = self.rec.track; units = self.units()
            path = filedialog.asksaveasfilename(defaultextension=".csv", initialdir=self.app._data_dir("monitor_data"), initialfile="axondrive_imu_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))
            if not path:
                return
            def work():
                n = tr.save_history_csv(path, units=units)
                self.app.ui_call(lambda: self.app.log("saved %d IMU samples (%.1f s) to %s" % (n, tr.history_span_s(), path)))
                self.app.ui_call(lambda: self.app._saved_note(self.row_save, path))
        elif kind in ("motor", "all"):
            m = self._master()
            if m is None or not getattr(m, "running", False):
                return
            path = filedialog.asksaveasfilename(defaultextension=".csv", initialdir=self.app._data_dir("monitor_data"), initialfile="axondrive_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))
            if not path:
                return
            def work():
                from . import axon_defs as D
                n = m.save_history_csv(path)
                self.app.ui_call(lambda: self.app.log("saved %d samples (%.1f s at 400 Hz) to %s (angles in radians, absolute; the display conversion is not applied to the CSV)" % (n, n * D.CYCLE_PERIOD_S, path)))
                self.app.ui_call(lambda: self.app._saved_note(self.row_save, path))
        else:
            return
        threading.Thread(target=work, daemon=True).start()

    def close(self):
        """The window closes: the panel stops drawing; the recordings belong to the application and go on."""
        self._closed = True
