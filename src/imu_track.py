"""The IMU recorder behind the Analyze window's IMU view: samples one IMU (a board's, a VN-100 on USB, the simulated one), works out
the channels the operator plots and keeps them in a two-minute history with the same window / span / CSV interface as a motor master's,
so the Analyze page plots them with its strip chart. Standard library only, no Tk: a thread samples, the page reads.

The channels, from one reading (rpy as the IMU reports it, accel, gyro) and the reference frame the IMU stores:
- attitude, zero corrected: pitch / roll / yaw as the IMU reports them - through the reference frame it stores, which holds the
  accelerometer calibration and the zero attitude (tare)
- attitude, calibrated but not zeroed: the reported attitude with the zero taken back out, when the frame the accelerometer
  calibration wrote is known (the Sensors page records it); otherwise the same as the raw attitude
- attitude, raw: in the sensor's own axes, nothing stored applied (R_raw = R_reported * C, C the stored frame)
- the angular velocity (the rate as read) and the angular acceleration (the rate's slope over a few samples); the acceleration as read;
  the g force per axis and of the vector, gravity included (the accelerometer's reading in g: 1 g on z
  at rest, with the sign the sensor uses) and gravity removed (the linear part: 0 at rest - the shaker table's figure); the linear acceleration in the world frame
  (x forward, y right, z down), its integral the velocity and that one's integral the position: a strapdown dead reckoning from the
  reported attitude, with the bias measured over the first half second after a Reset (hold the IMU still then), which drifts as any
  such estimate does; so when the IMU is still (small rate, steady acceleration for 0.3 s) the velocity is held at zero and the bias
  follows the reading, and in the shaker mode (the default) the velocity and position leak back toward zero with a 0.3 s time
  constant - a vibration above about 2 Hz shows at its amplitude, a drift dies away. The free mode integrates plainly - Reset it
  before a run
- statistics (instantaneous, minimum, maximum, average) of the g forces since the last Reset.
- the arm mode: for an IMU riding on a joint (the RCM fixture on the arm) the position is the lever from the joint turned by the
  reported attitude, from where it was at Reset: p = R L - R0 L. A slow swing of a few degrees is far below what the accelerometer
  can resolve, but the attitude measures it well, so the track repeats move for move - which is what a repeatability test needs.
Angles are kept in degrees and lengths in meters; the way out converts to the Settings page's units (angle deg / rad, length mm / in).
"""
import csv
import collections
import math
import threading
import time
from collections import deque
from typing import Dict, List, Optional

from . import sensors as S

BIAS_S = 0.5                         # the linear acceleration is averaged this long after a Reset and taken as the bias
STILL_S = 0.3                        # the IMU counts as still when, over this long, the rate stays under STILL_RATE and the linear
STILL_RATE = 2.0                     #   acceleration varies less than STILL_ACC (deg/s, m/s2): then the velocity is held at zero
STILL_ACC = 0.25                     #   and stays within STILL_ACC of the bias (a steady push is not stillness): then the velocity is
                                     #   held at zero (a zero-velocity update) and the bias follows the linear acceleration (a 1 s average)
BIAS_FOLLOW_S = 1.0
SHAKER_LEAK_S = 0.3                  # in the shaker mode the velocity and position leak with this time constant (a 0.5 Hz high-pass,
                                     #   twice): a vibration above about 2 Hz comes through whole (5 Hz: 99 %, 1 Hz: 78 %), a drift dies away
MODES = ("shaker", "free", "arm")    # shaker: vibration about a point (leaky, the still position is the origin); free: plain dead reckoning;
                                     # arm: the IMU on a lever from a joint - the position is the attitude turning the lever (p = R L - R0 L),
                                     # which repeats move for move, where the accelerometer cannot resolve a slow swing at all
LEVER_DEFAULT = (0.3, 0.0, 0.0)      # the lever from the joint to the IMU, in the IMU's reported axes (m): 300 mm along +X
KEEP_S = 120.0                       # seconds of history kept
PATH_HZ = 20.0                       # the drawing paths' rate (0.8.97): the Monitor's 3-D track is drawn from these, not from the 100 Hz history
RATE_HZ = 100.0                      # sampling rate of the thread (an IMU that repeats a sample is not recorded twice)

# (name, label, unit kind, group), in the order the page lists them. The unit kind is what the Settings page's units apply to:
# "angle" (deg / rad), "rate" (deg/s / rad/s), "aacc" (deg/s2 / rad/s2), "length" (mm / in), "speed" (mm/s / in/s); "m/s2" and "g" are
# as they are. The history keeps degrees and meters; the page converts on the way out (history_window, save_history_csv).
ATT = "Attitude, zero corrected (as the IMU reports)"; CAL = "Attitude, calibrated, not zeroed"; RAW = "Attitude, raw (the sensor's own axes, nothing stored applied)"
RATE = "Angular velocity (the gyro's rate about the case's axes, and the attitude's pitch / roll / yaw rates)"; AACC = "Angular acceleration (from the rate, and from the attitude)"; ACC = "Acceleration, as read (linear, gravity included)"
GI = "G force, gravity included (the accelerometer's reading in g)"; GL = "G force, gravity removed (the linear part: the shaker's figure)"
LIN = "Linear acceleration, world frame (x forward, y right, z down)"; VEL = "Velocity estimate, world frame (integrated: drifts, Reset before a run)"
POS = "Position estimate, world frame (3-D track; integrated twice: drifts)"
LINK = "Link attitude, robot frame (the link the IMU rides on, from the IMU and its mount: the same for every IMU on that link)"
CHANNELS = [
    ("att_pitch", "Pitch, zero corrected", "angle", ATT), ("att_roll", "Roll, zero corrected", "angle", ATT), ("att_yaw", "Yaw, zero corrected", "angle", ATT),
    ("cal_pitch", "Pitch, calibrated, not zeroed", "angle", CAL), ("cal_roll", "Roll, calibrated, not zeroed", "angle", CAL), ("cal_yaw", "Yaw, calibrated, not zeroed", "angle", CAL),
    ("raw_pitch", "Pitch, raw (sensor axes)", "angle", RAW), ("raw_roll", "Roll, raw (sensor axes)", "angle", RAW), ("raw_yaw", "Yaw, raw (sensor axes)", "angle", RAW),
    ("rate_x", "Angular velocity x", "rate", RATE), ("rate_y", "Angular velocity y", "rate", RATE), ("rate_z", "Angular velocity z", "rate", RATE),
    ("aacc_x", "Angular acceleration x", "aacc", AACC), ("aacc_y", "Angular acceleration y", "aacc", AACC), ("aacc_z", "Angular acceleration z", "aacc", AACC),
    ("drate_pitch", "Pitch rate (from the attitude)", "rate", RATE), ("drate_roll", "Roll rate (from the attitude)", "rate", RATE), ("drate_yaw", "Yaw rate (from the attitude)", "rate", RATE),
    ("dacc_pitch", "Pitch acceleration (from the attitude)", "aacc", AACC), ("dacc_roll", "Roll acceleration (from the attitude)", "aacc", AACC), ("dacc_yaw", "Yaw acceleration (from the attitude)", "aacc", AACC),
    ("acc_x", "Acceleration x (as read)", "m/s2", ACC), ("acc_y", "Acceleration y (as read)", "m/s2", ACC), ("acc_z", "Acceleration z (as read)", "m/s2", ACC),
    ("g_x", "G force x (as read, gravity included)", "g", GI), ("g_y", "G force y (as read, gravity included)", "g", GI),
    ("g_z", "G force z (as read, gravity included)", "g", GI), ("g_vec", "G force vector (as read, gravity included)", "g", GI),
    ("gl_x", "G force x (gravity removed)", "g", GL), ("gl_y", "G force y (gravity removed)", "g", GL),
    ("gl_z", "G force z (gravity removed)", "g", GL), ("gl_vec", "G force vector (gravity removed)", "g", GL),
    ("lin_x", "Linear acceleration x (world)", "m/s2", LIN), ("lin_y", "Linear acceleration y (world)", "m/s2", LIN), ("lin_z", "Linear acceleration z (world)", "m/s2", LIN),
    ("vel_x", "Velocity estimate x", "speed", VEL), ("vel_y", "Velocity estimate y", "speed", VEL), ("vel_z", "Velocity estimate z", "speed", VEL),
    ("pos_x", "Position estimate x", "length", POS), ("pos_y", "Position estimate y", "length", POS), ("pos_z", "Position estimate z", "length", POS),
    # 0.8.104: the link's attitude in the robot frame - what two IMUs on the same link must agree on, whatever their mounts and zeros
    ("link_pitch", "Link pitch (robot frame)", "angle", LINK), ("link_roll", "Link roll (robot frame)", "angle", LINK), ("link_yaw", "Link yaw (robot frame)", "angle", LINK),
]
PAIRS_N = 600                           # the Align data: (chain attitude, IMU attitude) pairs kept, at PAIRS_HZ
PAIRS_HZ = 10.0
AACC_WINDOW = 5                      # the angular acceleration is the rate's slope over this many samples (a plain difference is all noise)
UNIT_NAMES = {"angle": {"deg": "deg", "rad": "rad"}, "rate": {"deg": "deg/s", "rad": "rad/s"}, "aacc": {"deg": "deg/s\u00b2", "rad": "rad/s\u00b2"},
              "length": {"mm": "mm", "in": "in"}, "speed": {"mm": "mm/s", "in": "in/s"}, "m/s2": {None: "m/s\u00b2"}, "g": {None: "g"}}
DEFAULT_UNITS = {"angle": "deg", "length": "mm"}


def unit_of(name, units=None):
    """The unit a channel is shown in under the Settings page's units ({"angle": "deg"|"rad", "length": "mm"|"in"})."""
    kind = BY_NAME.get(name, {}).get("unit", "")
    u = dict(DEFAULT_UNITS, **(units or {}))
    if kind in ("angle", "rate", "aacc"):
        return UNIT_NAMES[kind][u.get("angle", "deg")]
    if kind in ("length", "speed"):
        return UNIT_NAMES[kind][u.get("length", "mm")]
    return UNIT_NAMES.get(kind, {None: kind})[None]


def factor_of(name, units=None):
    """What a stored value (degrees, meters) is multiplied by to show it in those units."""
    kind = BY_NAME.get(name, {}).get("unit", "")
    u = dict(DEFAULT_UNITS, **(units or {}))
    if kind in ("angle", "rate", "aacc"):
        return math.pi / 180.0 if u.get("angle") == "rad" else 1.0
    if kind in ("length", "speed"):
        return 1000.0 / 25.4 if u.get("length") == "in" else 1000.0
    return 1.0


NAMES = [c[0] for c in CHANNELS]
BY_NAME = {c[0]: {"name": c[0], "label": c[1], "unit": c[2], "group": c[3]} for c in CHANNELS}
GROUPS = []
for _c in CHANNELS:
    if _c[3] not in GROUPS:
        GROUPS.append(_c[3])
PRESETS = {"Attitude": ("att_pitch", "att_roll", "att_yaw", "raw_pitch", "raw_roll", "raw_yaw"),
           "Rates": ("rate_x", "rate_y", "rate_z", "aacc_x", "aacc_y", "aacc_z", "drate_pitch", "drate_roll", "drate_yaw", "dacc_pitch", "dacc_roll", "dacc_yaw"),
           "G force": ("g_x", "g_y", "g_z", "g_vec"),
           "G linear": ("gl_x", "gl_y", "gl_z", "gl_vec"),
           "Velocity": ("vel_x", "vel_y", "vel_z"),
           "Track": ("pos_x", "pos_y", "pos_z"),
           "Link": ("link_pitch", "link_roll", "link_yaw")}
STAT_AXES = (("x", "X"), ("y", "Y"), ("z", "Z"), ("vec", "Vector"))


def _slopes(pts):
    """The least-squares slope of each of the three values over the (t, [a, b, c]) samples; zeros with fewer than 3."""
    if len(pts) < 3 or pts[-1][0] - pts[0][0] <= 1e-6:
        return [0.0, 0.0, 0.0]
    tm = sum(p[0] for p in pts) / len(pts); den = sum((p[0] - tm) ** 2 for p in pts)
    out = []
    for i in range(3):
        m_ = sum(p[1][i] for p in pts) / len(pts)
        out.append(sum((p[0] - tm) * (p[1][i] - m_) for p in pts) / den if den > 0 else 0.0)
    return out


def _mmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _mtr(m):
    return [[m[j][i] for j in range(3)] for i in range(3)]


def thin(points, max_points=1500):
    """Every n-th point of a path (the first and the last kept): the samples a canvas can draw without zigzags."""
    n = len(points)
    if n <= max_points:
        return list(points)
    step = max(1, n // max_points)
    out = list(points[::step])
    if out[-1] is not points[-1]:
        out.append(points[-1])
    return out


def describe(name):
    return BY_NAME.get(name, {"name": name, "label": name, "unit": "", "group": "Other"})


def catalog(names=None):
    """{group: [describe(name), ...]} in the page's order."""
    names = set(names or NAMES)
    out = {}
    for c in CHANNELS:
        if c[0] in names:
            out.setdefault(c[3], []).append(BY_NAME[c[0]])
    return out


def preset(name):
    return list(PRESETS.get(name, ()))


class Stat:
    """Running minimum, maximum and mean, with the last value."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.n = 0; self.last = float("nan"); self.min = float("nan"); self.max = float("nan"); self.sum = 0.0

    def add(self, v):
        if v != v:
            return
        self.last = v
        if self.n == 0:
            self.min = self.max = v
        else:
            self.min = min(self.min, v); self.max = max(self.max, v)
        self.sum += v; self.n += 1

    @property
    def mean(self):
        return self.sum / self.n if self.n else float("nan")

    def as_dict(self):
        return {"now": self.last, "min": self.min, "max": self.max, "mean": self.mean, "n": self.n}


class History:
    """A ring of time stamps and one column per channel, aligned; the window / tail / span / CSV interface of a master's history,
    so the Analyze page plots an IMU as it plots a motor."""

    def __init__(self, names, keep_s=KEEP_S, rate_hz=RATE_HZ):
        self.n = int(keep_s * rate_hz) + 10
        self.t = deque(maxlen=self.n)
        self.cols = {k: deque(maxlen=self.n) for k in names}
        self.lock = threading.Lock()
        self.count = 0

    def append(self, t, values: Dict[str, float]):
        with self.lock:
            self.t.append(t); self.count += 1
            for k, d in self.cols.items():
                v = values.get(k, float("nan"))
                d.append(float(v) if v is not None else float("nan"))

    def clear(self):
        with self.lock:
            self.t.clear()
            for d in self.cols.values():
                d.clear()

    def tail(self, names, n):
        from .master import _tail
        with self.lock:                                                      # 0.8.100: copied from the end (see master._tail)
            total = len(self.t); n = max(0, min(int(n), total))
            ts = _tail(self.t, n)
            cols = {}
            for k in names:
                d = self.cols.get(k)
                cols[k] = _tail(d, n) if d is not None else []
        return ts, cols

    def rate(self):
        with self.lock:
            if len(self.t) > 10:
                return max(5.0, (len(self.t) - 1) / max(1e-3, self.t[-1] - self.t[0]))
        return RATE_HZ

    def window(self, names, t_end_offset_s, window_s, max_points=1200):
        """(t_rel, {name: values}) for the window ending t_end_offset_s before the newest sample, decimated by min/max pairs."""
        need = int((window_s + max(0.0, t_end_offset_s)) * self.rate()) + 40
        ts, cols = self.tail(names, need)
        if not ts:
            return [], {k: [] for k in names}
        t_end = ts[-1] - t_end_offset_s; t_start = t_end - window_s
        i0 = max(0, next((i for i, t in enumerate(ts) if t >= t_start), len(ts)))
        i1 = max(i0, next((i for i, t in enumerate(ts) if t > t_end), len(ts)))
        if i1 - i0 > max_points:
            step = max(1, (i1 - i0) // (max_points // 2)); idx = []
            for s in range(i0, i1, step):
                seg = range(s, min(s + step, i1)); idx.extend((min(seg), max(seg)))
            tr = [ts[i] - ts[-1] for i in idx]; out = {}
            for k in names:
                c = cols[k]; vals = []
                for s in range(i0, i1, step):
                    seg = [c[i] for i in range(s, min(s + step, i1)) if i < len(c) and c[i] == c[i]]
                    vals.extend((min(seg), max(seg)) if seg else (float("nan"), float("nan")))
                out[k] = vals
            return tr, out
        tr = [ts[i] - ts[-1] for i in range(i0, i1)]
        return tr, {k: [cols[k][i] if i < len(cols[k]) else float("nan") for i in range(i0, i1)] for k in names}

    def span_s(self):
        with self.lock:
            return (self.t[-1] - self.t[0]) if len(self.t) > 1 else 0.0

    def rows(self, t_from=None, t_to=None, names=None):
        """(t list, {name: list}) over [t_from, t_to] (None: all that is kept), copied under the lock: the analysis at a test's end."""
        with self.lock:
            ts = list(self.t); keys = [k for k in (names or list(self.cols)) if k in self.cols]
            cols = {k: list(self.cols[k]) for k in keys}
        idx = [i for i, t in enumerate(ts) if (t_from is None or t >= t_from) and (t_to is None or t <= t_to)]
        return [ts[i] for i in idx], {k: [cols[k][i] if i < len(cols[k]) else float("nan") for i in idx] for k in keys}

    def newest_t(self):
        with self.lock:
            return self.t[-1] if self.t else None

    def last(self, names):
        with self.lock:
            return {k: (self.cols[k][-1] if self.cols.get(k) else float("nan")) for k in names}

    def save_csv(self, path, names=None, units=None):
        with self.lock:
            ts = list(self.t); keys = [k for k in (names or NAMES) if k in self.cols]
            cols = {k: list(self.cols[k]) for k in keys}
        fac = {k: factor_of(k, units) for k in keys}
        from .analysis import epoch_of, CLOCK_COLS
        off = epoch_of(0.0)
        with open(path, "w", newline="") as fh:
            w = csv.writer(fh); w.writerow(["t_s"] + ["%s [%s]" % (k, unit_of(k, units)) for k in keys] + list(CLOCK_COLS))   # 0.8.86: the clocks, as the motors' CSVs
            t0 = ts[0] if ts else 0.0
            for i, t in enumerate(ts):
                w.writerow(["%.4f" % (t - t0)] + [("%.6g" % (cols[k][i] * fac[k])) if i < len(cols[k]) and cols[k][i] == cols[k][i] else "" for k in keys] + ["%.4f" % t, "%.4f" % (t + off)])
        return len(ts)


class ImuTrack:
    """Samples one IMU on a thread and keeps the channels. imu: anything with read() -> {"ok", "rpy", "accel", "gyro", ...} and
    read_ref_frame(); sign: +1 when the IMU reports gravity, -1 the specific force (None: from the kind, checked near level);
    cal_frame: the reference frame the accelerometer calibration stored (None: the calibrated attitude equals the raw one)."""

    def __init__(self, imu, sign=None, cal_frame=None, keep_s=KEEP_S, rate_hz=RATE_HZ, log=None):
        self.imu = imu; self.kind = getattr(imu, "kind", ""); self.log = log or (lambda *a: None)
        self.sign = sign; self._sign_checked = sign is not None
        self.cal_frame = [row[:] for row in cal_frame] if cal_frame else None
        self.ref_frame = None; self._ref_t = 0.0
        self.hist = History(NAMES, keep_s, rate_hz); self.rate_hz = rate_hz; self.keep_s = keep_s
        self.stats = {k: Stat() for k in ("g_x", "g_y", "g_z", "g_vec", "gl_x", "gl_y", "gl_z", "gl_vec")}
        self.vel = [0.0, 0.0, 0.0]; self.pos = [0.0, 0.0, 0.0]
        self.bias = [0.0, 0.0, 0.0]; self._bias_acc = [0.0, 0.0, 0.0]; self._bias_n = 0; self._bias_until = None
        self.mode = "shaker"; self.still = False; self._recent = []                   # (t, rate magnitude, lin before the bias)
        self.lever = list(LEVER_DEFAULT); self._R0 = None; self._pos_prev = None        # the arm mode: the lever and the attitude at Reset
        self.chain_fn = None                                                        # () -> the link's attitude from the motors (robot <- link, robot frame) or
        self._Rhome = None                                                          # None: the arm mode's Reset is taken back to the home position through it
        self.mount = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]            # robot <- case: how the IMU sits on its link (kinematics.mount_matrix; 0.8.85)
        self._C = None                                                              # robot <- the IMU's world, found at Reset from the chain and the mount
        self._Cl = None                                                             # the same anchor for the link attitude channels, whatever the track mode (0.8.104)
        self.pairs = collections.deque(maxlen=PAIRS_N)                              # (t, Rc, R) while a chain is there: the Align button's data (0.8.85)
        self._pair_t = None
        self.mount_err_deg = None                                                   # the mount check: gravity as the IMU sees it against the chain's prediction
        self.t0 = None; self.reset_t = None; self._last_t = None; self._last_id = None
        self.samples = 0; self.running = False; self.ok = False; self.error = ""; self._rates = []; self._atts = []; self._drates = []
        self.taps = []                                                              # callables fed every sample dict (the test's IMU log)
        self.truth = collections.deque()                                            # (t, (x, y, z) m, tracker frame): where the simulator really put the IMU (0.8.81)
        # 0.8.97: the paths the Monitor draws, decimated to PATH_HZ as they are fed - (t, x, y, z) of the estimate and of the simulator's
        # truth - so a redraw walks a few thousand points instead of copying the whole 100 Hz history (the GUI stalled 0.4 s per
        # redraw after two minutes of recording and the drives' deadman tripped)
        self.path = collections.deque(maxlen=int(self.keep_s * PATH_HZ) + 10)
        self.truth_path = collections.deque(maxlen=int(self.keep_s * 4 * PATH_HZ) + 10)
        self._path_t = None; self._truth_path_t = None
        self._stop = threading.Event(); self._thread = None

    # ---- control
    def start(self):
        if self.running:
            return
        if hasattr(self.imu, "quat_period"):                                # a VN-100 on USB: its register reads drop the stream's backlog, so while recording
            self._quat_period = self.imu.quat_period; self.imu.quat_period = 30.0   # the quaternion is read seldom (the attitude comes with every line)
        self._stop.clear(); self.running = True
        self._thread = threading.Thread(target=self._loop, name="imu-track", daemon=True); self._thread.start()

    def stop(self):
        self._stop.set(); self.running = False
        if hasattr(self.imu, "quat_period") and getattr(self, "_quat_period", None) is not None:
            self.imu.quat_period = self._quat_period

    def reset(self, now=None):
        """Velocity and position back to zero, the g-force statistics cleared, the bias measured anew: hold the IMU still for half a second."""
        now = time.monotonic() if now is None else now
        self.vel = [0.0, 0.0, 0.0]; self.pos = [0.0, 0.0, 0.0]
        self.bias = [0.0, 0.0, 0.0]; self._bias_acc = [0.0, 0.0, 0.0]; self._bias_n = 0; self._bias_until = now + BIAS_S; self._rates = []; self._recent = []; self._atts = []; self._drates = []
        self._R0 = None; self._pos_prev = None; self._C = None                      # the arm mode starts over from the attitude now
        self._Cl = None                                                             # and the link attitude's anchor with it
        for st in self.stats.values():
            st.reset()
        self.reset_t = now
        if self.running:
            self._ref_t = 0.0                                               # the thread rereads the stored frame (a calibration or zero may have changed it)

    def set_mode(self, mode):
        """"shaker": vibration about a point - the velocity and position leak toward zero with SHAKER_LEAK_S and the still position is the
        origin; "free": plain dead reckoning (a zero-velocity update when still either way); "arm": the position is the lever turned by
        the attitude, from where it was at Reset."""
        new = mode if mode in MODES else "shaker"
        if new != self.mode:
            self.vel = [0.0, 0.0, 0.0]; self.pos = [0.0, 0.0, 0.0]; self._R0 = None; self._pos_prev = None
        self.mode = new

    def set_mount(self, m):
        """robot <- case, the IMU's mount on its link (kinematics.mount_matrix); the arm mode starts over."""
        self.mount = [[float(v) for v in row] for row in m]; self._R0 = None; self._C = None; self._pos_prev = None; self._Cl = None

    def align(self, min_deg=5.0):
        """The mount from the motion recorded (kinematics.align_mount over the (chain, IMU) pairs): the result dict, or None when the
        motion has not turned about two different axes yet - run Find Home All (hip and bow) and press Align again."""
        from .kinematics import align_mount
        res = align_mount([(Rc, R) for _, Rc, R in list(self.pairs)], min_deg)
        if res is not None:
            self.set_mount(res["mount"])
        return res

    def track_rows_since(self, t0=None):
        """[(t, x, y, z, roll, pitch, yaw, vx, vy, vz), ...] of the position estimate since t0 (tracker frame, m, deg, m/s), every
        sample, t the host's monotonic clock: for the track files (0.8.86: the velocity estimate too)."""
        newest = self.hist.newest_t()
        if newest is None:
            return []
        ts, cols = self.hist.rows(t0, None, ["pos_x", "pos_y", "pos_z", "att_roll", "att_pitch", "att_yaw", "vel_x", "vel_y", "vel_z"])
        out = []
        for i, t in enumerate(ts):
            x, y, z = cols["pos_x"][i], cols["pos_y"][i], cols["pos_z"][i]
            if x == x and y == y and z == z:
                out.append((t, x, y, z, cols["att_roll"][i], cols["att_pitch"][i], cols["att_yaw"][i], cols["vel_x"][i], cols["vel_y"][i], cols["vel_z"][i]))
        return out

    def set_lever(self, lever):
        """The lever from the joint to the IMU, in the IMU's reported axes, meters (the arm mode)."""
        self.lever = [float(v) for v in lever][:3] + [0.0] * (3 - len(lever)); self._R0 = None; self._pos_prev = None

    def set_cal_frame(self, m):
        self.cal_frame = [row[:] for row in m] if m else None

    def refresh_ref_frame(self):
        try:
            new = self.imu.read_ref_frame()
        except Exception as e:
            self.error = "reference frame: %s" % e; self._ref_t = time.monotonic(); return
        old = self.ref_frame
        self.ref_frame = new
        self._ref_t = time.monotonic()
        if old is not None and new is not None and any(abs(a - b) > 1e-6 for ra, rb in zip(old, new) for a, b in zip(ra, rb)):
            # 0.8.98: a zero / calibration stored in the sensor steps the reported attitude; the slopes over the last samples, the
            # attitude's unwrap and the bias being measured would make a step of it (rates of thousands of deg/s, a velocity that
            # ran off at 77 m/s): they start over here, as after a Reset, with the position kept
            self._rates = []; self._atts = []; self._drates = []; self._recent = []
            self._bias_acc = [0.0, 0.0, 0.0]; self._bias_n = 0; self._bias_until = time.monotonic() + BIAS_S
            self.vel = [0.0, 0.0, 0.0]; self._pos_prev = None; self._R0 = None; self._C = None

    # ---- the thread
    def _loop(self):
        period = 1.0 / self.rate_hz
        self.refresh_ref_frame()
        if self.reset_t is None:
            self.reset()
        while not self._stop.is_set():
            t = time.monotonic()
            try:
                r = self.imu.read()
                if t - self._ref_t > 60.0:
                    self.refresh_ref_frame()                                # seldom: on a VN-100 on USB a register read costs a few stream lines
                self.feed(t, r)
            except Exception as e:
                self.error = str(e); self.ok = False
            dt = period - (time.monotonic() - t)
            if dt > 0:
                time.sleep(dt)

    # ---- the computation (no thread, no Tk: tests feed it)
    def _sample_id(self, r):
        ts = r.get("timestamp_ns")
        if ts:
            return ("t", ts)                                                # a board's IMU: the sensor's own time stamp
        p = r.get("packets")
        if isinstance(p, (tuple, list)) and p and p[0]:
            return ("p", p[0])                                              # a VN-100 on USB: the lines counted (the simulated IMU counts none: every read is new)
        return None

    def feed(self, t, r) -> Optional[Dict[str, float]]:
        """One reading at time t (monotonic seconds): the channels appended, or None when the reading is not new or not ok."""
        from .kinematics import robot_to_track
        self.ok = bool(r.get("ok"))
        if not self.ok:
            return None
        sid = self._sample_id(r)
        if sid is not None and sid == self._last_id:
            return None                                                     # the IMU has not produced a new sample yet
        self._last_id = sid
        rpy = tuple(float(v) for v in r.get("rpy", (0.0, 0.0, 0.0)))
        acc = [float(v) for v in r.get("accel", [0.0, 0.0, 0.0])]
        gyr = [float(v) for v in r.get("gyro", [0.0, 0.0, 0.0])]
        if not self._sign_checked:
            self.sign = S.GRAVITY_SIGN.get(self.kind, 1)
            if abs(rpy[0]) < 15 and abs(rpy[1]) < 15 and abs(acc[2]) > 0.5 * S.G:
                self.sign = 1 if acc[2] > 0 else -1                        # z reads down while level: what the sensor reports at rest
                self._sign_checked = True
        sign = self.sign or 1
        R = S.rpy_to_matrix(*rpy)                                           # world <- reported body
        C = self.ref_frame
        rate = [math.degrees(g) for g in gyr]
        v = {"att_roll": rpy[0], "att_pitch": rpy[1], "att_yaw": rpy[2],
             "acc_x": acc[0], "acc_y": acc[1], "acc_z": acc[2], "rate_x": rate[0], "rate_y": rate[1], "rate_z": rate[2]}
        # the angular acceleration: the slope of the rate over the last AACC_WINDOW samples (least squares), deg/s2
        self._rates.append((t, rate))
        if len(self._rates) > AACC_WINDOW:
            self._rates.pop(0)
        if len(self._rates) >= 3 and self._rates[-1][0] - self._rates[0][0] > 1e-6:
            tm = sum(p[0] for p in self._rates) / len(self._rates); den = sum((p[0] - tm) ** 2 for p in self._rates)
            for i, ax in enumerate("xyz"):
                m_ = sum(p[1][i] for p in self._rates) / len(self._rates)
                v["aacc_" + ax] = sum((p[0] - tm) * (p[1][i] - m_) for p in self._rates) / den if den > 0 else 0.0
        else:
            v.update({"aacc_x": 0.0, "aacc_y": 0.0, "aacc_z": 0.0})
        # the attitude's own rates and accelerations (0.8.87): pitch, roll and yaw unwrapped, their slope over the last AACC_WINDOW
        # samples, and the slope of that - the joint's angular velocity and acceleration when the joint turns about one of the
        # attitude's axes (the hip: yaw; the bow: pitch), where the gyro's x, y, z rates are about the case's axes
        ang = [rpy[1], rpy[0], rpy[2]]                                      # pitch, roll, yaw
        if self._atts:
            prev = self._atts[-1][1]
            ang = [a + 360.0 * round((p - a) / 360.0) for a, p in zip(ang, prev)]   # unwrapped against the last sample
        self._atts.append((t, ang))
        if len(self._atts) > AACC_WINDOW:
            self._atts.pop(0)
        drate = _slopes(self._atts)
        self._drates.append((t, drate))
        if len(self._drates) > AACC_WINDOW:
            self._drates.pop(0)
        dacc = _slopes(self._drates)
        for i, ax in enumerate(("pitch", "roll", "yaw")):
            v["drate_" + ax] = drate[i]; v["dacc_" + ax] = dacc[i]
        if C is not None:
            raw = S._mul(R, C)                                              # world <- sensor: body = C * sensor
            rr, rp, ry = S.quat_to_rpy(*S.matrix_to_quat(raw))
            v.update({"raw_roll": rr, "raw_pitch": rp, "raw_yaw": ry})
            if self.cal_frame is not None:
                cal = S._mul(raw, S.transpose(self.cal_frame))              # world <- calibrated body (the zero taken back out)
                cr, cp, cy = S.quat_to_rpy(*S.matrix_to_quat(cal))
            else:
                cr, cp, cy = rr, rp, ry
            v.update({"cal_roll": cr, "cal_pitch": cp, "cal_yaw": cy})
        else:
            v.update({"raw_roll": rpy[0], "raw_pitch": rpy[1], "raw_yaw": rpy[2], "cal_roll": rpy[0], "cal_pitch": rpy[1], "cal_yaw": rpy[2]})
        # g force, gravity included: the accelerometer's reading in g, as read (1 g on z at rest, with the sign the sensor uses: a VN-100
        # on USB reports the specific force, -1 g on z; a board's IMU and the simulated one report gravity, +1 g)
        gi = [a / S.G for a in acc]
        f = [-sign * a for a in acc] if sign > 0 else list(acc)             # the specific force either way: -g on z at rest
        v.update({"g_x": gi[0], "g_y": gi[1], "g_z": gi[2], "g_vec": math.sqrt(sum(x * x for x in gi))})
        # the linear acceleration in the world frame: a = R f + g_world (g_world = (0, 0, +G), z down); 0 at rest
        fw = S.apply(R, f)
        lin = [fw[0], fw[1], fw[2] + S.G]
        if self._bias_until is not None:
            if t <= self._bias_until:
                for i in range(3):
                    self._bias_acc[i] += lin[i]
                self._bias_n += 1
                if self._bias_n:
                    self.bias = [a / self._bias_n for a in self._bias_acc]
            else:
                self._bias_until = None
        # still? the rate small and the linear acceleration steady over the last STILL_S: then the velocity is zero whatever the integral
        # says (a zero-velocity update) and the bias follows what the accelerometer reads, so a stationary IMU does not wander off
        self._recent.append((t, math.sqrt(sum(x * x for x in rate)), lin))
        while self._recent and t - self._recent[0][0] > STILL_S:
            self._recent.pop(0)
        still = False
        if len(self._recent) >= 3 and t - self._recent[0][0] >= STILL_S * 0.8:
            if max(p[1] for p in self._recent) < STILL_RATE:
                m = [sum(p[2][i] for p in self._recent) / len(self._recent) for i in range(3)]
                still = (max(abs(p[2][i] - m[i]) for p in self._recent for i in range(3)) < STILL_ACC
                         and max(abs(m[i] - self.bias[i]) for i in range(3)) < STILL_ACC)
        self.still = still
        dt = (t - self._last_t) if (self._last_t is not None and 0.0 < t - self._last_t < 1.0) else 0.0
        if still and self._bias_until is None and dt > 0:
            a = min(1.0, dt / BIAS_FOLLOW_S)
            self.bias = [self.bias[i] + a * (lin[i] - self.bias[i]) for i in range(3)]
        lin = [lin[i] - self.bias[i] for i in range(3)]
        gl = [x / S.G for x in lin]
        v.update({"lin_x": lin[0], "lin_y": lin[1], "lin_z": lin[2], "gl_x": gl[0], "gl_y": gl[1], "gl_z": gl[2], "gl_vec": math.sqrt(sum(x * x for x in gl))})
        # dead reckoning: the velocity and position integrated; held when still; in the shaker mode both leak back toward zero (the
        # still position is the origin), so a vibration shows at its amplitude and a drift dies away instead of running off
        # 0.8.97: the mount is the CASE's, so the arm mode and the mount check take the case's attitude, R C (world <- case), where C is
        # the reference frame stored in the sensor (body = C case: a Set zero / imu_zero with the IMU mounted stored the whole mount
        # there, and the track came out turned 90 deg; with nothing stored, C is the identity and R C = R)
        Rcase = _mmul(R, self.ref_frame) if self.ref_frame is not None else R
        Rc = None
        if self.chain_fn is not None and (self._pair_t is None or t - self._pair_t >= 1.0 / PAIRS_HZ or self.mode == "arm" and self._R0 is None):
            try:
                Rc = self.chain_fn()                                                # robot <- link, from the motors
            except Exception:
                Rc = None
            if Rc is not None:
                self._pair_t = t; self.pairs.append((t, Rc, Rcase))
                # the mount check: gravity as the IMU reports it (its world z, down, seen in the case) against what the chain and the
                # configured mount predict (the robot's -Y seen in the case); the angle between them is the mount's roll / pitch error
                g_imu = S.apply(S.transpose(Rcase), (0.0, 0.0, 1.0))
                Rcm = _mmul(Rc, self.mount)
                g_pred = S.apply(S.transpose(Rcm), (0.0, -1.0, 0.0))
                c = max(-1.0, min(1.0, sum(a * b for a, b in zip(g_imu, g_pred))))
                self.mount_err_deg = math.degrees(math.acos(c))
        # 0.8.104, the link's attitude in the robot frame, in every track mode: anchored to the chain when it is first known after a
        # Reset (C = Rc M Rcase^T), then Rc_est = C Rcase M^T, given as roll, pitch, yaw about the robot's forward, right and down axes.
        # Two IMUs on one link report the same three angles, so they can be compared whatever their mounts, zeros and headings.
        if self._Cl is None and Rc is not None:
            self._Cl = _mmul(_mmul(Rc, self.mount), _mtr(Rcase))
        if self._Cl is not None:
            from .kinematics import C_ROBOT_TO_TRACK, C_TRACK_TO_ROBOT, matrix_to_rpy
            Rl = _mmul(_mmul(C_ROBOT_TO_TRACK, _mmul(_mmul(self._Cl, Rcase), _mtr(self.mount))), C_TRACK_TO_ROBOT)
            lr, lp, ly = matrix_to_rpy(Rl)
            v.update({"link_roll": lr, "link_pitch": lp, "link_yaw": ly})
        else:
            v.update({"link_roll": float("nan"), "link_pitch": float("nan"), "link_yaw": float("nan")})
        if self.mode == "arm":
            # the IMU rides on a lever from a joint: its position is the lever turned by the link's rotation since home. With a chain the
            # rotation is found in the robot frame: R = C^T Rc M (C: robot <- the IMU's world, M: robot <- case, the mount), C is fixed at
            # Reset from the chain's Rc and the mount, and from then on Rc_est = C R M^T, pos = Rc_est L - L (robot frame; 0.8.85). Without
            # a chain the IMU's world is taken as the robot frame and the turn is measured from Reset, as before.
            if self._R0 is None:
                self._R0 = Rcase; self._C = None
                if Rc is not None:
                    self._C = _mmul(_mmul(Rc, self.mount), _mtr(Rcase))
            if self._C is not None:
                from .kinematics import track_to_robot
                Rc_est = _mmul(_mmul(self._C, Rcase), _mtr(self.mount))
                L = track_to_robot(self.lever)
                p1 = S.apply(Rc_est, L)
                pos = list(robot_to_track([p1[i] - L[i] for i in range(3)]))
            else:
                Rrel = _mmul(Rcase, _mtr(self._R0))                                 # the turn since Reset, in the IMU's world
                p0 = self.lever; p1 = S.apply(Rrel, self.lever)
                pos = [p1[i] - p0[i] for i in range(3)]
            if dt > 0 and self._pos_prev is not None:
                self.vel = [(pos[i] - self._pos_prev[i]) / dt for i in range(3)]
            self.pos = pos; self._pos_prev = pos
        elif dt > 0:
            if still:
                k = math.exp(-dt / 0.1); self.vel = [x * k for x in self.vel]                           # the zero-velocity update
                if self.mode == "shaker":
                    k = math.exp(-dt / SHAKER_LEAK_S); self.pos = [x * k for x in self.pos]
            else:
                leak = math.exp(-dt / SHAKER_LEAK_S) if self.mode == "shaker" else 1.0
                for i in range(3):
                    self.vel[i] = (self.vel[i] + lin[i] * dt) * leak
                    self.pos[i] = (self.pos[i] + self.vel[i] * dt) * leak
        self._last_t = t
        v.update({"vel_x": self.vel[0], "vel_y": self.vel[1], "vel_z": self.vel[2], "pos_x": self.pos[0], "pos_y": self.pos[1], "pos_z": self.pos[2]})
        for k, st in self.stats.items():
            st.add(v[k])
        if self.t0 is None:
            self.t0 = t
        self.hist.append(t, v); self.samples += 1
        px, py, pz = v.get("pos_x", float("nan")), v.get("pos_y", float("nan")), v.get("pos_z", float("nan"))
        if px == px and py == py and pz == pz and (self._path_t is None or t - self._path_t >= 1.0 / PATH_HZ):
            self.path.append((t, px, py, pz)); self._path_t = t
        tp = r.get("true_pos_mm")
        if tp is not None:                                                         # the simulator's ground truth, kept beside the estimate
            try:
                from .kinematics import robot_to_track
                tt = tuple(c / 1000.0 for c in robot_to_track(tp))
                self.truth.append((t, tt))
                while self.truth and t - self.truth[0][0] > self.keep_s * 4:
                    self.truth.popleft()
                if self._truth_path_t is None or t - self._truth_path_t >= 1.0 / PATH_HZ:
                    self.truth_path.append((t, tt[0], tt[1], tt[2])); self._truth_path_t = t
            except Exception:
                pass
        v["t"] = t; v["still"] = 1 if still else 0
        for fn in list(self.taps):
            try:
                fn(v)
            except Exception:
                pass
        return v

    # ---- what the page reads
    def stat_table(self):
        """{"g": {axis: {now, min, max, mean}}, "gl": {...}} for X, Y, Z and the vector."""
        return {"g": {ax: self.stats["g_" + ax].as_dict() for ax, _ in STAT_AXES}, "gl": {ax: self.stats["gl_" + ax].as_dict() for ax, _ in STAT_AXES}}

    @staticmethod
    def _since(dq, t0):
        """The (x, y, z) of a path deque's entries with t >= t0, walked from the newest end: the cost is the points returned, not the
        points kept (0.8.97)."""
        out = []
        for e in reversed(dq):
            if t0 is not None and e[0] < t0:
                break
            out.append((e[1], e[2], e[3]))
        out.reverse()
        return out

    def track(self, seconds):
        """The position estimate over the last seconds: [(x, y, z), ...] at PATH_HZ (thin() for drawing). The chart's min / max
        decimation is not used here: min and max of x, y and z fall on different samples, and a path drawn through them zigzags
        (the jagged tracks of 0.8.74-0.8.78)."""
        if not self.path:
            return []
        return self._since(self.path, self.path[-1][0] - seconds)

    def truth_since(self, t0=None):
        """The simulator's true IMU path since t0 (empty for a real IMU), at PATH_HZ."""
        return self._since(self.truth_path, t0)

    def track_since(self, t0=None):
        """The position estimate since time t0 (monotonic seconds; None: all that is kept), at PATH_HZ: a couple of thousand points
        at most for the 120 s kept."""
        return self._since(self.path, t0)

    def history_window(self, names, t_end_offset_s, window_s, max_points=1200, units=None):
        """As the History's, converted to the Settings page's units ({"angle": "deg"|"rad", "length": "mm"|"in"}; none: deg and mm)."""
        tr, ser = self.hist.window(names, t_end_offset_s, window_s, max_points)
        for k in names:
            f = factor_of(k, units)
            if f != 1.0:
                ser[k] = [x * f for x in ser[k]]
        return tr, ser

    def history_span_s(self):
        return self.hist.span_s()

    def save_history_csv(self, path, names=None, units=None):
        """Every channel (or names) in the units given, the unit in each column's header: t_s, att_pitch [deg], ..."""
        return self.hist.save_csv(path, names, units)
