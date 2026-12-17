"""Sensors: the IMUs the robot's boards carry, seen through their EtherCAT fields.

A board that hosts an IMU publishes it in its telemetry (MISO) and keeps the IMU's calibration in its parameters; A2 RCM Shaker finds an IMU
by the field names it sees, reads it live, and runs the calibrations the way QGroundControl runs a vehicle's: a mount orientation, a
six-side orientation fit, a hold-still gyro bias, a level-horizon trim.

VN100 (VectorNav, on a UART of the hosting board; from the firmware driver vn100.cpp):
  telemetry   imu__delta_vel_{x,y,z}__mps, imu__delta_time__s, imu__c1_gyro_{x,y,z}__radps__c2_delta_theta_{x,y,z}__deg (gyro in output
              configuration 1, delta theta in 2), imu__quaternion_{x,y,z,w}__x, imu__timestamp__ns, imu__status__bits, imu__config_detected,
              imu__packets_sent__x, imu__packets_dropped__x, imu__rx_errors__x
  parameters  imu__ref_frame__r00..r22 (3x3 mounting rotation, row-major), imu__gyro_cal__gain00..gain22, imu__gyro_cal__bias_{x,y,z}
  services    imu__ref_frame__rw_cmd (IDLE / READ / WRITE / VERIFY), imu__gyro_cal__rw_cmd (IDLE / READ / WRITE),
              imu__serial_number, imu__firmware_version
  faults      bits of diag__status_1__x: IMU_REF_FRAME_UNKNOWN / MISSING / MISMATCH / INVALID
The command values and the status bit numbers are the firmware's; they are kept in one place below (CMD, STATUS1_BITS) to correct when the
board's definitions are in hand. The SPI IMUs (BMI330, ASM330LHHX) join when their board fields are known: add their names to KINDS.
"""
import math
import time
from typing import Dict, List, Optional, Tuple

G = 9.80665

# ----------------------------------------------------------------------------------------------------------------------- what an IMU looks like
KINDS = {
    "vn100": {"label": "VectorNav VN100", "detect": ("imu__quaternion_w__x", "imu__delta_vel_x__mps"), "bus": "UART"},
    "spi_imu": {"label": "SPI IMU (BMI330 / ASM330LHHX)", "detect": ("imu__accel_x__mps2", "imu__gyro_x__radps"), "bus": "SPI"},
    "vn100_serial": {"label": "VectorNav VN-100 (serial / USB)", "detect": (), "bus": "serial"},
    "vn100_sim": {"label": "VectorNav VN100 (simulated)", "detect": (), "bus": "simulator"},
    "livox_imu": {"label": "Livox Mid-360 IMU", "detect": (), "bus": "Ethernet"},
}

# firmware enumerations (vn100.cpp): correct here if the board's header says otherwise
CMD = {"IDLE": 0, "READ": 1, "WRITE": 2, "VERIFY": 3}
STATUS1_BITS = {"IMU_REF_FRAME_UNKNOWN": 1 << 8, "IMU_REF_FRAME_MISSING": 1 << 9, "IMU_REF_FRAME_MISMATCH": 1 << 10, "IMU_REF_FRAME_INVALID": 1 << 11}
IMU_STATUS_BITS = {"IMU_NO_DATA": 1 << 0, "IMU_PACKET_DROPPED": 1 << 1}

REF_FRAME = ["imu__ref_frame__r%d%d" % (i, j) for i in range(3) for j in range(3)]
GYRO_GAIN = ["imu__gyro_cal__gain%d%d" % (i, j) for i in range(3) for j in range(3)]
GYRO_BIAS = ["imu__gyro_cal__bias_x", "imu__gyro_cal__bias_y", "imu__gyro_cal__bias_z"]

# the live fields, with the plain names and units the Monitor, the recording and AxonFleet show
FIELDS_VN100 = [
    ("imu__delta_vel_x__mps", "IMU delta velocity X", "m/s"), ("imu__delta_vel_y__mps", "IMU delta velocity Y", "m/s"), ("imu__delta_vel_z__mps", "IMU delta velocity Z", "m/s"),
    ("imu__delta_time__s", "IMU delta time", "s"),
    ("imu__c1_gyro_x__radps__c2_delta_theta_x__deg", "IMU gyro X", "rad/s"), ("imu__c1_gyro_y__radps__c2_delta_theta_y__deg", "IMU gyro Y", "rad/s"),
    ("imu__c1_gyro_z__radps__c2_delta_theta_z__deg", "IMU gyro Z", "rad/s"),
    ("imu__quaternion_x__x", "IMU quaternion x", ""), ("imu__quaternion_y__x", "IMU quaternion y", ""), ("imu__quaternion_z__x", "IMU quaternion z", ""),
    ("imu__quaternion_w__x", "IMU quaternion w", ""), ("imu__timestamp__ns", "IMU timestamp", "ns"), ("imu__status__bits", "IMU status", ""),
    ("imu__config_detected", "IMU output configuration", ""), ("imu__packets_sent__x", "IMU packets sent", ""), ("imu__packets_dropped__x", "IMU packets dropped", ""),
    ("imu__rx_errors__x", "IMU receive errors", ""),
]
FIELDS_SPI = [
    ("imu__accel_x__mps2", "IMU acceleration X", "m/s²"), ("imu__accel_y__mps2", "IMU acceleration Y", "m/s²"), ("imu__accel_z__mps2", "IMU acceleration Z", "m/s²"),
    ("imu__gyro_x__radps", "IMU gyro X", "rad/s"), ("imu__gyro_y__radps", "IMU gyro Y", "rad/s"), ("imu__gyro_z__radps", "IMU gyro Z", "rad/s"),
    ("imu__temperature__c", "IMU temperature", "C"),
]
ALL_FIELDS = {n: (lab, unit) for n, lab, unit in FIELDS_VN100 + FIELDS_SPI}

# QGroundControl's mount orientations as rotation matrices (sensor frame -> body frame, row-major); the names are theirs
def _rot(axis, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    if axis == "x":
        return [[1, 0, 0], [0, c, -s], [0, s, c]]
    if axis == "y":
        return [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


def _mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


MOUNT_ORIENTATIONS = {
    "ROTATION_NONE": _rot("z", 0), "ROTATION_YAW_45": _rot("z", 45), "ROTATION_YAW_90": _rot("z", 90), "ROTATION_YAW_135": _rot("z", 135),
    "ROTATION_YAW_180": _rot("z", 180), "ROTATION_YAW_225": _rot("z", 225), "ROTATION_YAW_270": _rot("z", 270), "ROTATION_YAW_315": _rot("z", 315),
    "ROTATION_ROLL_180": _rot("x", 180), "ROTATION_ROLL_180_YAW_90": _mul(_rot("z", 90), _rot("x", 180)), "ROTATION_ROLL_180_YAW_180": _mul(_rot("z", 180), _rot("x", 180)),
    "ROTATION_ROLL_180_YAW_270": _mul(_rot("z", 270), _rot("x", 180)), "ROTATION_ROLL_90": _rot("x", 90), "ROTATION_ROLL_270": _rot("x", 270),
    "ROTATION_PITCH_90": _rot("y", 90), "ROTATION_PITCH_270": _rot("y", 270), "ROTATION_PITCH_180": _rot("y", 180),
}

# the mount orientation the page composes from three drop-downs (roll, pitch, yaw in 45-degree steps from 0.8.103; 90 before), named and labelled as
# QGroundControl names its list: ROTATION_ROLL_180_YAW_90 reads "Roll 180°, Yaw 90°"; the matrix is yaw after pitch after roll, as PX4's
MOUNT_ANGLES = (0, 45, 90, 135, 180, 225, 270, 315)


def mount_rotation(roll, pitch, yaw):
    return _mul(_mul(_rot("z", yaw), _rot("y", pitch)), _rot("x", roll))


def mount_name(roll, pitch, yaw) -> str:
    parts = [("%s_%d" % (ax, int(v))) for ax, v in (("ROLL", roll), ("PITCH", pitch), ("YAW", yaw)) if int(v) % 360]
    return "ROTATION_" + ("_".join(parts) if parts else "NONE")


def mount_label(roll, pitch, yaw) -> str:
    parts = [("%s %d°" % (ax, int(v))) for ax, v in (("Roll", roll), ("Pitch", pitch), ("Yaw", yaw)) if int(v) % 360]
    return ", ".join(parts) if parts else "No rotation"


def mount_from_matrix(m):
    """The (roll, pitch, yaw) in 45-degree steps nearest to a stored matrix, and how far it is (0 for an exact standard rotation; a
    six-side fit lands near one with a small residual). The combinations name far fewer rotations than there are of them: among equal ones the fewest terms
    win, then a roll-and-yaw form over a pitch one (Roll 180°, Yaw 90° rather than Pitch 180°, Yaw 270°), as QGroundControl's list names them."""
    best = None
    for r in MOUNT_ANGLES:
        for p in MOUNT_ANGLES:
            for y in MOUNT_ANGLES:
                R = mount_rotation(r, p, y)
                d = math.sqrt(sum((R[i][j] - m[i][j]) ** 2 for i in range(3) for j in range(3)))
                key = (round(d, 6), sum(1 for v in (r, p, y) if v), 1 if p else 0, r, p, y)
                if best is None or key < best[0]:
                    best = (key, (r, p, y), d)
    return best[1], best[2]


# the six placements of the accelerometer calibration, with the gravity each should read (x forward, y right, z down: level reads +g
# on z), in the order the page lists them; any order is accepted. There are two tables, and the page keeps them apart:
# - BODY_SIDES, for a REAL IMU: the sides are the body's, as the IMU reports them through the orientation it stores - the nose is
#   the reported +X end (nose up = +X up), the left and right sides the -Y and +Y flanks. This is the model proven on the bench
#   with the VN-100 (0.8.64); it is not changed for the simulator
# - SENSOR_SIDES, for the SIMULATED IMU: the sides are the sensor's own shape, read in its own axes - the VN-100 is long in Y and
#   short in X with its +Y end chamfered, that end is the nose (nose up = +Y up), left and right are its +X and -X flanks - so the
#   simulator's placements match the box as the live view draws it
BODY_SIDES = [("level", "Lay the robot IMU flat, top up", (0.0, 0.0, G)), ("nose up", "Stand it on its tail, +X up", (-G, 0.0, 0.0)),
              ("left side", "Lay it on its left side, +Y up", (0.0, -G, 0.0)), ("right side", "Lay it on its right side, +Y down", (0.0, G, 0.0)),
              ("nose down", "Stand it on its nose, +X down", (G, 0.0, 0.0)), ("upside down", "Turn it onto its back, top down", (0.0, 0.0, -G))]
BODY_POSES = {"level": (0, 0, 0), "nose down": (0, -90, 0), "upside down": (180, 0, 0), "nose up": (0, 90, 0), "left side": (-90, 0, 0), "right side": (90, 0, 0)}
SENSOR_SIDES = [("level", "Lay the robot IMU flat, top up", (0.0, 0.0, G)), ("nose up", "Stand it on its tail, the chamfered +Y end up", (0.0, -G, 0.0)),
                ("left side", "Lay it on its left side, +X down", (G, 0.0, 0.0)), ("right side", "Lay it on its right side, +X up", (-G, 0.0, 0.0)),
                ("nose down", "Stand it on its nose, the chamfered +Y end down", (0.0, G, 0.0)), ("upside down", "Turn it onto its back, top down", (0.0, 0.0, -G))]
SENSOR_POSES = {"level": (0, 0, 0), "nose down": (90, 0, 0), "upside down": (180, 0, 0), "nose up": (-90, 0, 0), "left side": (0, -90, 0), "right side": (0, 90, 0)}
SIX_SIDES = BODY_SIDES; SIDE_POSES = BODY_POSES          # the default is a real IMU's


def side_tables(simulated):
    """(sides, poses) for an IMU: the sensor's own sides for a simulated one, the body's for a real one."""
    return (SENSOR_SIDES, SENSOR_POSES) if simulated else (BODY_SIDES, BODY_POSES)


# what the accelerometer reports at rest: +1 when it reports gravity (the simulator), -1 when it reports the specific force (a VN-100 at
# rest reads -g on z: the reaction holding it up); the page checks this against the attitude the sensor reports and corrects itself
GRAVITY_SIGN = {"vn100": 1, "spi_imu": 1, "vn100_serial": -1, "livox_imu": -1}


class SixSideCalibration:
    """The accelerometer calibration as QGroundControl runs it: feed it samples and it tells which side the IMU rests on, waits for
    it to be held still there, captures that side after hold_s seconds, in any order, and fits the mounting once all six are in.
    No Tk, no threads: the page's worker feeds it and shows what it says."""

    def __init__(self, sides=None, hold_s=2.0, window_s=0.4, angle_deg=20.0, still_gyro=0.10, still_accel=0.6, sign=1, correct=None):
        self.sides = list(sides or SIX_SIDES); self.hold_s = hold_s; self.window_s = window_s
        self.cos_min = math.cos(math.radians(angle_deg)); self.still_gyro = still_gyro; self.still_accel = still_accel; self.sign = sign
        self.correct = correct                                 # a rotation applied to every reading first: the IMU reports through the frame it stores,
                                                               # and a zero-attitude tilt in it would put the sides off; R90 * stored^T takes it out
        self.captured = {}                                     # side name -> mean gravity (body frame)
        self.window = []                                       # (t, gravity, gyro) over the last window_s
        self.hold = []                                         # (t, gravity) while the detected side is held still
        self.detected = None; self.state = {}

    def next_side(self):
        for name, _, _ in self.sides:
            if name not in self.captured:
                return name
        return None

    @property
    def done(self):
        return len(self.captured) >= len(self.sides)

    def feed(self, t, accel, gyro):
        g = [self.sign * v for v in accel]
        if self.correct is not None:
            g = apply(self.correct, g)
        self.window.append((t, g, list(gyro)))
        while self.window and t - self.window[0][0] > self.window_s:
            del self.window[0]
        mean = [sum(w[1][i] for w in self.window) / len(self.window) for i in range(3)]
        n = math.sqrt(sum(v * v for v in mean)) or 1.0
        still = is_still([w[2] for w in self.window], self.still_gyro) and \
            (max(math.sqrt(sum(v * v for v in w[1])) for w in self.window) - min(math.sqrt(sum(v * v for v in w[1])) for w in self.window)) < self.still_accel
        det = None
        for name, _, e in self.sides:
            if sum(mean[i] * e[i] for i in range(3)) / (n * G) > self.cos_min:
                det = name; break
        moved = False
        if det != self.detected or not still:
            if self.hold and det == self.detected:
                moved = True                                   # the hold broke: the segment starts over
            self.hold = []
        self.detected = det
        frac = 0.0; just = None
        if det and det not in self.captured and still:
            self.hold.append((t, g))
            frac = min(1.0, (t - self.hold[0][0]) / self.hold_s)
            if frac >= 1.0:
                self.captured[det] = [sum(h[1][i] for h in self.hold) / len(self.hold) for i in range(3)]
                just = det; self.hold = []; frac = 0.0
        self.state = {"detected": det, "still": still, "hold": frac, "captured": list(self.captured), "just": just, "moved": moved,
                      "next": self.next_side(), "done": self.done}
        return self.state

    def fit(self):
        """The fitted mounting (sensor -> body) and the worst residual (m/s²)."""
        names = [n for n, _, _ in self.sides if n in self.captured]
        expected = [e for n, _, e in self.sides if n in self.captured]
        measured = [self.captured[n] for n in names]
        R = fit_rotation(measured, expected)
        resid = max(math.sqrt(sum((a - b) ** 2 for a, b in zip(apply(R, m), e))) for m, e in zip(measured, expected))
        return R, resid


class StillCapture:
    """Hold still for seconds (the gyroscope calibration), optionally level too (the level horizon): the timer starts over on a move,
    and the result is the mean of what was held."""

    def __init__(self, seconds, window_s=0.5, still_gyro=0.10, level=False, max_tilt_deg=10.0, sign=1):
        self.seconds = seconds; self.window_s = window_s; self.still_gyro = still_gyro; self.level = level; self.max_tilt = max_tilt_deg; self.sign = sign
        self.window = []; self.held = []; self.state = {}; self.restarts = 0

    def feed(self, t, accel, gyro, rpy=(0.0, 0.0, 0.0)):
        self.window.append((t, list(gyro)))
        while self.window and t - self.window[0][0] > self.window_s:
            del self.window[0]
        still = is_still([w[1] for w in self.window], self.still_gyro)
        tilted = self.level and (abs(rpy[0]) > self.max_tilt or abs(rpy[1]) > self.max_tilt)
        moved = False
        if not still or tilted:
            if self.held:
                moved = True; self.restarts += 1
            self.held = []
        else:
            self.held.append((t, [self.sign * v for v in accel], list(gyro), tuple(rpy)))
        frac = min(1.0, (t - self.held[0][0]) / self.seconds) if self.held else 0.0
        self.state = {"frac": frac, "moved": moved, "still": still, "tilted": tilted, "done": frac >= 1.0}
        return self.state

    def result(self):
        n = max(1, len(self.held))
        return ([sum(h[1][i] for h in self.held) / n for i in range(3)], [sum(h[2][i] for h in self.held) / n for i in range(3)], [h[2] for h in self.held])

    def mean_rpy(self):
        """The mean attitude held (roll, pitch, yaw in degrees), averaged as quaternions so a yaw near +-180 does not fold."""
        return mean_rpy([h[3] for h in self.held])


def mean_rpy(rpys):
    if not rpys:
        return (0.0, 0.0, 0.0)
    acc = [0.0, 0.0, 0.0, 0.0]; first = None
    for rpy in rpys:
        q = rpy_to_quat(*rpy)
        if first is None:
            first = q
        if sum(a * b for a, b in zip(q, first)) < 0:                     # q and -q are the same rotation: keep them on one side
            q = tuple(-v for v in q)
        acc = [a + b for a, b in zip(acc, q)]
    n = math.sqrt(sum(v * v for v in acc)) or 1.0
    return quat_to_rpy(*[v / n for v in acc])


def zero_imu(imu, hold_s=1.5, timeout_s=20.0, abort=None, log=None):
    """Zero the IMU's attitude where it is now, synchronously (the test engine's `imu_zero` step): read it until it has been still for
    hold_s (a move starts the hold over; timeout_s in all), then store the zero - a VN-100 on USB tares itself ($VNTAR), a board's IMU
    gets the attitude composed onto its stored frame - wait for the stream to come back and read the attitude after. Returns
    (ok, detail, info) with info = {"before": rpy, "after": rpy, "frame": the new reference frame}."""
    log = log or (lambda *a: None)
    machine = StillCapture(hold_s); t0 = time.monotonic(); last_state = None
    while True:
        if abort is not None and abort.is_set():
            return False, "aborted", {}
        if time.monotonic() - t0 > timeout_s:
            return False, "the IMU was not still for %.1f s within %.0f s (moved %d times)" % (hold_s, timeout_s, machine.restarts), {}
        r = imu.read()
        if r.get("ok"):
            machine.feed(time.monotonic(), r.get("accel", [0, 0, 0]), r.get("gyro", [0, 0, 0]), r.get("rpy", (0, 0, 0)))
            if machine.state.get("done"):
                break
        time.sleep(0.02)
    before = machine.mean_rpy()
    if hasattr(imu, "tare"):
        new = imu.tare()
    else:
        cur = imu.read_ref_frame(); new = zero_attitude(before, cur)
        if not is_rotation(new):
            return False, "the zero did not compose to a rotation (the stored frame is invalid: write the orientation first)", {}
        if not imu.write_ref_frame(new):
            return False, "the zero was sent but the firmware gave no confirmation", {}
        time.sleep(0.3)
    t1 = time.monotonic()
    while time.monotonic() - t1 < 4.0 and not imu.read().get("ok"):
        time.sleep(0.1)
    time.sleep(0.3)
    after = mean_rpy([imu.read()["rpy"] for _ in range(10) if not time.sleep(0.03)])
    detail = "zero attitude set on %s: roll %+.2f pitch %+.2f yaw %+.2f before, %+.2f %+.2f %+.2f after" % ((getattr(imu, "host", "IMU"),) + tuple(before) + tuple(after))
    log("sensors: " + detail + "; stored in the IMU")
    return True, detail, {"before": [round(v, 3) for v in before], "after": [round(v, 3) for v in after], "frame": new}


def body_rate(R_prev, R_now, dt):
    """The angular rate (rad/s, in the body's own axes) that turns R_prev into R_now over dt seconds - what a gyro on the body reads
    when the simulated body is turned. Zero when nothing moved or dt is not positive."""
    if dt <= 0.0:
        return [0.0, 0.0, 0.0]
    dR = _mul(transpose(R_prev), R_now)                                       # the turn, seen from the body before it
    x, y, z, w = matrix_to_quat(dR)
    s = math.sqrt(x * x + y * y + z * z)
    if s < 1e-12:
        return [0.0, 0.0, 0.0]
    ang = 2.0 * math.atan2(s, w)
    if ang > math.pi:
        ang -= 2.0 * math.pi
    return [v / s * ang / dt for v in (x, y, z)]


def zero_attitude(rpy_now, stored):
    """The reference frame that makes the attitude read now (roll, pitch, yaw) the zero: the attitude's rotation composed onto the
    stored frame (what VectorNav's Tare does). After it, the IMU reads 0, 0, 0 in this pose."""
    return _mul(rpy_to_matrix(*rpy_now), stored)


# ----------------------------------------------------------------------------------------------------------------------- math
def quat_to_rpy(x, y, z, w) -> Tuple[float, float, float]:
    """Roll, pitch, yaw in degrees from a unit quaternion (body frame; aerospace sequence)."""
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    sp = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.degrees(math.asin(sp))
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return roll, pitch, yaw


def rpy_to_quat(roll_deg, pitch_deg, yaw_deg):
    r, p, y = (math.radians(v) / 2 for v in (roll_deg, pitch_deg, yaw_deg))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def rpy_to_matrix(roll_deg, pitch_deg, yaw_deg):
    """World <- body rotation for roll, pitch, yaw (deg), aerospace sequence."""
    return _mul(_mul(_rot("z", yaw_deg), _rot("y", pitch_deg)), _rot("x", roll_deg))


def matrix_to_quat(m):
    """(x, y, z, w) from a rotation matrix."""
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        sq = math.sqrt(tr + 1.0) * 2; w = 0.25 * sq; x = (m[2][1] - m[1][2]) / sq; y = (m[0][2] - m[2][0]) / sq; z = (m[1][0] - m[0][1]) / sq
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        sq = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2; w = (m[2][1] - m[1][2]) / sq; x = 0.25 * sq; y = (m[0][1] + m[1][0]) / sq; z = (m[0][2] + m[2][0]) / sq
    elif m[1][1] > m[2][2]:
        sq = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2; w = (m[0][2] - m[2][0]) / sq; x = (m[0][1] + m[1][0]) / sq; y = 0.25 * sq; z = (m[1][2] + m[2][1]) / sq
    else:
        sq = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2; w = (m[1][0] - m[0][1]) / sq; x = (m[0][2] + m[2][0]) / sq; y = (m[1][2] + m[2][1]) / sq; z = 0.25 * sq
    return (x, y, z, w)


def apply(matrix, v):
    return [sum(matrix[i][k] * v[k] for k in range(3)) for i in range(3)]


def transpose(m):
    return [[m[j][i] for j in range(3)] for i in range(3)]


def is_rotation(m, tol=1e-3) -> bool:
    """Orthonormal with determinant +1."""
    mt = transpose(m); p = _mul(m, mt)
    ident = all(abs(p[i][j] - (1.0 if i == j else 0.0)) < tol for i in range(3) for j in range(3))
    det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    return ident and abs(det - 1.0) < tol


def flat(m) -> List[float]:
    return [m[i][j] for i in range(3) for j in range(3)]


def unflat(f) -> List[List[float]]:
    return [[float(f[3 * i + j]) for j in range(3)] for i in range(3)]


def fit_rotation(measured, expected):
    """The rotation R that best maps the measured vectors onto the expected ones (least squares; Kabsch, with a 3x3 SVD done by Jacobi
    iterations so no numpy is needed). measured and expected are lists of 3-vectors of equal length (the six gravity captures)."""
    n = len(measured)
    if n < 2:
        raise ValueError("at least two captures are needed")
    h = [[sum(measured[k][i] * expected[k][j] for k in range(n)) for j in range(3)] for i in range(3)]   # H = sum m e^T
    u, s, vt = _svd3(h)
    d = 1.0 if _det3(_mul(transpose(vt), transpose(u))) > 0 else -1.0
    dmat = [[1, 0, 0], [0, 1, 0], [0, 0, d]]
    return _mul(_mul(transpose(vt), dmat), transpose(u))                                  # R = V D U^T


def nearest_rotation(m):
    """The proper rotation nearest to m (polar decomposition, U V^T from the SVD; the determinant made +1): a product of read-back
    frames and a fit is a rotation only to the digits the sensor printed, and a VN-100 rejects a reference frame that is not one."""
    u, s, vt = _svd3(m)
    r = _mul(u, vt)
    if _det3(r) < 0:
        u = [[u[i][0], u[i][1], -u[i][2]] for i in range(3)]; r = _mul(u, vt)
    return [[0.0 if abs(v) < 5e-10 else v for v in row] for row in r]                      # no "-0.000000" in the command


def _det3(m):
    return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))


def _jacobi_eig(a, sweeps=50):
    """Eigen-decomposition of a symmetric 3x3: eigenvalues and the matrix of eigenvectors (columns)."""
    a = [row[:] for row in a]; v = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    for _ in range(sweeps):
        off = sum(a[i][j] ** 2 for i in range(3) for j in range(3) if i != j)
        if off < 1e-22:
            break
        for p in range(3):
            for q in range(p + 1, 3):
                if abs(a[p][q]) < 1e-30:
                    continue
                theta = (a[q][q] - a[p][p]) / (2 * a[p][q])
                t = (1.0 if theta >= 0 else -1.0) / (abs(theta) + math.sqrt(theta * theta + 1))
                c = 1 / math.sqrt(t * t + 1); s = t * c
                for k in range(3):
                    akp, akq = a[k][p], a[k][q]
                    a[k][p], a[k][q] = c * akp - s * akq, s * akp + c * akq
                for k in range(3):
                    apk, aqk = a[p][k], a[q][k]
                    a[p][k], a[q][k] = c * apk - s * aqk, s * apk + c * aqk
                for k in range(3):
                    vkp, vkq = v[k][p], v[k][q]
                    v[k][p], v[k][q] = c * vkp - s * vkq, s * vkp + c * vkq
    return [a[i][i] for i in range(3)], v


def _svd3(m):
    """m = U S V^T for a 3x3 via the eigen-decomposition of m^T m."""
    mtm = _mul(transpose(m), m)
    w, v = _jacobi_eig(mtm)
    order = sorted(range(3), key=lambda i: -w[i])
    v = [[v[r][i] for i in order] for r in range(3)]; s = [math.sqrt(max(w[i], 0.0)) for i in order]
    u_cols = []
    for i in range(3):
        col = apply(m, [v[r][i] for r in range(3)])
        nrm = math.sqrt(sum(c * c for c in col))
        u_cols.append([c / nrm for c in col] if nrm > 1e-12 else [1.0 if r == i else 0.0 for r in range(3)])
    u = [[u_cols[c][r] for c in range(3)] for r in range(3)]
    return u, s, transpose(v)


def level_trim(gravity_body):
    """The small rotation that makes the current (nearly level) pose read exactly level: maps the measured gravity direction onto +z."""
    gx, gy, gz = gravity_body
    n = math.sqrt(gx * gx + gy * gy + gz * gz) or 1.0
    a = [gx / n, gy / n, gz / n]; b = [0.0, 0.0, 1.0]
    v = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    c = a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    if c < -0.9999:
        return _rot("x", 180)
    vx = [[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]]
    vx2 = _mul(vx, vx); k = 1.0 / (1.0 + c)
    return [[(1.0 if i == j else 0.0) + vx[i][j] + vx2[i][j] * k for j in range(3)] for i in range(3)]


def gyro_bias(samples) -> Tuple[float, float, float]:
    """Mean of still-samples of (gx, gy, gz)."""
    n = len(samples)
    if not n:
        return (0.0, 0.0, 0.0)
    return tuple(sum(s[i] for s in samples) / n for i in range(3))


def stillness(samples) -> float:
    """Peak-to-peak of the gyro samples' magnitude: the hold-still check (rad/s)."""
    if not samples:
        return 0.0
    mags = [math.sqrt(s[0] ** 2 + s[1] ** 2 + s[2] ** 2) for s in samples]
    return max(mags) - min(mags)


def is_still(samples, pkpk=0.10, turning=0.30) -> bool:
    """Held still: the rate neither varies (peak to peak under pkpk) nor runs (a steady turn reads a steady magnitude; an uncalibrated
    bias is far under turning)."""
    if not samples:
        return False
    return stillness(samples) < pkpk and max(math.sqrt(s[0] ** 2 + s[1] ** 2 + s[2] ** 2) for s in samples) < turning


# ----------------------------------------------------------------------------------------------------------------------- the IMU on a board
def detect(field_names) -> Optional[str]:
    names = set(field_names)
    for kind, spec in KINDS.items():
        if any(n in names for n in spec["detect"]):
            return kind
    return None


class Imu:
    """One IMU seen through its hosting board's master: live values, health, calibration data and the firmware's read/write commands.
    Nothing here touches Tk; the page calls these from worker threads where they block (the commands wait for the firmware)."""

    def __init__(self, master, kind: str, host_label: str = ""):
        self.m = master
        self.kind = kind
        self.host = host_label
        self.fields = [n for n, _, _ in (FIELDS_VN100 if kind == "vn100" else FIELDS_SPI) if n in getattr(master.layout_in, "names", lambda: [])()] \
            if hasattr(master.layout_in, "names") else [n for n, _, _ in (FIELDS_VN100 if kind == "vn100" else FIELDS_SPI)]
        self.last = {}

    # ---- live
    def read(self) -> Dict:
        """Accel (m/s²), gyro (rad/s), quaternion, roll/pitch/yaw (deg), health, from the latest telemetry."""
        t = dict(getattr(self.m, "telemetry", {}) or {})
        out = {"kind": self.kind, "host": self.host, "ok": False}
        if self.kind == "vn100":
            dt = float(t.get("imu__delta_time__s", 0.0) or 0.0)
            dv = [float(t.get("imu__delta_vel_%s__mps" % a, 0.0) or 0.0) for a in "xyz"]
            cfg = int(t.get("imu__config_detected", 0) or 0)
            gf = [float(t.get("imu__c1_gyro_%s__radps__c2_delta_theta_%s__deg" % (a, a), 0.0) or 0.0) for a in "xyz"]
            if dt > 0:
                out["accel"] = [v / dt for v in dv]
                out["gyro"] = [math.radians(g) / dt for g in gf] if cfg == 2 else gf
            else:
                out["accel"] = [0.0, 0.0, 0.0]; out["gyro"] = gf if cfg != 2 else [0.0, 0.0, 0.0]
            q = [float(t.get("imu__quaternion_%s__x" % a, 0.0) or 0.0) for a in "xyzw"]
            out["quat"] = q
            out["rpy"] = quat_to_rpy(*q) if any(q) else (0.0, 0.0, 0.0)
            out["config"] = cfg
            st = int(t.get("imu__status__bits", 0) or 0)
            out["no_data"] = bool(st & IMU_STATUS_BITS["IMU_NO_DATA"]); out["dropped"] = bool(st & IMU_STATUS_BITS["IMU_PACKET_DROPPED"])
            out["packets"] = (int(t.get("imu__packets_sent__x", 0) or 0), int(t.get("imu__packets_dropped__x", 0) or 0), int(t.get("imu__rx_errors__x", 0) or 0))
            out["timestamp_ns"] = int(t.get("imu__timestamp__ns", 0) or 0)
            s1 = int(t.get("diag__status_1__x", 0) or 0)
            out["faults"] = [name for name, bit in STATUS1_BITS.items() if s1 & bit]
            out["ok"] = bool(t) and not out["no_data"] and cfg != 0
        else:
            out["accel"] = [float(t.get("imu__accel_%s__mps2" % a, 0.0) or 0.0) for a in "xyz"]
            out["gyro"] = [float(t.get("imu__gyro_%s__radps" % a, 0.0) or 0.0) for a in "xyz"]
            out["temperature"] = float(t.get("imu__temperature__c", 0.0) or 0.0)
            out["quat"] = None; out["rpy"] = _rpy_from_gravity(out["accel"]); out["faults"] = []
            out["ok"] = bool(t)
        self.last = out
        return out

    # ---- calibration data on the board (parameters) and the firmware's commands (services)
    def _cmd(self, service, value, wait_s=6.0):
        """Write a command and wait for the firmware to set it back to IDLE. Blocking: call from a worker thread."""
        self.m.write_service(service, CMD[value])
        t0 = time.monotonic()
        while time.monotonic() - t0 < wait_s:
            time.sleep(0.1)
            try:
                if int(self.m.read_service(service)) == CMD["IDLE"]:
                    return True
            except Exception:
                pass
        return False

    def read_ref_frame(self) -> List[List[float]]:
        """Ask the firmware to copy the IMU's stored mounting rotation into the parameters, then read them."""
        self._cmd("imu__ref_frame__rw_cmd", "READ")
        return unflat([self.m.read_param(n) or 0.0 for n in REF_FRAME])

    def write_ref_frame(self, matrix) -> bool:
        """Write a mounting rotation to the parameters and tell the firmware to store it in the IMU and in flash."""
        if not is_rotation(matrix):
            raise ValueError("not a rotation matrix")
        for n, v in zip(REF_FRAME, flat(matrix)):
            self.m.write_param(n, float(v), commit=False)
        return self._cmd("imu__ref_frame__rw_cmd", "WRITE", wait_s=10.0)

    def verify_ref_frame(self) -> bool:
        return self._cmd("imu__ref_frame__rw_cmd", "VERIFY")

    def read_gyro_cal(self):
        self._cmd("imu__gyro_cal__rw_cmd", "READ")
        gain = unflat([self.m.read_param(n) or 0.0 for n in GYRO_GAIN]); bias = [self.m.read_param(n) or 0.0 for n in GYRO_BIAS]
        return gain, bias

    def write_gyro_cal(self, gain, bias) -> bool:
        for n, v in zip(GYRO_GAIN, flat(gain)):
            self.m.write_param(n, float(v), commit=False)
        for n, v in zip(GYRO_BIAS, bias):
            self.m.write_param(n, float(v), commit=False)
        return self._cmd("imu__gyro_cal__rw_cmd", "WRITE", wait_s=10.0)

    def identity(self) -> Dict:
        out = {}
        for key, svc in (("serial", "imu__serial_number"), ("firmware", "imu__firmware_version")):
            try:
                out[key] = self.m.read_service(svc)
            except Exception:
                out[key] = None
        return out


def _rpy_from_gravity(accel):
    ax, ay, az = accel
    if not any(accel):
        return (0.0, 0.0, 0.0)
    roll = math.degrees(math.atan2(ay, az)); pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
    return (roll, pitch, 0.0)


def find_imus(motors) -> List[Imu]:
    """Every IMU on the selected motors' boards (one per board that publishes IMU fields)."""
    out = []
    for mo in motors:
        m = mo["master"]
        try:
            names = [f.name for f in m.layout_in.fields]
        except Exception:
            continue
        kind = detect(names)
        if kind:
            mc = mo.get("cfg")
            out.append(Imu(m, kind, mc.label() if mc else "node %d" % mo.get("node", 0)))
    return out
