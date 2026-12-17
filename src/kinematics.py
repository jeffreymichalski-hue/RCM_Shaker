"""The robot's kinematic chain (0.8.81): where the IMU is and how it moves when the motors do. Standard library only.

A small tree in the robot frame - the origin at the hip rotary's center of rotation, X to the torso's right, Y up and, by the
right-hand rule (Z = X x Y), Z out of the BACK of the torso: the cameras face -Z, the back plate with the IMU and the lidar is +Z
(0.8.85: the frame used to be described with Z out of the front, which with X right and Y up is left-handed; the mapping to the
tracker's frame was a reflection, and a hip turn came out mirrored). Each joint has an origin and an axis in that frame and is driven by a motor: a revolute joint
by the motor's angle (rad, from the center found by Find Home), a bow joint by a linear pair through a pushrod - angle = travel /
arm (the actuator's moment arm about the pivot). The IMU is a point on the last link. The model lives in the system configuration
("robot_model"); DEFAULT is the torso rig: the hip yaw at the origin, the bow about the same pivot - the linear pair pulls the torso down about the hip
rotary's pivot (0.8.92; the pivot was modelled 50 mm up before) - the IMU at (0, 1200, -150) mm: on the torso's back plate, which stands 150 mm
forward of the hip axis (0.8.89), with the torso upright. The actuator's arm, 44.7 mm, is fitted from the rig's find-home track (69.7 mm of
stroke, 89.3 deg of bow) until the measured moment arm replaces it; the torso is upright with the pair at its + stroke end (zero_travel_mm
34.85, 0.8.96: the rig's track starts upright and lies 90 deg forward at the - end, so the stroke's center, the pair's home, is 45 deg
forward - the simulator was bowing 45 deg either way about upright before).

The simulator's external VN-100 rides this chain (sensors.SimImu), and the Monitor shows the 3-D track and the arm-mode lever in this
frame. The tracker (imu_track) works in its own world frame - x forward, y right, z down - and robot_to_track / track_to_robot
convert: forward is the robot's -Z, right its +X, down its -Y."""
import math
from typing import Dict, List, Optional, Sequence, Tuple

Vec = List[float]
Mat = List[List[float]]

DEFAULT = {
    "frame": "origin at the hip rotary's center of rotation; X right, Y up, Z out of the back (right-handed)",
    "joints": [
        {"id": "hip_yaw", "label": "Hip rotation", "motor": "MR_003", "type": "revolute", "origin_mm": [0.0, 0.0, 0.0], "axis": [0.0, 1.0, 0.0]},
        {"id": "bow", "label": "Torso bow", "motors": ["ML_001", "ML_002"], "type": "pushrod", "origin_mm": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0],
         "arm_mm": 44.7, "zero_travel_mm": 34.85,
         "note": "the pair pulls the torso down about the hip rotary's pivot, the origin (0.8.92); arm_mm from the rig's find-home track of 2026-11-25: 69.7 mm "
                 "of stroke bowed the torso 89.3 deg, so (travel - zero_travel) / arm = bow angle with arm 44.7 mm (to be replaced by the measured moment arm); "
                 "zero_travel_mm 34.85 (0.8.96): the torso is upright with the pair at its + stroke end, the stroke's center is 45 deg forward; the axis is +X: "
                 "retracting the pair bows the torso forward and down (toward -Z), extending raises it"},
    ],
    "imu": {"mount_mm": [0.0, 1200.0, -150.0], "link": "bow", "mount_rpy_deg": [0.0, 0.0, 0.0]},
    "imus": {"livox": {"mount_mm": [0.0, 1000.0, -100.0], "link": "bow", "mount_rpy_deg": [45.0, 0.0, 270.0]}},
}
# imus (0.8.103): an IMU with a mount of its own, by kind - "livox" is the Livox Mid-360's IMU (the simulated lidar's and the real
# one's: one mount on the robot). The lidar sits at (0, 1000, -100) mm with its connector along the robot's +X and rolled 45 deg about
# its own X axis: its X (forward, away from the connector) points to the robot's left, its dome axis (Z) up and 45 deg toward the
# front, (0, 0.707, -0.707). Its IMU, read x forward, y right, z down, is then roll 45, pitch 0, yaw 270 from level, and the lidar's
# extrinsics in the robot frame (lidar_extrinsic) are roll 135, pitch 0, yaw 180; x 0, y 1000, z -100 mm. model_for(app, imu) gives
# the model with that IMU's mount in "imu", so everything written for the one IMU works for each; set_mount writes the right entry.
# mount_rpy_deg (0.8.85): how the IMU's case sits on the link, as roll, pitch, yaw (degrees) from LEVEL - level being the case the way
# an IMU is normally read, x forward (the robot's -Z), y right (+X), z down (-Y), which reports zero attitude at home. Roll is about the
# case's own x, then pitch about its y, then yaw about its z. [0, 0, 0] is level: what the simulator and every test assume. The torso's
# VN-100 sits on the plate 150 mm forward of the hip axis with its label toward the FRONT (the photographs are taken from the front):
# the printed X points to the robot's right, Y up, Z into the plate, toward the back - roll 270, pitch 0, yaw 90 from level (0.8.92;
# read as yaw 270, X to the left, from the photograph before, which laid the torso back for a forward bow). The Sensors page's
# ORIENTATION and Save orientation set it, the Monitor's Align mount button measures the exact angles from a Find Home All
# (kinematics.align_mount); Save System Config keeps them. Until then the Monitor's status line says "mount MISMATCH" when the IMU's
# gravity disagrees with this model.


def load(d: Optional[Dict]) -> Dict:
    """The model from the system configuration's "robot" (missing parts filled from DEFAULT)."""
    out = {"frame": DEFAULT["frame"], "joints": [dict(j) for j in DEFAULT["joints"]], "imu": dict(DEFAULT["imu"]),
           "imus": {k: dict(v) for k, v in DEFAULT["imus"].items()}}
    if isinstance(d, dict):
        if isinstance(d.get("frame"), str):
            out["frame"] = d["frame"]
        if isinstance(d.get("joints"), list) and d["joints"]:
            out["joints"] = [dict(j) for j in d["joints"] if isinstance(j, dict)]
        if isinstance(d.get("imu"), dict):
            out["imu"].update(d["imu"])
        if isinstance(d.get("imus"), dict):
            for k, v in d["imus"].items():
                if isinstance(v, dict):
                    out["imus"][str(k)] = dict(out["imus"].get(str(k), {"mount_mm": [0.0, 0.0, 0.0], "link": "bow"}), **v)
    for v in out["imus"].values():
        v.setdefault("mount_mm", [0.0, 0.0, 0.0]); v.setdefault("mount_rpy_deg", [0.0, 0.0, 0.0])
    out["imu"].setdefault("mount_rpy_deg", [0.0, 0.0, 0.0])
    for j in out["joints"]:
        j.setdefault("type", "revolute"); j.setdefault("origin_mm", [0.0, 0.0, 0.0]); j.setdefault("axis", [0.0, 1.0, 0.0])
        if j["type"] == "pushrod":
            j.setdefault("arm_mm", 44.7); j.setdefault("zero_travel_mm", 0.0)
    return out


# ------------------------------------------------------------------------------------------------------------ vectors
def _rot_axis(axis: Sequence[float], angle: float) -> Mat:
    """Rodrigues: the rotation of angle (rad) about axis (any length)."""
    n = math.sqrt(sum(a * a for a in axis)) or 1.0
    x, y, z = (a / n for a in axis)
    c, s = math.cos(angle), math.sin(angle); C = 1.0 - c
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


def _mul(a: Mat, b: Mat) -> Mat:
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _apply(m: Mat, v: Sequence[float]) -> Vec:
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def _transpose(m: Mat) -> Mat:
    return [[m[j][i] for j in range(3)] for i in range(3)]


IDENTITY = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
# robot (X right, Y up, Z out of the back) -> tracker world (x forward, y right, z down): x = -Z, y = X, z = -Y (a proper rotation)
C_ROBOT_TO_TRACK = [[0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]
C_TRACK_TO_ROBOT = _transpose(C_ROBOT_TO_TRACK)
M_LEVEL = C_TRACK_TO_ROBOT                 # robot <- a level case (x forward, y right, z down): the mount that reads zero attitude at home


def robot_to_track(p: Sequence[float]) -> Vec:
    return [-p[2], p[0], -p[1]]                 # C_ROBOT_TO_TRACK applied by hand (0.8.100: the track canvas converts thousands of points per redraw)


def track_to_robot(p: Sequence[float]) -> Vec:
    return [p[1], -p[2], -p[0]]                 # C_TRACK_TO_ROBOT applied by hand


# ------------------------------------------------------------------------------------------------------------ the chain
def joint_angles(model: Dict, positions: Dict[str, float]) -> Dict[str, float]:
    """Each joint's angle (rad) from the motors' positions relative to their centers ({motor id: rad for a rotary, m for a linear}).
    A joint whose motor is not there reads 0."""
    out = {}
    for j in model["joints"]:
        if j.get("type") == "pushrod":
            ids = j.get("motors") or ([j["motor"]] if j.get("motor") else [])
            travel = [positions[i] for i in ids if i in positions]
            arm = float(j.get("arm_mm", 44.7) or 44.7) / 1000.0
            if not travel:                                                          # the pair not there or not homed: the link at its zero (upright)
                out[j["id"]] = 0.0; continue
            trav = sum(travel) / len(travel)                                         # m from the stroke's center: the pair moves together
            zero = float(j.get("zero_travel_mm", 0.0) or 0.0) / 1000.0              # 0.8.96: the travel at which the link is at its zero (the rig: the + stroke end)
            out[j["id"]] = (trav - zero) / arm if arm else 0.0
        else:
            out[j["id"]] = float(positions.get(j.get("motor", ""), 0.0))
    return out


def imu_pose(model: Dict, angles: Dict[str, float]) -> Tuple[Mat, Vec]:
    """The IMU's orientation (robot <- IMU link, 3 x 3) and position (mm, robot frame) for the joint angles: the chain's joints in
    order, each turning everything above it about its own origin."""
    R = IDENTITY
    p = list(model["imu"]["mount_mm"])
    for j in reversed(model["joints"]):                                              # the joint nearest the IMU first, down to the root
        a = float(angles.get(j["id"], 0.0))
        if a == 0.0:
            continue
        Rj = _rot_axis(j["axis"], a); o = j["origin_mm"]
        p = [oi + v for oi, v in zip(o, _apply(Rj, [pi - oi for pi, oi in zip(p, o)]))]
        R = _mul(Rj, R)
    return R, p


def center_known(app, mo) -> bool:
    """Whether this motor's center (its home) has been found this session - without it the chain takes the joint as at home (0.8.91:
    an unhomed linear pair at an absolute 0.344 m read as 131 deg of bow before)."""
    try:
        node = mo.get("node"); runner = getattr(app, "runner", None)
        if node is None or runner is None:
            return False
        return bool(runner._cal_valid(node)) and runner.nodes[node].center_rad is not None
    except Exception:
        return False


def unhomed_motors(app) -> List[str]:
    """The ids of the selected motors whose center is not known (the chain takes those joints as at home)."""
    out = []
    for mo in getattr(app, "motors", []) or []:
        cfg = mo.get("cfg")
        if cfg is not None and getattr(cfg, "id", "") and not center_known(app, mo):
            out.append(cfg.id)
    return out


def positions_from_app(app) -> Dict[str, float]:
    """{motor id: position relative to its center} from the application's selected motors (rad for a rotary, m for a linear). A motor
    whose center is not known is left out, so its joint reads 0 - at home - rather than its absolute reading (0.8.91)."""
    out = {}
    for mo in getattr(app, "motors", []) or []:
        cfg = mo.get("cfg"); m = mo.get("master")
        if cfg is None or m is None or not getattr(cfg, "id", ""):
            continue
        if not center_known(app, mo):
            continue
        pos = None
        t = getattr(m, "telemetry", None) or {}
        for k in ("actuator__position__fxp_rad", "actuator__position__m__fxp", "position_rad"):
            if isinstance(t.get(k), (int, float)):
                pos = float(t[k]); break
        if pos is None:
            b = getattr(m, "backend", None)
            pos = float(getattr(b, "pos", 0.0) or 0.0) if b is not None else 0.0
        try:
            center = float(app._center_for(m))
        except Exception:
            center = 0.0
        out[cfg.id] = pos - center
    return out


def rpy_to_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> Mat:
    """Rz(yaw) . Ry(pitch) . Rx(roll): a frame rolled about X, then pitched about Y, then yawed about Z (the robot's axes)."""
    return _mul(_rot_axis([0, 0, 1], math.radians(yaw_deg)), _mul(_rot_axis([0, 1, 0], math.radians(pitch_deg)), _rot_axis([1, 0, 0], math.radians(roll_deg))))


def matrix_to_rpy(m: Mat) -> Vec:
    """The inverse of rpy_to_matrix, degrees (pitch in -90..90)."""
    sp = -m[2][0]
    sp = max(-1.0, min(1.0, sp))
    pitch = math.asin(sp)
    if abs(sp) < 0.999999:
        roll = math.atan2(m[2][1], m[2][2]); yaw = math.atan2(m[1][0], m[0][0])
    else:                                                                            # gimbal lock: put it all in roll
        roll = math.atan2(-m[1][2], m[1][1]); yaw = 0.0
    return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]


def mount_matrix(model: Dict) -> Mat:
    """robot <- IMU case: the case's axes in the robot frame, from the model's mount_rpy_deg - roll, pitch, yaw of the case from level
    (x forward, y right, z down), so [0, 0, 0] gives M_LEVEL."""
    try:
        r, p, y = (float(v) for v in model["imu"].get("mount_rpy_deg", [0, 0, 0]))
    except Exception:
        return M_LEVEL
    return _mul(M_LEVEL, rpy_to_matrix(r, p, y))


def mount_rpy(M: Mat) -> Vec:
    """The inverse: the case's roll, pitch, yaw from level for a mount matrix (robot <- case)."""
    return matrix_to_rpy(_mul(_transpose(M_LEVEL), M))


def axis_angle(m: Mat) -> Tuple[Vec, float]:
    """The unit axis and the angle (rad, 0..pi) of a rotation matrix; the axis is (0, 0, 0) for no rotation."""
    c = max(-1.0, min(1.0, (m[0][0] + m[1][1] + m[2][2] - 1.0) / 2.0))
    ang = math.acos(c)
    if ang < 1e-9:
        return [0.0, 0.0, 0.0], 0.0
    if ang < math.pi - 1e-6:
        v = [m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1]]
        n = math.sqrt(sum(x * x for x in v)) or 1.0
        return [x / n for x in v], ang
    # a half turn: the axis from the symmetric part
    v = [math.sqrt(max(0.0, (m[i][i] + 1.0) / 2.0)) for i in range(3)]
    i = max(range(3), key=lambda k: v[k])
    for k in range(3):
        if k != i and v[k] > 0 and m[i][k] < 0:
            v[k] = -v[k]
    return v, ang


def _unit(v: Sequence[float]) -> Vec:
    n = math.sqrt(sum(x * x for x in v)) or 1.0
    return [x / n for x in v]


def _cross(a: Sequence[float], b: Sequence[float]) -> Vec:
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return sum(x * y for x, y in zip(a, b))


def rotation_between(a: Sequence[float], b: Sequence[float]) -> Mat:
    """The smallest rotation taking direction a to direction b (identity when they agree; a half turn about a perpendicular when
    they oppose)."""
    a = _unit(a); b = _unit(b)
    c = _cross(a, b); s = math.sqrt(_dot(c, c)); d = _dot(a, b)
    if s < 1e-9:
        if d > 0:
            return [row[:] for row in IDENTITY]
        p = _cross(a, (1.0, 0.0, 0.0))
        if math.sqrt(_dot(p, p)) < 1e-6:
            p = _cross(a, (0.0, 1.0, 0.0))
        return _rot_axis(p, math.pi)
    return _rot_axis(c, math.atan2(s, d))


DRAW_FROM_BEHIND = [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]   # robot -> the Sensors page's drawing frame (x right, y toward you, z down): the view from behind the torso


def case_in_robot(R: Mat, mount_rpy_deg: Sequence[float], stored: Optional[Mat] = None, R_ref: Optional[Mat] = None) -> Tuple[Mat, Mat]:
    """The IMU's case in the robot frame, as the Sensors page draws it (0.8.92): (the case, the axes the IMU reports), both robot <- .
    R: the attitude the IMU reports (level <- its body frame); mount_rpy_deg: the case's mount from level (the ORIENTATION
    drop-downs, robot_model.imu.mount_rpy_deg); stored: the reference-frame rotation stored in the sensor (body <- case; None or
    the identity when it reports in the case's own axes); R_ref: the attitude the IMU reported when the case was as mounted - the
    reference (None: now, so the case is drawn exactly as mounted). The case is the mount turned by the IMU's rotation since the
    reference, the Monitor's arm-mode formula: robot <- level is fixed by the mount and R_ref, and from then on the case follows R.
    No gravity in it: the simulator's level IMU with the drop-downs at roll 90 shows a case rolled 90, and a yaw, a pitch or a roll of
    the IMU since the reference turns the case about that axis of the robot frame."""
    Mt = rpy_to_matrix(*mount_rpy_deg)
    Rhome = _mul(M_LEVEL, Mt)                                                      # robot <- case, as mounted
    Ft = _transpose(stored) if stored is not None else [row[:] for row in IDENTITY]
    Rbox = Rhome if R_ref is None else _mul(_mul(Rhome, _transpose(R_ref)), R)   # (robot <- level) R, the level frame fixed at the reference
    return Rbox, _mul(Rbox, Ft)


def triad(a1: Sequence[float], a2: Sequence[float], b1: Sequence[float], b2: Sequence[float]) -> Mat:
    """The rotation R with R a1 = b1 exactly and R a2 as close to b2 as the first allows (the TRIAD attitude solution): two
    directions seen in two frames fix the rotation between them."""
    def frame(u, v):
        e1 = _unit(u); w = [x - _dot(v, e1) * y for x, y in zip(v, e1)]; e2 = _unit(w); e3 = _cross(e1, e2)
        return [[e1[i], e2[i], e3[i]] for i in range(3)]                             # columns e1 e2 e3
    A = frame(a1, a2); B = frame(b1, b2)
    return _mul(B, _transpose(A))


def align_mount(pairs: Sequence[Tuple[Mat, Mat]], min_deg: float = 5.0) -> Optional[Dict]:
    """The IMU's mount on its link from motion: pairs of (Rc, R) taken over a motion that turned about two different axes (the hip and
    the bow of a Find Home All), Rc the link's orientation from the chain (robot <- link) and R the IMU's reported attitude (its
    world <- case). The model is R = C^T . Rc . M for an unknown world (C: robot <- IMU world, the heading reference and the zero) and
    the unknown mount M (robot <- case, the case's axes on the link). Relative rotations drop M: Rc_i Rc_j^T = C (R_i R_j^T) C^T, so the
    axis of each relative turn, seen in the robot frame (from the chain) and in the IMU's world (from the attitude), is one direction
    pair; two turns about different axes give C by TRIAD, then M = Rc^T C R from any pair. Returns {"mount": M, "mount_rpy_deg",
    "C", "turns": [deg, deg], "residual_deg"} or None when the motion did not turn about two different axes by at least min_deg."""
    n = len(pairs)
    if n < 2:
        return None
    # the first turn: the largest relative rotation among the pairs (the ends of the motion)
    best = None
    step = max(1, n // 40)
    idx = list(range(0, n, step)) + ([n - 1] if (n - 1) % step else [])
    for a in idx:
        for b in idx:
            if b <= a:
                continue
            rel = _mul(pairs[b][0], _transpose(pairs[a][0])); ax, ang = axis_angle(rel)
            if best is None or ang > best[0]:
                best = (ang, a, b, ax)
    if best is None or math.degrees(best[0]) < min_deg:
        return None
    ang1, a1i, b1i, b1 = best
    a1 = axis_angle(_mul(pairs[b1i][1], _transpose(pairs[a1i][1])))[0]
    # the second turn: the one whose axis is farthest from the first (its component across b1, weighted by the angle)
    best2 = None
    for a in idx:
        for b in idx:
            if b <= a:
                continue
            rel = _mul(pairs[b][0], _transpose(pairs[a][0])); ax, ang = axis_angle(rel)
            if math.degrees(ang) < min_deg:
                continue
            perp = math.sqrt(max(0.0, 1.0 - _dot(ax, b1) ** 2)) * ang
            if best2 is None or perp > best2[0]:
                best2 = (perp, a, b, ax, ang)
    if best2 is None or math.sqrt(max(0.0, 1.0 - _dot(best2[3], b1) ** 2)) < 0.25:
        return None                                                                  # the two turns are about (nearly) the same axis
    _, a2i, b2i, b2, ang2 = best2
    a2 = axis_angle(_mul(pairs[b2i][1], _transpose(pairs[a2i][1])))[0]
    C = triad(a1, a2, b1, b2)                                                        # robot <- IMU world
    # the mount from every pair, the median of the rpy as the answer, the spread as the residual
    Ms = [_mul(_mul(_transpose(Rc), C), R) for Rc, R in pairs[::step]]
    rpys = [mount_rpy(M) for M in Ms]
    med = [sorted(r[i] for r in rpys)[len(rpys) // 2] for i in range(3)]
    M = _mul(M_LEVEL, rpy_to_matrix(*med))
    resid = max(math.degrees(axis_angle(_mul(Mi, _transpose(M)))[1]) for Mi in Ms)
    return {"mount": M, "mount_rpy_deg": [round(v, 2) for v in med], "C": C, "turns": [round(math.degrees(ang1), 1), round(math.degrees(ang2), 1)],
            "residual_deg": round(resid, 2)}


# ------------------------------------------------------------------------------------------------- the Monitor's track view
VIEW_DEFAULT = (-30.0, 20.0)
VIEWS = {                                      # the six orthogonal views: (azimuth, elevation) - the camera on that axis, looking at the origin
    "back": (0.0, 0.0),                        # from +Z, behind the robot: X right, Y up (the natural plot)
    "front": (180.0, 0.0),                     # from -Z, facing the robot: X left, Y up
    "right": (-90.0, 0.0),                     # from +X: Z left, Y up
    "left": (90.0, 0.0),                       # from -X: Z right, Y up
    "top": (0.0, 90.0),                        # from +Y: X right, Z down the screen
    "bottom": (0.0, -90.0),                    # from -Y: X right, Z up the screen
}


def view_rows(view=None) -> Tuple[Vec, Vec, Vec]:
    """The screen's right, down and toward-you directions as unit vectors in the robot frame for a view (azimuth, elevation, degrees):
    screen x = row_x . p, screen y = row_y . p, depth = row_d . p for a robot-frame point p (0.8.85: the pan moves the view's center
    along the first two)."""
    az, el = view if view is not None else VIEW_DEFAULT
    ca, sa = math.cos(math.radians(az)), math.sin(math.radians(az))
    ce, se = math.cos(math.radians(el)), math.sin(math.radians(el))
    return [ca, 0.0, sa], [-sa * se, -ce, ca * se], [-sa * ce, se, ca * ce]


def project_robot(p: Sequence[float], view=None) -> Tuple[float, float, float]:
    """A robot-frame point on the screen: (x right, y down, depth toward you), unit length = the point's length."""
    rx, ry, rd = view_rows(view)
    return _dot(rx, p), _dot(ry, p), _dot(rd, p)


def view_project(p: Sequence[float], view=None) -> Tuple[float, float, float]:
    """A point of the tracker's world frame (x forward, y right, z down) on the Monitor's track canvas, shown in the robot frame: X to
    the right, Y up the screen, Z (out of the back of the torso) toward you. view: (azimuth, elevation) in degrees - the camera turned
    about the robot's Y axis, then tilted (0.8.83: an orthographic view the right mouse button turns; the default looks from behind,
    a little from the right and above, so all three axes show). Returns screen x, screen y (down the screen) and a depth (toward you)."""
    return project_robot(track_to_robot(p), view)


def chain_attitude(app) -> Optional[Mat]:
    """The IMU link's orientation from the motors' positions now, robot <- link, in the robot frame. None when the application has no
    motors. The Monitor's arm mode anchors its Reset to this (0.8.83), so a track is drawn from the home position whatever the joints
    were doing when Reset was pressed, and the Align button pairs it with the IMU's attitude to measure the mount (0.8.85)."""
    try:
        positions = positions_from_app(app)
        if not positions:
            return None
        model = model_of(app)
        R, _ = imu_pose(model, joint_angles(model, positions))
        return R
    except Exception:
        return None


def chain_attitude_track(app) -> Optional[Mat]:
    """chain_attitude in the tracker's world frame (x forward, y right, z down)."""
    R = chain_attitude(app)
    return None if R is None else _mul(_mul(C_ROBOT_TO_TRACK, R), C_TRACK_TO_ROBOT)


def model_of(app) -> Dict:
    """The application's model: the system configuration's "robot", else DEFAULT."""
    try:
        return load(getattr(getattr(app, "syscfg", None), "robot_model", None))
    except Exception:
        return load(None)


def mount_key(imu) -> str:
    """Which of the model's mounts an IMU uses: "livox" for the Livox Mid-360's IMU (the object, its kind, or the key itself), ""
    for the robot's IMU (the VN-100 and every other: the model's "imu")."""
    if isinstance(imu, str):
        return "livox" if imu in ("livox", "livox_imu") else ""
    return "livox" if getattr(imu, "kind", "") == "livox_imu" else ""


def model_for(app, imu=None) -> Dict:
    """The application's model as this IMU sees it (0.8.103): model_of with the IMU's own mount in "imu" (and its key in "imu_key"),
    so imu_pose, mount_matrix and the rest work for the Livox IMU as they do for the VN-100. A fresh copy, as model_of's."""
    model = model_of(app)
    k = mount_key(imu)
    if k and k in model.get("imus", {}):
        model["imu"] = dict(model["imus"][k]); model["imu_key"] = k
    return model


def set_mount(app, imu=None, mount_rpy_deg=None, mount_mm=None) -> Dict:
    """Write an IMU's mount into the system configuration's robot model: the model's "imu" for the robot's IMU, its own entry under
    "imus" for the Livox IMU (whose lidar extrinsics in the configuration's lidars follow). Returns the model as that IMU sees it."""
    model = model_of(app)
    k = mount_key(imu)
    ent = model["imus"].setdefault(k, {"mount_mm": [0.0, 0.0, 0.0], "link": "bow", "mount_rpy_deg": [0.0, 0.0, 0.0]}) if k else model["imu"]
    if mount_rpy_deg is not None:
        ent["mount_rpy_deg"] = [float(v) for v in mount_rpy_deg]
    if mount_mm is not None:
        ent["mount_mm"] = [float(v) for v in mount_mm]
    cfg = getattr(app, "syscfg", None)
    if cfg is not None:
        cfg.robot_model = model
        if k == "livox" and hasattr(cfg, "lidars"):
            cfg.lidars.setdefault("livox", {})["extrinsic"] = lidar_extrinsic(model)
    return model_for(app, imu)


def lidar_extrinsic(model: Dict, key: str = "livox") -> List[float]:
    """The lidar's extrinsics in the robot frame from its IMU's mount: [roll, pitch, yaw (deg), x, y, z (mm)] as Livox defines them -
    p_robot = Rz(yaw) Ry(pitch) Rx(roll) p_lidar + (x, y, z). The IMU's case is read x forward, y right, z down; the lidar's own
    frame is x forward, y left, z up (the dome), half a turn about x from it."""
    ent = (model.get("imus") or {}).get(key) or model["imu"]
    M = mount_matrix({"imu": ent})                                                  # robot <- the IMU's case (x forward, y right, z down)
    R = [[M[i][0], -M[i][1], -M[i][2]] for i in range(3)]                           # robot <- lidar (x forward, y left, z up)
    rpy = [round(v, 3) + 0.0 for v in matrix_to_rpy(R)]
    rpy = [v + 360.0 if v < -1e-9 else v for v in rpy]
    return rpy + [float(v) for v in ent.get("mount_mm", [0.0, 0.0, 0.0])]


CONNECTOR_DIRS = {"+x": (1.0, 0.0, 0.0), "-x": (-1.0, 0.0, 0.0), "+z": (0.0, 0.0, 1.0), "-z": (0.0, 0.0, -1.0)}


def lidar_mount(connector: str = "+x", roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0, position_mm: Sequence[float] = (0.0, 0.0, 0.0)) -> Dict:
    """A Mid-360's mount from how it is described on the robot (0.8.103): the connector pointing along a horizontal axis of the robot
    frame ("+x" right, "-x" left, "+z" back, "-z" front) with the dome up, then turned by roll, pitch, yaw (deg) about the lidar's
    OWN axes - roll about its X (the axis through the connector; X points away from the connector), pitch about its Y, yaw about
    its Z (the dome's axis), right-handed. Returns {"mount_rpy_deg", "mount_mm"} (the IMU's mount for robot_model.imus.livox),
    "extrinsic" (the lidar's six numbers in the robot frame) and "axes" (the lidar's X, Y, Z in the robot frame)."""
    c = CONNECTOR_DIRS[str(connector).lower()]
    x = [-v for v in c]; z = [0.0, 1.0, 0.0]; y = _cross(z, x)
    R = _mul([[x[i], y[i], z[i]] for i in range(3)], rpy_to_matrix(roll, pitch, yaw))     # robot <- lidar
    M = [[R[i][0], -R[i][1], -R[i][2]] for i in range(3)]                             # robot <- the IMU's case (x forward, y right, z down)
    rpy = [round(v, 3) + 0.0 for v in mount_rpy(M)]
    ent = {"mount_mm": [float(v) for v in position_mm], "link": "bow", "mount_rpy_deg": [v + 360.0 if v < -1e-9 else v for v in rpy]}
    return {"mount_rpy_deg": ent["mount_rpy_deg"], "mount_mm": ent["mount_mm"], "extrinsic": lidar_extrinsic({"imus": {"livox": ent}, "imu": ent}),
            "axes": [[round(R[i][j], 4) + 0.0 for i in range(3)] for j in range(3)]}


def mount_from_extrinsic(ext: Sequence[float]) -> Dict:
    """The inverse: the IMU's mount ({"mount_rpy_deg", "mount_mm"}) for a lidar's extrinsics in the robot frame."""
    R = rpy_to_matrix(*[float(v) for v in ext[0:3]])
    M = [[R[i][0], -R[i][1], -R[i][2]] for i in range(3)]
    rpy = [round(v, 3) + 0.0 for v in mount_rpy(M)]
    return {"mount_rpy_deg": [v + 360.0 if v < -1e-9 else v for v in rpy], "mount_mm": [float(v) for v in ext[3:6]]}


def describe(model: Dict) -> str:
    """One line per joint and the IMU, for the log and the help."""
    lines = [model.get("frame", "")]
    for j in model["joints"]:
        drive = ("%s, pushrod arm %g mm" % (" + ".join(j.get("motors") or []), j.get("arm_mm", 0))) if j.get("type") == "pushrod" else j.get("motor", "")
        lines.append("%s (%s): origin %s mm, axis %s, driven by %s" % (j.get("label", j["id"]), j["id"], j["origin_mm"], j["axis"], drive))
    lines.append("IMU at %s mm on the %s link" % (model["imu"]["mount_mm"], model["imu"].get("link", "last")))
    for k, v in (model.get("imus") or {}).items():
        lines.append("%s IMU at %s mm on the %s link, roll, pitch, yaw %s deg from level" % (k, v.get("mount_mm"), v.get("link", "last"), v.get("mount_rpy_deg")))
    return "\n".join(lines)
