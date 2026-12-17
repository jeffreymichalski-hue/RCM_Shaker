"""Which motors and which FRU-joints a test exercises, and how the tests are grouped by them (0.8.111). No tkinter here.

A test names the system configuration it runs on in its `system` step and addresses its motors by node number: node n is the n-th
motor of that configuration, and a motor in a coupled group brings the group's other motors along. The motors are tied to joints by the
configuration's robot model (frus.motors_of: on the torso rig MR_003 is the torso's waist yaw, the pair ML_001 / ML_002 its waist pitch).
A test with no system step is a bench test of one actuator: it has no joint, and it is of the motor type its moves are written for
(rotary, linear).

info(test, moves)   -> {"system", "motors", "types", "joints", "bench"}
group_of(info)      -> (order, key, label): the heading a test is listed under on the Test page
grouped(tests, moves, robot) -> [(key, label, [tests])] in the order of the robot's FRUs, bench tests after them
for_joint / for_motor -> the tests the sidebar lists under a joint and under a motor
"""
import json
import os
from typing import Dict, List, Optional, Tuple

from . import frus as FR
from .syscfg import SYSCFG_DIR

# steps that address no motor: their node number is a place holder
NO_MOTOR_OPS = ("system", "imu_zero", "imu_track_clear", "imu_track_save", "monitor", "lidar_connect", "imu_connect", "dwell")

_SYS_CACHE: Dict[str, Tuple[float, Optional[dict]]] = {}


def _root() -> str:
    from . import motion
    return motion.project_dir()                       # looked up at call time: the unit tests point it at their own data folder


def system(name: str, folder: Optional[str] = None) -> Optional[dict]:
    """A system configuration's motors and joint map: {"motors": [(id, type, group)], "joint_of": {motor id: "<fru>.<joint>"}, "robot"}.
    Read from systems/<name> and kept until the file changes; None when it cannot be read."""
    if not name:
        return None
    path = os.path.join(folder or os.path.join(_root(), SYSCFG_DIR), name if name.endswith(".json") else name + ".json")
    try:
        mt = os.path.getmtime(path)
    except OSError:
        return None
    hit = _SYS_CACHE.get(path)
    if hit and hit[0] == mt:
        return hit[1]
    out = None
    try:
        with open(path) as fh:
            d = json.load(fh)
        from .kinematics import load as load_model
        motors = [(str(m.get("id", "") or ""), str(m.get("type", "") or ""), str(m.get("group", "") or "")) for m in d.get("motors", []) if isinstance(m, dict)]
        ids = {m[0] for m in motors}
        joint_of = {}
        for key, ms in FR.motors_of(load_model(d.get("robot_model"))).items():
            for mid in ms:
                if mid in ids:
                    joint_of.setdefault(mid, key)
        out = {"motors": motors, "joint_of": joint_of, "robot": str(d.get("robot", "") or "")}
    except Exception:
        out = None
    _SYS_CACHE[path] = (mt, out)
    return out


def info(test, moves: Optional[dict] = None, folder: Optional[str] = None) -> Dict:
    """What a test exercises. motors: the ids, in the configuration's order; types: the motor types; joints: "<fru>.<joint>" keys in
    the FRUs' order; bench: True for a test with no system configuration."""
    name = next((str((s.params or {}).get("config") or "") for s in test.steps if s.op == "system" and (s.params or {}).get("config")), "")
    cfg = system(name, folder)
    nodes = []
    for s in test.steps:
        if s.op not in NO_MOTOR_OPS and isinstance(s.node, int) and s.node not in nodes:
            nodes.append(s.node)
    motors: List[str] = []; types: List[str] = []; joints: List[str] = []
    if cfg:
        picked = set()
        for n in nodes:
            if 1 <= n <= len(cfg["motors"]):
                mid, mtype, group = cfg["motors"][n - 1]
                picked.add(mid)
                if group:
                    picked |= {m[0] for m in cfg["motors"] if m[2] == group}
        for mid, mtype, _g in cfg["motors"]:
            if mid in picked:
                motors.append(mid)
                if mtype and mtype not in types:
                    types.append(mtype)
                key = cfg["joint_of"].get(mid)
                if key and key not in joints:
                    joints.append(key)
        order = ["%s.%s" % (f.id, j.id) for f in FR.FRUS for j in f.joints]
        joints.sort(key=lambda k: order.index(k) if k in order else 999)
    if not types:                                                   # no configuration: the type its moves are written for
        for s in test.steps:
            mv = (moves or {}).get(s.move_id) if s.move_id else None
            mt = getattr(mv, "motor_type", "")
            if mt and mt not in types:
                types.append(mt)
    return {"system": name if cfg else "", "motors": motors, "types": types, "joints": joints, "bench": not cfg}


def _joint_label(key: str) -> str:
    fid, _, jid = key.partition(".")
    f = FR.BY_ID.get(fid); j = FR.joint(fid, jid)
    return "%s  >  %s" % (f.label, j.label) if f and j else key


def group_of(inf: Dict) -> Tuple[int, str, str]:
    """(order, key, label) of the heading a test goes under: its joint; its FRU when it moves several joints of one; "Several FRUs";
    and for a test that is tied to no joint, the bench heading of its motor type."""
    joints = inf["joints"]
    frus = []
    for k in joints:
        f = k.split(".", 1)[0]
        if f not in frus:
            frus.append(f)
    fru_order = [f.id for f in FR.FRUS]
    if len(joints) == 1:
        f = frus[0]; j = joints[0].split(".", 1)[1]
        ji = [x.id for x in FR.BY_ID[f].joints].index(j) if f in FR.BY_ID and FR.joint(f, j) else 99
        return (fru_order.index(f) * 100 + 1 + ji if f in fru_order else 9000, "joint:" + joints[0], _joint_label(joints[0]))
    if len(frus) == 1:
        f = frus[0]; lab = FR.BY_ID[f].label if f in FR.BY_ID else f
        return (fru_order.index(f) * 100 + 90 if f in fru_order else 9000, "fru:" + f,
                "%s  >  %s" % (lab, " + ".join((FR.joint(*k.split(".", 1)).label if FR.joint(*k.split(".", 1)) else k) for k in joints)))
    if len(frus) > 1:
        return (9500, "frus", "Several FRUs  >  " + " + ".join((FR.BY_ID[f].label if f in FR.BY_ID else f) for f in frus))
    types = sorted(inf["types"])
    if types == ["rotary"]:
        return (9600, "bench:rotary", "Bench  >  Rotary actuator")
    if types == ["linear"]:
        return (9601, "bench:linear", "Bench  >  Linear actuator")
    if types:
        return (9602, "bench:mixed", "Bench  >  Rotary and linear actuators")
    return (9700, "other", "Other")


def grouped(tests, moves: Optional[dict] = None, folder: Optional[str] = None) -> List[Tuple[str, str, list]]:
    """[(key, label, [tests])]: the tests under their headings, the headings in the order of the FRUs and their joints."""
    groups: Dict[str, list] = {}
    for t in tests:
        order, key, label = group_of(info(t, moves, folder))
        g = groups.setdefault(key, [order, label, []])
        g[2].append(t)
    return [(k, g[1], g[2]) for k, g in sorted(groups.items(), key=lambda kv: (kv[1][0], kv[0]))]


def for_joint(tests, fru_id: str, joint_id: str, moves: Optional[dict] = None, folder: Optional[str] = None) -> list:
    """The tests that move a joint."""
    key = "%s.%s" % (fru_id, joint_id)
    return [t for t in tests if key in info(t, moves, folder)["joints"]]


def for_motor(tests, motor_id: str, motor_type: str = "", moves: Optional[dict] = None, folder: Optional[str] = None) -> list:
    """The tests that run a motor: those whose configuration drives it, and the bench tests written for its type."""
    out = []
    for t in tests:
        inf = info(t, moves, folder)
        if motor_id in inf["motors"] or (inf["bench"] and motor_type and inf["types"] == [motor_type]):
            out.append(t)
    return out
