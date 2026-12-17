"""System configuration: the motors A2 RCM Shaker found, their ids and names, and per-motor settings.

Motor ids are assigned at discovery, in bus order: ML_### for a linear actuator, MR_### for a rotary,
with ### counting up across both types (three motors are 001, 002, 003 whatever their types). The
id is also the default name. A file in systems/ keeps, per motor: the name, the Limits page values (SI)
and the Move page settings for each move kind (in the move file's units: degrees for rotary, mm for
linear). Nothing is loaded by itself: the application starts from the discovery every time, and a file is
loaded only when the user picks it, and accepted only when its motors match what was found, in
order, type for type; otherwise the discovery ids and defaults stand. templates/systemcfg.json is
the blank template (an empty motor list) and is read-only."""
import os
import json
from dataclasses import dataclass, field, asdict
from typing import Dict, List, Optional

SYSCFG_DIR = "systems"                      # the configurations the user saves, under their own names
SYSCFG_TEMPLATE = os.path.join("templates", "systemcfg.json")   # the blank, read-only template; never written
MOVE_SETTING_KEYS = ("plus_limit", "minus_limit", "target", "amplitude", "speed", "accel", "period_s", "kp", "kd",
                     "completion", "timeout_s", "tolerance", "ff_torque_nm", "gravity_nm", "gravity_zero_deg")


HOME_DEFAULTS = {"rotary": {"fast": 30.0, "slow": 10.0, "slow_zone": 8.0, "center": 45.0, "ff": 0.0, "search_force": 6.0},     # deg/s, deg; ff and search force N m
                 "linear": {"fast": 40.0, "slow": 8.0, "slow_zone": 4.0, "center": 50.0, "ff": 0.0, "search_force": 300.0}}    # mm/s, mm; ff and search force N
# "search_force" is how hard Find Home pushes above ff to find a stop (the spring clamp during the search); size it for the
# load: the empty RCM arm searched at 300 N, with the 12 kg fixture it needs about 500 N; the rotary with the fixture 15 N m.

# Manual-control defaults per motor, in display units (mm or deg): the Move page's jog speed, generated-move
# amplitude and period, ramp speed, sweep speed and margin. Loaded into the fields with the tab, saved from them.
MANUAL_DEFAULTS = {"rotary": {"jog": 10.0, "amplitude": 5.0, "period_s": 4.0, "ramp_speed": 15.0, "sweep_speed": 4.5, "margin": 5.0},
                   "linear": {"jog": 5.0, "amplitude": 5.0, "period_s": 4.0, "ramp_speed": 10.0, "sweep_speed": 10.0, "margin": 3.0}}

def manual_params(motor_type: str, stored: Optional[Dict] = None) -> Dict[str, float]:
    p = dict(MANUAL_DEFAULTS["linear" if motor_type == "linear" else "rotary"])
    if stored:
        for k, v in stored.items():
            try:
                p[k] = float(v)
            except (TypeError, ValueError):
                pass
    return p
# "ff" is the gravity feed-forward (N for a linear, N m for a rotary): the constant effort the axis needs to hold
# its load. It is applied throughout Find Home, Go Home and the hold after an enable, so a loaded axis can lift
# itself and the stall detector sees the stop rather than the weight. Measure it once: hold at Kp, read the steady
# error, ff = Kp x error (sign: positive pushes toward + travel).


def home_params(motor_type: str, stored: Optional[Dict] = None) -> Dict[str, float]:
    out = dict(HOME_DEFAULTS.get(motor_type, HOME_DEFAULTS["rotary"]))
    for k, v in (stored or {}).items():
        if k in out:
            try:
                out[k] = float(v)
            except (TypeError, ValueError):
                pass
    return out


def motor_id(n: int, motor_type: str) -> str:
    return "%s_%03d" % ("ML" if motor_type == "linear" else "MR", n)


@dataclass
class MotorCfg:
    id: str                                   # ML_001 / MR_002 ... from discovery
    type: str                                 # "linear" | "rotary"
    part: str = ""                            # PB320 / RB430 from the specification
    name: str = ""                            # user label; defaults to the id
    limits: Dict[str, float] = field(default_factory=dict)        # Limits page, SI
    moves: Dict[str, Dict] = field(default_factory=dict)          # per move kind: Move page settings, file units
    home: Dict[str, float] = field(default_factory=dict)          # Find Home speeds: fast, slow, slow_zone, center (deg/s or mm/s)
    travel: Dict[str, float] = field(default_factory=dict)        # override of the specification stroke for this unit: working, absolute (deg or mm)
    group: str = ""                                               # coupled group letter ("" = not coupled); members move together
    mode_gains: Dict[str, Dict[str, float]] = field(default_factory=dict)   # per control mode number (as a string): {"kp":, "kd":} safe starting gains
    hold_on_enable: bool = True                                   # enable holds the current position (saved mode-5 gains + gravity ff) instead of floating; the only release is E-STOP
    manual: Dict[str, float] = field(default_factory=dict)        # Move page manual-control defaults (jog, amplitude, period_s, ramp_speed, sweep_speed, margin), display units

    def label(self) -> str:
        return self.name or self.id

    def ensure_gains(self) -> bool:
        """Seed the saved mode-5 gains from the type default when a motor entry has none. Returns True if seeded."""
        if "5" not in self.mode_gains:
            self.mode_gains["5"] = dict(GAIN_DEFAULTS.get(self.type, GAIN_DEFAULTS["rotary"]))
            return True
        return False

    def gains_for_mode(self, mode: int) -> Dict[str, float]:
        """Starting Kp/Kd for a mode: the saved pair, else a conservative default for this motor type."""
        g = self.mode_gains.get(str(int(mode)))
        if g and "kp" in g and "kd" in g:
            return {"kp": float(g["kp"]), "kd": float(g["kd"])}
        return dict(MODE_GAIN_DEFAULTS.get(self.type, {}).get(int(mode), MODE_GAIN_DEFAULTS.get(self.type, {}).get(5, {"kp": 0.0, "kd": 0.0})))

    def set_gains_for_mode(self, mode: int, kp: float, kd: float):
        self.mode_gains[str(int(mode))] = {"kp": float(kp), "kd": float(kd)}


# conservative starting gains per motor type and control mode (used until a pair is saved for the motor)
# mode numbers: 5 ACTUATOR_IMPEDANCE on every generation; 7 JOINT_IMPEDANCE and 8 JOINT_POSITION on 1.x releases;
# 11 CASCADE_POSITION on 3.x. (10 is STEPPER_VELOCITY on 1.x - never a gain target.)
# THE gain defaults. Everything that needs a Kp/Kd (moves, holds, Find Home, Go Home, hold-on-enable, the manual
# controls) reads the motor's saved mode-5 gains from the system configuration, and these seed that entry the
# first time a motor is seen; nothing else in the code carries its own gain numbers.
GAIN_DEFAULTS = {"linear": {"kp": 55000.0, "kd": 1000.0},     # PB320_03: the firmware's own impedance constants
                 "rotary": {"kp": 150.0, "kd": 1.25}}         # RB430 bench value
MODE_GAIN_DEFAULTS = {
    "rotary": {5: dict(GAIN_DEFAULTS["rotary"]), 7: {"kp": 20.0, "kd": 1.0}, 8: {"kp": 20.0, "kd": 1.0}, 11: dict(GAIN_DEFAULTS["rotary"])},
    "linear": {5: dict(GAIN_DEFAULTS["linear"]), 7: {"kp": 2000.0, "kd": 100.0}, 8: {"kp": 2000.0, "kd": 100.0}, 11: dict(GAIN_DEFAULTS["linear"])},
}

def default_gains(motor_type: str) -> Dict[str, float]:
    return dict(GAIN_DEFAULTS.get("linear" if motor_type == "linear" else "rotary"))


COUPLING_DEFAULT_SKEW = {"linear": 5.0, "rotary": 5.0}       # mm / deg: how far two coupled motors may differ (unintended skew)


@dataclass
class SystemConfig:
    motors: List[MotorCfg] = field(default_factory=list)
    path: str = ""                            # set when saved or loaded; "" = unsaved discovery defaults
    dirty: bool = False
    couplings: Dict[str, Dict] = field(default_factory=dict)   # group letter -> {"skew": float (mm or deg)}
    robot: str = ""                           # the robot type this configuration is for (robots.py ids: "torso_arm", "a2_biped" ...); "" = not assigned
    imus: Dict[str, Dict] = field(default_factory=dict)   # IMU key ("serial:<n>" or "host:node 3") -> {"mount": [roll, pitch, yaw], "no_magnet": bool}: the Sensors page's choices (0.8.75)
    lidars: Dict[str, Dict] = field(default_factory=dict)   # "livox" -> {"host_ip", "lidar_ip", "claim", ...}: the Lidars page's connection and view settings (0.8.101)
    robot_model: Dict = field(default_factory=dict)         # the kinematic chain (kinematics.load): joints, the IMU mount, the robot frame (0.8.81); empty = kinematics.DEFAULT
    ports: Dict = field(default_factory=dict)               # A2_RCM_Shaker: {"mode": "auto" | "manual", "motors": {motor id: port}} (ports.py)
    monitor: Dict = field(default_factory=dict)             # the Monitor's selection: {"source": "motor:<id>" | "all" | "imu:<key>", "group", "signals": [...], "window_s", ...} (0.8.79)

    # ---- coupled groups ----
    def group_members(self, group: str) -> List[int]:
        """Indexes (0-based, discovery order) of the motors in a group."""
        return [i for i, m in enumerate(self.motors) if group and m.group == group]

    def group_skew(self, group: str) -> float:
        mt = next((m.type for m in self.motors if m.group == group), "linear")
        return float(self.couplings.get(group, {}).get("skew", COUPLING_DEFAULT_SKEW.get(mt, 1.0)))

    def group_leader(self, group: str) -> Optional[int]:
        """Index of the group's leader: its first member in discovery order. The followers' delta
        and phase are defined relative to the leader."""
        idx = self.group_members(group)
        return idx[0] if idx else None

    def member_offset(self, group: str, motor_id: str) -> Dict:
        """{"delta": mm|deg, "phase_s": s} for a follower: delta is how far ahead of the leader
        (from each motor's center) the follower is commanded; phase_s is how long after the
        leader it follows a sine or sweep. The leader's own offset is always 0, 0."""
        off = self.couplings.get(group, {}).get("offsets", {}).get(motor_id, {})
        return {"delta": float(off.get("delta", 0.0)), "phase_s": float(off.get("phase_s", 0.0))}

    def set_member_offset(self, group: str, motor_id: str, delta: float, phase_s: float):
        c = self.couplings.setdefault(group, {})
        c.setdefault("offsets", {})[motor_id] = {"delta": float(delta), "phase_s": float(phase_s)}
        self.dirty = True

    def set_group(self, i: int, group: str) -> Optional[str]:
        """Put motor i in a group (or none); returns an error when the group's type would be mixed."""
        mc = self.motor(i)
        if mc is None:
            return "no such motor"
        if group:
            others = [self.motors[j] for j in self.group_members(group) if j != i]
            if any(o.type != mc.type for o in others):
                return "group %s holds %s actuators; %s is %s - a coupled group must be one type" % (group, others[0].type, mc.label(), mc.type)
            self.couplings.setdefault(group, {"skew": COUPLING_DEFAULT_SKEW.get(mc.type, 1.0)})
        mc.group = group
        self.dirty = True
        return None

    # ---- discovery ----
    @classmethod
    def from_discovery(cls, found) -> "SystemConfig":
        """found: iterable of (motor_type, part) in discovery (bus) order."""
        cfg = cls()
        for i, (mt, part) in enumerate(found, start=1):
            mid = motor_id(i, mt)
            mc = MotorCfg(id=mid, type=mt, part=part or "", name=mid); mc.ensure_gains()
            cfg.motors.append(mc)
        return cfg

    def mismatch(self, found) -> Optional[str]:
        """None when this configuration describes exactly the motors found (count, order, type);
        otherwise a sentence saying what differs."""
        found = list(found)
        if len(found) != len(self.motors):
            return "the configuration has %d motor(s), the discovery found %d" % (len(self.motors), len(found))
        for i, ((mt, part), mc) in enumerate(zip(found, self.motors), start=1):
            if mt != mc.type:
                return "motor %d is a %s in the configuration but a %s was found" % (i, mc.type, mt)
            if mc.part and part and mc.part != part:
                return "motor %d is a %s in the configuration but a %s was found" % (i, mc.part, part)
        return None

    # ---- file ----
    def to_dict(self) -> dict:
        """The configuration as it is written to its file (the form AxonFleet versions and hashes)."""
        data = {"version": 1}
        if self.robot:
            data["robot"] = self.robot
        data.update({"motors": [asdict(m) for m in self.motors], "couplings": self.couplings})
        if self.imus:
            data["imus"] = {k: dict(v) for k, v in self.imus.items()}
        if self.lidars:
            data["lidars"] = {k: dict(v) for k, v in self.lidars.items()}
        if self.robot_model:
            data["robot_model"] = dict(self.robot_model)
        if self.monitor:
            data["monitor"] = dict(self.monitor)
        if self.ports:
            data["ports"] = dict(self.ports)
        return data

    def save(self, path: Optional[str] = None):
        for m in self.motors:
            m.ensure_gains()                                  # the file always carries every motor's mode-5 gains
        p = path or self.path
        if not p:
            raise ValueError("no file name for the system configuration")
        if os.path.abspath(p) == os.path.abspath(SYSCFG_TEMPLATE):
            raise ValueError("%s is the read-only template; save under a name in %s" % (SYSCFG_TEMPLATE, SYSCFG_DIR))
        d = os.path.dirname(p)
        if d:
            os.makedirs(d, exist_ok=True)
        data = self.to_dict()
        tmp = p + ".tmp"
        with open(tmp, "w") as f:
            json.dump(data, f, indent=2)
        os.replace(tmp, p)
        self.path = p
        self.dirty = False

    @classmethod
    def load(cls, path: str) -> "SystemConfig":
        with open(path) as f:
            data = json.load(f)
        cfg = cls(path=path)
        for m in data.get("motors", []):
            cfg.motors.append(MotorCfg(id=m.get("id", ""), type=m.get("type", "rotary"), part=m.get("part", ""),
                                       name=m.get("name", "") or m.get("id", ""), limits=dict(m.get("limits", {})),
                                       moves={k: dict(v) for k, v in m.get("moves", {}).items()}, home=dict(m.get("home", {})), travel=dict(m.get("travel", {})),
                                       group=str(m.get("group", "") or ""), mode_gains={str(k): dict(v) for k, v in m.get("mode_gains", {}).items()},
                                       hold_on_enable=bool(m.get("hold_on_enable", True)), manual=dict(m.get("manual", {}))))
        cfg.couplings = {k: dict(v) for k, v in data.get("couplings", {}).items()}
        cfg.robot = str(data.get("robot", "") or "")
        cfg.imus = {str(k): dict(v) for k, v in (data.get("imus", {}) or {}).items() if isinstance(v, dict)}
        cfg.lidars = {str(k): dict(v) for k, v in (data.get("lidars", {}) or {}).items() if isinstance(v, dict)}
        cfg.monitor = dict(data.get("monitor") or {}) if isinstance(data.get("monitor"), dict) else {}
        cfg.robot_model = dict(data.get("robot_model") or {}) if isinstance(data.get("robot_model"), dict) else {}
        cfg.ports = dict(data.get("ports") or {}) if isinstance(data.get("ports"), dict) else {}
        for m in cfg.motors:
            m.ensure_gains()
        return cfg

    def adopt(self, other: "SystemConfig"):
        """Take names and settings from a matching file over this discovery (ids stay from discovery)."""
        for mine, theirs in zip(self.motors, other.motors):
            mine.name = theirs.name or mine.id
            mine.limits = dict(theirs.limits)
            mine.moves = {k: dict(v) for k, v in theirs.moves.items()}
            mine.home = dict(theirs.home)
            mine.travel = dict(theirs.travel)
            mine.group = theirs.group
            mine.mode_gains = {k: dict(v) for k, v in theirs.mode_gains.items()}   # the file's gains, not the discovery seed
            mine.hold_on_enable = bool(theirs.hold_on_enable)
            mine.manual = dict(theirs.manual)
            mine.ensure_gains()
        self.couplings = {k: dict(v) for k, v in other.couplings.items()}
        self.robot = other.robot
        self.imus = {k: dict(v) for k, v in other.imus.items()}
        self.lidars = {k: dict(v) for k, v in other.lidars.items()}
        self.monitor = dict(other.monitor); self.robot_model = dict(other.robot_model)
        self.ports = dict(other.ports)
        self.path = other.path
        self.dirty = False

    @staticmethod
    def write_template(path: str = SYSCFG_TEMPLATE):
        """The blank template: a version and an empty motor list, read-only."""
        d = os.path.dirname(path)
        if d:
            os.makedirs(d, exist_ok=True)
        with open(path, "w") as f:
            json.dump({"version": 1, "note": "blank A2 RCM Shaker system configuration template - do not edit; saved configurations go in systems/", "motors": []}, f, indent=2)
        os.chmod(path, 0o444)

    # ---- access ----
    def motor(self, i: int) -> Optional[MotorCfg]:
        return self.motors[i] if 0 <= i < len(self.motors) else None

    def labels(self) -> List[str]:
        return [m.label() for m in self.motors]
