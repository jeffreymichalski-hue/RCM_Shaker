"""A2 RCM Shaker parameter manager: every configuration parameter in one registry, with its group, category, default,
limits, units and a short explanation, and a manager that reads and writes the values wherever they live today.

Like QGroundControl's parameter screen, a parameter has a name, a group it is listed under, a default value, the value
now, and the value saved. Nothing here owns the values: a motor parameter lives in the system configuration
(the MotorCfg of that motor, saved in systems/*.json); the few master-wide ones (safety timing) are fixed in the code. Application
settings (default mode, units, color theme) are NOT parameters: see appsettings.py. The pages of the GUI read and write the same places, so a value
set here shows on its page and the other way round. Every change is also recorded in a change journal (who, when, old value, new value).

Units: a parameter's default, minimum and maximum are in STORAGE units (SI for positions and speeds: rad, rad/s, m, m/s).
The manager takes and gives DISPLAY units (deg, deg/s, mm, mm/s) - what the GUI pages show.

No Tk in this file, so the registry and the manager are tested headless (simulation/test_params.py).
"""
import contextlib
import json
import math
import os
import re
import time
from dataclasses import dataclass, asdict
from typing import Callable, Dict, List, Optional, Tuple

from . import master as _master
from . import motion as _motion
from . import syscfg as S

SCOPE_APP, SCOPE_MOTOR = "app", "motor"
GROUP_ORDER = ("Limits", "Home", "Manual", "Control", "Mechanics", "Safety")
CATEGORIES = ("Safety", "Motion", "Control", "Mechanics", "Behavior")

# when a changed value takes effect
APPLY_TEXT = {
    "page": "Held in the system configuration; the page that uses it loads it when the motor's tab opens or Apply is pressed.",
    "live": "Takes effect at once.",
    "restart": "Takes effect the next time A2 RCM Shaker starts.",
    "fixed": "Fixed in the code for now; shown so it can be read, not changed here.",
}

_RAD = 180.0 / math.pi


@dataclass(frozen=True)
class ParamDef:
    name: str                       # unique, upper case: LIM_MAX_VEL
    group: str                      # the list it appears in (GROUP_ORDER)
    category: str                   # what it is for (CATEGORIES)
    scope: str                      # SCOPE_MOTOR: one value per motor; SCOPE_APP: one for the master (fixed)
    ptype: str                      # "float" | "int" | "bool" | "enum"
    default: object                 # storage units: a number, or {"rotary": x, "linear": y}
    units: object = ""              # display units: a string, or {"rotary": "deg", "linear": "mm"}
    short: str = ""                 # one line
    long: str = ""                  # a few sentences: what it does, when to change it
    min: Optional[float] = None     # storage units; for a motor parameter a number or {"rotary":, "linear":}
    max: Optional[float] = None
    choices: Tuple = ()             # for "enum"
    store: str = ""                 # limits | home | manual | gains | travel | hold | constant
    key: str = ""                   # the key inside that store
    si: Optional[str] = None        # "pos" or "vel": kept in rad or m, shown in deg or mm
    apply: str = "page"
    expert: bool = False

    def _pick(self, v, mtype):
        if isinstance(v, dict):
            return v.get("linear" if mtype == "linear" else "rotary")
        return v

    def default_for(self, mtype):
        return self._pick(self.default, mtype)

    def units_for(self, mtype):
        return self._pick(self.units, mtype) or ""

    def min_for(self, mtype):
        return self._pick(self.min, mtype)

    def max_for(self, mtype):
        return self._pick(self.max, mtype)

    def factor(self, mtype):
        """storage -> display"""
        if not self.si:
            return 1.0
        return 1000.0 if mtype == "linear" else _RAD


def _p(name, group, category, scope, ptype, default, **kw):
    return ParamDef(name=name, group=group, category=category, scope=scope, ptype=ptype, default=default, **kw)


_HOME = S.HOME_DEFAULTS
_MAN = S.MANUAL_DEFAULTS
_GAIN = S.GAIN_DEFAULTS
M = SCOPE_MOTOR
_ROT_LIN = lambda r, l: {"rotary": r, "linear": l}
_DEG_MM = _ROT_LIN("deg", "mm")
_DEGS_MMS = _ROT_LIN("deg/s", "mm/s")

PARAMS: List[ParamDef] = [
    # ---------------------------------------------------------------- Limits (what the master will not exceed)
    _p("LIM_MAX_VEL", "Limits", "Safety", M, "float", _ROT_LIN(math.radians(60.0), 0.060), units=_DEGS_MMS, si="vel", store="limits", key="max_velocity_radps",
       min=0.0, max=_ROT_LIN(math.radians(720.0), 1.0),
       short="Fastest speed the master will command.",
       long="Every velocity the master commands is clamped to this. Moves that ask for more are refused or slowed. Raise it only for a joint that can take the speed."),
    _p("LIM_MAX_EFFORT", "Limits", "Safety", M, "float", _ROT_LIN(5.0, 100.0), units=_ROT_LIN("N m", "N"), store="limits", key="max_effort_nm",
       min=0.0, max=_ROT_LIN(150.0, 4500.0),
       short="Largest feed-forward effort the master will command.",
       long="Clamps the effort feed-forward (and the gravity feed-forward) the master sends. The actuator's own peak effort is the ceiling."),
    _p("LIM_MAX_KP", "Limits", "Safety", M, "float", _ROT_LIN(200.0, 50000.0), units=_ROT_LIN("N m/rad", "N/m"), store="limits", key="max_kp",
       min=0.0, max=_ROT_LIN(5000.0, 500000.0),
       short="Highest position gain Kp any move may use.",
       long="A move or hold that asks for a larger Kp is clamped. Keeps a typing mistake from stiffening a joint past what the load can take."),
    _p("LIM_MAX_KD", "Limits", "Safety", M, "float", _ROT_LIN(5.0, 1000.0), units=_ROT_LIN("N m s/rad", "N s/m"), store="limits", key="max_kd",
       min=0.0, max=_ROT_LIN(100.0, 20000.0),
       short="Highest damping gain Kd any move may use.",
       long="Clamps the damping gain the master sends, the same way LIM_MAX_KP clamps the stiffness."),
    _p("LIM_POS_WINDOW", "Limits", "Safety", M, "float", _ROT_LIN(6.5, 0.20), units=_DEG_MM, si="pos", store="limits", key="position_window_rad",
       min=0.0, max=_ROT_LIN(4.0 * math.pi, 1.0),
       short="How far from the enable point a target may be.",
       long="Targets are clamped to this distance either side of where the joint was when it was enabled. Find Home widens it while it searches for the stops and puts it back."),
    _p("LIM_MAX_CURRENT", "Limits", "Safety", M, "float", _ROT_LIN(3.0, 3.0), units="A", store="limits", key="max_motor_current_a",
       min=0.0, max=40.0,
       short="Largest motor current the master will command.",
       long="Clamps the motor-current target. On a bench supply this protects the supply; the actuator's firmware has its own, higher limit."),
    _p("LIM_MAX_SPRING", "Limits", "Safety", M, "float", _ROT_LIN(8.0, 200.0), units=_ROT_LIN("N m", "N"), store="limits", key="max_spring_nm",
       min=0.0, max=_ROT_LIN(150.0, 5000.0),
       short="Largest spring effort Kp x position error may produce.",
       long="The impedance spring effort (Kp times the position error) is clamped to this, so a big step cannot ask for a big effort. Find Home lowers it for the search."),
    _p("LIM_MIN_BUS_V", "Limits", "Safety", M, "float", _ROT_LIN(0.0, 0.0), units="V", store="limits", key="min_bus_voltage_v",
       min=0.0, max=60.0,
       short="A move fails when the bus voltage sags below this (0 = off).",
       long="Catches supply droop and a current-limited bench supply: if the bus voltage reported by the actuator falls below this during a move, the move fails."),
    # ---------------------------------------------------------------- Home (Find Home and Go Home)
    _p("HOME_FAST", "Home", "Motion", M, "float", _ROT_LIN(_HOME["rotary"]["fast"], _HOME["linear"]["fast"]), units=_DEGS_MMS, store="home", key="fast",
       min=0.1, max=_ROT_LIN(360.0, 400.0),
       short="Find Home speed along the travel.",
       long="How fast Find Home moves while it looks for the first stop. Slower is gentler on a loaded joint."),
    _p("HOME_SLOW", "Home", "Motion", M, "float", _ROT_LIN(_HOME["rotary"]["slow"], _HOME["linear"]["slow"]), units=_DEGS_MMS, store="home", key="slow",
       min=0.1, max=_ROT_LIN(360.0, 400.0),
       short="Find Home speed inside the slow zone near a stop.",
       long="The speed used for the last part of the approach to a stop, so the stop is met gently and found accurately."),
    _p("HOME_SLOW_ZONE", "Home", "Motion", M, "float", _ROT_LIN(_HOME["rotary"]["slow_zone"], _HOME["linear"]["slow_zone"]), units=_DEG_MM, store="home", key="slow_zone",
       min=0.0, max=_ROT_LIN(90.0, 100.0),
       short="Distance before a stop where Find Home slows down.",
       long="Find Home switches from the fast to the slow speed this far before the expected stop."),
    _p("HOME_CENTER", "Home", "Motion", M, "float", _ROT_LIN(_HOME["rotary"]["center"], _HOME["linear"]["center"]), units=_DEGS_MMS, store="home", key="center",
       min=0.1, max=_ROT_LIN(360.0, 400.0),
       short="Speed of the move back to the center.",
       long="After both stops are found Find Home returns to the middle of the travel at this speed, and Go Home uses it too."),
    _p("HOME_FF", "Home", "Motion", M, "float", _ROT_LIN(_HOME["rotary"]["ff"], _HOME["linear"]["ff"]), units=_ROT_LIN("N m", "N"), store="home", key="ff",
       min=_ROT_LIN(-150.0, -4500.0), max=_ROT_LIN(150.0, 4500.0),
       short="Gravity feed-forward: the effort that holds the load.",
       long="The constant effort the axis needs to hold its load. Applied throughout Find Home, Go Home and the hold after an enable, so a loaded axis can lift itself and the stall detector sees the stop and not the weight. Measure it once: hold at Kp, read the steady error, ff = Kp x error."),
    _p("HOME_SEARCH_FORCE", "Home", "Motion", M, "float", _ROT_LIN(_HOME["rotary"]["search_force"], _HOME["linear"]["search_force"]), units=_ROT_LIN("N m", "N"), store="home", key="search_force",
       min=0.0, max=_ROT_LIN(150.0, 4500.0),
       short="How hard Find Home pushes above the feed-forward to find a stop.",
       long="Sets the spring clamp during the search. Size it for the load: the empty RCM arm searched at 300 N, with the 12 kg fixture it needs about 500 N; the rotary with the fixture 15 N m."),
    # ---------------------------------------------------------------- Manual (the Move page's manual controls)
    _p("MAN_JOG", "Manual", "Motion", M, "float", _ROT_LIN(_MAN["rotary"]["jog"], _MAN["linear"]["jog"]), units=_DEGS_MMS, store="manual", key="jog",
       min=0.0, max=_ROT_LIN(360.0, 400.0), short="Jog speed.", long="The speed of the Jog buttons on the Move page."),
    _p("MAN_AMPLITUDE", "Manual", "Motion", M, "float", _ROT_LIN(_MAN["rotary"]["amplitude"], _MAN["linear"]["amplitude"]), units=_DEG_MM, store="manual", key="amplitude",
       min=0.0, max=_ROT_LIN(360.0, 400.0), short="Amplitude of the generated sine, step and ramp moves.", long="The distance either side of the hold position that a generated move swings."),
    _p("MAN_PERIOD", "Manual", "Motion", M, "float", _ROT_LIN(_MAN["rotary"]["period_s"], _MAN["linear"]["period_s"]), units="s", store="manual", key="period_s",
       min=0.05, max=600.0, short="Period of the generated sine move.", long="The time of one cycle of the Move page's generated sine."),
    _p("MAN_RAMP_SPEED", "Manual", "Motion", M, "float", _ROT_LIN(_MAN["rotary"]["ramp_speed"], _MAN["linear"]["ramp_speed"]), units=_DEGS_MMS, store="manual", key="ramp_speed",
       min=0.0, max=_ROT_LIN(360.0, 400.0), short="Speed of the generated ramp.", long="How fast the Move page's ramp moves between its two ends."),
    _p("MAN_SWEEP_SPEED", "Manual", "Motion", M, "float", _ROT_LIN(_MAN["rotary"]["sweep_speed"], _MAN["linear"]["sweep_speed"]), units=_DEGS_MMS, store="manual", key="sweep_speed",
       min=0.0, max=_ROT_LIN(360.0, 400.0), short="Speed of the sweep over the whole travel.", long="How fast the Move page's sweep goes from one stop to the other."),
    _p("MAN_MARGIN", "Manual", "Motion", M, "float", _ROT_LIN(_MAN["rotary"]["margin"], _MAN["linear"]["margin"]), units=_DEG_MM, store="manual", key="margin",
       min=0.0, max=_ROT_LIN(90.0, 100.0), short="Margin the sweep keeps from each stop.", long="The sweep turns round this far before each stop so it never leans on the end of the travel."),
    # ---------------------------------------------------------------- Control (the starting gains)
    _p("GAIN_KP", "Control", "Control", M, "float", _ROT_LIN(_GAIN["rotary"]["kp"], _GAIN["linear"]["kp"]), units=_ROT_LIN("N m/rad", "N/m"), store="gains", key="kp",
       min=0.0, max=_ROT_LIN(5000.0, 500000.0),
       short="Impedance Kp: the stiffness a hold or move starts with.",
       long="The saved mode-5 (actuator impedance) position gain. Every hold, Find Home, Go Home and hold-on-enable reads it. It is clamped by LIM_MAX_KP."),
    _p("GAIN_KD", "Control", "Control", M, "float", _ROT_LIN(_GAIN["rotary"]["kd"], _GAIN["linear"]["kd"]), units=_ROT_LIN("N m s/rad", "N s/m"), store="gains", key="kd",
       min=0.0, max=_ROT_LIN(100.0, 20000.0),
       short="Impedance Kd: the damping a hold or move starts with.",
       long="The saved mode-5 damping gain, read the same places as GAIN_KP. It is clamped by LIM_MAX_KD."),
    # ---------------------------------------------------------------- Mechanics
    _p("TRV_WORKING", "Mechanics", "Mechanics", M, "float", 0.0, units=_DEG_MM, store="travel", key="working",
       min=0.0, max=_ROT_LIN(720.0, 500.0),
       short="Working travel of this unit (0 = use the specification).",
       long="Overrides the specification's working stroke for this one unit. Find Home's travel guard and the Limits ceiling use it when a unit's real stroke differs from the part number the firmware reports. 0 means no override."),
    _p("TRV_ABSOLUTE", "Mechanics", "Mechanics", M, "float", 0.0, units=_DEG_MM, store="travel", key="absolute",
       min=0.0, max=_ROT_LIN(720.0, 500.0),
       short="Absolute travel of this unit (0 = use the specification).",
       long="Overrides the specification's absolute stroke (mechanical stop to stop) for this one unit. 0 means no override."),
    _p("HOLD_ON_ENABLE", "Mechanics", "Behavior", M, "bool", True, store="hold", key="hold_on_enable",
       short="Enable holds the position instead of floating.",
       long="When on, enabling a motor holds its current position with the saved gains and the gravity feed-forward, and the only release is E-STOP. When off the motor enables floating (Kp = Kd = 0)."),
    # ---------------------------------------------------------------- Safety (fixed in the code today)
    _p("SAF_DEADMAN_S", "Safety", "Safety", SCOPE_APP, "float", _master.DEADMAN_S, units="s", store="constant", key="DEADMAN_S", apply="fixed", expert=True,
       short="The GUI must refresh the deadman this often.",
       long="If the master's deadman is not kicked within this time it brings the motor to a quick stop. Fixed in master.py for now."),
    _p("SAF_WKC_MISS", "Safety", "Safety", SCOPE_APP, "int", _master.WKC_MISS_LIMIT, units="cycles", store="constant", key="WKC_MISS_LIMIT", apply="fixed", expert=True,
       short="Consecutive bad working counters before the link is lost.",
       long="At 400 Hz, 40 cycles is 100 ms. When this many cycles in a row have a wrong working counter the master declares the link lost and stops. Fixed in master.py for now."),
    _p("SAF_ENABLE_TIMEOUT_S", "Safety", "Safety", SCOPE_APP, "float", _master.ENABLE_STEP_TIMEOUT_S, units="s", store="constant", key="ENABLE_STEP_TIMEOUT_S", apply="fixed", expert=True,
       short="Longest wait for each step of the enable sequence.",
       long="The CiA 402 enable walks through Shutdown, Switch On and Enable Operation; each step must be confirmed within this time. Fixed in master.py for now."),
]

DEFS: Dict[str, ParamDef] = {d.name: d for d in PARAMS}
_NAME_RE = re.compile(r"^[A-Z][A-Z0-9_]*$")
_TRUE = ("1", "true", "yes", "on", "y", "t")
_FALSE = ("0", "false", "no", "off", "n", "f")


@dataclass
class Row:
    """One line of the parameter table: everything the screen shows, in display units."""
    name: str
    motor: Optional[int]            # index into the system configuration's motors; None for an application parameter
    group: str
    category: str
    value: object
    default: object
    saved: object
    units: str
    short: str
    state: str                      # "default" | "changed" (differs from default) | "unsaved" (differs from the saved file) | "fixed"
    apply: str
    editable: bool


def _fmt(v):
    if isinstance(v, bool):
        return "on" if v else "off"
    if isinstance(v, float):
        return "%.6g" % v
    return str(v)


@dataclass
class Change:
    """One recorded change of one parameter (the change journal; AxonFleet will version these)."""
    ts: str
    who: str
    robot: str          # the robot tag of the system configuration ("torso_arm", ...)
    config: str         # the file name of the system configuration
    motor: str          # motor id in the configuration
    label: str          # its name on the pages
    name: str           # parameter
    old: object
    new: object
    units: str
    source: str         # ui | reset | import | revert | load

    def line(self) -> str:
        return "%s  %-8s %-18s %s: %s -> %s %s" % (self.ts, self.label, self.name, self.source, _fmt(self.old), _fmt(self.new), self.units)


class ChangeJournal:
    """The record of parameter changes, shared by every page of one application: kept in memory (oldest first) and, with a path,
    appended to a JSON-lines file so it survives a restart. AxonFleet reads these lines to version a robot's configuration."""
    def __init__(self, path: Optional[str] = None):
        self.entries: List[Change] = []
        self.path = path
        self._listeners: List[Callable[[Change], None]] = []

    def add_listener(self, fn):
        self._listeners.append(fn)

    def add(self, ch: Change):
        self.entries.append(ch)
        del self.entries[:-5000]
        if self.path:
            try:
                os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
                with open(self.path, "a", encoding="utf-8") as fh:
                    fh.write(json.dumps(asdict(ch)) + "\n")
            except (OSError, ValueError):
                pass                                   # the journal is a record, never a reason to refuse a change
        for fn in list(self._listeners):
            fn(ch)

    def load(self, limit: int = 500) -> int:
        """Read the last `limit` lines of the file into memory (the earlier sessions). Returns how many were read."""
        n = 0
        if self.path and os.path.exists(self.path):
            with open(self.path, encoding="utf-8") as fh:
                lines = fh.readlines()[-limit:]
            for ln in lines:
                try:
                    self.entries.insert(n, Change(**json.loads(ln))); n += 1
                except (ValueError, TypeError):
                    continue
        return n


def journal_of(app) -> Optional["ChangeJournal"]:
    """The application's shared change journal, or None (a page built without one keeps its own)."""
    j = getattr(app, "journal", None)
    return j if isinstance(j, ChangeJournal) else None


def _who() -> str:
    try:
        import getpass
        return getpass.getuser()
    except Exception:
        return "?"


@dataclass
class Diff:
    motor: str
    label: str
    name: str
    mine: object        # the value now
    theirs: object      # the value in the other configuration
    units: str


def diff_configs(cur: "S.SystemConfig", other: "S.SystemConfig"):
    """What loading `other` over `cur` would change, as QGroundControl's Load Parameters dialog lists it.
    Returns (diffs, unchanged, only_here, only_there): the Diff list of values that differ, how many values are the same,
    and the motor ids that exist in one configuration only (matched by motor id)."""
    ma, mb = ParamManager(lambda: cur), ParamManager(lambda: other)
    diffs, same = [], 0
    theirs = {m.id: j for j, m in enumerate(other.motors)}
    for i, m in enumerate(cur.motors):
        j = theirs.get(m.id)
        if j is None:
            continue
        for d in PARAMS:
            if d.scope != SCOPE_MOTOR:
                continue
            a, b = ma.value(d.name, i), mb.value(d.name, j)
            if ParamManager._same(a, b):
                same += 1
            else:
                diffs.append(Diff(m.id, m.label(), d.name, a, b, d.units_for(m.type)))
    here = {m.id for m in cur.motors}
    return diffs, same, [m.id for m in cur.motors if m.id not in theirs], [m.id for m in other.motors if m.id not in here]


class ParamManager:
    def __init__(self, syscfg: Callable[[], "S.SystemConfig"], on_dirty: Optional[Callable[[], None]] = None, journal_path: Optional[str] = None,
                 journal: Optional["ChangeJournal"] = None):
        """syscfg: returns the application's current SystemConfig (it is replaced when a file is loaded).
        on_dirty: called after a motor parameter changes, so the application can mark the configuration unsaved."""
        self._cfg = syscfg
        self.on_dirty = on_dirty
        self._listeners: List[Callable[[str, Optional[int]], None]] = []
        self._batch = False                            # while True, changes are collected and announced once at the end
        self._disk_cache = (None, None, None)          # (path, mtime, SystemConfig)
        self._j = journal if journal is not None else ChangeJournal(journal_path)     # shared by the pages when the application passes one
        self.source = "ui"                             # who is changing: ui | reset | import | revert | load

    # ------------------------------------------------------------ listing
    def add_listener(self, fn):
        """fn(name, motor_index) is called after a value changes (set, reset, import)."""
        self._listeners.append(fn)

    def groups(self, scope=None) -> List[str]:
        have = {d.group for d in PARAMS if scope in (None, d.scope)}
        return [g for g in GROUP_ORDER if g in have]

    def defs(self, scope=None, group=None) -> List[ParamDef]:
        return [d for d in PARAMS if scope in (None, d.scope) and group in (None, d.group)]

    def motors(self) -> List[Tuple[int, str, str, str]]:
        """(index, id, label, type) of each motor in the system configuration."""
        return [(i, m.id, m.label(), m.type) for i, m in enumerate(self._cfg().motors)]

    def _motor(self, i) -> "S.MotorCfg":
        mc = self._cfg().motor(i) if i is not None else None
        if mc is None:
            raise KeyError("no motor %r in the system configuration" % (i,))
        return mc

    # ------------------------------------------------------------ storage access
    def _disk_motor(self, i):
        """The same motor as saved on disk (the file the configuration came from or was saved to), or None."""
        cfg = self._cfg()
        path = cfg.path
        if not path or not os.path.exists(path):
            return None
        try:
            mt = os.path.getmtime(path)
            if self._disk_cache[0] != path or self._disk_cache[1] != mt:
                self._disk_cache = (path, mt, S.SystemConfig.load(path))
            disk = self._disk_cache[2]
        except Exception:
            return None
        mine = cfg.motor(i)
        theirs = disk.motor(i)
        return theirs if (mine is not None and theirs is not None and theirs.id == mine.id) else None

    @staticmethod
    def _store_get(d: ParamDef, mc, settings) -> Tuple[bool, object]:
        """(explicitly stored, raw value in storage units) - raw is None when nothing is stored."""
        if d.store == "limits":
            return (d.key in mc.limits, mc.limits.get(d.key))
        if d.store == "home":
            return (d.key in mc.home, mc.home.get(d.key))
        if d.store == "manual":
            return (d.key in mc.manual, mc.manual.get(d.key))
        if d.store == "gains":
            g = mc.mode_gains.get("5", {})
            return (d.key in g, g.get(d.key))
        if d.store == "travel":
            v = mc.travel.get(d.key)
            return (bool(v), v if v else None)
        if d.store == "hold":
            return (True, bool(mc.hold_on_enable))
        if d.store == "constant":
            return (False, getattr(_master, d.key))
        raise ValueError("unknown store %r for %s" % (d.store, d.name))

    def _effective(self, d: ParamDef, mc, settings):
        mtype = mc.type if mc is not None else "rotary"
        is_set, raw = self._store_get(d, mc, settings)
        if raw is None:
            raw = d.default_for(mtype)
        return raw

    def _to_display(self, d: ParamDef, raw, mtype):
        if d.ptype in ("bool", "enum"):
            return raw
        if d.ptype == "int":
            return int(raw)
        return float(raw) * d.factor(mtype)

    def value(self, name: str, motor: Optional[int] = None):
        """The value now, in display units."""
        d = DEFS[name]
        mc = self._motor(motor) if d.scope == SCOPE_MOTOR else None
        return self._to_display(d, self._effective(d, mc, _motion.load_settings()), mc.type if mc else "rotary")

    def default(self, name: str, motor: Optional[int] = None):
        d = DEFS[name]
        mtype = self._motor(motor).type if d.scope == SCOPE_MOTOR else "rotary"
        return self._to_display(d, d.default_for(mtype), mtype)

    def saved(self, name: str, motor: Optional[int] = None):
        """The value in the saved file (display units). An application parameter is saved the moment it is set, so this is the
        value now. A motor parameter with no file yet is at its default."""
        d = DEFS[name]
        if d.scope == SCOPE_APP:
            return self.value(name, None)
        mc = self._motor(motor)
        disk = self._disk_motor(motor)
        if disk is None:
            return self._to_display(d, d.default_for(mc.type), mc.type)
        return self._to_display(d, self._effective(d, disk, {}), mc.type)

    def is_set(self, name, motor=None) -> bool:
        d = DEFS[name]
        mc = self._motor(motor) if d.scope == SCOPE_MOTOR else None
        return self._store_get(d, mc, _motion.load_settings())[0]

    # ------------------------------------------------------------ validation and change
    def validate(self, name: str, raw, motor: Optional[int] = None) -> Tuple[bool, object]:
        """(True, the value in display units) or (False, a sentence saying what is wrong)."""
        d = DEFS[name]
        if d.apply == "fixed":
            return False, "%s is fixed in the code for now" % name
        mtype = self._motor(motor).type if d.scope == SCOPE_MOTOR else "rotary"
        units = d.units_for(mtype)
        try:
            if d.ptype == "bool":
                s = str(raw).strip().lower()
                if isinstance(raw, bool):
                    return True, raw
                if s in _TRUE:
                    return True, True
                if s in _FALSE:
                    return True, False
                return False, "%s is on or off" % name
            if d.ptype == "enum":
                s = str(raw).strip().lower()
                for c in d.choices:
                    if s == c.lower():
                        return True, c
                return False, "%s must be one of: %s" % (name, ", ".join(d.choices))
            v = float(str(raw).strip()) if not isinstance(raw, (int, float)) else float(raw)
        except (TypeError, ValueError):
            return False, "%s needs a number" % name
        if math.isnan(v) or math.isinf(v):
            return False, "%s needs a finite number" % name
        if d.ptype == "int":
            if abs(v - round(v)) > 1e-9:
                return False, "%s needs a whole number" % name
            v = int(round(v))
        f = d.factor(mtype)
        lo, hi = d.min_for(mtype), d.max_for(mtype)
        if lo is not None and v < lo * f - 1e-9:
            return False, "%s must be at least %s %s" % (name, _fmt(lo * f), units)
        if hi is not None and v > hi * f + 1e-9:
            return False, "%s must be at most %s %s" % (name, _fmt(hi * f), units)
        return True, v

    def _ensure_limits(self, mc):
        """The Limits dictionary always carries all eight keys: a partial one would fill the rest from the rotary dataclass defaults."""
        for d in PARAMS:
            if d.store == "limits" and d.key not in mc.limits:
                mc.limits[d.key] = d.default_for(mc.type)

    def _store_set(self, d: ParamDef, mc, raw):
        if d.store == "limits":
            self._ensure_limits(mc)
            mc.limits[d.key] = raw
        elif d.store == "home":
            mc.home[d.key] = raw
        elif d.store == "manual":
            mc.manual[d.key] = raw
        elif d.store == "gains":
            mc.ensure_gains()
            mc.mode_gains["5"][d.key] = raw
        elif d.store == "travel":
            if raw:
                mc.travel[d.key] = raw
            else:
                mc.travel.pop(d.key, None)
        elif d.store == "hold":
            mc.hold_on_enable = bool(raw)
        else:
            raise ValueError("%s is not stored in the system configuration" % d.name)

    def set(self, name: str, value, motor: Optional[int] = None) -> Tuple[bool, str]:
        """Validate and store a value given in display units. Returns (ok, message)."""
        ok, v = self.validate(name, value, motor)
        if not ok:
            return False, v
        d = DEFS[name]
        if d.apply == "fixed":
            return False, "%s is fixed in the code" % name
        mc = self._motor(motor)
        old = self.value(name, motor)
        raw = v if d.ptype in ("bool", "enum", "int") else v / d.factor(mc.type)
        self._store_set(d, mc, raw)
        self._dirty()
        self._record(d, mc, old, self.value(name, motor))
        self._notify(name, motor)
        return True, ("%s = %s %s" % (name, _fmt(v), d.units_for(mc.type))).strip() + " - not saved yet"

    def reset(self, name: str, motor: Optional[int] = None) -> Tuple[bool, str]:
        d = DEFS[name]
        if d.apply == "fixed":
            return False, "%s is fixed in the code" % name
        with self._source("reset"):
            return self.set(name, self.default(name, motor), motor)

    @property
    def journal(self) -> List[Change]:
        """Every change recorded, oldest first."""
        return self._j.entries

    @property
    def journal_path(self):
        return self._j.path

    @journal_path.setter
    def journal_path(self, v):
        self._j.path = v

    @contextlib.contextmanager
    def _source(self, src):
        prev, self.source = self.source, src
        try:
            yield
        finally:
            self.source = prev

    def _record(self, d: "ParamDef", mc, old, new):
        if self._same_value(old, new):
            return
        cfg = self._cfg()
        ch = Change(time.strftime("%Y-%m-%d %H:%M:%S"), _who(), getattr(cfg, "robot", "") or "", os.path.basename(cfg.path or ""),
                    mc.id, mc.label(), d.name, old, new, d.units_for(mc.type), self.source)
        self._j.add(ch)

    def summary(self) -> Dict[str, int]:
        """Across every motor: how many parameters are unsaved (differ from the file) and changed (differ from the default)."""
        out = {"unsaved": 0, "changed": 0}
        for i, _mid, _l, _t in self.motors():
            for r in self.rows(i):
                if r.state in out:
                    out[r.state] += 1
        return out

    @contextlib.contextmanager
    def _batched(self):
        """Changes made inside are announced once, by the outermost batch, as "*"."""
        outer = self._batch
        self._batch = True
        try:
            yield
        finally:
            self._batch = outer

    def reset_group(self, group: str, motor: Optional[int] = None) -> int:
        n = 0
        with self._batched():
            for d in self.defs(scope=SCOPE_MOTOR if motor is not None else SCOPE_APP, group=group):
                if d.apply != "fixed" and not self._same(self.value(d.name, motor), self.default(d.name, motor)):
                    n += self.reset(d.name, motor)[0]
        if n:
            self._notify("*", motor)
        return n

    def reset_all(self, motor: Optional[int] = None) -> int:
        n = 0
        with self._batched():
            for g in self.groups(SCOPE_MOTOR if motor is not None else SCOPE_APP):
                n += self.reset_group(g, motor)
        if n:
            self._notify("*", motor)
        return n

    def _dirty(self):
        cfg = self._cfg()
        cfg.dirty = True
        if self.on_dirty:
            self.on_dirty()

    def _notify(self, name, motor):
        if self._batch:
            return
        for fn in list(self._listeners):
            fn(name, motor)

    # ------------------------------------------------------------ table rows
    def state(self, name: str, motor: Optional[int] = None) -> str:
        d = DEFS[name]
        if d.apply == "fixed":
            return "fixed"
        v, s, df = self.value(name, motor), self.saved(name, motor), self.default(name, motor)
        if not self._same(v, s):
            return "unsaved"
        return "default" if self._same(v, df) else "changed"

    @staticmethod
    def _same(a, b):
        if isinstance(a, float) or isinstance(b, float):
            return abs(float(a) - float(b)) <= 1e-9 * max(1.0, abs(float(a)), abs(float(b)))
        return a == b

    def rows(self, motor: Optional[int] = None, group: Optional[str] = None, text: str = "", only_modified: bool = False) -> List[Row]:
        """The table for one motor (or, with motor None, for the application). group: one group, or None for all.
        text: every word must appear in the name, the explanation or the group. only_modified: unsaved or changed from default."""
        scope = SCOPE_MOTOR if motor is not None else SCOPE_APP
        mc = self._motor(motor) if motor is not None else None
        mtype = mc.type if mc else "rotary"
        words = [w for w in text.lower().split() if w]
        out = []
        for d in PARAMS:
            if d.scope != scope or (group and d.group != group):
                continue
            hay = (d.name + " " + d.short + " " + d.group + " " + d.category).lower()
            if any(w not in hay for w in words):
                continue
            st = self.state(d.name, motor)
            if only_modified and st in ("default", "fixed"):
                continue
            out.append(Row(d.name, motor, d.group, d.category, self.value(d.name, motor), self.default(d.name, motor), self.saved(d.name, motor),
                           d.units_for(mtype), d.short, st, d.apply, d.apply != "fixed"))
        return out

    def counts(self, motor: Optional[int] = None) -> Dict[str, int]:
        """Parameters per group, plus "All" and "Modified" (unsaved or changed from default)."""
        rows = self.rows(motor)
        c = {"All": len(rows), "Modified": sum(1 for r in rows if r.state in ("unsaved", "changed"))}
        for r in rows:
            c[r.group] = c.get(r.group, 0) + 1
        return c

    def describe(self, name: str, motor: Optional[int] = None) -> str:
        """The detail text under the table: name, group and category, the explanation, range, default, and when it takes effect."""
        d = DEFS[name]
        mtype = self._motor(motor).type if (d.scope == SCOPE_MOTOR and motor is not None) else "rotary"
        f, u = d.factor(mtype), d.units_for(mtype)
        lo, hi = d.min_for(mtype), d.max_for(mtype)
        rng = ""
        if d.ptype in ("float", "int") and (lo is not None or hi is not None):
            rng = "Range: %s to %s %s\n" % (_fmt(lo * f) if lo is not None else "-", _fmt(hi * f) if hi is not None else "-", u)
        elif d.ptype == "enum":
            rng = "Choices: %s\n" % ", ".join(d.choices)
        return ("%s    %s / %s\n%s\n\n%sDefault: %s %s\nApplies: %s"
                % (d.name, d.group, d.category, d.long or d.short, rng, _fmt(self._to_display(d, d.default_for(mtype), mtype)), u, APPLY_TEXT[d.apply])).rstrip()

    # ------------------------------------------------------------ saving, reverting
    def save(self) -> str:
        """Save the system configuration (the motor parameters) to its file. 
        Raises ValueError when the configuration has no file name yet (the application then asks for one)."""
        cfg = self._cfg()
        if not cfg.path:
            raise ValueError("the system configuration has no file yet")
        cfg.save()
        return cfg.path

    def revert(self) -> int:
        """Replace the motor parameters with what the saved file holds. Returns how many motors were reloaded."""
        cfg = self._cfg()
        if not cfg.path or not os.path.exists(cfg.path):
            raise ValueError("there is no saved file to revert to")
        before = {(m.id, d.name): self.value(d.name, i) for i, m in enumerate(cfg.motors) for d in PARAMS if d.scope == SCOPE_MOTOR}
        cfg.adopt(S.SystemConfig.load(cfg.path))
        with self._source("revert"):
            for i, m in enumerate(cfg.motors):
                for d in PARAMS:
                    if d.scope == SCOPE_MOTOR and (m.id, d.name) in before:
                        self._record(d, m, before[(m.id, d.name)], self.value(d.name, i))
        self._notify("*", None)
        return len(cfg.motors)

    # ------------------------------------------------------------ export and import
    def export_json(self, path: str) -> int:
        """Every parameter, the application's and each motor's, with units and defaults, as readable JSON. Returns the count."""
        data = {"axondrive_params": 1, "created": time.strftime("%Y-%m-%d %H:%M:%S"), "app": {}, "motors": {}}
        for r in self.rows(None):
            data["app"][r.name] = {"value": r.value, "units": r.units, "default": r.default}
        n = len(data["app"])
        for i, mid, label, mtype in self.motors():
            ent = {"type": mtype, "name": label, "params": {}}
            for r in self.rows(i):
                ent["params"][r.name] = {"value": r.value, "units": r.units, "default": r.default}
            data["motors"][mid] = ent
            n += len(ent["params"])
        d = os.path.dirname(path)
        if d:
            os.makedirs(d, exist_ok=True)
        with open(path, "w") as fh:
            json.dump(data, fh, indent=2)
        return n

    def import_json(self, path: str) -> Tuple[int, List[str]]:
        """Apply an exported file: motors are matched by id, units must agree. Returns (parameters applied, problems).
        Fixed parameters and parameters whose value is already the same are skipped without a problem."""
        with open(path) as fh:
            data = json.load(fh)
        if data.get("axondrive_params") != 1:
            raise ValueError("not an A2 RCM Shaker parameter file")
        applied, problems = 0, []

        def apply_block(params, motor, who):
            nonlocal applied
            for name, ent in params.items():
                if name not in DEFS:
                    problems.append("%s: unknown parameter %s" % (who, name))
                    continue
                d = DEFS[name]
                if d.apply == "fixed":
                    continue
                mtype = self._motor(motor).type if motor is not None else "rotary"
                if ent.get("units", d.units_for(mtype)) != d.units_for(mtype):
                    problems.append("%s: %s is in %s in the file, %s here" % (who, name, ent.get("units"), d.units_for(mtype)))
                    continue
                if self._same_value(self.value(name, motor), ent.get("value")):
                    continue
                ok, msg = self.set(name, ent.get("value"), motor)
                if ok:
                    applied += 1
                else:
                    problems.append("%s: %s" % (who, msg))

        with self._batched(), self._source("import"):
            apply_block(data.get("app", {}), None, "application")
            by_id = {mid: i for i, mid, _l, _t in self.motors()}
            for mid, ent in data.get("motors", {}).items():
                if mid not in by_id:
                    problems.append("%s: no such motor in this system" % mid)
                    continue
                apply_block(ent.get("params", {}), by_id[mid], mid)
        if applied:
            self._notify("*", None)
        return applied, problems

    def _same_value(self, a, b):
        try:
            return self._same(a, b)
        except (TypeError, ValueError):
            return False


def check_registry() -> List[str]:
    """Problems in the registry itself (empty list when it is sound): used by the tests and worth running after adding a parameter."""
    errs, seen = [], set()
    for d in PARAMS:
        if d.name in seen:
            errs.append("duplicate name " + d.name)
        seen.add(d.name)
        if not _NAME_RE.match(d.name):
            errs.append("bad name " + d.name)
        if d.group not in GROUP_ORDER:
            errs.append("%s: unknown group %s" % (d.name, d.group))
        if d.category not in CATEGORIES:
            errs.append("%s: unknown category %s" % (d.name, d.category))
        if d.scope not in (SCOPE_APP, SCOPE_MOTOR) or d.ptype not in ("float", "int", "bool", "enum") or d.apply not in APPLY_TEXT:
            errs.append("%s: bad scope, type or apply" % d.name)
        if not d.short or len(d.short) > 80 or not d.long:
            errs.append("%s: needs a short explanation (80 characters or fewer) and a long one" % d.name)
        if d.ptype == "enum" and d.default not in d.choices:
            errs.append("%s: default is not one of the choices" % d.name)
        if d.scope == SCOPE_MOTOR and d.store not in ("limits", "home", "manual", "gains", "travel", "hold"):
            errs.append("%s: a motor parameter needs a motor store" % d.name)
        for mtype in (("rotary", "linear") if d.scope == SCOPE_MOTOR else ("rotary",)):
            dv, lo, hi = d.default_for(mtype), d.min_for(mtype), d.max_for(mtype)
            if d.ptype in ("float", "int"):
                if dv is None:
                    errs.append("%s: no default for %s" % (d.name, mtype))
                    continue
                if lo is not None and dv < lo - 1e-12 or hi is not None and dv > hi + 1e-12:
                    errs.append("%s: default %s outside its range for %s" % (d.name, dv, mtype))
                if d.si and not (isinstance(d.units, dict) or d.units):
                    errs.append("%s: needs units" % d.name)
    return errs
