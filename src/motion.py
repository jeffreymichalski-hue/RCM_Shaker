"""Moves: a named, storable description of one motion for one node.

A move is defined in the node's natural units (degrees at the output for a rotary actuator,
millimetres for a linear one) relative to the node's CENTER, which is found once by a
find_center move and stored in nodes.json. Limits are +/- from that center.

Kinds
  hold         close the loop where the joint is (Kp/Kd), no motion
  step         jump the target by `amplitude`
  ramp         move the target to `target` (relative to center) at `speed`, with `accel` limiting
  sine         oscillate +/- `amplitude` about the start with `period`
  sweep        ramp back and forth between the limits at `speed` (continuous)
  find_center  sweep to both end stops by stall, record them, center = midpoint
  dwell        do nothing for `duration_s` (used in tests)

Completion
  continuous   never completes on its own (sweep, sine); a test ends it with halt/hold
  timed        done when |pos - goal| <= tolerance, or FAILED after timeout_s
"""
import json
import math
import os
from dataclasses import dataclass, field, asdict
from typing import Dict, List, Optional

KINDS = ("hold", "step", "ramp", "sine", "sweep", "find_center", "dwell")
MOTOR_TYPES = ("rotary", "linear")


def project_dir() -> str:
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def moves_dir() -> str:
    d = os.path.join(project_dir(), "moves")
    os.makedirs(d, exist_ok=True)
    return d


@dataclass
class Move:
    move_id: str
    name: str
    kind: str = "ramp"
    motor_type: str = "rotary"          # rotary -> degrees, linear -> mm
    units: str = "deg"
    node: int = 1
    # limits, +/- from the node's center
    plus_limit: float = 90.0
    minus_limit: float = 90.0
    # motion parameters (units per second, per second^2)
    target: float = 0.0                 # relative to center (ramp)
    amplitude: float = 5.0              # step, sine
    speed: float = 4.5                  # ramp, sweep  (deg/s: 4.5 deg/s = 270 deg/min)
    accel: float = 20.0                 # ramp
    period_s: float = 4.0               # sine
    phase_s: float = 0.0                # sine, sweep on a coupled group: the followers lag the leader by this (s); 0 = the group's configured phase
    max_tracking: float = 0.0           # sine: the move fails when the motor lags its command by more than this (units) for 0.25 s; 0 = report the worst lag only
    duration_s: float = 2.0             # dwell
    # gains
    kp: float = 150.0
    kd: float = 1.25
    # feed-forward torque (N m at the output), sent as the effort command every cycle:
    #   tau_ff = ff_torque_nm + gravity_nm * sin(angle_from_center - gravity_zero_deg)
    # ff_torque_nm   constant offset (a spring, a counterweight imbalance)
    # gravity_nm     m*g*r of the hanging load: the torque when the load arm is horizontal
    # gravity_zero_deg  angle (from center) at which the load hangs straight down (zero torque)
    ff_torque_nm: float = 0.0
    gravity_nm: float = 0.0
    gravity_zero_deg: float = 0.0
    # completion
    completion: str = "timed"           # continuous | timed
    timeout_s: float = 30.0
    tolerance: float = 1.0              # units; a Kp 150 spring against ~3 N m of friction settles about 1 deg short
    notes: str = ""

    # ---- units ----
    def to_rad(self, v: float) -> float:
        return math.radians(v) if self.motor_type == "rotary" else v / 1000.0

    def from_rad(self, v: float) -> float:
        return math.degrees(v) if self.motor_type == "rotary" else v * 1000.0

    def validate(self) -> List[str]:
        errs = []
        if self.kind not in KINDS:
            errs.append("unknown kind %r" % self.kind)
        if self.motor_type not in MOTOR_TYPES:
            errs.append("unknown motor type %r" % self.motor_type)
        if self.plus_limit < 0 or self.minus_limit < 0:
            errs.append("limits must be >= 0")
        if self.kind == "ramp" and not (-self.minus_limit <= self.target <= self.plus_limit):
            errs.append("ramp target %.2f is outside the +/- limits" % self.target)
        if self.kind in ("step", "sine") and self.amplitude > max(self.plus_limit, self.minus_limit):
            errs.append("amplitude exceeds the limits")
        if self.speed <= 0 and self.kind in ("ramp", "sweep", "find_center"):
            errs.append("speed must be > 0")
        if self.completion not in ("continuous", "timed"):
            errs.append("completion must be continuous or timed")
        return errs

    # ---- persistence ----
    def path(self) -> str:
        return os.path.join(moves_dir(), "%s.json" % self.move_id)

    def save(self):
        with open(self.path(), "w") as fh:
            json.dump(asdict(self), fh, indent=2)

    @classmethod
    def load(cls, path: str) -> "Move":
        with open(path) as fh:
            d = json.load(fh)
        return cls(**{k: v for k, v in d.items() if k in cls.__dataclass_fields__})

    @classmethod
    def load_all(cls) -> Dict[str, "Move"]:
        out = {}
        for f in sorted(os.listdir(moves_dir())):
            if f.endswith(".json"):
                try:
                    m = cls.load(os.path.join(moves_dir(), f))
                    out[m.move_id] = m
                except Exception:
                    pass
        return out

    @staticmethod
    def next_id(existing: Dict[str, "Move"], motor_type: str = "rotary", context: str = "B") -> str:
        """mL_B001 / mR_B001: the motor type (L linear, R rotary) and, after the underscore, where the move was
        proven: B a motor alone on the bench, A the arm without the RCM fixture, R the arm with the RCM fixture."""
        prefix = "%s_%s" % ("mL" if motor_type == "linear" else "mR", (context or "B")[0].upper())
        n = 1
        while "%s%03d" % (prefix, n) in existing:
            n += 1
        return "%s%03d" % (prefix, n)

CONTEXTS = {"B": "a motor alone on the bench", "A": "the arm without the RCM fixture", "R": "the arm with the RCM fixture"}

def context_of_config(path: str) -> str:
    """The context letter a system configuration file name implies: arm_rcm -> R, arm -> A, anything else -> B."""
    import os
    n = os.path.basename(path or "").lower()
    if "rcm" in n:
        return "R"
    if n.startswith("arm"):
        return "A"
    return "B"


# --------------------------------------------------------------------------- app settings
def settings_path() -> str:
    return os.path.join(project_dir(), "a2_rcm_shaker_settings.json")


def load_settings() -> Dict:
    try:
        with open(settings_path()) as fh:
            return json.load(fh)
    except Exception:
        return {}


def save_settings(d: Dict):
    cur = load_settings()
    cur.update(d)
    with open(settings_path(), "w") as fh:
        json.dump(cur, fh, indent=2)


# --------------------------------------------------------------------------- node calibration
@dataclass
class NodeCal:
    node: int = 1
    serial: str = ""
    motor_type: str = "rotary"
    gear_ratio: float = 80.0
    center_rad: Optional[float] = None
    stop_pos_rad: Optional[float] = None
    stop_neg_rad: Optional[float] = None

    @property
    def travel_rad(self) -> Optional[float]:
        if self.stop_pos_rad is None or self.stop_neg_rad is None:
            return None
        return self.stop_pos_rad - self.stop_neg_rad


def nodes_path() -> str:
    return os.path.join(project_dir(), "nodes.json")


def load_nodes() -> Dict[int, NodeCal]:
    try:
        with open(nodes_path()) as fh:
            raw = json.load(fh)
        return {int(k): NodeCal(**v) for k, v in raw.items()}
    except Exception:
        return {}


def save_nodes(nodes: Dict[int, NodeCal]):
    with open(nodes_path(), "w") as fh:
        json.dump({str(k): asdict(v) for k, v in nodes.items()}, fh, indent=2)


# --------------------------------------------------------------------------- calculator
@dataclass
class ActuatorSpec:
    """Published specification of an actuator part number (Apptronik datasheet values). SI throughout:
    rotary in rad, N m; linear in m, N. `ratio` is motor rad per output rad (rotary) or motor rad per
    output metre (linear). `travel` is the mechanical range (rad) or the working stroke (m); `travel_abs`
    the absolute stroke where published."""
    part: str
    kind: str                      # "rotary" | "linear"
    arena_pn: str = ""
    mass_kg: float = 0.0
    drivetrain: str = ""
    ratio: float = 1.0
    efficiency: float = 1.0
    motor: str = ""
    pole_pairs: int = 0
    kt_nm_per_a: float = 0.0       # motor torque constant, N m per A peak (at 77.5 C)
    no_load_speed: float = 0.0     # output, rad/s or m/s (at 43 V)
    peak_effort: float = 0.0       # mechanical peak, N m or N
    cont_effort: float = 0.0       # continuous rating at 35 C ambient
    peak_current_a: float = 0.0
    cont_current_a: float = 0.0
    source_inertia_kgm2: float = 0.0
    travel: float = 0.0            # range of motion (rad) or working stroke (m)
    travel_abs: float = 0.0        # absolute stroke (m) where published, else = travel
    thermal_limit_c: float = 130.0
    max_winding_c: float = 155.0
    encoder: str = ""
    aps: str = ""

    @property
    def half_travel(self) -> float:
        return self.travel / 2.0

    @property
    def kt_out(self) -> float:     # N m per A (rotary) or N per A (linear) at the output
        return self.kt_nm_per_a * self.ratio * self.efficiency

    @property
    def reflected_inertia(self) -> float:   # kg m^2 (rotary) or kg (linear) at the output
        return self.source_inertia_kgm2 * self.ratio ** 2

    def units(self):
        return ("deg", "N m") if self.kind == "rotary" else ("mm", "N")


SPECS = {
    "RB430": ActuatorSpec(part="RB430", kind="rotary", arena_pn="845-000097", mass_kg=1.352, drivetrain="Harmonic Drive CSG-20-80-2A-GR",
                          ratio=80.0, efficiency=0.75, motor="Kollmorgen TBM2G 06813D", pole_pairs=10, kt_nm_per_a=0.049,
                          no_load_speed=8.5, peak_effort=96.0, cont_effort=46.0, peak_current_a=34.6, cont_current_a=16.6,
                          source_inertia_kgm2=5.6e-5, travel=math.radians(200.0), travel_abs=math.radians(200.0),
                          encoder="A1333 (4096)", aps="ADMT4000"),
    "PB320": ActuatorSpec(part="PB320", kind="linear", arena_pn="845-000096", mass_kg=1.191, drivetrain="Eichenberger FGR 10x2",
                          ratio=3141.59, efficiency=0.85, motor="Kollmorgen TBM2G 05026D", pole_pairs=7, kt_nm_per_a=0.052,
                          no_load_speed=0.23, peak_effort=4000.0, cont_effort=1480.0, peak_current_a=30.0, cont_current_a=11.1,
                          source_inertia_kgm2=2.57e-5, travel=0.0691, travel_abs=0.0741,
                          encoder="A1333 (4096)", aps="ADMT4000"),
}


def spec_for(actuator_type: str, motor_type: str = "rotary") -> ActuatorSpec:
    """The spec for a firmware actuator_type string (e.g. 'RB430_02', 'PB320_03'); by family prefix, else
    the family's default for the motor type."""
    t = (actuator_type or "").upper()
    for key, sp in SPECS.items():
        if t.startswith(key):
            return sp
    return SPECS["RB430"] if motor_type != "linear" else SPECS["PB320"]


@dataclass
class ActuatorModel:
    """Numbers the calculator needs; defaults are the RB430 / Axon 6.2 bench values."""
    kt_nm_per_a: float = 0.046          # motor torque constant
    gear_ratio: float = 80.0
    efficiency: float = 0.85
    inertia_out_kgm2: float = 0.05      # reflected inertia at the output (motor J x N^2 + link)
    friction_nm: float = 3.0            # breakaway / Coulomb friction at the output
    max_current_a: float = 3.0          # A2 RCM Shaker clamp (Limits.max_motor_current_a)
    max_spring_nm: float = 8.0          # A2 RCM Shaker spring clamp
    max_velocity_radps: float = 1.0     # A2 RCM Shaker clamp
    max_effort_nm: float = 5.0          # A2 RCM Shaker feed-forward clamp (Limits.max_effort_nm)
    max_kp: float = 200.0               # A2 RCM Shaker gain clamps (Limits.max_kp / max_kd)
    max_kd: float = 5.0
    position_window_rad: float = 6.5    # A2 RCM Shaker position window from the enable point
    bus_voltage_v: float = 32.0
    spec: Optional["ActuatorSpec"] = None     # the published specification, when known

    @classmethod
    def from_spec(cls, sp: "ActuatorSpec") -> "ActuatorModel":
        """Calculator model from the published specification; friction is not in the datasheet and
        keeps the bench-identified value (37 N on the linear unit, 0.3 N m assumed on the rotary)."""
        if sp.kind == "linear":
            return cls(kt_nm_per_a=sp.kt_nm_per_a, gear_ratio=sp.ratio, efficiency=sp.efficiency, inertia_out_kgm2=sp.reflected_inertia, friction_nm=37.0,
                       max_current_a=3.0, max_spring_nm=200.0, max_velocity_radps=0.25 * sp.no_load_speed, max_effort_nm=100.0,
                       max_kp=50000.0, max_kd=1000.0, position_window_rad=sp.travel, spec=sp)
        return cls(kt_nm_per_a=sp.kt_nm_per_a, gear_ratio=sp.ratio, efficiency=sp.efficiency, inertia_out_kgm2=sp.reflected_inertia, friction_nm=0.3,
                   max_current_a=3.0, max_spring_nm=8.0, max_velocity_radps=1.0, max_effort_nm=5.0,
                   max_kp=200.0, max_kd=5.0, position_window_rad=sp.travel, spec=sp)

    @classmethod
    def for_type(cls, motor_type: str) -> "ActuatorModel":
        """Bench defaults per actuator type. Linear (PB320, from its identified params): 133 N/A at the
        output (4000 N / 30 A), 218 kg reflected, 37 N Coulomb friction; kt x ratio x efficiency = N/A."""
        if motor_type == "linear":
            return cls(kt_nm_per_a=133.0, gear_ratio=1.0, efficiency=1.0, inertia_out_kgm2=218.0, friction_nm=37.0,
                       max_current_a=3.0, max_spring_nm=200.0, max_velocity_radps=0.1, max_effort_nm=100.0,
                       max_kp=50000.0, max_kd=1000.0, position_window_rad=0.2)
        return cls()
    ke_v_per_radps: float = 0.046       # back-EMF constant (motor side)
    supply_current_a: float = 5.2


@dataclass
class Check:
    cid: str
    name: str
    description: str
    value: str
    limit: str
    passed: bool


@dataclass
class MoveEstimate:
    distance: float = 0.0
    peak_velocity: float = 0.0
    accel_time_s: float = 0.0
    cruise_time_s: float = 0.0
    total_time_s: float = 0.0
    peak_torque_nm: float = 0.0
    cruise_torque_nm: float = 0.0
    peak_current_a: float = 0.0
    bus_current_peak_a: float = 0.0
    back_emf_margin_v: float = 0.0
    gravity_peak_nm: float = 0.0
    ff_peak_nm: float = 0.0
    warnings: List[str] = field(default_factory=list)
    checks: List[Check] = field(default_factory=list)


def estimate(move: Move, model: ActuatorModel) -> MoveEstimate:
    """Trapezoidal profile for ramp/step/sweep; peak of the sine for sine. Units: the move's."""
    e = MoveEstimate()
    kt_out = model.kt_nm_per_a * model.gear_ratio * model.efficiency      # N m/A (rotary) or N/A (linear: ratio in rad/m)
    to_rad = move.to_rad
    if move.kind == "sine":
        A = to_rad(move.amplitude)
        w = 2 * math.pi / max(move.period_s, 1e-3)
        e.distance = move.amplitude * 2
        v_peak, a_peak = A * w, A * w * w
        v = v_peak
        e.peak_velocity = move.from_rad(v_peak)
        e.total_time_s = move.period_s
        e.peak_torque_nm = model.inertia_out_kgm2 * a_peak + model.friction_nm
        e.cruise_torque_nm = model.friction_nm
    else:
        if move.kind == "ramp":
            dist = abs(to_rad(move.target))          # worst case: from the far limit... use target from center
        elif move.kind == "step":
            dist = to_rad(move.amplitude)
        elif move.kind in ("sweep", "find_center"):
            dist = to_rad(move.plus_limit + move.minus_limit)
        else:
            dist = 0.0
        v = to_rad(move.speed)
        a = max(to_rad(move.accel), 1e-6)
        e.distance = move.from_rad(dist)
        t_acc = v / a
        d_acc = 0.5 * a * t_acc * t_acc
        if 2 * d_acc >= dist:                        # triangular
            t_acc = math.sqrt(dist / a) if dist > 0 else 0.0
            v = a * t_acc
            e.cruise_time_s = 0.0
        else:
            e.cruise_time_s = (dist - 2 * d_acc) / v
        e.accel_time_s = t_acc
        e.peak_velocity = move.from_rad(v)
        e.total_time_s = 2 * t_acc + e.cruise_time_s
        e.peak_torque_nm = model.inertia_out_kgm2 * a + model.friction_nm
        e.cruise_torque_nm = model.friction_nm
        v_peak = v
    # feed-forward: worst case over the move's reach
    reach = max(move.plus_limit, move.minus_limit)
    e.gravity_peak_nm = abs(move.gravity_nm) * (1.0 if reach + abs(move.gravity_zero_deg) >= 90 else math.sin(math.radians(reach + abs(move.gravity_zero_deg))))
    e.ff_peak_nm = abs(move.ff_torque_nm) + e.gravity_peak_nm
    e.peak_torque_nm += e.ff_peak_nm
    e.cruise_torque_nm += e.ff_peak_nm
    e.peak_current_a = e.peak_torque_nm / kt_out if kt_out > 0 else float("inf")
    mech_w = e.peak_torque_nm * v_peak
    e.bus_current_peak_a = (mech_w / max(model.efficiency, 0.1) + 3 * (e.peak_current_a ** 2) * 0.142 / 2) / max(model.bus_voltage_v, 1.0)
    e.back_emf_margin_v = model.bus_voltage_v / math.sqrt(3) - model.ke_v_per_radps * v_peak * model.gear_ratio
    # structured checks (the Move page shows these as a table)
    spring_nm = e.peak_torque_nm - e.ff_peak_nm
    def chk(cid, name, desc, value, limit, ok, fmt="%.2f"):
        e.checks.append(Check(cid, name, desc, fmt % value, fmt % limit, bool(ok)))
    chk("C-1", "Peak motor current", "J*alpha + friction + feed-forward, through Kt*N*eff, must be within the motor-current clamp (A)", e.peak_current_a, model.max_current_a, e.peak_current_a <= model.max_current_a)
    chk("C-2", "Spring torque", "Torque the Kp term must supply (peak torque minus feed-forward) within the spring clamp (N m)", spring_nm, model.max_spring_nm, spring_nm <= model.max_spring_nm)
    chk("C-3", "Peak velocity", "Profile peak velocity at the output within the velocity clamp (rad/s)", v_peak, model.max_velocity_radps, v_peak <= model.max_velocity_radps, "%.3f")
    chk("C-4", "Back-EMF headroom", "Bus/sqrt(3) minus Ke*N*omega at peak speed must leave >= 2 V (V)", e.back_emf_margin_v, 2.0, e.back_emf_margin_v >= 2.0, "%.1f")
    chk("C-5", "Bus current", "Mechanical power plus copper loss over the bus voltage within the supply limit (A)", e.bus_current_peak_a, model.supply_current_a, e.bus_current_peak_a <= model.supply_current_a)
    if move.completion == "timed" and move.kind in ("ramp", "step"):
        chk("C-6", "Move time", "Profile time must fit inside the move's timeout (s)", e.total_time_s, move.timeout_s, e.total_time_s <= move.timeout_s, "%.1f")
    chk("C-7", "Feed-forward torque", "Constant plus gravity feed-forward within the effort clamp (N m)", e.ff_peak_nm, model.max_effort_nm, e.ff_peak_nm <= model.max_effort_nm)
    if move.kind == "ramp":
        chk("C-8", "Target within limits", "Ramp target (deg from center) inside the +/- limits", move.target, max(move.plus_limit, move.minus_limit), -move.minus_limit <= move.target <= move.plus_limit, "%.1f")
    if move.kind in ("step", "sine"):
        chk("C-8", "Amplitude within limits", "Step/sine amplitude inside the +/- limits", move.amplitude, max(move.plus_limit, move.minus_limit), move.amplitude <= max(move.plus_limit, move.minus_limit), "%.1f")
    # the move's own parameters against the A2 RCM Shaker limits: anything the master would clamp fails here
    chk("C-9", "Kp within limit", "Move Kp must not exceed the A2 RCM Shaker Kp limit (N m/rad)", move.kp, model.max_kp, 0 <= move.kp <= model.max_kp, "%.1f")
    chk("C-10", "Kd within limit", "Move Kd must not exceed the A2 RCM Shaker Kd limit (N m s/rad)", move.kd, model.max_kd, 0 <= move.kd <= model.max_kd, "%.2f")
    chk("C-11", "Commanded speed", "Move speed at the output must not exceed the velocity clamp (rad/s)", v, model.max_velocity_radps, v <= model.max_velocity_radps, "%.3f")
    reach_rad = move.to_rad(max(move.plus_limit, move.minus_limit))
    chk("C-12", "Reach within window", "Larger of the +/- limits must fit inside the position window from the enable point (rad)", reach_rad, model.position_window_rad, reach_rad <= model.position_window_rad, "%.2f")
    chk("C-13", "Feed-forward within clamp", "Constant feed-forward alone must not exceed the effort clamp (N m)", abs(move.ff_torque_nm), model.max_effort_nm, abs(move.ff_torque_nm) <= model.max_effort_nm)
    sp = model.spec
    if sp is not None:
        # the actuator's published specification: the move's limits inside the range of motion / stroke
        # about the center, the speed under the no-load speed, the current under the peak
        half = move.from_rad(sp.half_travel) if hasattr(move, "from_rad") else (math.degrees(sp.half_travel) if move.motor_type == "rotary" else sp.half_travel * 1000.0)
        chk("C-14", "Limits within %s travel" % sp.part, "+/- limits inside half the specified %s (%s)" % ("range of motion" if sp.kind == "rotary" else "working stroke", move.units),
            max(move.plus_limit, move.minus_limit), half, max(move.plus_limit, move.minus_limit) <= half + 1e-9, "%.1f")
        chk("C-15", "Speed within %s no-load" % sp.part, "Peak output speed below the specified no-load speed (%s)" % ("rad/s" if sp.kind == "rotary" else "m/s"),
            v, sp.no_load_speed, v <= sp.no_load_speed, "%.3f")
        chk("C-16", "Current within %s peak" % sp.part, "Estimated peak current below the specified peak current (A)", e.peak_current_a, sp.peak_current_a, e.peak_current_a <= sp.peak_current_a)
    e.warnings = ["%s %s: %s > %s" % (c.cid, c.name, c.value, c.limit) for c in e.checks if not c.passed]
    return e
    # (legacy warnings below are unreachable)
    if e.peak_current_a > model.max_current_a:
        e.warnings.append("peak current %.2f A exceeds the motor-current clamp %.2f A" % (e.peak_current_a, model.max_current_a))
    if e.peak_torque_nm > model.max_spring_nm:
        e.warnings.append("peak torque %.1f N m exceeds the spring clamp %.1f N m: the move will lag" % (e.peak_torque_nm, model.max_spring_nm))
    if v_peak > model.max_velocity_radps:
        e.warnings.append("peak velocity %.2f rad/s exceeds the velocity clamp %.2f rad/s" % (v_peak, model.max_velocity_radps))
    if e.back_emf_margin_v < 2.0:
        e.warnings.append("back-EMF leaves only %.1f V of headroom at this speed on a %.0f V bus" % (e.back_emf_margin_v, model.bus_voltage_v))
    if e.bus_current_peak_a > model.supply_current_a:
        e.warnings.append("bus current %.1f A exceeds the supply limit %.1f A" % (e.bus_current_peak_a, model.supply_current_a))
    if move.completion == "timed" and move.kind in ("ramp", "step") and e.total_time_s > move.timeout_s:
        e.warnings.append("move takes %.1f s but the timeout is %.1f s" % (e.total_time_s, move.timeout_s))
    return e
