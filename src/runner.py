"""MotionRunner: turns Moves and test primitives into master commands, blocking until each
completes (or fails, or is aborted). Used by the TestEngine; the GUI's own buttons keep their
interactive generators. Everything here is headless, so it runs against the simulator."""
import math
import threading
import time
from typing import Callable, Dict, Optional, Tuple

from . import axon_defs as D
from .syscfg import default_gains
from .master import AxonMaster, Limits
from .motion import Move, NodeCal, load_nodes, save_nodes

TICK_S = 0.02


class MotionRunner:
    def __init__(self, get_master: Callable[..., Optional[AxonMaster]], make_master: Callable[[], AxonMaster], log: Callable[[str], None]):
        """get_master(node=None) returns the master that owns a node (node numbers run across every
        connected bus: node 1 is the first motor, node 2 the second, whichever NIC each is on); with
        node None it returns the active one. Each public primitive sets self.node first, so the
        helpers below address the right bus without every call site carrying it."""
        self._get_master = get_master
        self.make_master = make_master          # creates (and registers) a new AxonMaster with the chosen backend
        self.log = log
        self.nodes: Dict[int, NodeCal] = load_nodes()
        self._ff_center = 0.0
        self._ctx = threading.local()            # the node a primitive is working on, per thread (parallel tests, Home All)
        self.progress_map: Dict[int, str] = {}   # node -> one line about what the runner is doing there ("" when idle)
        self.homing = 0                          # stop searches in progress, from any caller (the GUI skew guard stands down)
        self._homing_lock = threading.Lock()

    @property
    def node(self) -> Optional[int]:
        return getattr(self._ctx, "node", None)

    @property
    def progress(self) -> str:
        return self.progress_map.get(self.node or 0, "") or next((p for p in self.progress_map.values() if p), "")

    @progress.setter
    def progress(self, text: str):
        self.progress_map[self.node or 0] = text

    def get_master(self, node=None):
        try:
            return self._get_master(node if node is not None else self.node)
        except TypeError:                        # a get_master that takes no argument (older callers)
            return self._get_master()

    def set_node(self, node):
        self._ctx.node = int(node) if node is not None else None

    # ---- helpers ----
    def _is_linear(self) -> bool:
        m = self.get_master()
        return bool(m is not None and getattr(m, "motor_type", "rotary") == "linear")

    def _conv(self, v_units: float) -> float:
        """Move/step units -> SI: degrees -> rad (rotary), mm -> m (linear)."""
        return v_units / 1000.0 if self._is_linear() else math.radians(v_units)

    def _unit(self) -> str:
        return "mm" if self._is_linear() else "deg"

    def _fmt(self, v_si: float) -> str:
        return "%+.2f %s" % ((v_si * 1000.0) if self._is_linear() else math.degrees(v_si), self._unit())

    def _deg(self, pos_rad: float, node: int = 1) -> str:
        """Report positions in the node's units from its center (0 = center); absolute if no center."""
        c = self.nodes.get(node)
        if self._cal_valid(node):
            return self._fmt(pos_rad - c.center_rad)
        return self._fmt(pos_rad) + " (abs)"

    def _default_gains(self):
        g = default_gains("linear" if self._is_linear() else "rotary")
        return g["kp"], g["kd"]

    def _m(self) -> AxonMaster:
        m = self.get_master()
        if m is None:
            raise RuntimeError("no master: run connect first")
        return m

    def _kick(self, m):
        m.kick()

    def _cal(self, node: int) -> NodeCal:
        return self.nodes.setdefault(node, NodeCal(node=node))

    def _unit_id(self, node=None) -> str:
        """What identifies the connected unit for calibration purposes: the simulator is its own unit,
        hardware is the slave's name (serial when the firmware publishes one)."""
        m = self.get_master(node)
        try:
            if m is not None and getattr(m.b, "simulated", False):
                return "sim-%s" % m.motor_type
            return m.slaves[m.pos].name if (m is not None and m.slaves) else ""
        except Exception:
            return ""

    def _cal_valid(self, node: int) -> bool:
        """A stored calibration counts only if it was taken on the same kind of actuator and the same
        unit (the simulator never shares a calibration with hardware)."""
        c = self.nodes.get(node)
        if c is None or c.center_rad is None:
            return False
        m = self.get_master(node)
        want = "linear" if (m is not None and m.motor_type == "linear") else "rotary"
        if (c.motor_type or want) != want:
            return False
        uid = self._unit_id(node)
        if uid and c.serial and c.serial != uid:
            return False
        return True

    def _center(self, node: int) -> float:
        c = self._cal(node)
        if not self._cal_valid(node):
            want = "linear" if self._is_linear() else "rotary"
            if c.center_rad is not None and (c.motor_type or want) != want:
                raise RuntimeError("node %d's stored center is for a %s actuator; this node is %s - run find_center" % (node, c.motor_type, want))
            raise RuntimeError("node %d has no center: run find_center first" % node)
        return c.center_rad

    # ---- primitives ----
    def connect(self) -> Tuple[bool, str]:
        self.set_node(None)
        m = self.get_master(1) or self.get_master()
        if m is None or not m.slaves:
            m = self.make_master()
            m.open_and_scan()
        axons = [s for s in m.slaves if s.is_axon]
        return (len(axons) > 0), "%d slave(s), %d Axon" % (len(m.slaves), len(axons))

    def select(self, node: int) -> Tuple[bool, str]:
        self.set_node(node)
        m = self._m()
        # on one bus node k is slave k; with several buses the GUI registers each motor's (bus, slave)
        # and the master handed back for the node already carries its slave position
        if getattr(m, "multi_bus", False):
            pos = m.pos if getattr(m, "pos", None) is not None else next((s.pos for s in m.slaves if s.is_axon), 0)
        else:
            pos = node - 1
        if pos < 0 or pos >= len(m.slaves):
            return False, "node %d not on the bus" % node
        if not m.running:
            m.select(pos)
            if not m.start():
                return False, m.last_error
        cal = self._cal(node)
        cal.gear_ratio = m.gear_ratio
        if cal.center_rad is None:                     # a fresh record takes this unit's identity;
            cal.serial = self._unit_id() or m.slaves[pos].name   # a stored one keeps its own, so a mismatch is seen

        return True, "node %d in OP, gear ratio %.0f" % (node, m.gear_ratio)

    def apply_limits(self, params: Dict, node=None) -> Tuple[bool, str]:
        if node is not None: self.set_node(node)
        m = self._m()
        cur = m.limits
        vals = {k: float(params.get(k, getattr(cur, k))) for k in Limits.__dataclass_fields__}
        m.limits = Limits(**vals)
        return True, str(m.limits)

    def enable(self, node=None, hold: bool = False, kp: float = None, kd: float = None, ff: float = 0.0) -> Tuple[bool, str]:
        from .trace import trace
        trace("runner.enable node %s hold %s" % (node, hold))
        try:
            return self._enable(node, hold, kp, kd, ff)
        finally:
            trace("runner.enable node %s done" % node)

    def _enable(self, node=None, hold: bool = False, kp: float = None, kd: float = None, ff: float = 0.0) -> Tuple[bool, str]:
        """Enable; with hold=True the joint holds its current position (kp/kd, feed-forward ff) as soon as it is
        operation-enabled instead of floating - for an axis that would otherwise fall under its load."""
        if node is not None: self.set_node(node)
        m = self._m()
        m.enable()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 4.0:
            self._kick(m)
            if m.enable_phase == "enabled":
                # let the alignment finish if it is running
                t1 = time.monotonic()
                while "COMMUTATION_INCOMPLETE" in m.telemetry.get("info_flags", "") and time.monotonic() - t1 < 5.0:
                    self._kick(m); time.sleep(TICK_S)
                if hold:
                    dkp, dkd = self._default_gains()
                    m.set_mode(D.MODES["ACTUATOR_IMPEDANCE"])
                    m.set_targets(position_rad=m.position() or 0.0, velocity_radps=0.0, effort_nm=float(ff or 0.0),
                                  kp=float(kp if kp is not None else dkp), kd=float(kd if kd is not None else dkd))
                    self._kick(m)
                    return True, "enabled at %s and holding (Kp %g, Kd %g, ff %g)" % (self._deg(m.enable_position or 0.0), kp if kp is not None else dkp, kd if kd is not None else dkd, ff or 0.0)
                return True, "enabled at %s" % self._deg(m.enable_position or 0.0)
            if not m.enable_requested and m.enable_phase == "":
                return False, m.last_error or "enable refused"
            time.sleep(TICK_S)
        return False, "enable did not complete"

    def disable(self, node=None) -> Tuple[bool, str]:
        if node is not None: self.set_node(node)
        m = self._m()
        m.targets.mode = D.MODES["OFF"]
        m.disable()
        return True, "disabled"

    # ---- soft release: a graceful way down before the drive goes off ----
    def soft_release(self, m, ff: Optional[float] = None, kp: float = None, kd: float = None, speed_si: float = None,
                     abort: Optional[threading.Event] = None, log_tag: str = "") -> str:
        """Bring one enabled motor to rest and then off, gently:
          1 hold where it is (kp/kd, gravity ff);
          2 LOWER: when a gravity ff is known, walk the target in the direction gravity pulls (opposite to ff)
            at speed_si with the gains intact until the joint stops following (resting on a stop or a support),
            or the stroke is used up;
          3 SOFTEN: ramp Kp and ff to zero over 2 s, target pinned to the joint's position, Kd kept for damping;
            the ramp pauses while the joint moves faster than the motion limit;
          4 DAMP OUT: ramp Kd to zero over 1 s; then mode OFF and disable.
        Returns a one-line description. Safe on a disabled or lost drive (does nothing but the disable)."""
        tag = log_tag or ("release node %d" % getattr(m, "node_no", 0))
        lin = m.motor_type == "linear"
        if not (m.status_word & D.SW_OPERATION_ENABLED) or m.link_lost_at is not None or not m.running:
            m.targets.mode = D.MODES["OFF"]; m.disable()
            return "%s: drive not enabled - disabled" % tag
        g = default_gains("linear" if lin else "rotary")
        kp0 = float(kp if kp is not None else (m.targets.kp or g["kp"])); kd0 = float(kd if kd is not None else (m.targets.kd or g["kd"]))
        ff0 = float(m.targets.effort_nm or 0.0) if ff is None else float(ff or 0.0)    # None = keep the feed-forward on the wire
        v_rel = float(speed_si if speed_si is not None else (0.005 if lin else math.radians(5.0)))   # 5 mm/s or 5 deg/s
        v_lim = 0.030 if lin else math.radians(30.0)                                                # "moving" during the ramps
        tol = 0.004 if lin else math.radians(2.0)                                                    # lead that means "not following"
        pos = m.position() or 0.0
        m.set_mode(D.MODES["ACTUATOR_IMPEDANCE"])
        m.set_targets(position_rad=pos, velocity_radps=0.0, effort_nm=ff0, kp=kp0, kd=kd0)
        self._kick(m)
        notes = []
        # 2. lower toward the resting point
        if abs(ff0) > 0:
            direction = -1.0 if ff0 > 0 else 1.0
            p_start = pos; t0 = time.monotonic(); target = pos; last_move = time.monotonic(); p_last = pos
            sp0 = getattr(m, "spec", None); stroke = (sp0.travel_abs or sp0.travel) if sp0 is not None else (0.2 if lin else math.radians(360))
            while time.monotonic() - t0 < 40.0 and not (abort and abort.is_set()):
                target += direction * v_rel * TICK_S
                m.set_targets(position_rad=target, velocity_radps=direction * v_rel, effort_nm=ff0, kp=kp0, kd=kd0)
                self._kick(m)
                p = m.position() or target
                if abs(p - p_last) > 0.0005 if lin else abs(p - p_last) > math.radians(0.2):
                    last_move = time.monotonic(); p_last = p
                lead = (target - p) * direction
                if lead > tol and time.monotonic() - last_move > 0.4:
                    notes.append("lowered %s to rest" % self._fmt(p - p_start).lstrip("+")); break
                if abs(target - p_start) > stroke:
                    notes.append("lowered the whole stroke (%s)" % self._fmt(p - p_start).lstrip("+")); break
                if self._drive_lost(m):
                    break
                time.sleep(TICK_S)
            else:
                notes.append("lowered %s (time limit)" % self._fmt((m.position() or p_start) - p_start).lstrip("+"))
            pos = m.position() or pos
        # 3. soften: Kp and ff to zero, Kd stays; pause while moving
        t0 = time.monotonic(); el = 0.0; p_prev = pos; t_prev = t0
        while el < 2.0 and not (abort and abort.is_set()):
            now = time.monotonic(); p = m.position() or pos
            v = (p - p_prev) / max(now - t_prev, 1e-3); p_prev, t_prev = p, now
            if abs(v) < v_lim:
                el += TICK_S
            f = max(0.0, 1.0 - el / 2.0)
            m.set_targets(position_rad=p, velocity_radps=0.0, effort_nm=ff0 * f, kp=kp0 * f, kd=kd0)
            self._kick(m)
            if self._drive_lost(m):
                break
            time.sleep(TICK_S)
        # 4. damp out
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.0 and not (abort and abort.is_set()):
            f = max(0.0, 1.0 - (time.monotonic() - t0))
            m.set_targets(position_rad=m.position() or pos, velocity_radps=0.0, effort_nm=0.0, kp=0.0, kd=kd0 * f)
            self._kick(m)
            if self._drive_lost(m):
                break
            time.sleep(TICK_S)
        m.set_targets(position_rad=m.position() or pos, velocity_radps=0.0, effort_nm=0.0, kp=0.0, kd=0.0)   # exactly zero before OFF
        self._kick(m)
        m.targets.mode = D.MODES["OFF"]; m.disable()
        return "%s: %s, gains ramped to zero, disabled at %s" % (tag, "; ".join(notes) if notes else "no load term", self._deg(m.position() or 0.0))

    def release_on_failure(self, masters, tag: str):
        """A step failed: every listed master comes down through the soft release (in parallel, with the gains and
        feed-forward that were on the wire) instead of a hard disable. Logs one line per motor."""
        live = [m for m in masters if m is not None and m.running and (m.status_word & D.SW_OPERATION_ENABLED) and m.link_lost_at is None]
        for m in masters:
            if m is not None and m not in live:
                try:
                    m.targets.mode = D.MODES["OFF"]; m.disable()
                except Exception:
                    pass
        if not live:
            return
        self.log("%s: soft release of %d motor(s) - lowering to rest, then ramping the gains to zero" % (tag, len(live)))
        for n in self.soft_release_many([(m, {"ff": None, "kp": None, "kd": None, "tag": "%s" % tag}) for m in live]):
            self.log(n)

    def soft_release_many(self, masters_params, abort: Optional[threading.Event] = None) -> list:
        """Release several motors at once, each in its own thread: masters_params is a list of
        (master, {"ff", "kp", "kd", "tag"}). Returns the per-motor descriptions."""
        out = [None] * len(masters_params)
        with self._homing_lock:
            self.homing += 1                           # the coupled-group guard stands down while members come to rest
        def work(i, m, pr):
            try:
                out[i] = self.soft_release(m, ff=pr.get("ff", None), kp=pr.get("kp"), kd=pr.get("kd"), abort=abort, log_tag=pr.get("tag", ""))
            except Exception as e:
                try:
                    m.targets.mode = D.MODES["OFF"]; m.disable()
                except Exception:
                    pass
                out[i] = "%s: release failed (%s) - disabled" % (pr.get("tag", "node"), e)
        ths = [threading.Thread(target=work, args=(i, m, pr), daemon=True) for i, (m, pr) in enumerate(masters_params)]
        for th in ths: th.start()
        for th in ths: th.join()
        with self._homing_lock:
            self.homing -= 1
        return out

    def deenergize(self, params: Dict, node=None) -> Tuple[bool, str]:
        if node is not None: self.set_node(node)
        """Disable the drive (voltage off, mode OFF) and wait for the firmware to report MOTOR_DISABLED.
        Passes only on confirmation, so a test that ends with this step is known to have left the
        motor de-energized."""
        m = self._m()
        m.sweep_active = False
        if params.get("soft", True) and (m.status_word & D.SW_OPERATION_ENABLED):
            note = self.soft_release(m, ff=float(params.get("ff", 0.0) or 0.0), kp=params.get("kp"), kd=params.get("kd"), log_tag="node %d" % (node or 0))
            self.log(note)
        m.targets.mode = D.MODES["OFF"]
        m.disable()
        timeout = float(params.get("timeout_s", 3.0))
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self._kick(m)
            if m.motor_confirmed_off():
                return True, "motor de-energized (%s confirmed in %.2f s)" % ("mode OFF" if m.ctrl_profile == "sdo_mode" else "MOTOR_DISABLED", time.monotonic() - t0)
            time.sleep(TICK_S)
        return False, "disable sent but the firmware did not confirm within %.0f s" % timeout

    def hold(self, kp=None, kd=None, node=None, ff: float = 0.0) -> Tuple[bool, str]:
        """Hold where the joint is: the given gains (else the ones in force, else the type default) and the
        gravity feed-forward ff, so a loaded axis stays put with the drive energized."""
        if node is not None: self.set_node(node)
        m = self._m()
        p = m.position() or 0.0
        m.set_mode(D.MODES["ACTUATOR_IMPEDANCE"])
        dkp, dkd = self._default_gains()
        kp_ = float(kp if kp is not None else m.targets.kp or dkp); kd_ = float(kd if kd is not None else m.targets.kd or dkd)
        m.set_targets(position_rad=p, velocity_radps=0.0, effort_nm=float(ff or 0.0), kp=kp_, kd=kd_)
        c = self.nodes.get(self.node)
        where = ("%s from center" % self._fmt(p - c.center_rad)) if (c is not None and c.center_rad is not None) else self._deg(p)
        return True, "holding at %s (Kp %g, Kd %g, ff %g)" % (where, kp_, kd_, ff or 0.0)

    def halt(self, node=None) -> Tuple[bool, str]:
        if node is not None: self.set_node(node)
        m = self._m()
        m.sweep_active = False
        return self.hold()

    def _drive_lost(self, m) -> Optional[str]:
        """Reason the move cannot continue, or None: link lost, stopping fault, drive disabled."""
        if m.link_lost_at is not None:
            return "link lost"
        if m.telemetry.get("fault_flags"):
            return "fault: " + m.telemetry["fault_flags"]
        if not (m.status_word & D.SW_OPERATION_ENABLED):
            return "drive disabled" + ((": " + m.stop_reason) if getattr(m, "stop_reason", "") else "")
        vmin = float(getattr(m.limits, "min_bus_voltage_v", 0.0) or 0.0)
        if vmin > 0:
            vb = m.telemetry.get("slow:bus_voltage__fxp_v")
            if vb is not None and float(vb) < vmin:
                return "bus voltage %.1f V below the %.1f V floor (supply droop or current limit)" % (float(vb), vmin)
        return None

    # ---- feed-forward ----
    def _node_center(self, node) -> Optional[float]:
        cal = self.nodes.get(node)
        return cal.center_rad if (cal is not None and cal.center_rad is not None and self._cal_valid(node)) else None

    def _model_ff(self, m, pos_rad: float, center_rad: Optional[float]) -> float:
        """The motor's own gravity model (Move parameters, set on the master by the GUI): a constant
        feed-forward plus, for a rotary, a hanging load Gravity x sin(angle from center - Gravity zero)."""
        gm = getattr(m, "gravity_model", None)
        if not gm:
            return 0.0
        out = float(gm.get("ff", 0.0) or 0.0)
        gnm = float(gm.get("gravity_nm", 0.0) or 0.0)
        if gnm and getattr(m, "motor_type", "") == "rotary" and center_rad is not None:
            ang = math.degrees(pos_rad - center_rad)
            out += gnm * math.sin(math.radians(ang - float(gm.get("gravity_zero_deg", 0.0) or 0.0)))
        return out

    def _ff(self, mv: Move, pos_rad: float, center_rad: float, m=None) -> float:
        """Feed-forward at this position (N m / N at the output): the move's own FF torque plus the motor's
        gravity model. A motor without a model (older configurations) falls back to the move's Gravity fields."""
        m = m if m is not None else self._m()
        if getattr(m, "gravity_model", None):
            return mv.ff_torque_nm + self._model_ff(m, pos_rad, center_rad)
        ang = mv.from_rad(pos_rad - center_rad) if mv.motor_type == "rotary" else 0.0
        return mv.ff_torque_nm + mv.gravity_nm * math.sin(math.radians(ang - mv.gravity_zero_deg))

    # ---- moves ----
    def run_move(self, mv: Move, abort: threading.Event) -> Tuple[bool, str]:
        self.set_node(mv.node)
        m = self._m()
        if not (m.status_word & D.SW_OPERATION_ENABLED):
            return False, "drive is not enabled"
        errs = mv.validate()
        if errs:
            return False, "; ".join(errs)
        want = "linear" if self._is_linear() else "rotary"
        if mv.motor_type != want:
            return False, "move %s is for a %s actuator; node %d is %s" % (mv.move_id, mv.motor_type, mv.node, want)
        if mv.kind == "dwell":
            return self._dwell(mv.duration_s, abort)
        if mv.kind == "find_center":
            # the move's speed is the slow approach speed near a known stop; fast travel is always 45 deg/s
            return self.find_center(mv.node, {"fast": 50.0, "slow": min(mv.speed, 50.0)}, abort, mv)
        m.set_mode(D.MODES["ACTUATOR_IMPEDANCE"])
        m.set_targets(kp=mv.kp, kd=mv.kd, effort_nm=0.0, velocity_radps=0.0)
        p0 = m.position() or 0.0
        if mv.kind == "hold":
            m.set_targets(position_rad=p0, effort_nm=self._ff(mv, p0, center))
            return True, "holding at %s" % self._deg(p0, mv.node)
        # limits in rad, absolute, from the node's center
        try:
            center = self._center(mv.node) if mv.kind in ("ramp", "sweep") else (self._cal(mv.node).center_rad if self._cal_valid(mv.node) else p0)
        except RuntimeError as e:
            return False, "%s (a %s move is defined from the center)" % (e, mv.kind)
        self._ff_center = center
        lo, hi = center - mv.to_rad(mv.minus_limit), center + mv.to_rad(mv.plus_limit)
        if mv.kind == "step":
            goal = min(hi, max(lo, p0 + mv.to_rad(mv.amplitude)))
            m.set_targets(position_rad=goal, effort_nm=self._ff(mv, goal, center))
            return self._complete(mv, goal, abort)
        if mv.kind == "ramp":
            goal = min(hi, max(lo, center + mv.to_rad(mv.target)))
            return self._profile(mv, p0, goal, abort)
        if mv.kind == "sine":
            A, w = mv.to_rad(mv.amplitude), 2 * math.pi / max(mv.period_s, 0.05)
            t0 = time.monotonic()
            dur = mv.timeout_s
            # not-following (stall) check, only when the move sets max_tracking: the motor must stay within it
            # of the commanded sine after the first half period. The worst lag is always measured and reported,
            # so a threshold can be set from real runs (a healthy PB320 at Kp 20000 lags a 10 mm, 4 s sine by 2-3 mm).
            follow = mv.to_rad(mv.max_tracking) if getattr(mv, "max_tracking", 0.0) and mv.max_tracking > 0 else None
            off_since = None; worst = 0.0
            pt_prev = None; el_prev = 0.0; stalls = 0; longest = 0.0; jump = 0.0
            while time.monotonic() - t0 < dur and not abort.is_set():
                el = time.monotonic() - t0
                pt = min(hi, max(lo, p0 + A * math.sin(w * el)))
                p = m.position()
                had = pt if pt_prev is None else pt_prev                # 0.8.100: the error is measured against the command the drive has HAD, not the one
                if el - el_prev > 0.1:                                  # about to be sent: a host that stood still jumps the command, not the motor (a 0.3 s
                    stalls += 1; longest = max(longest, el - el_prev)   # stall of the GUI process read as a 13 mm "tracking error" of a 10 mm sine)
                    jump = max(jump, abs(pt - had))
                el_prev = el; pt_prev = pt
                m.set_targets(position_rad=pt, velocity_radps=A * w * math.cos(w * el), effort_nm=self._ff(mv, pt, center))
                self._kick(m)
                lost = self._drive_lost(m)
                if lost:
                    return False, lost
                if p is not None and el > 0.5 * mv.period_s:
                    err = abs(p - had); worst = max(worst, err)
                    if follow is not None and err > follow:
                        off_since = off_since or time.monotonic()
                        if time.monotonic() - off_since > 0.25:
                            m.set_targets(position_rad=p, velocity_radps=0.0)
                            return False, "motor not following the sine: %s behind the command for 0.25 s (max tracking %s) - stall, current limit or supply droop" % (
                                self._fmt(err).lstrip("+"), self._fmt(follow).lstrip("+"))
                    else:
                        off_since = None
                time.sleep(TICK_S)
            m.set_targets(position_rad=m.position() or p0, velocity_radps=0.0)
            host = ""
            if stalls:
                host = "; the host stood still %d time(s), %.2f s at the longest (the command jumped %s)" % (stalls, longest, self._fmt(jump).lstrip("+"))
                self.log("sine %s: the host stood still %d time(s) for more than 0.1 s, %.2f s at the longest - the command jumped %s; the tracking "
                         "error is measured against the command the drive had, so this counts as host latency, not motor error" % (mv.move_id, stalls, longest, self._fmt(jump).lstrip("+")))
            if A > 0 and worst >= 0.9 * A:
                return False, "motor did not follow the sine at all: worst tracking error %s of a %s amplitude (stalled, load not lifted, or disabled)%s" % (
                    self._fmt(worst).lstrip("+"), self._fmt(A).lstrip("+"), host)
            return (not abort.is_set()), ("sine ran %.1f s, worst tracking error %s%s" % (time.monotonic() - t0, self._fmt(worst).lstrip("+"), host))
        if mv.kind == "sweep":
            return self._sweep(mv, lo, hi, abort)
        return False, "unsupported kind %s" % mv.kind

    def _coupled_masters(self, lead_node, nodes):
        nodes = [int(n) for n in nodes]
        if lead_node not in nodes:
            nodes = [lead_node] + nodes
        else:
            nodes = [lead_node] + [n for n in nodes if n != lead_node]
        masters = [(n, self.get_master(n)) for n in nodes]
        if any(m is None or not m.running for _, m in masters):
            return None, "a coupled motor is not running"
        if any(not (m.status_word & D.SW_OPERATION_ENABLED) for _, m in masters):
            return None, "a coupled motor is not enabled: %s" % ", ".join("node %d" % n for n, m in masters if not (m.status_word & D.SW_OPERATION_ENABLED))
        return masters, ""

    def _start_mirror(self, masters, skew_si, offsets, abort, tag, speed_si=0.0, use_centers=True, skew_trips=True):
        """Start the follower mirror for a coupled group. The leader is masters[0]; every 5 ms each
        follower gets the leader's current targets in its own frame plus its offset:
          delta    - a constant position difference (SI) the follower holds ahead of the leader,
                     measured from each motor's center (from the starting positions when a motor
                     has no center yet, or when use_centers is False); approached at speed_si,
                     never stepped;
          phase_s  - a time delay: the follower repeats what the leader commanded phase_s ago
                     (positive only; to make the other motor lag, make it the follower).
        offsets = {node: (delta_si, phase_s)}; a missing node is (0, 0).
        The skew guard compares unintended skew - the difference between the follower's and the
        leader's tracking errors, so delta and phase do not count - against skew_si, and disables
        every member when it is exceeded, when a member leaves operation-enabled, or when a link
        is lost. Returns (stop_event, thread, breach) where breach["why"] is set on a trip."""
        offsets = dict(offsets or {})
        lead_node, lead = masters[0]
        base = {n: (m.position() or 0.0) for n, m in masters}
        if use_centers and all(self._cal_valid(n) for n, _ in masters):
            ref = {n: self.nodes[n].center_rad for n, _ in masters}
        else:
            ref = dict(base)
        delta = {n: float(offsets.get(n, (0.0, 0.0))[0]) for n, _ in masters[1:]}
        phase = {n: max(0.0, float(offsets.get(n, (0.0, 0.0))[1])) for n, _ in masters[1:]}
        delta0 = {n: (base[n] - ref[n]) - (base[lead_node] - ref[lead_node]) for n, _ in masters[1:]}
        # at the move's speed, but never faster than over 0.5 s, so a small delta is eased in rather than stepped
        t_ramp = {n: max(0.5, abs(delta[n] - delta0[n]) / speed_si if speed_si > 0 else 0.5) for n, _ in masters[1:]}
        t_start = time.monotonic()
        hist = []
        breach = {"why": "", "max_skew": 0.0, "ramp_until": t_start + (max(t_ramp.values()) if t_ramp else 0.0)}
        stop = threading.Event()
        local_abort = threading.Event(); breach["abort"] = local_abort   # what the leader's move watches

        def leader_at(t_now, lag):
            if lag <= 0 or not hist:
                return None
            want = t_now - lag
            pick = hist[0][1]
            for ts, snap in hist:
                if ts <= want:
                    pick = snap
                else:
                    break
            return pick

        def mirror():
            while not stop.is_set():
                now = time.monotonic()
                t = lead.targets
                hist.append((now, (t.position_rad, t.velocity_radps, t.kp, t.kd, t.effort_nm)))
                keep = max(phase.values()) + 0.2 if phase else 0.2
                while hist and now - hist[0][0] > keep:
                    hist.pop(0)
                lp = lead.position()
                cmd = {}
                for n, m in masters[1:]:
                    snap = leader_at(now, phase[n])
                    pos, vel, kp, kd, ff = snap if snap is not None else (t.position_rad, t.velocity_radps, t.kp, t.kd, t.effort_nm)
                    f = min(1.0, (now - t_start) / t_ramp[n]) if t_ramp[n] > 0 else 1.0
                    tgt = (pos - ref[lead_node]) + ref[n] + delta0[n] + (delta[n] - delta0[n]) * f
                    cmd[n] = tgt
                    # the leader's effort carries the leader's gravity model; swap it for this member's own
                    ff_n = ff - self._model_ff(lead, pos, self._node_center(lead_node)) + self._model_ff(m, tgt, self._node_center(n))
                    m.set_targets(position_rad=tgt, velocity_radps=vel, kp=kp, kd=kd, effort_nm=ff_n)
                    self._kick(m)                                   # the followers' deadmen are fed here
                for n, m in masters:
                    if not (m.status_word & D.SW_OPERATION_ENABLED) or m.link_lost_at is not None:
                        breach["why"] = "node %d %s" % (n, "link lost" if m.link_lost_at is not None else "left operation-enabled: faults [%s]" % m.telemetry.get("fault_flags", ""))
                        break
                if not breach["why"] and lp is not None:
                    lead_err = lp - t.position_rad
                    for n, m in masters[1:]:
                        p = m.position()
                        if p is None:
                            continue
                        d = (p - cmd[n]) - lead_err                 # unintended skew: tracking-error difference
                        breach["max_skew"] = max(breach["max_skew"], abs(d))
                        if skew_trips and abs(d) > skew_si:
                            breach["why"] = "skew %s between node %d and node %d exceeds the coupling limit %s (positions %s / %s)" % (
                                self._fmt(abs(d)).lstrip("+"), lead_node, n, self._fmt(skew_si).lstrip("+"), self._fmt(lp - ref[lead_node]), self._fmt(p - ref[n]))
                            break
                if breach["why"]:
                    self.log("%s: %s - every member released" % (tag, breach["why"]))
                    threading.Thread(target=self.release_on_failure, args=([m for n, m in masters], tag), daemon=True).start()
                    local_abort.set(); stop.set(); return         # ends this move; the test decides FAIL, not ABORTED
                if abort.is_set():
                    local_abort.set()                                # the operator's Stop reaches the leader's move too
                time.sleep(0.005)
        for n, m in masters[1:]:
            m.set_mode(D.MODES["ACTUATOR_IMPEDANCE"])
            m.set_targets(kp=lead.targets.kp or default_gains(m.motor_type)["kp"], kd=lead.targets.kd or default_gains(m.motor_type)["kd"],
                          effort_nm=0.0, velocity_radps=0.0, position_rad=base[n])
        if any(delta.values()) or any(phase.values()):
            self.log("%s: %s" % (tag, "; ".join("node %d delta %s, phase %.3f s" % (n, self._fmt(delta[n]), phase[n]) for n, _ in masters[1:])))
        th = threading.Thread(target=mirror, daemon=True); th.start()
        return stop, th, breach

    def run_coupled_move(self, mv: Move, nodes, skew_si: float, abort: threading.Event, offsets=None) -> Tuple[bool, str]:
        """A move on a coupled group: the leader (mv.node) runs the move, the followers mirror it
        (see _start_mirror for delta, phase and the skew guard)."""
        masters, why = self._coupled_masters(mv.node, nodes)
        if masters is None:
            return False, why
        lead = masters[0][1]
        lead.set_mode(D.MODES["ACTUATOR_IMPEDANCE"]); lead.set_targets(kp=mv.kp, kd=mv.kd)
        v_si = mv.to_rad(mv.speed) if getattr(mv, "speed", 0) and mv.speed > 0 else 0.0
        stop, th, breach = self._start_mirror(masters, skew_si, offsets, abort, "coupled move %s" % mv.move_id, speed_si=v_si)
        try:
            ok, detail = self.run_move(mv, breach["abort"])
            while ok and not abort.is_set() and time.monotonic() < breach["ramp_until"] and not breach["why"]:
                time.sleep(0.01)                            # a short move: let the followers finish easing in their delta
        finally:
            stop.set(); th.join(1.0)
        if breach["why"]:
            return False, breach["why"]
        if abort.is_set():
            return False, "aborted"
        return ok, "coupled %s: %s" % (", ".join("node %d" % n for n, _ in masters), detail)

    def find_center_coupled(self, nodes, params: Dict, skew_si: float, abort: threading.Event, params_by_node: Optional[Dict] = None) -> Tuple[bool, str]:
        """Find Home for a coupled group: every member searches for its own stops at the same time,
        on the same speeds, each in its own thread. The members are not mirrored while homing:
        mirroring would drive a follower that starts at a different point of its stroke into its
        stop and record the wrong center (seen on the bench). Members of a linked mechanism push
        into the shared stop together and stall together; separate actuators find their own. A
        member that fails takes the group down."""
        masters, why = self._coupled_masters(int(nodes[0]), nodes)
        if masters is None:
            return False, why
        results = {}
        local = threading.Event()                               # set by a failing member or by the operator's abort
        def work(n):
            try:
                # speeds come from the leader's set (the members search in step); the gravity ff is each
                # member's own - a follower on the heavier end of an arm needs its own number
                results[n] = self.find_center(n, (params_by_node or {}).get(n, params), local)
            except Exception as e:
                results[n] = (False, "find_center raised %s: %s" % (type(e).__name__, e))
            if not results[n][0]:
                local.set()                                     # the others stop too; the step fails, the test is not aborted
        threads = [threading.Thread(target=work, args=(n,), daemon=True) for n, _ in masters]
        for th in threads:
            th.start()
        while any(th.is_alive() for th in threads):
            if abort.is_set():
                local.set()
            time.sleep(0.02)
        for th in threads:
            th.join()
        if abort.is_set():
            return False, "aborted"
        bad = [n for n, _ in masters if not results.get(n, (False, ""))[0]]
        if bad:
            self.release_on_failure([m for n, m in masters], "coupled find_center")
            return False, "; ".join("node %d: %s" % (n, results.get(n, (False, "no result"))[1]) for n, _ in masters) + " - every member released"
        trav = {n: self.nodes[n].travel_rad for n, _ in masters}
        note = ""
        if max(trav.values()) - min(trav.values()) > skew_si:
            note = "; the members' travels differ by %s (more than the skew limit %s) - fine on separate actuators, check the mechanism if they are linked" % (
                self._fmt(max(trav.values()) - min(trav.values())).lstrip("+"), self._fmt(skew_si).lstrip("+"))
            self.log("coupled Find Home: " + note[2:])
        return True, "coupled %s: %s%s" % (", ".join("node %d" % n for n, _ in masters), "; ".join("node %d %s" % (n, results[n][1]) for n, _ in masters), note)

    def home_coupled(self, nodes, params: Dict, skew_si: float, abort: threading.Event, offsets=None) -> Tuple[bool, str]:
        """Go Home for a coupled group: the leader ramps to its center, the followers mirror it with
        their configured delta (so they end at their center plus delta)."""
        masters, why = self._coupled_masters(int(nodes[0]), nodes)
        if masters is None:
            return False, why
        lead_node, lead = masters[0]
        v_si = self._conv(float(params.get("speed", 45.0)))
        stop, th, breach = self._start_mirror(masters, skew_si, offsets, abort, "coupled Go Home", speed_si=v_si)
        try:
            ok, detail = self.home(lead_node, params, breach["abort"])
            if not ok:
                self.release_on_failure([m_ for n_, m_ in masters], "coupled home")   # one member failed to home: the whole group comes down gently
                detail = detail + " - every member released"
            while ok and not abort.is_set() and time.monotonic() < breach["ramp_until"] and not breach["why"]:
                time.sleep(0.01)                            # a short move: let the followers finish easing in their delta
        finally:
            stop.set(); th.join(1.0)
        if breach["why"]:
            return False, breach["why"]
        return ok, "coupled %s: %s" % (", ".join("node %d" % n for n, _ in masters), detail)

    def dwell(self, s, abort):
        return self._dwell(s, abort)

    def _dwell(self, s, abort):
        t0 = time.monotonic()
        m = self.get_master()
        while time.monotonic() - t0 < s and not abort.is_set():
            if m:
                self._kick(m)
            time.sleep(TICK_S)
        return (not abort.is_set()), "dwelt %.1f s" % s

    def _complete(self, mv: Move, goal: float, abort: threading.Event) -> Tuple[bool, str]:
        """Timed completion: within tolerance before the timeout; continuous: hold for timeout_s."""
        m = self._m()
        tol = mv.to_rad(mv.tolerance)
        t0 = time.monotonic()
        while time.monotonic() - t0 < mv.timeout_s:
            if abort.is_set():
                return False, "aborted"
            lost = self._drive_lost(m)
            if lost:
                return False, lost
            p = m.position() or 0.0
            if mv.completion == "timed" and abs(p - goal) <= tol:
                return True, "reached %s (goal %s) in %.1f s" % (self._deg(p, mv.node), self._deg(goal, mv.node), time.monotonic() - t0)
            self._kick(m); time.sleep(TICK_S)
        if mv.completion == "continuous":
            return True, "held %.1f s" % mv.timeout_s
        p = m.position() or 0.0
        return False, "did not reach %s in %.1f s (at %s, error %s, tolerance %.2f %s)" % (
            self._deg(goal, mv.node), mv.timeout_s, self._deg(p, mv.node), self._fmt(abs(p - goal)).lstrip("+"), mv.tolerance, mv.units)

    def _profile(self, mv: Move, p0: float, goal: float, abort: threading.Event) -> Tuple[bool, str]:
        """Trapezoidal target ramp at mv.speed with mv.accel, then timed completion at the goal."""
        m = self._m()
        v, a = mv.to_rad(mv.speed), max(mv.to_rad(mv.accel), 1e-6)
        dist = goal - p0
        sgn = 1.0 if dist >= 0 else -1.0
        t0 = time.monotonic()
        cur_v, pos = 0.0, p0
        last = t0
        while abs(pos - goal) > 1e-4 and not abort.is_set():
            now = time.monotonic(); dt = now - last; last = now
            remaining = abs(goal - pos)
            v_allowed = max(min(v, math.sqrt(2 * a * remaining)), 0.02 * v)   # decelerate into the goal, never below a crawl
            cur_v = min(v_allowed, cur_v + a * dt)
            pos += sgn * cur_v * dt
            if (sgn > 0 and pos > goal) or (sgn < 0 and pos < goal):
                pos = goal
            m.set_targets(position_rad=pos, velocity_radps=sgn * cur_v, effort_nm=self._ff(mv, pos, self._ff_center))
            self._kick(m)
            lost = self._drive_lost(m)
            if lost:
                return False, lost
            if time.monotonic() - t0 > mv.timeout_s:
                break
            time.sleep(TICK_S)
        m.set_targets(position_rad=goal, velocity_radps=0.0)
        return self._complete(mv, goal, abort)

    def _sweep(self, mv: Move, lo: float, hi: float, abort: threading.Event) -> Tuple[bool, str]:
        m = self._m()
        v = mv.to_rad(mv.speed)
        dur = mv.timeout_s           # a continuous move runs for timeout_s inside a test, then holds
        t0 = time.monotonic()
        sgn = 1.0
        pos = m.position() or lo
        last = t0
        legs = 0
        while time.monotonic() - t0 < dur and not abort.is_set():
            now = time.monotonic(); dt = now - last; last = now
            pos += sgn * v * dt
            if pos >= hi:
                pos, sgn, legs = hi, -1.0, legs + 1
            elif pos <= lo:
                pos, sgn, legs = lo, 1.0, legs + 1
            m.set_targets(position_rad=pos, velocity_radps=sgn * v, effort_nm=self._ff(mv, pos, self._ff_center))
            self._kick(m)
            lost = self._drive_lost(m)
            if lost:
                return False, lost
            time.sleep(TICK_S)
        m.set_targets(position_rad=m.position() or pos, velocity_radps=0.0)
        return (not abort.is_set()), "swept %d leg(s) in %.1f s" % (legs, time.monotonic() - t0)

    def home(self, node: int, params: Dict, abort: threading.Event) -> Tuple[bool, str]:
        self.set_node(node)
        """Ramp to the node's center (0 deg) with acceleration and deceleration, settle within
        `tolerance` deg (default 1.0) inside `timeout_s` (default 20), and hold there."""
        m = self._m()
        if not (m.status_word & D.SW_OPERATION_ENABLED):
            return False, "drive is not enabled"
        center = self._center(node)
        v = min(self._conv(float(params.get("speed", 45.0))), 0.9 * m.limits.max_velocity_radps)
        accel = self._conv(float(params.get("accel", 120.0)))
        tol = self._conv(float(params.get("tolerance", 1.0)))
        timeout = float(params.get("timeout_s", 20.0))
        dkp, dkd = self._default_gains()
        m.set_mode(D.MODES["ACTUATOR_IMPEDANCE"])
        m.set_targets(kp=float(params.get("kp", dkp)), kd=float(params.get("kd", dkd)), effort_nm=float(params.get("ff", 0.0) or 0.0))
        pos = m.position() or center
        sgn = 1.0 if center >= pos else -1.0
        t0 = time.monotonic(); last = t0; vc = 0.0
        while (sgn > 0 and pos < center) or (sgn < 0 and pos > center):
            if abort.is_set():
                return False, "aborted"
            now = time.monotonic(); dt = now - last; last = now
            remaining = abs(center - pos)
            vc = min(v, vc + accel * dt, max(math.sqrt(2 * accel * remaining), 0.05 * v))
            pos += sgn * vc * dt
            if (sgn > 0 and pos > center) or (sgn < 0 and pos < center):
                pos = center
            m.set_targets(position_rad=pos, velocity_radps=sgn * vc)
            self._kick(m)
            self.progress = "Go Home: ramping to the center at %s/s, position %s, %s to go" % (self._fmt(vc).lstrip("+"), self._fmt(m.position() or pos), self._fmt(abs(center - pos)).lstrip("+"))
            lost = self._drive_lost(m)
            if lost:
                self.progress = ""
                return False, lost
            if time.monotonic() - t0 > timeout:
                break
            if abort.is_set():
                return False, "aborted"
            time.sleep(TICK_S)
        m.set_targets(position_rad=center, velocity_radps=0.0)
        self.progress = "Go Home: at the center, settling"
        while time.monotonic() - t0 < timeout:
            if abort.is_set():
                return False, "aborted"
            lost = self._drive_lost(m)
            if lost:
                return False, lost
            p = m.position() or 0.0
            if abs(p - center) <= tol:
                return True, "at center (%s) in %.1f s, holding" % (self._deg(p, node), time.monotonic() - t0)
            self._kick(m); time.sleep(TICK_S)
        p = m.position() or 0.0
        m.set_targets(position_rad=p, velocity_radps=0.0)
        m.disable()
        self.log("home: did not reach center in %.0f s - drive disabled" % timeout)
        return False, "did not reach center in %.0f s (at %s) - drive disabled" % (timeout, self._deg(p, node))

    def find_center(self, node: int, params: Dict, abort: threading.Event, mv: Optional[Move] = None) -> Tuple[bool, str]:
        self.set_node(node)
        # while any search runs, the GUI's coupled-group skew guard stands down (the members run to
        # their own stops, which is a difference the guard would otherwise trip on)
        with self._homing_lock:
            self.homing += 1
        try:
            return self._find_center(node, params, abort, mv)
        finally:
            with self._homing_lock:
                self.homing -= 1

    def _find_center(self, node: int, params: Dict, abort: threading.Event, mv: Optional[Move] = None) -> Tuple[bool, str]:
        """Find both end stops by stall and store the midpoint as the node's center.
        Fast: travels at `fast` deg/s (default 45, capped by the velocity clamp) with an acceleration
        ramp, slowing to `slow` deg/s (default 12; a `speed` param is taken as `slow`) inside
        `slow_zone` deg (default 10) of a stop known from a previous calibration. Without a previous calibration the whole search runs at the fast
        speed; the stall detector and the spring clamp keep the touch gentle either way. Then returns
        to the center at the fast speed and dwells 2 s. About 12 s for 200 deg of travel."""
        m = self._m()
        if not (m.status_word & D.SW_OPERATION_ENABLED):
            return False, "drive is not enabled"
        conv = self._conv
        # "speed" (from older steps and from a move file) is the SLOW approach speed; fast travel is 45 deg/s unless "fast" is given
        cap = 0.9 * m.limits.max_velocity_radps
        want_fast = conv(float(params.get("fast", 50.0)))
        want_center = conv(float(params.get("center", 1.5 * float(params.get("fast", 50.0)))))
        v_fast = min(want_fast, cap)
        v_slow = min(conv(float(params.get("slow", params.get("speed", 12.0)))), v_fast)
        v_center = min(want_center, cap)
        zone = conv(float(params.get("slow_zone", 6.0)))
        accel = conv(float(params.get("accel", 120.0)))
        if want_fast > cap or want_center > cap:
            self.log("find_center: speeds capped at %s/s by the velocity limit (%s/s) - raise it on the Limits page for a faster search" % (
                self._fmt(cap).lstrip("+"), self._fmt(m.limits.max_velocity_radps).lstrip("+")))
        dkp, dkd = self._default_gains()
        if mv is not None:
            dkp, dkd = mv.kp, mv.kd
        kp, kd = float(params.get("kp", dkp)), float(params.get("kd", dkd))
        ff = float(params.get("ff", 0.0) or 0.0)          # gravity feed-forward (N / N m), held through the search and the return
        # the search needs its gains: if the Limits page would clamp them to a fraction (a rotary-scale
        # Max Kp on a linear motor clamps 20000 N/m to 200), the motor cannot push to a stop and the
        # search would run to its timeout - fail now with the reason instead
        L = m.limits
        if L.max_kp < 0.5 * kp or (L.max_spring_nm > 0 and L.max_spring_nm < (2.0 if self._is_linear() else 0.5)):
            return False, "Find Home cannot push: Max Kp %g (search uses %g) / Max spring %g on the Limits page are too low for a %s motor - check the Limits tab for this motor (rotary values on a linear motor?)" % (
                L.max_kp, kp, L.max_spring_nm, "linear" if self._is_linear() else "rotary")
        prev = self.nodes.get(node) if self._cal_valid(node) else None
        known = {+1.0: prev.stop_pos_rad, -1.0: prev.stop_neg_rad} if (prev and prev.stop_pos_rad is not None and prev.stop_neg_rad is not None) else {}
        applied_ff = float(getattr(m.targets, "effort_nm", 0.0) or 0.0)
        if ff == 0.0 and abs(applied_ff) > 0.0:
            self.log("find_center: gravity ff is 0 in this motor's Find Home set, so the %.0f %s of feed-forward applied now is dropped for the search and the return to center - "
                     "Find Home uses only the Move page's 'Gravity feed-forward' (Move parameters), not the manual effort field or a move's FF torque" % (applied_ff, "N" if self._is_linear() else "N m"))
        m.set_mode(D.MODES["ACTUATOR_IMPEDANCE"])
        m.set_targets(kp=kp, kd=kd, effort_nm=ff)             # the gravity ff rides on every target of the search and the return
        m.sweep_active = True
        stops = {}
        t_all = time.monotonic()
        total_timeout = float(params.get("timeout_s", 30.0 if self._is_linear() else 60.0))   # for the whole search
        # the search goes to the stops whatever the move limits or the position window say: the
        # window (Limits page) is widened to twice the specification's absolute travel for the
        # duration of the search and restored afterwards; the stall detector and the spring clamp
        # are what keep the touch gentle
        sp0 = getattr(m, "spec", None)
        span = (sp0.travel_abs or sp0.travel) if sp0 is not None else 0.0
        window_saved = m.limits.position_window_rad
        if span > 0 and window_saved < 2.0 * span:
            m.limits.position_window_rad = 2.0 * span
        # the stop search pushes gently: the spring clamp is lowered for the search to the gravity
        # feed-forward plus a search force (a 1000 N clamp set for lifting hammers a stop and a cantilevered
        # arm bounces on it, which the stall detector reads as motion), and the stall current threshold is
        # raised by the current the feed-forward itself draws
        spring_saved = m.limits.max_spring_nm
        search_force = float(params.get("search_force", 300.0 if self._is_linear() else 6.0))
        m.limits.max_spring_nm = max(min(spring_saved, abs(ff) + search_force), 1e-6)
        stall_saved, lead_saved = m.stall_current_a, m.stall_lead_frac
        # force per amp on the same scale as the drive's reported effort (Kt x ratio, no efficiency: the
        # telemetry's actuator__effort is Kt x ratio x current, so an efficiency factor here put the threshold
        # at 100 % of the clamp - 1.94 A for a 300 N clamp that draws 1.84 A - and no stop could ever trip it)
        try:
            k_force_per_a = (sp0.kt_nm_per_a or 0.0) * (sp0.ratio or 1.0)
        except Exception:
            k_force_per_a = 0.0
        # a stop is "pushing as hard as the search allows and not moving": the current threshold sits at 90 % of
        # the search clamp's current and the lead at 95 % of its reach, so stiction and the weight before the
        # spring is wound up are never mistaken for a stop (they were, from the bottom stop of a loaded arm).
        # The threshold is set from the clamp, not raised above the master's resting default, because the
        # default may already be above what the search clamp can draw
        if k_force_per_a > 0:
            m.stall_current_a = max(0.2, 0.9 * m.limits.max_spring_nm / k_force_per_a)
        m.stall_lead_frac = 0.95
        fu = "N" if self._is_linear() else "N m"
        self.log("find_center: search force %.0f %s above ff %.0f %s (spring clamp %.0f %s for the search); a stop is >= %.2f A or 95 %% of the reach with no motion for %.2f s" % (
            search_force, fu, ff, fu, m.limits.max_spring_nm, fu, m.stall_current_a, m.stall_hold_s))
        def restore():
            m.limits.position_window_rad = window_saved
            m.limits.max_spring_nm = spring_saved
            m.stall_current_a = stall_saved
            m.stall_lead_frac = lead_saved
        def fail(msg):
            m.sweep_active = False
            restore()
            m.set_targets(position_rad=m.position() or 0.0, velocity_radps=0.0, effort_nm=ff, kp=kp, kd=kd)
            self.log("find_center: %s - releasing" % msg)
            self.release_on_failure([m], "find_center")
            return False, msg + " (drive released)"
        try:
            for sgn in (+1.0, -1.0):
                pos = m.position() or 0.0
                start_pos = pos
                m._stall_since, m.stalled = None, False
                t0 = time.monotonic(); last = t0; v = 0.0
                while not abort.is_set():
                    now = time.monotonic(); dt = now - last; last = now
                    # speed: slow inside the zone of a known stop, fast elsewhere; accelerate smoothly
                    v_cmd = v_fast
                    if sgn in known and abs(known[sgn] - pos) < zone:
                        v_cmd = v_slow
                    v = min(v_cmd, v + accel * dt) if v_cmd >= v else v_cmd
                    pos += sgn * v * dt
                    m.set_targets(position_rad=pos, velocity_radps=sgn * v)
                    self._kick(m)
                    self.progress = "Find Home: seeking the %s stop at %s/s (%s), position %s, %.1f s%s" % (
                        "+" if sgn > 0 else "-", self._fmt(v).lstrip("+"), "slow" if v_cmd == v_slow else "fast", self._fmt(m.position() or pos), time.monotonic() - t0,
                        ("   (- stop found at %s)" % self._fmt(stops[1.0])) if sgn < 0 else "")
                    if m.stalled:
                        stops[sgn] = m.position() or pos
                        i_now = float(getattr(m, "stall_current_now", 0.0) or 0.0)
                        if getattr(m, "cmd_railed", False) and i_now < 0.5 * m.stall_current_a:
                            how = " (command field at its limit and the drive not pushing: the actuator's own stroke end, not a stop of the load)"
                        elif getattr(m, "cmd_railed", False):
                            how = " (%.2f A against the stop; command field at its limit)" % i_now
                        else:
                            how = " (%.2f A against the stop)" % i_now
                        self.log("find_center: stop at %s (abs) going %s, %.1f s%s" % (self._fmt(stops[sgn]), "+" if sgn > 0 else "-", time.monotonic() - t0, how))
                        break
                    lost = self._drive_lost(m)
                    if lost:
                        return fail("%s while finding the %s stop" % (lost, "+" if sgn > 0 else "-"))
                    if time.monotonic() - t_all > total_timeout:
                        return fail("no stop found going %s within %.0f s" % ("+" if sgn > 0 else "-", total_timeout))
                    sp = getattr(m, "spec", None)
                    if sp is not None and abs((m.position() or pos) - start_pos) > (sp.travel_abs or sp.travel) * 2.0:
                        return fail("travelled %s going %s without a stop - twice the %s specification (%s); stall detection is not working" % (
                            self._fmt(abs((m.position() or pos) - start_pos)).lstrip("+"), "+" if sgn > 0 else "-", sp.part, self._fmt(sp.travel_abs or sp.travel).lstrip("+")))
                    time.sleep(TICK_S)
                if abort.is_set():
                    return fail("aborted")
                self.progress = "Find Home: %s stop found at %s, backing off" % ("+" if sgn > 0 else "-", self._fmt(stops[sgn]))
                m.set_targets(position_rad=stops[sgn] - sgn * self._conv(1.5 if self._is_linear() else 1.7), velocity_radps=0.0)   # back off the stop 1.5 mm / 1.7 deg
                self._dwell(0.3, abort)
        finally:
            m.sweep_active = False
            restore()
            self.progress = ""
        v = v_fast
        sp = getattr(m, "spec", None)
        if sp is not None and (stops[1.0] - stops[-1.0]) > (sp.travel_abs or sp.travel) * 1.1:
            self.log("find_center: found travel %s is more than the %s specification (%s) - the unit has more stroke than its reported part number; set the travel override on the Limits page so the Limits ceiling and the move checks use the real stroke" % (
                self._fmt(stops[1.0] - stops[-1.0]).lstrip("+"), sp.part, self._fmt(sp.travel_abs or sp.travel).lstrip("+")))
        cal = self._cal(node)
        cal.serial = self._unit_id() or cal.serial
        self.progress = "Find Home: both stops found, ramping to the center %s at %s/s" % (self._fmt(0.5 * (stops[1.0] + stops[-1.0])), self._fmt(v_center).lstrip("+"))
        cal.stop_pos_rad, cal.stop_neg_rad = stops[1.0], stops[-1.0]
        cal.center_rad = 0.5 * (stops[1.0] + stops[-1.0])
        cal.gear_ratio = m.gear_ratio
        cal.motor_type = "linear" if self._is_linear() else "rotary"
        self.nodes[node] = cal
        save_nodes(self.nodes)
        # ramp to the center at the search speed, settle, dwell 2 s there
        pos = m.position() or cal.center_rad
        sgn = 1.0 if cal.center_rad >= pos else -1.0
        last = time.monotonic(); t0 = last; vc = 0.0
        while (sgn > 0 and pos < cal.center_rad) or (sgn < 0 and pos > cal.center_rad):
            if abort.is_set():
                return fail("aborted on the way to center")
            if time.monotonic() - t_all > total_timeout + 20.0:
                return fail("did not reach the center within the time allowed")
            now = time.monotonic(); dt = now - last; last = now
            remaining = abs(cal.center_rad - pos)
            vc = min(v_center, vc + 1.5 * accel * dt, max(math.sqrt(2 * accel * remaining), 0.05 * v_center))   # decelerate into the center
            pos += sgn * vc * dt
            pos = cal.center_rad if (sgn > 0 and pos > cal.center_rad) or (sgn < 0 and pos < cal.center_rad) else pos
            m.set_targets(position_rad=pos, velocity_radps=sgn * vc)
            self._kick(m); time.sleep(TICK_S)
        m.set_targets(position_rad=cal.center_rad, velocity_radps=0.0)
        min_travel = 0.25 * span if span > 0 else self._conv(10.0)
        if cal.travel_rad < min_travel:
            return fail("stops found only %s apart (%s / %s): the axis did not move - the search force (%.0f %s above ff) cannot lift the load, the stall threshold tripped on stiction, or the axis is jammed" % (
                self._fmt(cal.travel_rad).lstrip("+"), self._fmt(cal.stop_neg_rad), self._fmt(cal.stop_pos_rad), search_force, fu))
        self.progress = "Find Home: at the center, dwelling 2 s"
        self._dwell(2.0, abort)
        self.progress = ""
        here = m.position() or cal.center_rad
        # the center must actually be reached: an axis that cannot lift its load (gravity against the spring
        # clamp, an obstruction) ends up parked at a stop with a "found" center, and every later move is a lie
        ctol = self._conv(float(params.get("center_tolerance", 2.0 if self._is_linear() else 2.0)))
        if abs(here - cal.center_rad) > ctol:
            return fail("stops found (%s / %s) but the axis did not return to center: %s off after the dwell - cannot lift the load (gravity vs the spring clamp or current limit) or obstructed" % (
                self._fmt(cal.stop_neg_rad - cal.center_rad), self._fmt(cal.stop_pos_rad - cal.center_rad), self._fmt(here - cal.center_rad)))
        return True, "stops %s / %s from center, travel %s; at center (%s) and dwelt 2 s; %.1f s total" % (
            self._fmt(cal.stop_neg_rad - cal.center_rad), self._fmt(cal.stop_pos_rad - cal.center_rad), self._fmt(cal.travel_rad).lstrip("+"), self._fmt(here - cal.center_rad), time.monotonic() - t_all)
