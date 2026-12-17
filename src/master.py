"""Lightweight EtherCAT master for one or more Axon 6.2 actuators, on top of pysoem.

Design
  * All bus access goes through one AxonMaster object. A background thread runs the
    400 Hz process-data cycle; everything else (SDO, state changes) is done under the
    same lock so the two never interleave on the wire.
  * The GUI never touches pysoem. It calls set_mode()/set_target()/enable()/estop()
    and reads the latest telemetry dict.
  * A SimBackend provides the same surface without hardware, so the GUI can be
    exercised on a laptop before it meets a robot.

Safety rules enforced here, not in the GUI
  * command clamps (velocity, effort, kp, kd, position window)
  * deadman: the GUI must call kick() at least every DEADMAN_S or the drive is disabled
  * working-counter watchdog: WKC_MISS_LIMIT consecutive bad cycles -> disable
  * estop(): quick stop, then disable voltage, mode OFF, all targets zero
"""
import math
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional

from . import axon_defs as D
from .codec import PdoLayout, FxpScale, decode_pdo, encode_pdo, parse_pdo_mapping

try:
    import pysoem  # type: ignore
except Exception:  # pragma: no cover - hardware library optional
    pysoem = None

from . import __version__                     # one version: src/__init__.py
DEADMAN_S = 0.5
WKC_MISS_LIMIT = 40        # consecutive bad cycles before the link is declared lost: 100 ms at 400 Hz
ENABLE_STEP_TIMEOUT_S = 1.0


def _tail(d, n):
    """The last n items of a deque, as a list. Walking in from the END costs n steps; islice(d, start, end) walks from the FRONT and cost
    the whole two-minute ring (48000 steps per column, 77 columns) under the master's lock every recorder pass - the cycle thread, which
    needs the lock for every exchange, was held off ~100 ms per master per second, and a coupled pair skewed by whichever member's bus
    was stalled (0.8.100)."""
    from itertools import islice
    if n <= 0:
        return []
    out = list(islice(reversed(d), n))
    out.reverse()
    return out


@dataclass
class SlaveInfo:
    pos: int
    name: str
    man: int
    id: int
    rev: int
    is_axon: bool
    motor_type: str = ""      # "Rotary", "Linear", "Other" or "" when not an Axon
    hw_version: str = ""      # services 0x8002:07 hardware_version, e.g. "6.2.0"
    actuator_type: str = ""   # services 0x8002:02 actuator_type (ACTUATOR_NAME_STRING)
    fw_version: str = ""      # services 0x8002:05 firmware_version
    git_revision: str = ""    # services 0x8002:06 git_revision
    identity: dict = field(default_factory=dict)   # the other identity services, by name

    @property
    def node_type(self) -> str:
        return "Axon" if self.is_axon else "Other"


@dataclass
class Limits:
    max_velocity_radps: float = 1.0
    max_effort_nm: float = 5.0
    max_kp: float = 200.0
    max_kd: float = 5.0
    position_window_rad: float = 6.5     # from the position at enable time (one full turn; the sweep needs the whole range)
    max_motor_current_a: float = 3.0
    max_spring_nm: float = 8.0           # Kp x |position error| is clamped to this: protects a bench supply
    min_bus_voltage_v: float = 0.0       # a move fails when the bus sags below this (0 = not checked); catches supply droop and current-limit


@dataclass
class Targets:
    mode: int = D.MODES["OFF"]
    position_rad: float = 0.0
    velocity_radps: float = 0.0
    effort_nm: float = 0.0
    kp: float = 0.0
    kd: float = 0.0
    motor_current_a: float = 0.0
    motor_position_rad: float = 0.0
    motor_velocity_radps: float = 0.0


class Backend:
    simulated = False                          # True only on the unit tests' simulated bus
    """Minimal interface the master needs from the bus."""
    def open(self): ...
    def scan(self) -> List[SlaveInfo]: ...
    def prepare(self, pos: int): ...
    def sdo_read(self, pos, index, sub, size) -> bytes: ...
    def sdo_write(self, pos, index, sub, data: bytes): ...
    def od_names(self, pos) -> Dict: ...
    def pdo_mapping(self, pos, map_index) -> List[int]: ...
    def go_op(self, pos) -> bool: ...
    def exchange(self, pos, outputs: bytes) -> (bytes, bool): ...
    def close(self): ...


# ---------------------------------------------------------------------------
class PysoemBackend(Backend):
    sdo_errors: List[str] = []

    def __init__(self, ifname: str):
        if pysoem is None:
            raise RuntimeError("pysoem is not installed: pip install pysoem")
        self.ifname = ifname
        self.master = pysoem.Master()
        self._mapped = False
        self.sdo_errors = []
        self.op_detail = ""
        self.op_trace = []
        self.link_loss = 0

    @staticmethod
    def adapters() -> List[tuple]:
        if pysoem is None:
            return []
        def _s(v):
            return v.decode(errors="replace") if isinstance(v, (bytes, bytearray)) else str(v)
        return [(_s(a.name), _s(a.desc)) for a in pysoem.find_adapters()]

    @staticmethod
    def _s(v) -> str:
        return v.decode(errors="replace") if isinstance(v, (bytes, bytearray)) else ("" if v is None else str(v))

    def open(self):
        self.master.open(self.ifname)

    def scan(self) -> List[SlaveInfo]:
        self.master.config_init()
        out = []
        for i, s in enumerate(self.master.slaves):
            name = self._s(s.name)
            is_axon = (s.man == D.APPTRONIK_VENDOR_ID) or (D.AXON_SLAVE_NAME.lower() in name.lower())
            info = SlaveInfo(i, name, s.man, s.id, s.rev, is_axon)
            if is_axon:
                info.actuator_type = self.read_string(i, D.IDX_SERVICES, D.SUB_SERVICE_ACTUATOR_TYPE)
                info.hw_version = self.read_string(i, D.IDX_SERVICES, D.SUB_SERVICE_HARDWARE_VERSION)
                info.fw_version = self.read_string(i, D.IDX_SERVICES, D.SUB_SERVICE_FIRMWARE_VERSION)
                info.git_revision = self.read_string(i, D.IDX_SERVICES, D.SUB_SERVICE_GIT_REVISION)
                # every identity string the firmware offers, by name: what it believes it is, and what the
                # hardware carries (part/serial, unique id). A mismatch between them is worth seeing.
                ident = {}
                try:
                    for obj in self.master.slaves[i].od:
                        if obj.index == D.IDX_SERVICES:
                            for ent in obj.entries:
                                nm = self._s(ent.name).lstrip("*") if ent.name else ""
                                if nm in ("name", "part_and_serial_number", "actuator_serial_number", "unique_id", "firmware_project", "semantic_firmware_version", "processor_name", "bootloader_version"):
                                    sub = obj.entries.index(ent) + 1
                                    try:
                                        ident[nm] = self.read_string(i, D.IDX_SERVICES, sub)
                                    except Exception as e:
                                        ident[nm] = "(read failed: %s)" % e
                            break
                except Exception as e:
                    ident["_"] = "(identity list failed: %s)" % e
                info.identity = ident
                info.motor_type = self.motor_type(i, info.actuator_type)
            out.append(info)
        return out

    def read_string(self, pos, index, sub, size=64) -> str:
        """Read a VISIBLE_STRING service (the firmware declares them 512 bits = 64 bytes).
        Tries the declared size, then lets SOEM size the transfer; failures are kept in sdo_errors."""
        last = None
        for attempt in range(3):                      # the first mailbox exchange right after the scan fails now and then on 1.7 firmware
            for sz in (size, 0):
                try:
                    raw = self.master.slaves[pos].sdo_read(index, sub, sz)
                    return bytes(raw).split(b"\0", 1)[0].decode(errors="replace").strip()
                except Exception as e:
                    last = e
            time.sleep(0.05 * (attempt + 1))
        self.sdo_errors.append("0x%04X:%02X %s (after 3 attempts)" % (index, sub, last))
        return ""

    @staticmethod
    def type_from_names(names) -> str:
        """Rotary or linear from the generated field names. Only the actuator-side fields decide
        (actuator__*, cmd__actuator__*, gain__actuator_*): a linear actuator also publishes
        rotary-named js__joint__* fields for the joint it drives, and motor__* fields are angular on both."""
        act = [n for n in names if n.startswith(("actuator__", "cmd__actuator__", "gain__actuator", "aps__"))]
        toks = set()
        for n in (act if act else names):
            toks.update(n.split("__"))
        LIN = {"m", "mps", "n", "npm", "nspm", "fxp_m", "fxp_mps", "fxp_n", "fxp_npm", "fxp_nspm", "m_fxp", "mps_fxp", "n_fxp"}
        ROT = {"rad", "radps", "nm", "nmprad", "nmsprad", "fxp_rad", "fxp_radps", "fxp_nm", "fxp_nmprad", "fxp_nmsprad"}
        lin, rot = len(toks & LIN), len(toks & ROT)
        if lin > rot:
            return "Linear"
        if rot > lin:
            return "Rotary"
        return "Other"

    def motor_type(self, pos, actuator_type="") -> str:
        """Rotary or linear, from the TxPDO field names (joint-side names carry the unit); the
        actuator_type string is only a fallback."""
        try:
            for obj in self.master.slaves[pos].od:
                if obj.index == D.IDX_MISO:
                    joint = [self._s(e.name).lstrip("*") for e in obj.entries if e.name and "motor__" not in self._s(e.name) and not self._s(e.name).lstrip("*").startswith("js__")]
                    t = self.type_from_names(joint)
                    if t != "Other":
                        return t
        except Exception:
            pass
        t = (actuator_type or "").lower()
        if "rot" in t or t.startswith(("rb", "rd")):
            return "Rotary"
        if "lin" in t or t.startswith(("lb", "la", "ld", "pb")):
            return "Linear"
        return "Other"

    def prepare(self, pos: int):
        if not self._mapped:
            self.master.config_map()
            self._mapped = True

    def sdo_read(self, pos, index, sub, size) -> bytes:
        return self.master.slaves[pos].sdo_read(index, sub, size)

    def sdo_write(self, pos, index, sub, data: bytes):
        self.master.slaves[pos].sdo_write(index, sub, data)

    def od_names(self, pos) -> Dict:
        """(index, subindex) -> (name, coe_datatype) for the four generated object lists.
        Each object is read separately with retries, because the SDO-info reads of the big
        lists (0x8001 has hundreds of entries) fail intermittently on a busy slave.
        pysoem hands back names as bytes; Apptronik's SOES prefixes '*' to entries that carry
        metadata (esc_coe.cpp:778) - both are stripped here."""
        names = {}
        wanted = set((D.IDX_MISO, D.IDX_MOSI, D.IDX_PARAMS, D.IDX_SERVICES))
        # whatever objects the PDO mappings point at (a flavour may put control fields in another object)
        for map_index in (D.IDX_TXPDO_MAP, D.IDX_RXPDO_MAP):
            try:
                for ent in self.pdo_mapping(pos, map_index):
                    wanted.add((ent >> 16) & 0xFFFF)
            except Exception as e:
                self.sdo_errors.append("PDO mapping 0x%04X read failed: %s" % (map_index, e))
        wanted.discard(0)
        objs = None
        for attempt in range(3):
            try:
                objs = [o for o in self.master.slaves[pos].od if o.index in wanted]
                break
            except Exception as e:
                self.sdo_errors.append("OD list read attempt %d: %s" % (attempt + 1, e))
                time.sleep(0.05)
        if not objs:
            return names
        for obj in objs:
            got = 0
            for attempt in range(3):
                try:
                    for sub, ent in enumerate(obj.entries):
                        if sub == 0:
                            continue
                        names[(obj.index, sub)] = (self._s(ent.name).lstrip("*"), int(ent.data_type))
                        got += 1
                    break
                except Exception as e:
                    self.sdo_errors.append("OD 0x%04X entries attempt %d: %s (got %d)" % (obj.index, attempt + 1, e, got))
                    time.sleep(0.05)
            self.sdo_errors.append("OD 0x%04X: %d entries" % (obj.index, got))
        return names

    def pdo_mapping(self, pos, map_index) -> List[int]:
        n = struct.unpack("<B", self.sdo_read(pos, map_index, 0, 1))[0]
        return [struct.unpack("<I", self.sdo_read(pos, map_index, i, 4))[0] for i in range(1, n + 1)]

    def _state_str(self, pos):
        s = self.master.slaves[pos]
        try:
            self.master.read_state()
        except Exception:
            pass
        st, code = s.state, s.al_status
        names = {1: "INIT", 2: "PREOP", 3: "BOOT", 4: "SAFEOP", 8: "OP"}
        txt = names.get(st & 0x0F, "0x%02X" % st) + ("+ERROR" if st & 0x10 else "")
        try:
            desc = pysoem.al_status_code_to_string(code) if code else ""
        except Exception:
            desc = ""
        return "%s al_status=0x%04X %s" % (txt, code, desc)

    REG_TIMEOUT_US = 20000   # SOEM's default 2 ms is tight on a laptop NIC with interrupt moderation

    def _request_state(self, s, state, tries=25):
        """Write AL control and read it back until the slave shows the request. Single datagrams
        are lost on a marginal link, so one write is not enough; count what it took."""
        want = state & 0x0F
        lost = 0
        for i in range(tries):
            try:
                s._fpwr(0x0120, want.to_bytes(2, "little"), self.REG_TIMEOUT_US)
            except Exception:
                lost += 1
            try:
                if (int.from_bytes(s._fprd(0x0120, 2, self.REG_TIMEOUT_US), "little") & 0x0F) == want:
                    return i + 1, lost
            except Exception:
                lost += 1
            time.sleep(0.002)
        return 0, lost

    def go_op(self, pos) -> bool:
        """PREOP -> SAFEOP -> OP, verifying every AL-control write by read-back. self.op_detail
        carries what happened; self.link_loss the number of lost register datagrams."""
        m, s = self.master, self.master.slaves[pos]
        self.op_detail = ""
        self.link_loss = 0
        try:
            self.op_detail = "mapped sizes: %d in / %d out bytes" % (len(s.input), len(s.output))
        except Exception:
            pass
        # SAFEOP (config_map normally leaves the slave there already)
        n, lost = self._request_state(s, pysoem.SAFEOP_STATE)
        self.link_loss += lost
        m.state = pysoem.SAFEOP_STATE
        if m.state_check(pysoem.SAFEOP_STATE, 200000) != pysoem.SAFEOP_STATE:
            self.op_detail += "; SAFEOP refused: " + self._state_str(pos)
            return False
        # OP: process data must be flowing, then request and verify
        m.state = pysoem.OP_STATE
        s.output = bytes(len(s.output))
        m.send_processdata()
        m.receive_processdata(2000)
        n, lost = self._request_state(s, pysoem.OP_STATE)
        self.link_loss += lost
        if n == 0:
            self.op_detail += "; OP request never landed (%d datagrams lost)" % lost
            self.op_trace = [self._esc_regs(s)]
            return False
        self.op_detail += "; OP requested (took %d write%s, %d lost)" % (n, "" if n == 1 else "s", lost)
        trace, last, t0 = [], None, time.monotonic()
        for _ in range(100):
            m.send_processdata()
            m.receive_processdata(2000)
            if m.state_check(pysoem.OP_STATE, 20000) == pysoem.OP_STATE:
                self.op_detail += "; OP reached"
                self.op_trace = []
                return True
            snap = self._esc_regs(s)
            if snap != last:
                trace.append("%5.0f ms %s" % ((time.monotonic() - t0) * 1e3, snap))
                last = snap
        self.op_detail += "; OP refused: " + self._state_str(pos)
        self.op_trace = trace
        return False

    @classmethod
    def _esc_regs(cls, s):
        """Read the ESC registers that explain a refused state change."""
        def rd(addr, n):
            try:
                return int.from_bytes(s._fprd(addr, n, cls.REG_TIMEOUT_US), "little")
            except Exception:
                return -1
        return "ALctl=0x%04X ALstat=0x%04X ALcode=0x%04X ALevent=0x%04X DLstat=0x%04X SM2[act=0x%02X pdi=0x%02X len=%d] SM3[act=0x%02X len=%d] WDstat=0x%04X" % (
            rd(0x0120, 2), rd(0x0130, 2), rd(0x0134, 2), rd(0x0220, 2), rd(0x0110, 2),
            rd(0x0816, 1), rd(0x0817, 1), rd(0x0812, 2), rd(0x081E, 1), rd(0x081A, 2), rd(0x0440, 2))

    def exchange(self, pos, outputs: bytes):
        s = self.master.slaves[pos]
        s.output = outputs
        self.master.send_processdata()
        wkc = self.master.receive_processdata(2000)
        return bytes(s.input), wkc >= self.master.expected_wkc

    def close(self):
        try:
            self.master.state = pysoem.INIT_STATE
            self.master.write_state()
        finally:
            self.master.close()


# ---------------------------------------------------------------------------
# A2_RCM_Shaker has no simulated bus: the simulator that A2 RCM Shaker carries here lives in simulation/test_sim_backend.py and is
# given to this hook by the unit tests only (simulation/conftest.py). In the application the hook stays None.
SIM_BACKEND = None


def sim_backend(**kw):
    if SIM_BACKEND is None:
        raise RuntimeError("this build has no simulated bus (the simulator is test-only code in simulation/)")
    return SIM_BACKEND(**kw)


# ---------------------------------------------------------------------------
class AxonMaster:
    def __init__(self, backend: Backend, log: Optional[Callable[[str], None]] = None):
        self.b = backend
        self.log = log or (lambda m: None)
        self.lock = threading.RLock()
        self.slaves: List[SlaveInfo] = []
        self.pos: Optional[int] = None
        self.layout_in = PdoLayout()
        self.layout_out = PdoLayout()
        self.scales: Dict[str, FxpScale] = {}
        self.od: Dict = {}
        self.services_by_name: Dict[str, int] = {}
        self.params_by_name: Dict[str, int] = {}
        self.telemetry: Dict[str, float] = {}
        self.services_subs: Dict[str, List[int]] = {}
        self.last_wire: Dict[str, float] = {}
        # stall / end-stop detection (used by Spin): current flowing, velocity commanded, no motion
        self.stall_current_a = 1.0
        self.stall_hold_s = 0.25
        self.stall_pos_tol_rad = 0.004
        self.stall_lead_frac = 0.75      # "pushing" when the command leads the joint by this much of the spring-clamp reach
        self._stall_since = None
        self._stall_pos_ref = None
        self.stalled = False
        self.sweep_active = False
        self.limit_pos = None      # +direction end stop position found by sweeping
        self.limit_neg = None      # -direction end stop position found by sweeping
        self.HIST_S = 120.0                                   # seconds of full-rate history kept
        self.hist_n = int(self.HIST_S / D.CYCLE_PERIOD_S)
        self.hist_t = deque(maxlen=self.hist_n)               # monotonic time of each sample
        self.hist_count = 0                                   # samples recorded since the start (the ring forgets, this does not)
        # repeated-frame watch: the slave's packet_counter should step every cycle; a repeat means our
        # frame did not reach the slave before it refreshed its data (frames arriving in bunches, a
        # USB adapter trait) and the slave counts the same event in ecat_miss_count
        self._pc_last = None
        self._dup_win = 0; self._frames_win = 0
        self.dup_frame_rate = 0.0                              # fraction of repeated frames, last 10 s window
        self._dup_warned_t = 0.0
        self.hist: Dict[str, deque] = {}                      # field -> values, same length as hist_t
        self.gear_ratio = 80.0          # rotary: motor rad per output rad; linear: motor rad per output metre
        self.motor_type = "rotary"      # "rotary" | "linear" - set at select from the field names
        self.multi_bus = False          # set by the GUI when this master is one of several (one per NIC)
        self.bus_name = ""              # the NIC (or simulator flavour) this master runs on
        self.spec = None                # ActuatorSpec for the connected part (motion.spec_for)
        self.modes, self.mode_names, self.mode_desc = D.MODES, D.MODE_NAMES, D.MODE_DESC   # per firmware generation, set at select
        self.joint_frame = False        # rotary 1.7 builds: commands go to cmd__joint__*, position from js__joint__position
        self.hold_gains = None          # (kp, kd) to close the loop at enable; set by the GUI from the motor's mode-5 starting gains
        self.ctrl_profile = "cia402_pdo"   # "cia402_pdo" (3.0) | "sdo_mode" (1.7)
        self.sdo_mode_rb = None            # last read-back of the mode service (sdo_mode profile)
        self.sdo_mode_want = 0             # mode last written to the service
        self.pos_offset = None
        self.slow_values: Dict[str, float] = {}
        self.alias_out: Dict[str, str] = {}
        self.alias_in: Dict[str, str] = {}
        self.status_word = 0
        self.targets = Targets()
        self.limits = Limits()
        self.enable_requested = False
        self.fault_reset_pending = False
        self.cw = D.CW_DISABLE_VOLTAGE
        self.enable_phase = ""
        self.enable_phase_t = 0.0
        self.enable_position = None
        self.mode_after_enable = D.MODES["OFF"]
        self.running = False
        self._thread: Optional[threading.Thread] = None
        self._last_kick = time.monotonic()
        self.wkc_misses = 0
        self.link_lost_at = None
        self.stop_reason = ""
        self.cycles = 0
        self.cycle_jitter_us = 0.0
        self.last_error = ""

    # ---- lifecycle --------------------------------------------------------
    def open_and_scan(self) -> List[SlaveInfo]:
        with self.lock:
            self.b.open()
            self.slaves = self.b.scan()
        self.log("scan: %d slave(s)" % len(self.slaves))
        for err in getattr(self.b, "sdo_errors", []):
            self.log("  identity SDO read failed: %s" % err)
        if hasattr(self.b, "sdo_errors"):
            self.b.sdo_errors = []
        for s in self.slaves:
            self.log("  node %d: %s %s hw=%s type=%s man=0x%08X id=0x%08X rev=0x%08X name=%s" % (s.pos + 1, s.node_type, s.motor_type, s.hw_version or "-", s.actuator_type or "-", s.man, s.id, s.rev, s.name))
            if s.is_axon:
                self.log("  node %d: firmware_version=%s git_revision=%s" % (s.pos + 1, s.fw_version or "-", s.git_revision or "-"))
                for k in ("name", "part_and_serial_number", "actuator_serial_number", "unique_id", "firmware_project", "semantic_firmware_version", "processor_name", "bootloader_version"):
                    if k in getattr(s, "identity", {}):
                        self.log("  node %d: %s = %s" % (s.pos + 1, k, s.identity[k]))
            if s.man == 0 and s.id == 0:
                self.log("  [%d] identity is all zeros: the SII is served by the MCU (EEPROM emulation). "
                         "If the F28375D is halted in the debugger, resume it and rescan." % s.pos)
        return self.slaves

    def select(self, pos: int):
        """Read the object dictionary, PDO layout and fixed-point scales of one Axon."""
        with self.lock:
            self.pos = pos
            self.b.prepare(pos)
            self.od = self.b.od_names(pos)
            joint_names = [n for (i, s), (n, _) in self.od.items() if i in (D.IDX_MISO, D.IDX_MOSI) and "motor__" not in n and not n.startswith("js__")]
            t = PysoemBackend.type_from_names(joint_names)
            if t == "Other" and self.slaves and 0 <= pos < len(self.slaves):
                t = self.slaves[pos].motor_type or "Rotary"
            self.motor_type = "linear" if t == "Linear" else "rotary"
            self.stall_pos_tol_rad = 0.0005 if self.motor_type == "linear" else 0.004     # 0.5 mm vs 0.23 deg
            self.log("actuator type: %s (from the published field names)" % self.motor_type)
            from .motion import spec_for
            at = self.slaves[pos].actuator_type if (self.slaves and 0 <= pos < len(self.slaves)) else ""
            self.spec = spec_for(at, self.motor_type)
            fwv = self.slaves[pos].fw_version if (self.slaves and 0 <= pos < len(self.slaves)) else ""
            self.modes, self.mode_names, self.mode_desc = D.mode_tables(fwv)      # the mode numbering of this firmware generation
            self.log("control modes: %s table (firmware_version %s)" % ("1.x/2.x" if self.modes is D.MODES_1P7 else "3.x", fwv or "unknown"))
            # the type's own limit ceilings from the moment the part is known: a linear motor must
            # never run on the rotary-scale defaults of Limits() (Kp clamped to 200 N/m cannot move it)
            try:
                from .motion import ActuatorModel
                am = ActuatorModel.from_spec(self.spec)
                self.limits = Limits(max_velocity_radps=am.max_velocity_radps, max_effort_nm=am.max_effort_nm, max_kp=am.max_kp, max_kd=am.max_kd,
                                     position_window_rad=am.position_window_rad, max_motor_current_a=am.max_current_a, max_spring_nm=am.max_spring_nm)
            except Exception as e:
                self.log("limits: could not derive the %s defaults from the specification: %s" % (self.motor_type, e))
            self.log("specification: %s (%s) - %s, ratio %g, Kt %.3f N m/A, no-load %g %s, peak %g %s, peak current %g A, %s %s" % (
                self.spec.part, at or "by type", self.spec.drivetrain, self.spec.ratio, self.spec.kt_nm_per_a, self.spec.no_load_speed,
                "rad/s" if self.spec.kind == "rotary" else "m/s", self.spec.peak_effort, "N m" if self.spec.kind == "rotary" else "N", self.spec.peak_current_a,
                ("range %.0f deg" % math.degrees(self.spec.travel)) if self.spec.kind == "rotary" else ("stroke %.1f mm" % (self.spec.travel * 1000)), ""))
            self.services_by_name = {n: s for (i, s), (n, _) in self.od.items() if i == D.IDX_SERVICES}
            self.services_subs = {}
            for (i, s), (n, _) in self.od.items():
                if i == D.IDX_SERVICES:
                    self.services_subs.setdefault(n, []).append(s)
            for n in self.services_subs:
                self.services_subs[n].sort()
            self.params_by_name = {n: s for (i, s), (n, _) in self.od.items() if i == D.IDX_PARAMS}
            self.log("object dictionary: %d MISO, %d MOSI, %d params, %d services" % tuple(
                sum(1 for (i, _) in self.od if i == k) for k in (D.IDX_MISO, D.IDX_MOSI, D.IDX_PARAMS, D.IDX_SERVICES)))
            for err in getattr(self.b, "sdo_errors", []):
                self.log("  " + err)
            if hasattr(self.b, "sdo_errors"):
                self.b.sdo_errors = []
            tx = self.b.pdo_mapping(pos, D.IDX_TXPDO_MAP)
            rx = self.b.pdo_mapping(pos, D.IDX_RXPDO_MAP)
            if tx and rx and self.od:
                self.layout_in = PdoLayout.from_entries(parse_pdo_mapping(tx, self.od))
                self.layout_out = PdoLayout.from_entries(parse_pdo_mapping(rx, self.od))
                self.log("PDO layout read from the slave: %d in / %d out bytes" % (self.layout_in.size, self.layout_out.size))
            elif getattr(self.b, "simulated", False):
                self.layout_in, self.layout_out = self.b.layout_in, self.b.layout_out
                self.log("PDO layout: simulator (%s)" % ("linear" if self.b.linear else "rotary"))
            else:
                self.layout_in = PdoLayout.from_entries(D.MISO_LAYOUT_DEBUG)
                self.layout_out = PdoLayout.from_entries(D.MOSI_LAYOUT_DEBUG)
                self.log("PDO layout: using built-in debug table")
            self._dump_od()
            self._resolve_names()
            self._read_scales()
            try:
                r = self.read_param("Actuator__Speed_ratio")
                if r and r > 0:
                    self.gear_ratio = float(r)
                self.log("gear ratio (Actuator__Speed_ratio): %.1f" % self.gear_ratio)
            except Exception as e:
                self.log("gear ratio: using default %.0f (%s)" % (self.gear_ratio, e))
            # control profile: 3.0 carries control_word/control_mode in the RxPDO (CiA 402 over PDO);
            # 1.7 has neither and is driven by writing the 'mode' service over SDO (a non-OFF mode
            # starts the motor, OFF stops it, 'clear_faults' resets), reporting 'fsm_state' in the TxPDO.
            if "control_word" in self.alias_out and "control_mode" in self.alias_out:
                self.ctrl_profile = "cia402_pdo"
            elif "mode" in self.services_by_name:
                self.ctrl_profile = "sdo_mode"
                self.log("control profile: SDO mode (no control word in the PDO; 'mode' service 0x%02X, 'clear_faults' 0x%02X, status from fsm_state)" % (
                    self.services_by_name["mode"], self.services_by_name.get("clear_faults", 0)))
                try:
                    self.log("  mode service reads %s, fsm_state %s" % (self.read_service("mode"), "in TxPDO" if any(f.name == "fsm_state" for f in self.layout_in.fields) else "absent"))
                except Exception as e:
                    self.log("  mode service read failed: %s" % e)
            else:
                raise RuntimeError("could not find control_word / control_mode in the MOSI layout, nor a 'mode' service.\n\nMOSI fields (%d): %s\n\nservices read: %d, params read: %d" % (
                    len(self.layout_out.fields), ", ".join(f.name for f in self.layout_out.fields), len(self.services_by_name), len(self.params_by_name)))
            if not self.scales:
                self.log("WARNING: no fixed-point scales read; fixed-point fields will not be usable")
            unusable = [f.name for f in self.layout_out.fields if f.fxp_group and f.fxp_group not in self.scales]
            if unusable:
                self.log("WARNING: command fields without a usable scale are sent as ZERO: %s" % ", ".join(unusable))

    # canonical name -> substrings that identify the field in this firmware's PDO (rotary names are
    # the canon; the linear firmware publishes the same quantities with m / mps / n / npm / nspm)
    CANON_OUT_LINEAR = {
        "control_word": ["control_word", "controlword", "control__word", "ctrl_word"], "control_mode": ["control_mode", "controlmode", "control__mode", "ctrl_mode"],
        "cmd__actuator__position__rad": ["cmd__actuator__position"], "cmd__actuator__velocity__fxp_radps": ["cmd__actuator__velocity"],
        "cmd__actuator__effort__fxp_nm": ["cmd__actuator__effort"],
        "gain__actuator_impedance_kp__fxp_nmprad": ["impedance_kp", "__kp"], "gain__actuator_impedance_kd__fxp_nmsprad": ["impedance_kd", "__kd"],
        "cmd__motor__effort__a__fxp": ["cmd__motor__effort"], "cmd__motor__position__rad__fxp": ["cmd__motor__position"], "cmd__motor__velocity__radps__fxp": ["cmd__motor__velocity"],
    }
    CANON_OUT = {
        "control_word": ["control_word", "controlword", "control__word", "ctrl_word", "cmd__word"], "control_mode": ["control_mode", "controlmode", "control__mode", "ctrl_mode", "cmd__mode", "__mode"],
        "cmd__actuator__position__rad": ["cmd__actuator__position"],
        "cmd__actuator__velocity__fxp_radps": ["cmd__actuator__velocity"],
        "cmd__actuator__effort__fxp_nm": ["cmd__actuator__effort"],
        "gain__actuator_impedance_kp__fxp_nmprad": ["impedance_kp", "actuator_kp", "__kp"],
        "gain__actuator_impedance_kd__fxp_nmsprad": ["impedance_kd", "actuator_kd", "__kd"],
        "cmd__motor__effort__a__fxp": ["cmd__motor__effort"],
        "cmd__motor__position__rad__fxp": ["cmd__motor__position"],
        "cmd__motor__velocity__radps__fxp": ["cmd__motor__velocity"],
    }
    CANON_IN = {
        "actuator__position__fxp_rad": ["actuator__position"], "actuator__velocity__fxp_radps": ["actuator__velocity"],
        "actuator__effort__fxp_nm": ["actuator__effort__"], "aps__position__fxp_rad": ["aps__position"],
        "motor__effort__a__fxp": ["motor__effort__a", "motor__current"], "motor__position__rad__fxp": ["motor__position__rad__fxp", "motor__position"],
        "motor__velocity__radps__fxp": ["motor__velocity"], "diag__status_0__x": ["status_0"], "diag__faults_0__x": ["faults_0"],
        "slow_comms__mux": ["slow_comms"], "packet_counter": ["packet_counter"], "motor__voltage__fxp_v": ["motor__voltage"],
    }

    @staticmethod
    def _match(canon_map, names):
        out = {}
        for canon, keys in canon_map.items():
            if canon in names:
                out[canon] = canon
                continue
            for k in keys:
                hits = [n for n in names if k in n]
                if hits:
                    out[canon] = sorted(hits, key=len)[0]
                    break
        return out

    @property
    def pos_unit(self):
        return "m" if self.motor_type == "linear" else "rad"

    @property
    def effort_unit(self):
        return "N" if self.motor_type == "linear" else "N m"

    def _resolve_names(self):
        """Map the names A2 RCM Shaker uses to the names this firmware publishes, by substring."""
        for f in self.layout_in.fields + self.layout_out.fields:
            if len(f.name) >= self.NAME_MAX - 1:
                self.log("note: field name '%s' is at SOEM's 40-char limit and may be truncated" % f.name)
        self.alias_out = self._match(self.CANON_OUT_LINEAR if self.motor_type == "linear" else self.CANON_OUT, [f.name for f in self.layout_out.fields])
        self.alias_in = self._match(self.CANON_IN, [f.name for f in self.layout_in.fields])
        # Release 1.7.x ROTARY builds: ACTUATOR_IMPEDANCE (5) runs the joint impedance controller (axon.cpp:
        # JointImpControl.servo() under #else of ACTUATOR_TYPE_LINEAR), which reads cmd__joint__position /
        # velocity / torque and gain__joint_impedance_* and compares against output_joint_position. The
        # cmd__actuator__* fields are ignored in that mode, so A2 RCM Shaker's commands go to the joint fields
        # and the position it closes on is js__joint__position. (Linear 1.7 builds run ActImpControl on the
        # actuator fields; 3.x builds have no joint fields.)
        out_names = [f.name for f in self.layout_out.fields]; in_names = [f.name for f in self.layout_in.fields]
        self.joint_frame = False
        if self.motor_type != "linear" and any(n.startswith("cmd__joint__position") for n in out_names) and any("joint_impedance_kp" in n for n in out_names):
            jp = next(n for n in out_names if n.startswith("cmd__joint__position"))
            jv = next((n for n in out_names if n.startswith("cmd__joint__velocity")), None)
            je = next((n for n in out_names if n.startswith("cmd__joint__effort")), None)
            self.alias_out["cmd__actuator__position__rad"] = jp
            if jv: self.alias_out["cmd__actuator__velocity__fxp_radps"] = jv
            if je: self.alias_out["cmd__actuator__effort__fxp_nm"] = je
            jsp = next((n for n in in_names if n.startswith("js__joint__position") and n.endswith("fxp")), None)
            jsv = next((n for n in in_names if n.startswith("js__joint__velocity") and n.endswith("fxp")), None)
            if jsp: self.alias_in["actuator__position__fxp_rad"] = jsp
            if jsv: self.alias_in["actuator__velocity__fxp_radps"] = jsv
            self.joint_frame = True
            self.log("rotary 1.7 build: ACTUATOR_IMPEDANCE is the joint impedance controller here - commands go to cmd__joint__*, position from js__joint__position")
        for canon, real in sorted(self.alias_out.items()):
            if canon != real:
                self.log("out %-44s -> %s" % (canon, real))
        for canon, real in sorted(self.alias_in.items()):
            if canon != real:
                self.log("in  %-44s -> %s" % (canon, real))
        for canon in self.CANON_OUT:
            if canon not in self.alias_out:
                self.log("out %-44s -> (not in this firmware)" % canon)

    def _dump_od(self):
        """Write every PDO field and every fixed_point service name to a file next to the launcher."""
        import os
        path = os.path.join(os.getcwd(), "axondrive_od_dump.txt")
        try:
            with open(path, "w") as fh:
                fh.write("MISO (TxPDO) fields, wire order\n")
                for f in self.layout_in.fields:
                    fh.write("  0x%02X %-48s %2d %s\n" % (f.offset, f.name, f.bits, f.kind))
                fh.write("MOSI (RxPDO) fields, wire order\n")
                for f in self.layout_out.fields:
                    fh.write("  0x%02X %-48s %2d %s\n" % (f.offset, f.name, f.bits, f.kind))
                fh.write("services (0x8002)\n")
                for n, s in sorted(self.services_by_name.items(), key=lambda kv: kv[1]):
                    fh.write("  %02X %s\n" % (s, n))
                fh.write("params (0x8001): %d entries (name = current value)\n" % len(self.params_by_name))
                for n, s in sorted(self.params_by_name.items(), key=lambda kv: kv[1]):
                    try:
                        raw = self.b.sdo_read(self.pos, D.IDX_PARAMS, s, 4)
                        dt = self.od.get((D.IDX_PARAMS, s), ("", 8))[1]
                        val = struct.unpack("<f", bytes(raw[:4]))[0] if int(dt) == 8 else int.from_bytes(bytes(raw[:4]), "little")
                        fh.write("  %02X %-48s = %s\n" % (s, n, ("%g" % val) if isinstance(val, float) else str(val)))
                    except Exception as e:
                        fh.write("  %02X %-48s = (read failed: %s)\n" % (s, n, e))
                # a few services worth knowing the value of on an unfamiliar interface generation
                for n in ("mode", "actuator_type", "firmware_version", "semantic_firmware_version", "name", "Motor_drive__Sys_id_mode"):
                    if n in self.services_by_name:
                        try:
                            fh.write("service %-40s = %s\n" % (n, self.read_service(n) if n in ("mode", "Motor_drive__Sys_id_mode") else self.b.sdo_read(self.pos, D.IDX_SERVICES, self.services_by_name[n], 64).split(b"\0", 1)[0].decode(errors="replace")))
                        except Exception as e:
                            fh.write("service %-40s = (read failed: %s)\n" % (n, e))
            self.log("object dictionary written to %s" % path)
        except Exception as e:
            self.log("OD dump failed: %s" % e)

    NAME_MAX = 40   # SOEM truncates OD names at EC_MAXNAME; the '*' marker costs one more

    def _find_service_sub(self, expected, which):
        """Subindex of a fixed_point service, tolerating SOEM's 40-character truncation.
        Several full names can collapse onto one truncated name (kp/kd pairs, shift/step pairs);
        the generated list is alphabetical, so the expected full names that share a truncated name
        are sorted and matched to the subindexes in order."""
        subs = self.services_subs.get(expected)
        if subs:
            return subs[0]
        for n, subs in self.services_subs.items():
            if len(n) >= self.NAME_MAX - 1 and expected.startswith(n):
                siblings = sorted(e for e in self._expected_service_names() if e.startswith(n))
                if expected in siblings and len(siblings) <= len(subs):
                    return subs[siblings.index(expected)]
                if len(subs) >= 2:
                    return subs[0] if which == "shift" else subs[1]
                return subs[0]
        return None

    def _expected_service_names(self):
        """Every fixed_point__<group>__shift/step name the current layouts imply."""
        groups = set(self.layout_in.fxp_groups()) | set(self.layout_out.fxp_groups())
        return ["fixed_point__%s__%s" % (g, w) for g in groups for w in ("shift", "step")]

    def _scale_service(self, group, which, truncated=False):
        """Return (service name, subindex) for a fixed-point group, or None."""
        groups = [group]
        if truncated:
            full = [n[len("fixed_point__"):-len("__shift")] for n in self.services_subs if n.startswith("fixed_point__") and n.endswith("__shift")]
            longer = [g for g in full if g.startswith(group) and g != group]
            if len(longer) == 1:
                groups.insert(0, longer[0])
        for g in groups:
            expected = "fixed_point__%s__%s" % (g, which)
            sub = self._find_service_sub(expected, which)
            if sub is not None:
                return expected, sub
        return None

    def _read_scales(self):
        groups = sorted(set(self.layout_in.fxp_groups()) | set(self.layout_out.fxp_groups()) | {"fxp_v", "fxp_c"})
        if getattr(self.b, "simulated", False):
            self.scales = dict(self.b.scales)
            return
        truncated = {f.fxp_group for f in self.layout_in.fields + self.layout_out.fields
                     if f.fxp_group and len(f.name) >= self.NAME_MAX - 1}
        for g in groups:
            sh, st = self._scale_service(g, "shift", g in truncated), self._scale_service(g, "step", g in truncated)
            if not sh or not st:
                self.log("scale %-40s: no fixed_point service found" % g)
                continue
            try:
                shift = struct.unpack("<f", self.b.sdo_read(self.pos, D.IDX_SERVICES, sh[1], 4))[0]
                step = struct.unpack("<f", self.b.sdo_read(self.pos, D.IDX_SERVICES, st[1], 4))[0]
                bad = not (step == step and shift == shift) or step <= 0.0 or shift == step
                # a truncated name shared by more than one shift/step pair is ambiguous even when the first
                # pair reads fine (kp took kd's pair on the bench): always resolve through the candidates
                trunc0 = next((n for n, subs in self.services_subs.items() if len(n) >= self.NAME_MAX - 1 and ("fixed_point__%s__shift" % g).startswith(n) and len(subs) > 2), None)
                if bad or trunc0:
                    # the names collapsed under SOEM's 40-char limit: read every subindex that shares the
                    # truncated name and take the first consecutive pair that looks like (shift, step)
                    trunc = next((n for n, subs in self.services_subs.items() if len(n) >= self.NAME_MAX - 1 and ("fixed_point__%s__shift" % g).startswith(n)), None)
                    subs = self.services_subs.get(trunc, []) if trunc else []
                    vals = []
                    for s_ in subs:
                        try:
                            vals.append((s_, struct.unpack("<f", self.b.sdo_read(self.pos, D.IDX_SERVICES, s_, 4))[0]))
                        except Exception:
                            vals.append((s_, float("nan")))
                    if vals:
                        self.log("scale %-40s candidates under '%s': %s" % (g, trunc, ", ".join("%02X=%g" % (s_, v) for s_, v in vals)))
                    # usable (shift, step) pairs under this name, in subindex order; the groups that
                    # share the name are alphabetical, so the n-th group among ours takes the n-th pair
                    pairs = [(s1, v1, s2, v2) for (s1, v1), (s2, v2) in zip(vals, vals[1:])
                             if s2 == s1 + 1 and s1 % 2 == subs[0] % 2 and v1 == v1 and v2 == v2 and v2 > 0 and v1 != v2]
                    ours = sorted(gg for gg in groups if trunc and ("fixed_point__%s__shift" % gg).startswith(trunc))
                    k = ours.index(g) if g in ours else 0
                    chosen = pairs[k] if k < len(pairs) else (pairs[0] if pairs else None)
                    if chosen is None:
                        self.log("scale %-40s UNRESOLVED (shift=%g step=%g at %02X/%02X) - field not usable" % (g, shift, step, sh[1], st[1]))
                        continue
                    sh, st, shift, step = (sh[0], chosen[0]), (st[0], chosen[2]), chosen[1], chosen[3]
                    self.log("scale %-40s chose sub %02X/%02X" % (g, chosen[0], chosen[2]))
                self.scales[g] = FxpScale(shift, step)
                self.log("scale %-40s shift=%10.4f step=%.6g  (sub %02X/%02X)" % (g, shift, step, sh[1], st[1]))
            except Exception as e:
                self.log("scale %s: read failed (%s)" % (g, e))

    def start(self) -> bool:
        with self.lock:
            ok = self.b.go_op(self.pos)
        detail = getattr(self.b, "op_detail", "")
        self.log("state machine: %s" % (detail or ("OP reached" if ok else "failed")))
        for line in getattr(self.b, "op_trace", []) or []:
            self.log("  ESC " + line)
        loss = getattr(self.b, "link_loss", 0)
        if loss:
            self.log("link: %d register datagram%s lost during the state change - a single slave should lose none; check the cable, the NIC and whether another EtherCAT master is on this port" % (loss, "" if loss == 1 else "s"))
        if not ok:
            self.last_error = "slave did not reach OP (%s)" % detail
            self.log(self.last_error)
            return False
        self.running = True
        self._last_kick = time.monotonic()
        self._thread = threading.Thread(target=self._cycle_loop, name="ecat-cycle", daemon=True)
        self._thread.start()
        self.log("cyclic exchange running at %.0f Hz" % (1.0 / D.CYCLE_PERIOD_S))
        return True

    def stop(self):
        self.running = False
        if self._thread:
            self._thread.join(1.0)
        with self.lock:
            try:
                self.b.close()
            except Exception as e:
                self.log("close: %s" % e)

    # ---- commands (called from the GUI thread) ------------------------------
    def kick(self):
        self._last_kick = time.monotonic()

    UNSUPPORTED_MODES = {D.MODES["ACTUATOR_VELOCITY"]: "motor_interface_drv::set_mode() maps it to MODE_OFF (firmware omission), which stops the motor"}

    def set_mode(self, mode: int):
        why = self.UNSUPPORTED_MODES.get(mode)
        if why:
            self.log("mode %s refused: %s" % (D.MODE_NAMES.get(mode, mode), why))
            return False
        self.targets.mode = mode
        if self.ctrl_profile == "sdo_mode" and self.enable_requested:
            threading.Thread(target=self._sdo_set_mode, args=(mode, "mode change"), daemon=True).start()
        return True

    def set_targets(self, **kw):
        for k, v in kw.items():
            setattr(self.targets, k, float(v))

    FSM17 = {0: "init", 1: "idle", 2: "running", 3: "faulted"}      # fsm_state on the 1.7 interface, from the bench

    def _sdo_apply(self):
        """Service writes on this generation take effect when parameters_updated is pulsed."""
        if "parameters_updated" in self.services_by_name:
            self.write_service("parameters_updated", 1)

    def _sdo_wait(self, pred, timeout_s: float) -> bool:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            if pred():
                return True
            time.sleep(0.02)
        return pred()

    def _sdo_set_mode(self, mode: int, why: str):
        """sdo_mode profile: the mode service is the control path. Written from whichever thread asks;
        the mailbox is used under the master lock, between cycles."""
        self.sdo_mode_want = int(mode)
        try:
            self.write_service("mode", int(mode))
            self._sdo_apply()
            want_fsm = 1 if int(mode) == 0 else 2
            self._sdo_wait(lambda: int(self.telemetry.get("fsm_state", -1)) == want_fsm, 0.6)
            self.sdo_mode_rb = self.read_service("mode")
            self.log("mode service <- %s, applied (%s): reads back %s, fsm_state %s, faults 0x%04X" % (
                D.MODE_NAMES.get(int(mode), mode), why, D.MODE_NAMES.get(self.sdo_mode_rb, self.sdo_mode_rb),
                self.FSM17.get(int(self.telemetry.get("fsm_state", -1)), int(self.telemetry.get("fsm_state", -1))), int(self.telemetry.get("diag__faults__x", 0))))
        except Exception as e:
            self.log("mode service write failed (%s): %s" % (why, e))

    def enable(self):
        if self.enable_phase == "enabled" and (self.status_word & D.SW_OPERATION_ENABLED):
            self.log("enable: already operation enabled - nothing to do")
            return                                       # never re-run the handshake on a live drive: the 1.7 OFF step drops it
        if self.ctrl_profile == "sdo_mode":
            if self.enable_phase == "sdo":
                return                                   # a sequence is already running
            self.enable_requested = True
            self.enable_phase = "sdo"
            self.enable_phase_t = time.monotonic()
            self.enable_position = None
            self.targets.mode = D.MODES["ACTUATOR_IMPEDANCE"]
            self.targets.kp = 0.0; self.targets.kd = 0.0; self.targets.effort_nm = 0.0
            self.targets.position_rad = self.position() or 0.0
            self._sdo_mode_written = False               # set by the sequence once the mode (not the OFF) has been applied
            threading.Thread(target=self._sdo_enable_sequence, daemon=True).start()
            return
        if int(self.telemetry.get("diag__status_0__x", 0)) & D.STATUS0_HARDWARE_STO_BIT:
            self.log("enable refused: E-stop input is asserted (HARDWARE_STO). Clear it and try again")
            return
        self.enable_requested = True
        self.enable_phase = "fault_reset" if (self.status_word & D.SW_FAULT) else "shutdown"
        self.enable_phase_t = time.monotonic()
        self.enable_position = None

    def _sdo_enable_sequence(self):
        """1.7 enable, as found on the bench: clear faults (applied) until the FSM leaves 'faulted',
        acknowledge with an explicit OFF (applied), then the mode (applied), and wait for 'running'."""
        try:
            fsm = lambda: int(self.telemetry.get("fsm_state", -1))
            if fsm() == 3 or int(self.telemetry.get("diag__faults__x", 0)) & D.FAULT0_STOPPING_MASK:
                self.write_service("clear_faults", 1); self._sdo_apply()
                if not self._sdo_wait(lambda: fsm() != 3, 1.0):
                    f = int(self.telemetry.get("diag__faults__x", 0))
                    names = [n for i, n in enumerate(D.FAULT_BITS_1P7) if n and f & (1 << i)]
                    # 0.8.121: name the faults; an E-stop that is still open is the usual one that will not clear, and it is not the joint encoder
                    what = ("the E-stop is engaged - release it (or power its circuit) and run again" if "ESTOP" in names
                            else "check the fault list")
                    self.last_error = "enable refused: faults [%s] did not clear - %s" % (", ".join(names) or ("0x%04X" % f), what)
                    self.log("enable: faults did not clear (fsm_state %s, faults 0x%04X [%s]) - %s" % (self.FSM17.get(fsm(), fsm()), f, ", ".join(names), what))
                    self.enable_requested = False; self.enable_phase = ""
                    return
                self.log("enable: faults cleared (fsm_state %s, faults 0x%04X)" % (self.FSM17.get(fsm(), fsm()), int(self.telemetry.get("diag__faults__x", 0))))
            # the handshake, retried: on the bench the first attempt after power-up often leaves the FSM in
            # 'init' or 'idle' (the OFF acknowledgement lands before the firmware is ready for it) and only a
            # second Enable ran; so OFF+apply -> wait idle -> mode+apply -> wait running, up to three times
            for attempt in range(1, 4):
                self.write_service("mode", 0); self._sdo_apply()          # the legacy acknowledgement
                if not self._sdo_wait(lambda: fsm() == 1, 1.5):
                    self.log("enable: attempt %d - fsm_state %s after OFF, expected idle; %s" % (
                        attempt, self.FSM17.get(fsm(), fsm()), "retrying" if attempt < 3 else "giving up"))
                    if fsm() == 0:                                             # init: nudge the parameter path
                        self.write_service("parameters_updated", 1)
                    time.sleep(0.4)
                    continue
                self._sdo_set_mode(self.targets.mode, "enable: floating impedance (attempt %d)" % attempt)
                self._sdo_mode_written = True
                if self._sdo_wait(lambda: fsm() == 2, 1.5):
                    break
                self.log("enable: attempt %d - fsm_state %s after the mode write, expected running; %s" % (
                    attempt, self.FSM17.get(fsm(), fsm()), "retrying" if attempt < 3 else "giving up"))
                time.sleep(0.4)
        except Exception as e:
            why = str(e) or type(e).__name__                                 # 0.8.121: never an empty reason
            if self.link_lost_at is not None:
                why = "the EtherCAT link to this motor is lost (%s) - check its power and cable" % why
            self.last_error = "enable refused: %s" % why
            self.log("enable sequence failed: %s" % why)
            self.enable_requested = False; self.enable_phase = ""

    def disable(self):
        self.enable_requested = False
        self.enable_phase = ""
        self.cw = D.CW_DISABLE_VOLTAGE
        if self.ctrl_profile == "sdo_mode":
            self.targets.mode = D.MODES["OFF"]
            threading.Thread(target=self._sdo_set_mode, args=(D.MODES["OFF"], "disable"), daemon=True).start()

    def fault_reset(self):
        if self.ctrl_profile == "sdo_mode":
            def work():
                try:
                    self.write_service("clear_faults", 1); self._sdo_apply()
                    self._sdo_wait(lambda: int(self.telemetry.get("fsm_state", -1)) != 3, 1.0)
                    self.log("clear_faults applied: fsm_state %s, faults 0x%04X" % (
                        self.FSM17.get(int(self.telemetry.get("fsm_state", -1)), "?"), int(self.telemetry.get("diag__faults__x", 0))))
                except Exception as e:
                    self.log("clear_faults failed: %s" % e)
            threading.Thread(target=work, daemon=True).start()
            return
        self.fault_reset_pending = True

    def estop(self, reason=""):
        if reason:
            self.stop_reason = reason
        self.enable_requested = False
        self.enable_phase = ""
        self.targets = Targets()
        self.cw = D.CW_QUICK_STOP
        self.log("E-STOP: quick stop, mode OFF, targets zeroed")
        if self.ctrl_profile == "sdo_mode":
            threading.Thread(target=self._sdo_set_mode, args=(D.MODES["OFF"], "E-STOP"), daemon=True).start()

    # ---- SDO helpers ---------------------------------------------------------
    _DT = {0x0002: ("<b", 1), 0x0003: ("<h", 2), 0x0004: ("<i", 4), 0x0005: ("<B", 1), 0x0006: ("<H", 2), 0x0007: ("<I", 4), 0x0008: ("<f", 4), 0x0001: ("<B", 1)}

    def _service_fmt(self, name):
        sub = self.services_by_name[name]
        dt = self.od.get((D.IDX_SERVICES, sub), ("", 0x0006))[1]
        return sub, self._DT.get(int(dt), ("<H", 2))

    def read_service(self, name: str):
        sub, (fmt, n) = self._service_fmt(name)
        with self.lock:
            raw = self.b.sdo_read(self.pos, D.IDX_SERVICES, sub, n)
        return struct.unpack(fmt, bytes(raw[:n]))[0]

    def write_service(self, name: str, value):
        sub, (fmt, n) = self._service_fmt(name)
        data = struct.pack(fmt, int(value) if fmt != "<f" else float(value))
        with self.lock:
            self.b.sdo_write(self.pos, D.IDX_SERVICES, sub, data)

    def probe_legacy_enable(self, log=None):
        """SDO-mode diagnostics, run in a worker: watch the fault word respond to clear_faults, then try
        the legacy acknowledgement sequence (OFF, then the mode), sampling mode/fsm_state/faults."""
        log = log or self.log
        if self.ctrl_profile != "sdo_mode":
            log("probe: not an SDO-mode node"); return
        def snap():
            return "mode=%s fsm=%s faults=0x%04X warn=0x%04X i=%.2fA" % (
                D.MODE_NAMES.get(self.sdo_mode_rb, self.sdo_mode_rb), int(self.telemetry.get("fsm_state", -1)),
                int(self.telemetry.get("diag__faults__x", 0)), int(self.telemetry.get("diag__warnings__x", 0)), float(self.telemetry.get("motor__effort__a__fxp", 0.0)))
        def samples(n, dt):
            out = []
            for _ in range(n):
                time.sleep(dt)
                try:
                    self.sdo_mode_rb = self.read_service("mode")
                except Exception:
                    pass
                out.append(int(self.telemetry.get("diag__faults__x", 0)))
            return out
        log("probe 1: before anything: " + snap())
        try:
            self.write_service("clear_faults", 1)
            f = samples(20, 0.05)
            log("probe 2: clear_faults -> fault word over 1 s: %s" % ["0x%04X" % v for v in f[::4]])
            if "parameters_updated" in self.services_by_name:
                self.write_service("parameters_updated", 1)
                f = samples(10, 0.05)
                log("probe 3: + parameters_updated -> fault word: %s" % ["0x%04X" % v for v in f[::3]])
            # legacy acknowledgement: an explicit OFF, applied, then the mode
            self.write_service("mode", 0)
            if "parameters_updated" in self.services_by_name:
                self.write_service("parameters_updated", 1)
            samples(6, 0.05)
            log("probe 4: mode OFF written and applied: " + snap())
            self.write_service("mode", D.MODES["ACTUATOR_IMPEDANCE"])
            if "parameters_updated" in self.services_by_name:
                self.write_service("parameters_updated", 1)
            seen = []
            for _ in range(10):
                samples(2, 0.05)
                seen.append(snap())
            log("probe 5: mode ACTUATOR_IMPEDANCE written and applied, 1 s of samples:")
            for s in seen[::3]:
                log("         " + s)
            # the dump showed Sys_id_mode = 0; see whether the firmware mirrors the mode anywhere else
            for name in ("Motor_drive__Sys_id_mode", "parameters_updated", "param_checksum_cached"):
                if name in self.services_by_name:
                    try:
                        log("probe 6: service %s = %s" % (name, self.read_service(name)))
                    except Exception as e:
                        log("probe 6: service %s read failed: %s" % (name, e))
        finally:
            try:
                self.write_service("mode", 0)
                if "parameters_updated" in self.services_by_name:
                    self.write_service("parameters_updated", 1)
            except Exception:
                pass
            log("probe done: mode set back to OFF: " + snap())

    def motor_confirmed_off(self) -> bool:
        """True when the firmware itself reports the motor de-energized: MOTOR_DISABLED on 3.0,
        mode service OFF plus no operation-enabled inference on 1.7."""
        if self.ctrl_profile == "sdo_mode":
            return int(self.telemetry.get("fsm_state", -1)) in (0, 1) or (self.sdo_mode_rb == 0 and not (self.status_word & D.SW_OPERATION_ENABLED))
        return bool(int(self.telemetry.get("diag__status_0__x", 0)) & D.STATUS0_MOTOR_DISABLED_BIT)

    def read_param(self, name: str) -> Optional[float]:
        sub = self.params_by_name.get(name)
        idx = D.IDX_PARAMS
        if sub is None:
            sub = self.services_by_name.get(name)
            idx = D.IDX_SERVICES
        if sub is None:
            return None
        dtype = self.od.get((idx, sub), ("", 0x0008))[1]
        with self.lock:
            raw = self.b.sdo_read(self.pos, idx, sub, 4 if dtype in (0x0004, 0x0007, 0x0008) else 2)
        if dtype == 0x0008:
            return struct.unpack("<f", raw)[0]
        if dtype in (0x0006, 0x0007):
            return int.from_bytes(raw, "little")
        return int.from_bytes(raw, "little", signed=True)

    def write_params_safely(self, items, commit=True, reenable=True, timeout_s=3.0):
        """Cancel every motion command, disable the drive, write the parameters, then re-enable
        if it was enabled. Blocks the caller for the duration; the cyclic thread keeps running.
        items: list of (name, value). Returns True when the writes went through."""
        was_enabled = bool(self.status_word & D.SW_OPERATION_ENABLED) or self.enable_requested
        self.log("parameter write: cancelling motion and disabling the drive")
        self.targets = Targets()                      # all motion commands cancelled
        self.disable()
        t0 = time.monotonic()
        while (self.status_word & D.SW_OPERATION_ENABLED) and time.monotonic() - t0 < timeout_s:
            time.sleep(0.01)
        if self.status_word & D.SW_OPERATION_ENABLED:
            self.log("parameter write aborted: drive did not disable")
            return False
        time.sleep(0.05)
        ok = True
        for i, (name, value) in enumerate(items):
            try:
                self.write_param(name, value, commit=(commit and i == len(items) - 1))
                self.log("  %s = %s" % (name, value))
            except Exception as e:
                self.log("  %s: write failed (%s)" % (name, e))
                ok = False
        if reenable and was_enabled:
            self.log("parameter write: re-enabling (floating impedance)")
            self.enable()
        return ok

    def write_param(self, name: str, value: float, commit=True):
        if (self.status_word & D.SW_OPERATION_ENABLED) and not name.startswith("imu__"):
            raise RuntimeError("refusing to write parameters while operation is enabled")   # gains and limits; the IMU's calibration does not touch motion
        sub = self.params_by_name.get(name)
        if sub is None:
            raise KeyError(name)
        dtype = self.od.get((D.IDX_PARAMS, sub), ("", 0x0008))[1]
        data = struct.pack("<f", float(value)) if dtype == 0x0008 else int(value).to_bytes(2, "little", signed=dtype == 0x0003)
        with self.lock:
            self.b.sdo_write(self.pos, D.IDX_PARAMS, sub, data)
            if commit and "parameters_updated" in self.services_by_name:
                self.b.sdo_write(self.pos, D.IDX_SERVICES, self.services_by_name["parameters_updated"], (1).to_bytes(2, "little"))

    # ---- cyclic -------------------------------------------------------------
    def _clamped_outputs(self) -> Dict[str, float]:
        t, L = self.targets, self.limits
        pos = t.position_rad
        kp = max(0.0, min(L.max_kp, t.kp))
        if self.enable_position is not None:
            lo, hi = self.enable_position - L.position_window_rad, self.enable_position + L.position_window_rad
            pos = max(lo, min(hi, pos))
        # spring-torque clamp: never ask for more than max_spring_nm from the Kp term, by limiting
        # how far the target may sit from the measured position
        here = self.position()
        if kp > 0 and here is not None and L.max_spring_nm > 0:
            reach = L.max_spring_nm / kp
            pos = max(here - reach, min(here + reach, pos))
        return {
            "cmd__actuator__position__rad": pos,
            "cmd__actuator__velocity__fxp_radps": max(-L.max_velocity_radps, min(L.max_velocity_radps, t.velocity_radps)),
            "cmd__actuator__effort__fxp_nm": max(-L.max_effort_nm, min(L.max_effort_nm, t.effort_nm)),
            "gain__actuator_impedance_kp__fxp_nmprad": max(0.0, min(L.max_kp, t.kp)),
            "gain__actuator_impedance_kd__fxp_nmsprad": max(0.0, min(L.max_kd, t.kd)),
            "cmd__motor__effort__a__fxp": max(-L.max_motor_current_a, min(L.max_motor_current_a, t.motor_current_a)),
            "cmd__motor__position__rad__fxp": t.motor_position_rad,
            "cmd__motor__velocity__radps__fxp": max(-L.max_velocity_radps * self.gear_ratio, min(L.max_velocity_radps * self.gear_ratio, t.motor_velocity_radps)),
            "control_mode": t.mode,
            "control_word": self.cw,
        }


    def _hold_on_enable(self):
        """Close the loop at the enable position with hold_gains, so a loaded (vertical) axis does not fall
        when it is enabled. hold_gains = (kp, kd) or None (then the joint floats, the old behaviour)."""
        g = getattr(self, "hold_gains", None)
        if g and g[0] > 0:
            self.targets.kp, self.targets.kd = float(g[0]), float(g[1])
            self.targets.velocity_radps = 0.0; self.targets.effort_nm = 0.0
            self.targets.position_rad = self.enable_position
            self.log("holding at the enable position with Kp %g, Kd %g" % (g[0], g[1]))
        else:
            self.log("joint is floating (impedance, Kp = Kd = 0); apply targets or Hold here to close the loop")

    def _sequence_enable(self, sw: int):
        if self.ctrl_profile == "sdo_mode":
            if self.enable_phase == "sdo":
                if (sw & D.SW_OPERATION_ENABLED) and getattr(self, "_sdo_mode_written", True) and int(self.telemetry.get("fsm_state", 2)) == 2:
                    self.enable_phase = "enabled"
                    self.stop_reason = ""
                    self.enable_position = self.position() or 0.0
                    self.targets.position_rad = self.enable_position
                    self.log("operation enabled (SDO mode) at %.3f %s" % (self.enable_position, self.pos_unit))
                    self._hold_on_enable()
                elif time.monotonic() - self.enable_phase_t > 12.0:
                    self.enable_requested = False
                    self.enable_phase = ""
                    self.last_error = "enable timed out (SDO mode): mode reads %s, fsm_state %s, faults [%s]" % (
                        D.MODE_NAMES.get(self.sdo_mode_rb, self.sdo_mode_rb), self.FSM17.get(int(self.telemetry.get("fsm_state", -1)), "?"), self.telemetry.get("fault_flags", ""))
                    self.log(self.last_error)
            elif self.enable_phase == "enabled" and not (sw & D.SW_OPERATION_ENABLED):
                self.log("drive left operation-enabled (SDO mode): %s faults [%s]" % (self.telemetry.get("status_flags", ""), self.telemetry.get("fault_flags", "")))
                if not self.stop_reason:
                    self.stop_reason = "drive left operation-enabled: faults [%s]" % self.telemetry.get("fault_flags", "")
                self.enable_requested = False
                self.enable_phase = ""
            return
        """One step of the CiA 402 power-on sequence.

        6.x gives no status word back, so each command is held for HOLD_S and the result is
        confirmed only at the end: MOTOR_DISABLED must clear once a non-OFF mode is commanded.
        """
        HOLD_S = 0.03
        now = time.monotonic()
        if not self.enable_requested:
            return
        if self.fault_reset_pending or (sw & D.SW_FAULT and self.enable_phase not in ("fault_reset_hold", "fault_reset_release")):
            self.cw = D.CW_FAULT_RESET
            self.enable_phase, self.enable_phase_t = "fault_reset_hold", now
            self.fault_reset_pending = False
            return
        ph, dt = self.enable_phase, now - self.enable_phase_t
        if ph == "fault_reset_hold":
            if dt > 0.05:
                self.cw = D.CW_DISABLE_VOLTAGE
                self.enable_phase, self.enable_phase_t = "fault_reset_release", now
        elif ph == "fault_reset_release":
            if dt > 0.05:
                if sw & D.SW_FAULT:
                    self.last_error = "fault did not clear: %s" % self.telemetry.get("fault_flags", "")
                    self.log(self.last_error)
                    self.disable()
                else:
                    self.enable_phase, self.enable_phase_t = "shutdown", now
        elif ph == "shutdown":
            self.cw = D.CW_SHUTDOWN
            if dt > HOLD_S:
                self.enable_phase, self.enable_phase_t = "switch_on", now
        elif ph == "switch_on":
            self.cw = D.CW_SWITCH_ON
            if dt > HOLD_S:
                self.enable_phase, self.enable_phase_t = "enable_op", now
                # enable always in floating impedance: a non-OFF, current-producing mode is needed for
                # MOTOR_DISABLED to clear, and zero gains make it safe. The user's mode comes back after.
                self.mode_after_enable = self.targets.mode
                self.targets.mode = D.MODES["ACTUATOR_IMPEDANCE"]
                self.targets.kp = 0.0
                self.targets.kd = 0.0
                self.targets.effort_nm = 0.0
        elif ph == "enable_op":
            self.cw = D.CW_ENABLE_OPERATION
            if sw & D.SW_OPERATION_ENABLED:
                self.enable_phase = "enabled"
                self.stop_reason = ""
                self.enable_position = self.position() or 0.0
                self.targets.position_rad = self.enable_position
                self.log("operation enabled at %.3f rad" % self.enable_position)
                if "COMMUTATION_INCOMPLETE" in self.telemetry.get("info_flags", ""):
                    self.log("encoder alignment running: expect the rotor to pull to electrical zero for ~2 s; COMMUTATION_INCOMPLETE clears when done")
                self._hold_on_enable()
            elif dt > ENABLE_STEP_TIMEOUT_S:
                self.last_error = "enable timed out: status %s faults [%s]" % (self.telemetry.get("status_flags", ""), self.telemetry.get("fault_flags", ""))
                self.log(self.last_error)
                self.disable()
        elif ph == "enabled":
            self.cw = D.CW_ENABLE_OPERATION
            if not (sw & D.SW_OPERATION_ENABLED):
                self.log("drive left operation-enabled: status [%s] faults [%s]" % (self.telemetry.get("status_flags", ""), self.telemetry.get("fault_flags", "")))
                if not self.stop_reason:
                    self.stop_reason = "drive left operation-enabled: faults [%s]" % self.telemetry.get("fault_flags", "")
                self.enable_requested = False
                self.enable_phase = ""

    def _cycle_loop(self):
        next_t = time.perf_counter()
        while self.running:
            next_t += D.CYCLE_PERIOD_S
            t0 = time.perf_counter()
            try:
                # deadman and WKC watchdog
                if self.enable_requested and (time.monotonic() - self._last_kick) > DEADMAN_S:
                    self.log("deadman: GUI stopped kicking, disabling")
                    self.estop()
                vals = self._clamped_outputs()
                self._cmd_pos_req = vals.get("cmd__actuator__position__rad")   # before fixed-point encoding, for the rail check
                self.last_wire = decode_pdo(self.layout_out, encode_pdo(self.layout_out, {self.alias_out.get(k, k): v for k, v in vals.items()}, self.scales), self.scales)
                # canonical keys for the GUI, whatever this firmware calls the fields
                for canon, real in self.alias_out.items():
                    if real in self.last_wire and canon not in self.last_wire:
                        self.last_wire[canon] = self.last_wire[real]
                outputs = encode_pdo(self.layout_out, {self.alias_out.get(k, k): v for k, v in vals.items()}, self.scales)
                with self.lock:
                    data, ok = self.b.exchange(self.pos, outputs)
                if ok:
                    if self.wkc_misses >= WKC_MISS_LIMIT:
                        self.log("link restored after %d bad cycles" % self.wkc_misses)
                    self.wkc_misses = 0
                    self.link_lost_at = None
                    tele = decode_pdo(self.layout_in, data, self.scales, mux_ids=({} if self.ctrl_profile == "sdo_mode" else None))
                    # the slow-comm mux carries one channel per cycle; keep the last value of every channel
                    for k, v in tele.items():
                        if k.startswith("slow:"):
                            self.slow_values[k] = v
                    for k, v in self.slow_values.items():
                        tele.setdefault(k, v)
                    for canon, real in self.alias_in.items():
                        if real in tele and canon not in tele:
                            tele[canon] = tele[real]
                    tele.update(self._derived(tele))
                    self._fuse_position(tele)
                    self.telemetry = tele
                    self._watch_frames(tele)
                    self._record(tele)
                    self._detect_stall(tele)
                    sw = int(tele.get("status_word", 0))
                    self.status_word = sw
                    self._sequence_enable(sw)
                else:
                    self.wkc_misses += 1
                    if self.wkc_misses == WKC_MISS_LIMIT:
                        self.link_lost_at = time.monotonic()
                        self.stop_reason = "link lost (%d bad cycles)" % self.wkc_misses
                        self.log("WKC watchdog: %d bad cycles - link lost (last vbus %s V); %s" % (
                            self.wkc_misses, self.telemetry.get("slow:bus_voltage__fxp_v", "?"),
                            "disabling" if self.enable_requested else "telemetry is now stale"))
                        if self.enable_requested:
                            self.estop()
                self.cycles += 1
                if self.ctrl_profile == "sdo_mode" and self.enable_requested and self.cycles % 200 == 0:
                    try:
                        sub, (fmt, n) = self._service_fmt("mode")
                        with self.lock:
                            raw = self.b.sdo_read(self.pos, D.IDX_SERVICES, sub, n)
                        self.sdo_mode_rb = struct.unpack(fmt, bytes(raw[:n]))[0]
                    except Exception:
                        pass
            except Exception as e:  # keep the loop alive, report once per second
                self.last_error = str(e)
                if self.cycles % 400 == 0:
                    self.log("cycle error: %s" % e)
            # pace
            jitter = (time.perf_counter() - t0) * 1e6
            self.cycle_jitter_us = 0.9 * self.cycle_jitter_us + 0.1 * jitter
            delay = next_t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.perf_counter()

    def _detect_stall(self, tele: Dict[str, float]):
        """Stall = a non-zero velocity command, at least stall_current_a flowing, and the output
        position not moving by more than stall_pos_tol_rad for stall_hold_s. Sets self.stalled."""
        w = lambda canon, d=0.0: float(self.last_wire.get(self.alias_out.get(canon, canon), d))
        pos0 = tele.get("position_rad", tele.get("actuator__position__fxp_rad", 0.0))
        if self.targets.mode == D.MODES["MOTOR_VELOCITY"]:
            cmd = abs(w("cmd__motor__velocity__radps__fxp"))
        elif self.targets.mode == D.MODES["ACTUATOR_IMPEDANCE"] and self.sweep_active:
            cmd = 1.0 if abs(w("cmd__actuator__position__rad") - pos0) > (0.002 if self.motor_type == "linear" else 0.02) else 0.0
        else:
            cmd = 0.0
        i = abs(tele.get("motor__effort__a__fxp", 0.0))
        pos = tele.get("position_rad", tele.get("actuator__position__fxp_rad"))
        tol = self.stall_pos_tol_rad * (5 if tele.get("position_saturated") else 1)   # motor-derived position is coarser
        now = time.monotonic()
        # pushing = the current threshold is met, OR the commanded position leads the joint by most of the
        # spring-clamp reach (the clamp caps the force, so a stage with a weak force constant never reaches
        # stall_current_a even hard against its stop - the linear unit extended to its end and sat there)
        wire_cmd = w("cmd__actuator__position__rad")
        lead = abs(wire_cmd - (pos if pos is not None else 0.0))
        kp = max(w("gain__actuator_impedance_kp__fxp_nmprad"), 1e-6)
        reach = self.limits.max_spring_nm / kp
        # the command field is int16 fixed point: past its rail the target cannot be sent any further, the
        # lead stops growing and the firmware (which also caps the command at its stroke) stops pushing. A
        # railed command with no motion is therefore an end of stroke, not a search still under way (the
        # linear's field rails at 352.6 mm abs; the arm bench ran to it and the search timed out there)
        req = getattr(self, "_cmd_pos_req", None)
        railed = req is not None and abs(req - wire_cmd) > (0.0005 if self.motor_type == "linear" else 0.005)
        self.cmd_railed = railed
        self.stall_current_now = i
        pushing = (i >= self.stall_current_a) or (lead >= self.stall_lead_frac * reach) or railed
        if cmd < 1.0 or not pushing or pos is None or pos != pos:
            self._stall_since, self._stall_pos_ref, self.stalled = None, None, False
            return
        if self._stall_since is None or abs(pos - self._stall_pos_ref) > tol:
            self._stall_since, self._stall_pos_ref, self.stalled = now, pos, False
            return
        if now - self._stall_since >= self.stall_hold_s:
            self.stalled = True

    def _watch_frames(self, tele: Dict[str, float]):
        """Count cycles in which the slave handed back the data of the previous cycle (its
        packet_counter did not step). Over 10 % is reported once a minute: it is frame delivery
        timing, not lost data, but it adds jitter to every tracking-error figure."""
        pc = tele.get("packet_counter")
        if pc is None:
            return
        self._frames_win += 1
        if pc == self._pc_last:
            self._dup_win += 1
        self._pc_last = pc
        if self._frames_win >= 4000:                           # 10 s at 400 Hz
            self.dup_frame_rate = self._dup_win / float(self._frames_win)
            self._dup_win = 0; self._frames_win = 0
            now = time.monotonic()
            if self.dup_frame_rate > 0.10 and now - self._dup_warned_t > 60.0:
                self._dup_warned_t = now
                self.log("%s: %.0f%% of the last 10 s of frames repeated the slave's previous data (frames reaching the slave in bunches, "
                         "typical of a USB adapter; the slave counts them in ecat_miss_count) - readings and forces are right, "
                         "tracking-error figures carry the extra jitter" % (getattr(self, "bus_name", "") or "bus", 100.0 * self.dup_frame_rate))

    def _record(self, tele: Dict[str, float]):
        """Append every numeric field to the 400 Hz history (the Monitor page plots from here).
        Every column gets exactly one value per cycle (NaN for a field that did not arrive), so
        the columns stay aligned with hist_t however long the ring has been full."""
        now = time.monotonic()
        self.hist_t.append(now)
        self.hist_count += 1
        n = len(self.hist_t)
        seen = set()
        for k, v in tele.items():
            if isinstance(v, (int, float)) and not k.endswith("_raw"):
                d = self.hist.get(k)
                if d is None:
                    d = deque([float("nan")] * (n - 1), maxlen=self.hist_n)   # back-fill so lengths stay aligned
                    self.hist[k] = d
                d.append(float(v))
                seen.add(k)
        # outgoing command fields too, so cause and effect sit on the same time base. Appended
        # unconditionally like the telemetry: the old "if len(d) < n" guard stopped appending the
        # moment the ring was full (len(d) == n == hist_n from then on), so every cmd: column froze
        # 120 s after connect and a saved CSV showed the first two minutes of commands beside the
        # latest two minutes of telemetry.
        for k, v in self.last_wire.items():
            if isinstance(v, (int, float)) and not k.endswith("_raw"):
                key = "cmd:" + k
                d = self.hist.get(key)
                if d is None:
                    d = deque([float("nan")] * (n - 1), maxlen=self.hist_n)
                    self.hist[key] = d
                d.append(float(v))
                seen.add(key)
        for k, d in self.hist.items():
            if k not in seen:
                d.append(float("nan"))

    def history_tail(self, names, n):
        """The last n samples of the time column and of each named column, copied under the lock. The copy is bounded by n (not the
        ring's two minutes), so the cycle thread, which needs the same lock for every exchange, is held off for microseconds: copying
        the whole ring here let the drives miss process-data deadlines and fault on the rig (0.8.61)."""
        with self.lock:
            total = len(self.hist_t)
            n = max(0, min(int(n), total))
            ts = _tail(self.hist_t, n)
            cols = {}
            for nme in names:
                d = self.hist.get(nme)
                cols[nme] = [] if d is None else _tail(d, n)
        return ts, cols

    def history_window(self, names, t_end_offset_s, window_s, max_points=1200):
        """Return (t_rel list, {name: values}) for the window ending t_end_offset_s before the newest sample.
        Decimated to about max_points by min/max pairs so spikes survive. Only the samples the window needs are copied (see history_tail)."""
        rate = 400.0
        try:
            if len(self.hist_t) > 10:
                rate = max(50.0, (len(self.hist_t) - 1) / max(1e-3, self.hist_t[-1] - self.hist_t[0]))
        except Exception:
            pass
        need = int((window_s + max(0.0, t_end_offset_s)) * rate) + 40
        ts, cols = self.history_tail(names, need)
        if not ts:
            return [], {n: [] for n in names}
        t_end = ts[-1] - t_end_offset_s
        t_start = t_end - window_s
        i0 = max(0, next((i for i, t in enumerate(ts) if t >= t_start), len(ts)))
        i1 = max(i0, next((i for i, t in enumerate(ts) if t > t_end), len(ts)))
        if i1 - i0 > max_points:
            step = max(1, (i1 - i0) // (max_points // 2))
            idx = []
            for s in range(i0, i1, step):
                seg = range(s, min(s + step, i1))
                idx.extend((min(seg), max(seg)))
            tr = [ts[i] - ts[-1] for i in idx]
            out = {}
            for nme in names:
                c = cols[nme]
                vals = []
                for s in range(i0, i1, step):
                    seg = [c[i] for i in range(s, min(s + step, i1)) if i < len(c) and c[i] == c[i]]
                    if seg:
                        vals.extend((min(seg), max(seg)))
                    else:
                        vals.extend((float("nan"), float("nan")))
                out[nme] = vals
            return tr, out
        tr = [ts[i] - ts[-1] for i in range(i0, i1)]
        return tr, {nme: [cols[nme][i] if i < len(cols[nme]) else float("nan") for i in range(i0, i1)] for nme in names}

    def history_span_s(self):
        return (self.hist_t[-1] - self.hist_t[0]) if len(self.hist_t) > 1 else 0.0

    def save_history_csv(self, path, names=None):
        import csv
        with self.lock:                       # snapshot only; the file write happens with the lock released
            ts = list(self.hist_t)
            keys = sorted(names or self.hist.keys())
            cols = {k: list(self.hist[k]) for k in keys if k in self.hist}
        from .analysis import epoch_of, CLOCK_COLS
        off = epoch_of(0.0)
        with open(path, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["t_s"] + keys + list(CLOCK_COLS))                    # 0.8.86: the host's monotonic and wall clocks per row, so the files of one run line up
            t0 = ts[0] if ts else 0.0
            for i, t in enumerate(ts):
                w.writerow(["%.4f" % (t - t0)] + [("%.6g" % cols[k][i]) if k in cols and i < len(cols[k]) else "" for k in keys] + ["%.4f" % t, "%.4f" % (t + off)])
        return len(ts)

    POS_RAIL = 32760   # int16 counts: at or beyond this the actuator position telemetry is saturated

    def _fuse_position(self, tele: Dict[str, float]):
        """The actuator position PDO is int16 fixed point and saturates at about +-2.18 rad on this
        firmware (its limits are +-1.745 rad). The motor-side position spans +-480 rad at the output
        through the gear ratio, coarsely. Track the offset between the two while the actuator value is
        valid and fall back to motor/ratio + offset while it is at the rail."""
        raw = tele.get("actuator__position__fxp_rad_raw")
        act = tele.get("actuator__position__fxp_rad")
        mot = tele.get("motor__position__rad__fxp")
        if act is None or mot is None or raw is None:
            tele["position_saturated"] = 0
            tele["position_rad"] = act if act is not None else float("nan")
            return
        mot_out = mot / max(self.gear_ratio, 1.0)
        saturated = abs(raw) >= self.POS_RAIL
        if not saturated:
            off = act - mot_out
            self.pos_offset = off if self.pos_offset is None else 0.98 * self.pos_offset + 0.02 * off
            tele["position_rad"] = act
        else:
            tele["position_rad"] = (mot_out + self.pos_offset) if self.pos_offset is not None else act
        tele["position_saturated"] = 1 if saturated else 0

    def position(self) -> Optional[float]:
        """Best available output position: actuator PDO when in range, motor-derived when saturated."""
        p = self.telemetry.get("position_rad")
        return p if (p is not None and p == p) else self.telemetry.get("actuator__position__fxp_rad")

    def _derived(self, tele: Dict[str, float]) -> Dict[str, float]:
        """6.x does not publish the CiA 402 status word, so the state is inferred from the
        diagnostic words: faults_0 != 0 -> fault; status_0 MOTOR_DISABLED clear -> operation enabled
        with a non-OFF mode. The simulator passes a real status word through for testing."""
        out = {}
        if self.ctrl_profile == "sdo_mode":
            # the 1.7 words are decoded with the shared Fault0 / Status1 layouts (enums.csv is common to
            # both generations); as on 3.0, only the motor-stopping Fault0 bits count as a fault
            faults = int(tele.get("diag__faults__x", 0))
            warns = int(tele.get("diag__warnings__x", 0))
            fsm = int(tele.get("fsm_state", -1))
            old_gen = self.modes is D.MODES_1P7            # 1.x: its own fault/warning layout; every fault bit stops the motor
            fbits = D.FAULT_BITS_1P7 if old_gen else D.FAULT0_BITS
            wbits = D.WARN_BITS_1P7 if old_gen else D.STATUS1_BITS
            if old_gen:
                stopping = faults & ~(0x0002 if fsm in (0, 1) else 0)   # the DRIVER bit reads set while idle
            else:
                stopping = faults & D.FAULT0_STOPPING_MASK
            if fsm == 3:
                stopping = stopping or faults            # the FSM is latched faulted: whatever is set is what holds it
            running = (fsm == 2)
            if fsm == 3:
                out["status_word"] = D.SW_FAULT | D.SW_VOLTAGE_ENABLED
            elif running:
                out["status_word"] = D.SW_READY_TO_SWITCH_ON | D.SW_SWITCHED_ON | D.SW_OPERATION_ENABLED | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
            else:
                out["status_word"] = D.SW_SWITCH_ON_DISABLED | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
            out["status_flags"] = "fsm %s(%d) mode=%s%s" % (self.FSM17.get(fsm, "?"), fsm, self.mode_names.get(self.sdo_mode_rb, self.sdo_mode_rb),
                                                             (" warnings=" + ",".join(D.bits_set(warns, wbits))) if warns else "")
            out["fault_flags"] = ",".join(D.bits_set(stopping, fbits)) if stopping else ""
            info = 0 if old_gen else (faults & ~D.FAULT0_STOPPING_MASK)
            if fsm in (0, 1):
                info &= ~0x0002                          # the gate driver's idle over-current reading
            out["info_flags"] = ",".join(D.bits_set(info, fbits))
            return out
        st0 = int(tele.get("diag__status_0__x", 0))
        f0 = int(tele.get("diag__faults_0__x", 0))
        if "status_word_sim" in tele:
            out["status_word"] = int(tele["status_word_sim"])
        elif f0 & D.FAULT0_STOPPING_MASK:
            out["status_word"] = D.SW_FAULT | D.SW_VOLTAGE_ENABLED
        elif not (st0 & D.STATUS0_MOTOR_DISABLED_BIT):
            out["status_word"] = D.SW_READY_TO_SWITCH_ON | D.SW_SWITCHED_ON | D.SW_OPERATION_ENABLED | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
        else:
            out["status_word"] = D.SW_SWITCH_ON_DISABLED | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
        out["status_flags"] = ",".join(D.bits_set(st0, D.STATUS0_BITS))
        out["fault_flags"] = ",".join(D.bits_set(f0 & D.FAULT0_STOPPING_MASK, D.FAULT0_BITS))
        out["info_flags"] = ",".join(D.bits_set(f0 & ~D.FAULT0_STOPPING_MASK, D.FAULT0_BITS))
        return out
