"""Tests: a stored sequence of primitives and moves, run by the TestEngine.

Test types
  sequential   steps run one after another; a step completes before the next starts
  parallel     all steps start together (one per node), the test ends when all complete
  timed        every step has start_s; the engine starts it at that offset from test start
  system       (step) connect every ticked interface, load params.config from systems/, select every motor;
               params.interfaces (optional list of NIC names) ticks those first - the user-mode start

Primitives (op)
  connect   open the bus and scan                      select    read the node interface, go OP
  limits    apply A2 RCM Shaker limits (fields = Limits)   enable    CiA 402 enable (floating)
  move      run a saved move (move_id)                 dwell     wait duration_s
  hold      lock the joint where it is (kp/kd)         halt      stop any generator, hold
  disable   disable the drive                          find_center  sweep to both stops, store center
  coupled_move  run a saved move on the node's coupled group (leader + mirrored followers, skew guard)
  sync      a synchronization checkpoint (params: label, timeout_s)

Synchronization across motors, two strategies
  1  checkpoints   in a `parallel` test every node runs its own list; a `sync` step with a label is a
                   barrier: the node waits there until every node that has a `sync` with that label
                   has arrived (or timeout_s passes -> the step fails). The arrival spread is recorded.
  2  one clock     in a `timed` test every step has start_s from the test start; the engine starts each
                   at its offset, on every bus, so the nodes move to one schedule. A `sync` step there
                   records how far from its start_s it actually began (the schedule's lateness).

Every step carries `node` (ECAT node number). The master drives one node per bus today; the
model carries the node so tests do not need to change when a second actuator arrives.
"""
import json
import math
import os
import threading
import time
from dataclasses import dataclass, field, asdict
from typing import Callable, Dict, List, Optional

from . import axon_defs as D
from .motion import Move, NodeCal, load_nodes, save_nodes, project_dir, moves_dir

OPS = ("system", "connect", "select", "limits", "enable", "move", "coupled_move", "dwell", "hold", "halt", "disable", "find_center", "home", "deenergize", "sync", "imu_zero", "imu_track_clear", "imu_track_save", "monitor", "lidar_connect", "imu_connect")
SETUP_OPS = ("system", "lidar_connect", "imu_connect", "imu_zero")      # in a parallel or timed test these run first, in file order, before any node's list starts (the IMU is zeroed before anything moves)
TEST_TYPES = ("sequential", "parallel", "timed")


def tests_dir() -> str:
    d = os.path.join(project_dir(), "tests")
    os.makedirs(d, exist_ok=True)
    return d


def results_dir() -> str:
    """test_results/ (0.8.97; axddata/ before): one folder per test run, <start stamp>_<serial>_<run no>/, holding the report (.csv,
    .json), the status log, the motors' and the IMU's monitor data and the tracks the test saves, each <start stamp>_<serial>_<what>_<run
    no>.<ext>."""
    d = os.path.join(project_dir(), "test_results")
    os.makedirs(d, exist_ok=True)
    return d


def next_run_no() -> int:
    """The test run number (0.8.97): counts every run started on this computer, kept in test_results/run_counter.txt; 001, 002, ..."""
    path = os.path.join(results_dir(), "run_counter.txt")
    try:
        with open(path) as fh:
            n = int(fh.read().strip() or "0")
    except Exception:
        n = 0
    n += 1
    try:
        with open(path, "w") as fh:
            fh.write("%d\n" % n)
    except Exception:
        pass
    return n


def run_file_name(base: str, what: str, run_no: int, ext: str, folder: Optional[str] = None) -> str:
    """test_results/<start stamp>_<serial>_<NNN>/<start stamp>_<serial>_<what>_<NNN>.<ext> (0.8.97): one folder per run, the files in
    it named for the run - report, status_log, <motor>_monitor, imu_monitor, <label>_track. The folder gets _PASSED or _FAILED
    appended when the run ends (0.8.98); folder names it once renamed."""
    folder = folder or os.path.join(results_dir(), "%s_%03d" % (base, run_no))
    os.makedirs(folder, exist_ok=True)
    return os.path.join(folder, "%s_%s_%03d.%s" % (base, _safe(what), run_no, ext.lstrip(".")))


def _safe(s: str) -> str:
    return "".join(c if (c.isalnum() or c in "-_") else "_" for c in s.strip())[:60]


@dataclass
class Step:
    op: str
    node: int = 1
    motor: str = ""               # the motor's id in the system configuration ("ML_001"); when set, node is resolved from it at run time
    move_id: str = ""
    duration_s: float = 0.0
    start_s: float = 0.0          # timed tests
    params: Dict = field(default_factory=dict)

    def who(self) -> str:
        return ("%s, node %d" % (self.motor, self.node)) if self.motor else ("node %d" % self.node)

    def label(self) -> str:
        if self.op == "system":
            return "system (%s)" % (self.params.get("config") or "current configuration")
        if self.op == "move":
            return "move %s (%s)" % (self.move_id, self.who())
        if self.op == "coupled_move":
            return "coupled move %s (group of %s)" % (self.move_id, self.who())
        if self.op == "sync":
            return "sync '%s' (%s)" % (self.params.get("label", ""), self.who())
        if self.op == "dwell":
            return "dwell %.1f s" % self.duration_s
        if self.op == "imu_zero":
            return "imu_zero: reset the IMU to the origin (%s, %s)" % (self.params.get("imu", "any"), self.who())
        if self.op == "imu_connect":
            return "imu_connect: connect the IMU (%s)%s" % (self.params.get("imu", "usb"), " and show it on the Monitor" if self.params.get("monitor") else "")
        if self.op == "lidar_connect":
            return "lidar_connect: connect the Livox lidar and its IMU (%s)" % self.params.get("lidar", "auto")
        if self.op == "imu_track_clear":
            return "imu_track_clear: clear the Monitor's IMU track and statistics (%s)" % self.who()
        if self.op == "imu_track_save":
            return "imu_track_save: save the Monitor's IMU track as %s (%s)" % (self.params.get("label", "track"), self.who())
        if self.op == "monitor":
            sel = self.params.get("selection") if isinstance(self.params.get("selection"), dict) else self.params
            return "monitor: show %s" % (sel.get("source", "the selection") if isinstance(sel, dict) else "the selection")
        return "%s (%s)" % (self.op, self.who())


@dataclass
class Dut:
    """What is under test. require_serial makes Run ask for (or scan) the serial number first."""
    name: str = ""                # e.g. "Apollo 2 shoulder actuator"
    part_number: str = ""         # e.g. "RB430-02"
    require_serial: bool = False


@dataclass
class Test:
    test_id: str
    name: str                     # short
    type: str = "sequential"
    steps: List[Step] = field(default_factory=list)
    description: str = ""         # detailed
    dut: Dut = field(default_factory=Dut)
    notes: str = ""               # kept for files written by 0.2.0
    version: str = ""             # the test's own version, set by its author ("1.2"); shown by AxonFleet beside the result
    criteria: List[Dict] = field(default_factory=list)   # pass / fail criteria on the analysis at the end: [{"metric", "min", "max"}] (imu_analysis.catalog)
    monitor: Dict = field(default_factory=dict)          # the Monitor selection applied when the test runs (gui_monitor_panel.MonitorPanel.selection; 0.8.79)

    def __post_init__(self):
        if self.notes and not self.description:
            self.description, self.notes = self.notes, ""

    def path(self) -> str:
        return os.path.join(tests_dir(), "%s.json" % self.test_id)

    def resolve_nodes(self, motor_ids: List[str]):
        """Set each step's node from its motor id, given the motor ids in the order of the system configuration the test runs with
        (node 1 is the first). A test that names its motors runs the same on any NIC order. Returns the motor ids it could not find."""
        missing = []
        for s in self.steps:
            if s.motor:
                if s.motor in motor_ids:
                    s.node = motor_ids.index(s.motor) + 1
                else:
                    missing.append(s.motor)
        return sorted(set(missing))

    def save(self):
        with open(self.path(), "w") as fh:
            d = {"test_id": self.test_id, "name": self.name, "description": self.description, "type": self.type, "version": self.version,
                 "dut": asdict(self.dut), "steps": [asdict(s) for s in self.steps]}
            if self.criteria:
                d["criteria"] = [dict(c) for c in self.criteria]
            if self.monitor:
                d["monitor"] = dict(self.monitor)
            json.dump(d, fh, indent=2)

    @classmethod
    def load(cls, path: str) -> "Test":
        with open(path) as fh:
            d = json.load(fh)
        dd = d.get("dut", {}) or {}
        return cls(test_id=d["test_id"], name=d.get("name", d["test_id"]), type=d.get("type", "sequential"),
                   description=d.get("description", d.get("notes", "")), version=str(d.get("version", "")), steps=[Step(**s) for s in d.get("steps", [])],
                   dut=Dut(name=dd.get("name", ""), part_number=dd.get("part_number", ""), require_serial=bool(dd.get("require_serial", False))),
                   criteria=[dict(c) for c in (d.get("criteria") or []) if isinstance(c, dict) and c.get("metric")],
                   monitor=dict(d.get("monitor")) if isinstance(d.get("monitor"), dict) else {})

    @classmethod
    def load_all(cls) -> Dict[str, "Test"]:
        out = {}
        for f in sorted(os.listdir(tests_dir())):
            if f.endswith(".json"):
                try:
                    t = cls.load(os.path.join(tests_dir(), f))
                    out[t.test_id] = t
                except Exception:
                    pass
        return out

    @staticmethod
    def next_id(existing: Dict[str, "Test"], prefix: str = "tR_B") -> str:
        """tR_B001 (rotary), tL_B001 (linear, a coupled pair included), t_B001 (both types): after the
        underscore, where the test runs: B a motor alone on the bench, A the arm, R the arm with the RCM fixture."""
        n = 1
        while ("%s%03d" % (prefix, n)) in existing:
            n += 1
        return "%s%03d" % (prefix, n)

    @staticmethod
    def id_prefix(steps, moves: Dict[str, Move], context: str = "B") -> str:
        """The id prefix for a test: motor-type letter from its moves (none when both types), then the context."""
        types = {moves[s.move_id].motor_type for s in steps if s.op in ("move", "coupled_move") and s.move_id in moves}
        head = "tL" if types == {"linear"} else ("tR" if types == {"rotary"} else ("t" if types else "tR"))
        return "%s_%s" % (head, (context or "B")[0].upper())

    def validate(self, moves: Dict[str, Move]) -> List[str]:
        errs = []
        if self.type not in TEST_TYPES:
            errs.append("unknown test type %r" % self.type)
        for i, s in enumerate(self.steps):
            if s.op not in OPS:
                errs.append("step %d: unknown op %r" % (i + 1, s.op))
            if s.op in ("move", "coupled_move") and s.move_id not in moves:
                errs.append("step %d: move %r not found" % (i + 1, s.move_id))
            if s.op == "sync" and not s.params.get("label"):
                errs.append("step %d: sync needs a label" % (i + 1))
        from . import imu_analysis as IA
        for i, c in enumerate(self.criteria):
            if c.get("metric") not in IA.UNITS:
                errs.append("criterion %d: unknown metric %r" % (i + 1, c.get("metric")))
            if c.get("min") is None and c.get("max") is None:
                errs.append("criterion %d: %s needs a min or a max" % (i + 1, c.get("metric")))
        return errs


# --------------------------------------------------------------------------- engine
@dataclass
class StepResult:
    index: int
    label: str
    status: str = "pending"      # pending | running | pass | fail | skipped | aborted
    t_start: float = 0.0
    t_end: float = 0.0
    detail: str = ""


class TestEngine:
    """Runs one Test in a thread against an AxonMaster (or an object with the same surface).
    The GUI supplies `motion` - a MotionRunner that knows how to execute a Move - so the engine
    stays independent of Tk."""

    def __init__(self, master_getter: Callable, motion, log: Callable[[str], None], group_of: Optional[Callable] = None, system_setup: Optional[Callable] = None,
                 imu_zero: Optional[Callable] = None, imu_track_clear: Optional[Callable] = None, metrics: Optional[Callable] = None,
                 monitor: Optional[Callable] = None, imu_track_save: Optional[Callable] = None, lidar_connect: Optional[Callable] = None,
                 imu_connect: Optional[Callable] = None):
        self.master_getter = master_getter      # returns the current AxonMaster or None
        self.motion = motion                     # MotionRunner (see gui.py)
        self.log = log
        self.group_of = group_of                 # node -> (member nodes, skew SI, offsets) for coupled steps; None = no coupling known
        self.system_setup = system_setup         # params -> (ok, detail): connect, load the system configuration, select every motor (the GUI)
        self.imu_zero = imu_zero                 # (node, params, abort) -> (ok, detail): zero the IMU's attitude where it is and reset the Analyze track (the GUI's Sensors page)
        self.imu_track_clear = imu_track_clear   # (node, params) -> (ok, detail): clear the Monitor's IMU tracks and start its statistics over (the GUI)
        self.imu_track_save = imu_track_save     # (node, params, path_fn) -> (ok, detail): save the Monitor's IMU track to a file of the run (the GUI, 0.8.97)
        self.imu_connect = imu_connect           # (node, params, abort) -> (ok, detail): connect the VN-100 on USB and, asked to, open the Monitor on it (the GUI, 0.8.113)
        self.lidar_connect = lidar_connect       # (node, params, abort) -> (ok, detail): connect the Livox lidar (simulated or real) so its IMU can be zeroed and monitored (the GUI, 0.8.103)
        self.monitor = monitor                   # (node, params) -> (ok, detail): the Monitor shows the step's selection (the GUI, 0.8.81)
        self.metrics_fn = metrics                # (engine) -> {metric: value}: the analysis at the end of the run, for the test's criteria (the GUI)
        self.metrics = {}                        # what it returned
        self.criteria_results = []               # imu_analysis.evaluate's rows
        self.node_params = None                  # node -> dict: the motor's saved home set (speeds, ff) and mode-5 gains; a step's own params override
        self._barriers = {}                      # sync label -> {"expected": set, "arrived": {node: t}}
        self._barrier_lock = threading.Lock()
        self.results: List[StepResult] = []
        self.running = False
        self.abort = threading.Event()
        self.thread: Optional[threading.Thread] = None
        self.test: Optional[Test] = None
        self.outcome = ""
        self.result_path = ""
        self.csv_path = ""
        self.dut_serial = ""
        self.started_str = ""
        self.run_base = ""                                                   # 0.8.97: <start stamp>_<serial>, the stem of every file of the run
        self.run_no = 0
        self.run_dir = ""                                                    # the run's folder once renamed _PASSED / _FAILED (0.8.98)
        self.duration_s = 0.0

    # ---- control ----
    def start(self, test: Test, moves: Dict[str, Move], dut_serial: str = ""):
        if self.running:
            return False
        self.dut_serial = dut_serial
        errs = test.validate(moves)
        if errs:
            self.log("test %s not run: %s" % (test.test_id, "; ".join(errs)))
            return False
        self.test, self.moves = test, moves
        self.results = [StepResult(i, s.label()) for i, s in enumerate(test.steps)]
        self._barriers = {}
        for s in test.steps:                     # who is expected at each checkpoint: every node with a sync of that label
            if s.op == "sync":
                self._barriers.setdefault(s.params.get("label", ""), {"expected": set(), "arrived": {}})["expected"].add(s.node)
        self.abort.clear()
        # 0.8.97: every file of the run is <start stamp>_<serial>_<what>_<run no>.<ext> in test_results/ (the test id stands in for a
        # serial the test does not ask for); the report's name is fixed when the test starts (the session recording uses it)
        self.run_no = next_run_no(); self.run_dir = ""
        self.run_base = "%s_%s" % (time.strftime("%Y%m%d_%H%M%S"), _safe(dut_serial) if dut_serial else _safe(test.test_id))
        self.csv_path = self.run_file("report", "csv")
        self.result_path = ""
        self.running = True
        self.outcome = "running"
        self.thread = threading.Thread(target=self._run, name="test-engine", daemon=True)
        self.thread.start()
        return True

    def stop(self):
        self.abort.set()

    # ---- execution ----
    def _kicker(self):
        """Feed every bus's deadman for the whole run, whatever a step is doing: the active master and
        the master of every node the test names."""
        nodes = sorted({s.node for s in self.test.steps}) if self.test else []
        while self.running:
            seen = set()
            m = self.master_getter()
            if m is not None:
                m.kick(); seen.add(id(m))
            for n in nodes:
                try:
                    mm = self.motion.get_master(n)
                except Exception:
                    mm = None
                if mm is not None and id(mm) not in seen:
                    mm.kick(); seen.add(id(mm))
            time.sleep(0.1)

    def _run(self):
        t = self.test
        t0 = time.monotonic()
        self._t0 = t0
        self.started_str = time.strftime("%Y-%m-%d %H:%M:%S")
        self.log("TEST %s '%s' (%s) started" % (t.test_id, t.name, t.type))
        threading.Thread(target=self._kicker, daemon=True).start()
        try:
            if t.type == "sequential":
                for i, s in enumerate(t.steps):
                    if self.abort.is_set():
                        self._mark_rest(i, "aborted"); break
                    self._exec(i, s, wait=True)
                    if self.results[i].status == "fail":
                        self._mark_rest(i + 1, "skipped")
                        self._release_nodes({x.node for x in t.steps}, "step %d failed" % (i + 1)); break
            elif t.type == "parallel":
                # the setup steps (system: connect, configuration, select; imu_zero: the IMU zeroed while nothing moves) run first,
                # in file order, before any node list starts
                setup_fail = False
                for i, s in enumerate(t.steps):
                    if s.op in SETUP_OPS and not setup_fail:
                        self._exec(i, s, wait=True)
                        if self.results[i].status == "fail":
                            setup_fail = True
                if setup_fail:
                    self._mark_rest(0, "skipped", only_pending=True)
                    raise StopIteration
                # one sequential list per node, the nodes running at the same time
                by_node = {}
                for i, s in enumerate(t.steps):
                    if s.op in SETUP_OPS:
                        continue
                    by_node.setdefault(s.node, []).append(i)
                def run_list(idxs):
                    for i in idxs:
                        if self.abort.is_set():
                            self.results[i].status = "aborted"; continue
                        self._exec(i, t.steps[i], True)
                        if self.results[i].status == "fail":
                            for j in idxs[idxs.index(i) + 1:]:
                                self.results[j].status = "skipped"
                            self._release_nodes({t.steps[j].node for j in idxs}, "step %d failed" % (i + 1))
                            break
                threads = [threading.Thread(target=run_list, args=(idxs,), daemon=True) for idxs in by_node.values()]
                for th in threads:
                    th.start()
                for th in threads:
                    th.join()
            elif t.type == "timed":
                # the setup steps (system, imu_zero) run first, in file order; the clock for the timed steps starts after them
                for i, s in enumerate(t.steps):
                    if s.op in SETUP_OPS:
                        self._exec(i, s, wait=True)
                        if self.results[i].status == "fail":
                            self._mark_rest(0, "skipped", only_pending=True)
                            raise StopIteration
                t0 = time.monotonic(); self._t0 = t0
                order = sorted((i for i in range(len(t.steps)) if t.steps[i].op not in SETUP_OPS), key=lambda i: t.steps[i].start_s)
                threads = []
                for i in order:
                    s = t.steps[i]
                    while time.monotonic() - t0 < s.start_s and not self.abort.is_set():
                        time.sleep(0.01)
                    if self.abort.is_set():
                        self._mark_rest(0, "aborted", only_pending=True); break
                    th = threading.Thread(target=self._exec, args=(i, s, True), daemon=True); th.start(); threads.append(th)
                for th in threads:
                    th.join()
                if any(r.status == "fail" for r in self.results):
                    self._release_nodes({x.node for x in t.steps}, "a timed step failed")
        except StopIteration:
            pass                                             # the system step failed: nothing else runs
        except Exception as e:
            self.log("test engine error: %s" % e)
        finally:
            if self.abort.is_set():
                self._release_nodes({x.node for x in t.steps}, "test stopped")
            self._judge_criteria(t)
            fails = [r for r in self.results if r.status == "fail"]
            aborted = any(r.status == "aborted" for r in self.results) or self.abort.is_set()
            self.outcome = "ABORTED" if aborted else ("FAIL" if fails else "PASS")
            self.duration_s = time.monotonic() - t0
            self.log("TEST %s %s in %.1f s" % (t.test_id, self.outcome, time.monotonic() - t0))
            self._write_result(t, t0)
            self.running = False                                 # last: whoever sees the run end finds the outcome and the result file written (0.8.79)

    def _judge_criteria(self, t: Test):
        """The test's pass / fail criteria, judged on the analysis at the end of the run: each becomes a result row of its own after the
        steps (pass / fail with the value and the bound), so the report and the outcome carry them. Skipped when the run was aborted."""
        self.metrics = {}; self.criteria_results = []
        if not t.criteria or self.abort.is_set():
            return
        from . import imu_analysis as IA
        bad = next((r for r in self.results if r.status == "fail"), None)
        if bad is not None:                                      # 0.8.119: a run that stopped has no figures worth judging - one cause, one failed row
            base = len(self.results); now = time.monotonic()     # (a drive fault's drop passed g-force minimums; an IMU that never connected failed all of its own)
            why = "not judged: the run stopped at step %d (%s)" % (bad.index + 1, str(bad.label).split(":")[0].split(" (")[0])
            for k, c in enumerate(t.criteria):
                self.results.append(StepResult(base + k, "criterion: %s%s" % (("%s - " % c["imu"]) if c.get("imu") else "", IA.LABELS.get(c.get("metric", ""), c.get("metric", ""))), "skipped", now, now, why))
            self.log("  criteria: " + why)
            return
        try:
            self.metrics = dict(self.metrics_fn(self)) if self.metrics_fn is not None else {}
        except Exception as e:
            self.log("analysis at the end of the test failed: %s" % e); self.metrics = {}
        self.criteria_results = IA.evaluate(t.criteria, self.metrics)
        base = len(self.results); now = time.monotonic()
        for k, c in enumerate(self.criteria_results):
            r = StepResult(base + k, "criterion: %s%s" % (("%s - " % c["imu"]) if c.get("imu") else "", IA.LABELS.get(c["metric"], c["metric"])), "pass" if c["ok"] else "fail", now, now, c["text"])
            self.results.append(r)
            self.log("  criterion %d: %s %s" % (k + 1, r.status.upper(), c["text"]))

    def _release_nodes(self, nodes, why: str):
        """A step failed or the test was stopped: the motors of these nodes (and their coupled groups) come down
        through the runner's soft release, in parallel. Nothing is cut; E-STOP is the only hard stop."""
        want = set()
        for n in nodes:
            want.add(int(n))
            if self.group_of is not None:
                try:
                    info = self.group_of(int(n))
                    if len(info[0]) >= 2:
                        want.update(int(x) for x in info[0])
                except Exception:
                    pass
        masters = []
        for n in sorted(want):
            try:
                m = self.motion.get_master(n)
            except Exception:
                m = None
            if m is not None and m not in masters:
                masters.append(m)
        if masters and hasattr(self.motion, "release_on_failure"):
            try:
                self.motion.release_on_failure(masters, why)
            except Exception as e:
                self.log("%s: release failed (%s)" % (why, e))

    def _mark_rest(self, start, status, only_pending=False):
        for r in self.results[start:]:
            if not only_pending or r.status == "pending":
                r.status = status

    def _run_move_step(self, mo, s: Step):
        """move / coupled_move with the step's node and duration (the move file's own node and timeout are only
        defaults); coupled_move runs on the node's group."""
        from dataclasses import replace
        mv = replace(self.moves[s.move_id], node=s.node)
        if s.duration_s and s.duration_s > 0:
            mv = replace(mv, timeout_s=float(s.duration_s))
        if s.op == "coupled_move":
            if self.group_of is None:
                return False, "no coupled groups are configured"
            info = self.group_of(s.node)
            members, skew = list(info[0]), info[1]
            offsets = info[2] if len(info) > 2 else {}
            if not members or len(members) < 2:
                return False, "node %d is not in a coupled group" % s.node
            mv_phase = float(getattr(mv, "phase_s", 0.0) or 0.0) if mv.kind in ("sine", "sweep") else 0.0
            if mv_phase > 0:
                offsets = {n: (d, mv_phase) for n, (d, ph) in offsets.items()}
            return mo.run_coupled_move(replace(mv, node=members[0]), members, skew, self.abort, offsets)
        return mo.run_move(mv, self.abort)

    @staticmethod
    def _fmt_params(p: Dict) -> str:
        keys = ("fast", "slow", "slow_zone", "center", "ff", "kp", "kd", "hold", "tolerance", "center_tolerance", "search_force", "speed")
        return "{" + ", ".join(("%s %g" % (k, p[k])) if isinstance(p[k], (int, float)) and not isinstance(p[k], bool) else ("%s %s" % (k, p[k])) for k in keys if k in p) + "}"

    def _exec(self, i: int, s: Step, wait: bool):
        r = self.results[i]
        r.status, r.t_start = "running", time.monotonic()
        self.log("  step %d: %s" % (i + 1, r.label))
        from .trace import trace
        trace("step %d start: %s" % (i + 1, s.label()))
        try:
            ok, detail = self._do(s)
            r.status, r.detail = ("pass" if ok else "fail"), detail
        except Exception as e:
            r.status, r.detail = "fail", str(e)
            trace("step %d raised: %r" % (i + 1, e))
        r.t_end = time.monotonic()
        trace("step %d end: %s %s" % (i + 1, r.status, (r.detail or "")[:80]))
        self.log("  step %d: %s %s" % (i + 1, r.status.upper(), r.detail))

    def _wait(self, cond: Callable[[], bool], timeout_s: float, what: str):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            if self.abort.is_set():
                return False, "aborted"
            if cond():
                return True, ""
            time.sleep(0.02)
        return False, "%s: timed out after %.1f s" % (what, timeout_s)

    def _do(self, s: Step):
        mo = self.motion
        if s.op == "system":
            if self.system_setup is None:
                return False, "the system step needs the GUI (connect, load the configuration, select every motor)"
            return self.system_setup(dict(s.params))
        if s.op == "connect":
            return mo.connect()
        if s.op == "imu_zero":
            # reset the IMU to the origin: its attitude reads 0 / 0 / 0 where it is now (the zero stored in the IMU) and the Analyze
            # window's velocity / position track and g-force statistics start over. params: imu = "any" (the board IMU of this step's
            # node, else the first board IMU, else a VN-100 on USB, else the simulated one) | "node" | "usb" | "sim"; hold_s (1.5)
            if self.imu_zero is None:
                return False, "the imu_zero step needs the GUI (the Sensors page)"
            return self.imu_zero(s.node, dict(s.params), self.abort)
        if s.op == "imu_connect":
            # connect an IMU for the test (0.8.113). params: imu = "usb" (the VectorNav VN-100 on a USB serial adapter: found on the USB
            # ports by itself, or on `port` at `baud`); serial = the serial number it must have (the step fails on another sensor);
            # rate_hz (40); monitor = true, or a Monitor selection without its source ({"group", "signals", "window_s", "track_mode"}):
            # the Monitor window is opened on this IMU, which is then recorded for the run. Under --sim the simulated VN-100 stands in.
            if self.imu_connect is None:
                return False, "the imu_connect step needs the GUI"
            return self.imu_connect(s.node, dict(s.params), self.abort)
        if s.op == "lidar_connect":
            # connect the Livox Mid-360 and its IMU (0.8.103). params: lidar = "sim" (the simulated lidar, riding the robot's chain) |
            # "real" (the lidar on the network) | "auto" (the simulated one under --sim, else the real one); lidar_ip / host_ip (else
            # the system configuration's lidars.livox, else the settings file); mount = {"mount_mm": [x, y, z], "mount_rpy_deg":
            # [roll, pitch, yaw]}: the IMU's mount the test runs with, put into the robot model (robot_model.imus.livox)
            if self.lidar_connect is None:
                return False, "the lidar_connect step needs the GUI"
            return self.lidar_connect(s.node, dict(s.params), self.abort)
        if s.op == "imu_track_clear":
            # clear the Analyze window's IMU tracks (the kept ones too) and start its velocity / position and g-force statistics
            # over - between a home and the moves under test, say; the IMU's own zero is not touched
            if self.imu_track_clear is None:
                return False, "the imu_track_clear step needs the GUI (the Analyze window)"
            return self.imu_track_clear(s.node, dict(s.params))
        if s.op == "imu_track_save":
            # the track since the last imu_zero / imu_track_clear goes to test_results/<run>_<label>_<NNN>.<ext>, the Settings page's
            # format - the homing's track, the moves' track, each under its own name (0.8.97)
            if self.imu_track_save is None:
                return False, "the imu_track_save step needs the GUI (the Monitor)"
            return self.imu_track_save(s.node, dict(s.params), lambda label, ext: self.run_file(label + "_track", ext))
        if s.op == "monitor":
            # the Monitor switches to the step's selection (params["selection"], as the Monitor's Save to Test writes it, or the params
            # themselves): the linear motor's signals for its steps, the rotary's for its, All motors at the end (0.8.81)
            if self.monitor is None:
                return False, "the monitor step needs the GUI"
            return self.monitor(s.node, dict(s.params))
        if s.op == "select":
            return mo.select(s.node)
        if s.op == "limits":
            return mo.apply_limits(s.params, s.node)
        if s.op in ("enable", "disable"):
            # a coupled group is enabled and disabled as one: the step's node first, then the rest
            members = []
            if self.group_of is not None:
                members = list(self.group_of(s.node)[0])
            nodes = [s.node] + [n for n in (members or []) if n != s.node]
            details = []
            for n in nodes:
                # the hold after an enable uses the motor's saved gains and gravity ff unless the step names its own
                pr = dict(self.node_params(n) or {}) if (self.node_params and s.op == "enable") else {}
                pr.update(s.params or {})
                if s.op == "enable":
                    self.log("enable (node %d): effective params %s" % (n, self._fmt_params(pr)))
                ok, detail = (mo.enable(n, hold=bool(pr.get("hold", True)), kp=pr.get("kp"), kd=pr.get("kd"), ff=float(pr.get("ff", 0.0) or 0.0)) if s.op == "enable" else mo.disable(n))
                details.append(detail if len(nodes) == 1 else "node %d: %s" % (n, detail))
                if not ok:
                    if len(nodes) > 1:
                        # undo on failure so the group is never half enabled
                        for d in nodes:
                            if d != n:
                                mo.disable(d)
                        details.append("coupled group not left half enabled")
                    return False, "; ".join(details)
            mo.set_node(s.node)
            return True, "; ".join(details) + (" (coupled group)" if len(nodes) > 1 else "")
        if s.op == "hold":
            # every member of the node's coupled group holds, each at its own saved gains and gravity ff
            nodes = [s.node]
            if self.group_of is not None:
                info = self.group_of(s.node)
                if len(info[0]) >= 2:
                    nodes = list(info[0])
            outs = []
            for n in nodes:
                pr = dict(self.node_params(n) or {}) if self.node_params else {}
                pr.update(s.params or {})
                ok, detail = mo.hold(pr.get("kp"), pr.get("kd"), n, ff=float(pr.get("ff", 0.0) or 0.0))
                outs.append("node %d: %s" % (n, detail))
                if not ok:
                    return False, "; ".join(outs)
            return True, "; ".join(outs)
        if s.op == "halt":
            return mo.halt(s.node)
        if s.op == "dwell":
            return mo.dwell(s.duration_s, self.abort)
        if s.op in ("find_center", "home"):
            # the motor's saved home set (speeds, gravity ff) and mode-5 gains come first; the step's own params win
            def pnode(n):
                base = dict(self.node_params(n) or {}) if self.node_params else {}
                base.update(s.params or {})
                return base
            params = pnode(s.node)
            self.log("%s (node %d): effective params %s" % (s.op, s.node, self._fmt_params(params)))
            # a coupled group homes as one (see find_center_coupled / home_coupled); the step's node names it
            if self.group_of is not None:
                info = self.group_of(s.node)
                members, skew = list(info[0]), info[1]
                if len(members) >= 2:
                    if s.op == "find_center":
                        # a coupled pair shares its load: the centre is accepted within 3 mm / 1.5 deg, as the Find Home button does
                        by_node = {}
                        for n in members:
                            pn = pnode(n)
                            lin = (mo.get_master(n).motor_type == "linear") if mo.get_master(n) is not None else True
                            pn.setdefault("center_tolerance", 3.0 if lin else 1.5)
                            by_node[n] = pn
                        return mo.find_center_coupled(members, params, skew, self.abort, params_by_node=by_node)
                    return mo.home_coupled(members, params, skew, self.abort, info[2] if len(info) > 2 else {})
            if s.op == "find_center":
                return mo.find_center(s.node, params, self.abort)
            return mo.home(s.node, params, self.abort)
        if s.op == "deenergize":
            nodes = [s.node]
            if self.group_of is not None:
                members = list(self.group_of(s.node)[0])
                if len(members) >= 2:
                    nodes = [s.node] + [n for n in members if n != s.node]
            if len(nodes) == 1:
                return mo.deenergize(s.params, s.node)
            res = [(n, mo.deenergize(s.params, n)) for n in nodes]        # the whole coupled group
            ok = all(r[0] for _, r in res)
            return ok, "; ".join("node %d: %s" % (n, r[1]) for n, r in res) + " (coupled group)"
        if s.op == "move":
            return self._run_move_step(mo, s)
        if s.op in ("move", "coupled_move") and not (s.params or {}).get("must_reach", True):
            # a park against a hard stop: the ramp runs, wherever it ends is fine, and the joint keeps holding there
            ok, detail = self._run_move_step(mo, s)
            if not ok and ("did not reach" in detail or "outside" in detail):
                return True, "parked (not judged on position): %s" % detail
            return ok, detail
        if s.op == "coupled_move":
            return self._run_move_step(mo, s)
        if s.op == "sync":
            return self._sync(s)
        return False, "unknown op %s" % s.op

    def _sync(self, s: Step):
        """Strategy 1 (barrier) in a parallel test; a timestamped checkpoint (strategy 2) otherwise."""
        label = s.params.get("label", "")
        t_now = time.monotonic() - self._t0
        if self.test.type != "parallel":
            late = t_now - s.start_s if self.test.type == "timed" else 0.0
            return True, "checkpoint '%s' at %.3f s%s" % (label, t_now, (" (%.3f s after its start_s)" % late) if self.test.type == "timed" else "")
        b = self._barriers.get(label)
        if not b:
            return False, "unknown sync label %r" % label
        with self._barrier_lock:
            b["arrived"][s.node] = t_now
        timeout = float(s.params.get("timeout_s", 30.0))
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.abort.is_set():
                return False, "aborted at sync '%s'" % label
            with self._barrier_lock:
                if b["expected"] <= set(b["arrived"]):
                    ts = [b["arrived"][n] for n in b["expected"]]
                    return True, "sync '%s': %d node(s) met, spread %.3f s (node %d first at %.3f s)" % (
                        label, len(ts), max(ts) - min(ts), min(b["arrived"], key=b["arrived"].get), min(ts))
            time.sleep(0.005)
        with self._barrier_lock:
            missing = sorted(b["expected"] - set(b["arrived"]))
        return False, "sync '%s': node(s) %s did not arrive within %.1f s" % (label, ", ".join(str(n) for n in missing), timeout)

    def run_file(self, what: str, ext: str) -> str:
        """A file of this run: test_results/<start stamp>_<serial>_<what>_<NNN>.<ext> (0.8.97)."""
        if not getattr(self, "run_base", ""):
            self.run_no = getattr(self, "run_no", 0) or next_run_no()
            self.run_base = "%s_%s" % (time.strftime("%Y%m%d_%H%M%S"), _safe(self.dut_serial) if self.dut_serial else _safe(self.test.test_id if self.test else "test"))
        return run_file_name(self.run_base, what, self.run_no, ext, getattr(self, "run_dir", "") or None)

    def _mark_run_folder(self, outcome: str):
        """The run's folder gets _PASSED / _FAILED appended once the outcome is known (0.8.98); the files written after that (the
        status log, the IMU log, the motors' recordings) land in the renamed folder through run_file."""
        try:
            cur = getattr(self, "run_dir", "") or os.path.join(results_dir(), "%s_%03d" % (self.run_base, self.run_no))
            if not os.path.isdir(cur) or cur.endswith("_PASSED") or cur.endswith("_FAILED"):
                return
            new = cur + ("_PASSED" if outcome == "PASS" else "_FAILED")
            os.rename(cur, new)
            self.run_dir = new
            self.csv_path = os.path.join(new, os.path.basename(self.csv_path)) if self.csv_path else self.csv_path
            self.result_path = os.path.join(new, os.path.basename(self.result_path)) if self.result_path else self.result_path
        except Exception as e:
            self.log("run folder not renamed: %s" % e)

    def _write_result(self, t: Test, t0: float):
        path = self.run_file("report", "json")
        # CSV report: header block then one row per step
        self.csv_path = self.run_file("report", "csv")
        try:
            import csv
            with open(self.csv_path, "w", newline="") as fh:
                w = csv.writer(fh)
                w.writerow(["test_id", t.test_id]); w.writerow(["name", t.name]); w.writerow(["description", t.description])
                w.writerow(["dut_name", t.dut.name]); w.writerow(["dut_part_number", t.dut.part_number]); w.writerow(["dut_serial", self.dut_serial])
                w.writerow(["type", t.type]); w.writerow(["started", self.started_str]); w.writerow(["duration_s", "%.2f" % (time.monotonic() - t0)])
                w.writerow(["outcome", self.outcome]); w.writerow([])
                w.writerow(["step", "label", "status", "t_start_s", "t_end_s", "detail"])
                for r in self.results:
                    w.writerow([r.index + 1, r.label, r.status.upper(), ("%.3f" % (r.t_start - t0)) if r.t_start else "", ("%.3f" % (r.t_end - t0)) if r.t_end else "", r.detail])
        except Exception as e:
            self.log("CSV report not written: %s" % e)
        with open(path, "w") as fh:
            json.dump({"test_id": t.test_id, "name": t.name, "description": t.description, "type": t.type, "outcome": self.outcome, "version": t.version,
                       "dut": {"name": t.dut.name, "part_number": t.dut.part_number, "serial": self.dut_serial},
                       "started": self.started_str, "duration_s": round(time.monotonic() - t0, 2),
                       "steps": [{"index": r.index, "label": r.label, "status": r.status, "detail": r.detail,
                                  "t_start_s": round(r.t_start - t0, 3) if r.t_start else None,
                                  "t_end_s": round(r.t_end - t0, 3) if r.t_end else None} for r in self.results],
                       "criteria": self.criteria_results, "metrics": {k: (round(v, 6) if isinstance(v, float) else v) for k, v in self.metrics.items()}}, fh, indent=2)
        self.result_path = path
        self._mark_run_folder(self.outcome)
        self.log("report written to %s (.csv/.json)" % self.csv_path)
