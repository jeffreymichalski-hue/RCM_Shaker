"""Coupled motors and synchronization, on simulated buses:
  - a coupled move on two linears: the follower mirrors the leader within the skew limit
  - the skew guard: a follower that cannot keep up (held) trips the guard and both are disabled
  - strategy 1: a parallel test with a sync barrier - the fast node waits for the slow one
  - strategy 2: a timed test with sync checkpoints - both nodes start on one schedule"""
import sys, os, time, threading
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from src.master import AxonMaster
from test_sim_backend import SimBackend
from src.motion import Move
from src.testplan import Test, Step, TestEngine
from src.runner import MotionRunner
from src import axon_defs as D

LIM_L = {"max_kp": 1e6, "max_kd": 1e4, "max_spring_nm": 1e6, "max_motor_current_a": 1e3, "max_velocity_radps": 10}


def setup(logs):
    masters = []
    for name in ("sim-linear-a", "sim-linear-b"):
        m = AxonMaster(SimBackend(linear=True), log=logs.append); m.bus_name = name; m.multi_bus = True; m.open_and_scan(); masters.append(m)
    r = MotionRunner(lambda node=None: masters[(node or 1) - 1], lambda: masters[0], logs.append)
    for n in (1, 2):
        assert r.select(n)[0] and r.apply_limits(LIM_L, n)[0] and r.enable(n)[0]
        t0 = time.time()
        while not (masters[n - 1].status_word & D.SW_OPERATION_ENABLED) and time.time() - t0 < 5:
            time.sleep(0.05)
        assert masters[n - 1].status_word & D.SW_OPERATION_ENABLED
        assert r.hold(20000.0, 300.0, n)[0]
    # a center for each node (a ramp is defined from the center): the simulators start at 0
    from src.motion import NodeCal
    for n in (1, 2):
        c = r._cal(n); c.center_rad = masters[n - 1].position() or 0.0; c.stop_neg_rad = c.center_rad - 0.034; c.stop_pos_rad = c.center_rad + 0.034
        c.motor_type = "linear"; c.serial = r._unit_id(n)
    return masters, r


def test_coupled_move():
    logs = []; masters, r = setup(logs)
    try:
        # a ramp (a step is a target jump: the members would see a transient skew of a few mm even on identical sims)
        mv = Move("L01", "ramp +8 mm", kind="ramp", node=1, motor_type="linear", units="mm", target=8.0, speed=20.0, accel=100.0, plus_limit=30, minus_limit=30, timeout_s=6, tolerance=0.5, kp=20000, kd=300)
        p0 = [m.position() for m in masters]
        ok, detail = r.run_coupled_move(mv, [1, 2], 0.0015, threading.Event())      # 1.5 mm skew limit
        assert ok, detail
        moved = [(m.position() - p) * 1000 for m, p in zip(masters, p0)]
        assert abs(moved[0] - moved[1]) < 0.6, moved
        print("coupled ramp: leader %.2f mm, follower %.2f mm (%s)" % (moved[0], moved[1], detail))
        # the guard: the follower is pinned (its backend stalls) so it cannot follow a 10 mm step
        # pin by giving the follower an impossible, held target each cycle through a competing thread
        stop = threading.Event()
        def hold_back():
            p = masters[1].position()
            while not stop.is_set():
                masters[1].set_targets(position_rad=p, velocity_radps=0.0); time.sleep(0.002)
        th = threading.Thread(target=hold_back, daemon=True); th.start()
        mv2 = Move("L02", "step +10 mm", kind="step", node=1, motor_type="linear", units="mm", amplitude=10.0, plus_limit=30, minus_limit=30, timeout_s=4, tolerance=0.5, kp=20000, kd=300)
        engine_abort = threading.Event()
        ok, detail = r.run_coupled_move(mv2, [1, 2], 0.0015, engine_abort)
        stop.set(); th.join(1)
        assert not ok and "skew" in detail, (ok, detail)
        assert not engine_abort.is_set(), "a guard trip must fail the step, not abort the test (operator Stop is the only abort)"
        # the members now come down through the soft release (lower, ramp Kp/ff out, ramp Kd out): a few seconds
        for _ in range(120):
            time.sleep(0.1)
            if not (masters[0].status_word & D.SW_OPERATION_ENABLED) and not (masters[1].status_word & D.SW_OPERATION_ENABLED):
                break
        assert not (masters[0].status_word & D.SW_OPERATION_ENABLED) and not (masters[1].status_word & D.SW_OPERATION_ENABLED), "both members must be disabled (after the soft release)"
        print("skew guard: %s" % detail)
    finally:
        for m in masters:
            m.stop()


def test_sync_strategies():
    logs = []; masters, r = setup(logs)
    try:
        moves = {"S1": Move("S1", "step +3 mm", kind="step", node=1, motor_type="linear", units="mm", amplitude=3.0, plus_limit=30, minus_limit=30, timeout_s=3, tolerance=0.5, kp=20000, kd=300),
                 "S2": Move("S2", "step +3 mm", kind="step", node=2, motor_type="linear", units="mm", amplitude=3.0, plus_limit=30, minus_limit=30, timeout_s=3, tolerance=0.5, kp=20000, kd=300)}
        eng = TestEngine(lambda: masters[0], r, logs.append)
        # strategy 1: node 1 arrives at the barrier after a 1.5 s dwell, node 2 at once; both leave together
        par = Test("P1", "barrier", type="parallel", steps=[
            Step("dwell", 1, duration_s=1.5), Step("sync", 1, params={"label": "A", "timeout_s": 10}), Step("move", 1, move_id="S1"),
            Step("sync", 2, params={"label": "A", "timeout_s": 10}), Step("move", 2, move_id="S2")])
        assert eng.start(par, moves)
        while eng.running: time.sleep(0.05)
        assert eng.outcome == "PASS", [(x.label, x.status, x.detail) for x in eng.results]
        res = {x.label: x for x in eng.results}
        s1, s2 = res["sync 'A' (node 1)"], res["sync 'A' (node 2)"]
        assert s2.t_end - s2.t_start > 1.2, "node 2 should have waited at the barrier for node 1"
        assert abs(res["move S1 (node 1)"].t_start - res["move S2 (node 2)"].t_start) < 0.1, "the moves must leave the barrier together"
        print("barrier: node 2 waited %.2f s; moves started %.3f s apart; %s" % (s2.t_end - s2.t_start, abs(res["move S1 (node 1)"].t_start - res["move S2 (node 2)"].t_start), s1.detail))
        # strategy 2: one clock - both moves at start_s 1.0, checkpoints at 0.5
        tim = Test("T1", "one clock", type="timed", steps=[
            Step("sync", 1, start_s=0.5, params={"label": "c"}), Step("sync", 2, start_s=0.5, params={"label": "c"}),
            Step("move", 1, start_s=1.0, move_id="S1"), Step("move", 2, start_s=1.0, move_id="S2")])
        assert eng.start(tim, moves)
        while eng.running: time.sleep(0.05)
        assert eng.outcome == "PASS", [(x.label, x.status, x.detail) for x in eng.results]
        res = {x.label: x for x in eng.results}
        assert abs(res["move S1 (node 1)"].t_start - res["move S2 (node 2)"].t_start) < 0.05
        print("one clock: moves started %.3f s apart; %s" % (abs(res["move S1 (node 1)"].t_start - res["move S2 (node 2)"].t_start), res["sync 'c' (node 1)"].detail))
    finally:
        for m in masters:
            m.stop()


def test_coupled_delta_phase():
    """A follower holds a position delta ahead of the leader, and lags it by a phase on a sine,
    while the skew guard (which measures unintended skew only) stays quiet."""
    logs = []; masters, r = setup(logs)
    try:
        c = [r._cal(n).center_rad for n in (1, 2)]
        # delta: a ramp with the follower 2 mm ahead -> it ends 2 mm further from its center than the leader is from its
        mv = Move("L03", "ramp +6 mm", kind="ramp", node=1, motor_type="linear", units="mm", target=6.0, speed=20.0, accel=100.0, plus_limit=30, minus_limit=30, timeout_s=6, tolerance=0.5, kp=20000, kd=300)
        ok, detail = r.run_coupled_move(mv, [1, 2], 0.0015, threading.Event(), {2: (0.002, 0.0)})
        assert ok, detail
        rel = [(masters[i].position() - c[i]) * 1000 for i in (0, 1)]
        assert abs((rel[1] - rel[0]) - 2.0) < 0.4, rel
        print("delta: leader %+.2f mm, follower %+.2f mm from their centers (delta 2.0 mm held, guard quiet)" % (rel[0], rel[1]))
        # phase: a 1 s sine with the follower 0.25 s behind: a quarter period, so the follower sits near its
        # center while the leader is at a peak - a 5 mm "skew" that is intended and must not trip a 1.5 mm guard
        mv2 = Move("L04", "sine 5 mm", kind="sine", node=1, motor_type="linear", units="mm", amplitude=5.0, period_s=1.0, duration_s=2.0, plus_limit=30, minus_limit=30, timeout_s=6, tolerance=0.5, kp=20000, kd=300)
        samples = []
        stop = threading.Event()
        def watch():
            while not stop.is_set():
                samples.append(((masters[0].position() - c[0]) * 1000, (masters[1].position() - c[1]) * 1000)); time.sleep(0.01)
        th = threading.Thread(target=watch, daemon=True); th.start()
        ok, detail = r.run_coupled_move(mv2, [1, 2], 0.0015, threading.Event(), {2: (0.0, 0.25)})
        stop.set(); th.join(1)
        assert ok, detail
        gap = max(abs(a - b) for a, b in samples[30:])
        assert gap > 2.5, "the follower should have lagged the leader by a visible amount, max gap %.2f mm" % gap
        assert all(m.status_word & D.SW_OPERATION_ENABLED for m in masters), "the guard must not trip on an intended phase lag"
        print("phase: max leader/follower gap %.1f mm during the sine with 0.25 s lag; guard quiet, both still enabled" % gap)
    finally:
        for m in masters:
            m.stop()


def test_coupled_home():
    """Find Home on a coupled group: the leader searches, the follower mirrors and is given the
    leader's travel about where it sits at the leader's center; Go Home then returns both, the
    follower with its delta."""
    logs = []; masters, r = setup(logs)
    try:
        from src.syscfg import home_params
        hp = home_params("linear", None)
        ok, detail = r.find_center_coupled([1, 2], hp, 0.0015, threading.Event())
        assert ok, detail
        c1, c2 = r.nodes[1], r.nodes[2]
        assert c1.travel_rad and c2.travel_rad and abs(c1.travel_rad - c2.travel_rad) < 0.002, (c1.travel_rad, c2.travel_rad)
        for i in (0, 1):
            assert abs((masters[i].position() - r.nodes[i + 1].center_rad)) * 1000 < 0.6, "member %d should be at its own center after the coupled Find Home" % (i + 1)
        print("coupled Find Home: both members found their own stops at once (travel %.1f / %.1f mm) and sit at their centers" % (c1.travel_rad * 1000, c2.travel_rad * 1000))
        # move both away, then Go Home with a 2 mm delta on the follower
        mv = Move("L05", "ramp +5 mm", kind="ramp", node=1, motor_type="linear", units="mm", target=5.0, speed=20.0, accel=100.0, plus_limit=30, minus_limit=30, timeout_s=6, tolerance=0.5, kp=20000, kd=300)
        assert r.run_coupled_move(mv, [1, 2], 0.0015, threading.Event())[0]
        ok, detail = r.home_coupled([1, 2], {"speed": 30.0, "tolerance": 0.5}, 0.0015, threading.Event(), {2: (0.002, 0.0)})
        assert ok, detail
        rel = [(masters[i].position() - r.nodes[i + 1].center_rad) * 1000 for i in (0, 1)]
        assert abs(rel[0]) < 0.6 and abs(rel[1] - 2.0) < 0.6, rel
        print("coupled Go Home: leader %+.2f mm, follower %+.2f mm from their centers (delta 2.0 mm)" % (rel[0], rel[1]))
    finally:
        for m in masters:
            m.stop()


def test_coupled_enable_disable():
    """An enable or disable step on one member of a coupled group acts on the whole group."""
    logs = []
    masters = []
    for name in ("sim-linear-a", "sim-linear-b"):
        m = AxonMaster(SimBackend(linear=True), log=logs.append); m.bus_name = name; m.multi_bus = True; m.open_and_scan(); masters.append(m)
    r = MotionRunner(lambda node=None: masters[(node or 1) - 1], lambda: masters[0], logs.append)
    for n in (1, 2):
        assert r.select(n)[0] and r.apply_limits(LIM_L, n)[0]
    try:
        eng = TestEngine(lambda: masters[0], r, logs.append, group_of=lambda node: ([1, 2], 0.0015))
        t = Test("E1", "coupled enable", steps=[Step("enable", 1), Step("dwell", 1, duration_s=0.2), Step("disable", 2)])
        assert eng.start(t, {})
        while eng.running: time.sleep(0.05)
        assert eng.outcome == "PASS", [(x.label, x.status, x.detail) for x in eng.results]
        res = {x.label: x for x in eng.results}
        en = res["enable (node 1)"]; di = res["disable (node 2)"]
        assert "node 1" in en.detail and "node 2" in en.detail and "coupled group" in en.detail, en.detail
        assert "node 1" in di.detail and "node 2" in di.detail, di.detail
        t0 = time.time()
        while any(m.status_word & D.SW_OPERATION_ENABLED for m in masters) and time.time() - t0 < 3:
            time.sleep(0.05)
        assert not any(m.status_word & D.SW_OPERATION_ENABLED for m in masters), "a member is still enabled after a coupled disable"
        print("coupled enable/disable: the node-1 enable step enabled both members; the node-2 disable step disabled both")
    finally:
        for m in masters:
            m.stop()


if __name__ == "__main__":
    test_coupled_move(); test_coupled_delta_phase(); test_coupled_home(); test_sync_strategies(); test_coupled_enable_disable(); print("ok test_coupled_sync")


def test_a_host_stall_during_a_sine_is_reported_as_latency_not_motor_error():
    """0.8.100: the sine's tracking error is measured against the command the drive has had, not the one about to be sent. A host that
    stood still (the GUI process, 0.3 s in run 020) used to jump the command and read as a 13 mm 'tracking error' of a 10 mm sine - the
    motor had followed every command it was given. Now such a stall is counted and said in the detail, and the error stays the motor's."""
    logs = []; masters, r = setup(logs)
    try:
        mv = Move("L05", "sine 10 mm", kind="sine", node=1, motor_type="linear", units="mm", amplitude=10.0, period_s=1.0, duration_s=2.0, plus_limit=30, minus_limit=30, timeout_s=2.5, tolerance=0.5, kp=20000, kd=300)
        m = masters[0]
        real = m.position; t_begin = time.monotonic(); done = []; me = threading.get_ident()
        def slow():                                     # once, a second into the sine, the runner's loop stands 0.35 s (as a stalled host would);
            if not done and time.monotonic() - t_begin > 1.0 and threading.get_ident() == me:   # the cycle thread reads position() too: not it
                done.append(1); time.sleep(0.35)
            return real()
        m.position = slow
        ok, detail = r.run_move(mv, threading.Event())
        assert ok, detail
        assert "the host stood still 1 time(s)" in detail and "0.3" in detail, detail
        worst = float(detail.split("worst tracking error ")[1].split(" mm")[0])
        assert worst < 5.0, detail                         # the motor's own lag on a 10 mm, 1 s sine - not the 10-15 mm the command jumped
        assert any("counts as host latency" in l for l in logs)
        print(detail)
    finally:
        for m in masters:
            m.stop()
