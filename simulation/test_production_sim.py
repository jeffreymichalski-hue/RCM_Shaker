"""The shipped a2_rcm_production test on three simulated buses: its own move files and its own step order, the rotary and the coupled
linear pair stepping at the same time. The hardware-only steps (configuration, IMU, find home, park) are left out, and PRODUCTION_SIM_BLOCKS=n
runs only up to each list's n-th checkpoint (default 0 = the whole test).

    python3 -m pytest simulation/test_production_sim.py -s
    PRODUCTION_SIM_BLOCKS=10 python3 -m pytest simulation/test_production_sim.py -s
"""
import sys, os, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from src.master import AxonMaster
from test_sim_backend import SimBackend
from src.motion import Move
from src.testplan import Test, Step, TestEngine
from src.runner import MotionRunner
from src import motion, testplan

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SQUARE = ("mL_R005", "mL_R006", "mR_R005", "mR_R006")
SKIP = ("system", "imu_connect", "imu_zero", "imu_track_save", "imu_track_clear", "find_center", "home", "dwell", "enable")


def test_production_square_waves_on_simulated_buses(monkeypatch):
    monkeypatch.setattr(motion, "project_dir", lambda: ROOT); monkeypatch.setattr(testplan, "project_dir", lambda: ROOT)
    monkeypatch.chdir(ROOT)
    prod, moves = testplan.Test.load_all()["a2_rcm_production"], motion.Move.load_all()
    limit = int(os.environ.get("PRODUCTION_SIM_BLOCKS", "0"))     # 0 = the whole test; n = up to each list's n-th checkpoint after 'go'
    steps, count, blocks = [], {}, {}
    for s in prod.steps:
        if s.op in SKIP or s.move_id == "mL_R003":
            continue
        if limit and blocks.get(s.node, 0) >= limit and (s.move_id in SQUARE or s.op == "sync"):
            continue
        if s.move_id in SQUARE:
            count[s.node] = count.get(s.node, 0) + 1
        if s.op == "sync" and s.params.get("label") != "go":
            blocks[s.node] = blocks.get(s.node, 0) + 1
        steps.append(s)
    logs, masters = [], []
    for name, b in (("sim-rotary", SimBackend()), ("sim-linear-a", SimBackend(linear=True)), ("sim-linear-b", SimBackend(linear=True))):
        m = AxonMaster(b, log=logs.append); m.bus_name = name; m.multi_bus = True; m.open_and_scan(); masters.append(m)
    get_master = lambda node=None: masters[(node or 1) - 1]
    r = MotionRunner(get_master, lambda: masters[0], logs.append)
    lim_r = {"max_velocity_radps": 0.698, "max_kp": 700.0, "max_kd": 30.0, "max_spring_nm": 200.0, "max_motor_current_a": 30.0}
    lim_l = {"max_kp": 1e6, "max_kd": 1e4, "max_spring_nm": 1e6, "max_motor_current_a": 1e3, "max_velocity_radps": 10}
    up = [Step("connect")]
    for n in (1, 2, 3):
        up += [Step("select", n), Step("limits", n, params=(lim_r if n == 1 else lim_l))]
    up += [Step("enable", 1), Step("hold", 1), Step("enable", 2), Step("hold", 2)]
    eng = TestEngine(get_master, r, logs.append, group_of=lambda node: ([2, 3], 0.012) if node in (2, 3) else ([node], 0.0))
    try:
        assert eng.start(Test("UP", "bring up", steps=up), moves)
        while eng.running: time.sleep(0.05)
        assert eng.outcome == "PASS", [(x.label, x.detail) for x in eng.results if x.status == "fail"]
        for n in (1, 2, 3):                                   # home = where each simulated motor sits
            c = r._cal(n); c.center_rad = masters[n - 1].position() or 0.0
            c.motor_type = "rotary" if n == 1 else "linear"; c.serial = r._unit_id(n)
            c.stop_neg_rad, c.stop_pos_rad = (c.center_rad - 1.57, c.center_rad + 1.57) if n == 1 else (c.center_rad - 0.034, c.center_rad + 0.034)
        center = [masters[i].position() or 0.0 for i in range(3)]
        seen = [[], [], []]
        t0 = time.time()
        assert eng.start(Test(prod.test_id, prod.name, type=prod.type, steps=steps), moves)
        while eng.running:
            for i in range(3):
                seen[i].append((masters[i].position() or 0.0) - center[i])
            time.sleep(0.02)
        took = time.time() - t0
        fails = [(x.label, x.detail) for x in eng.results if x.status == "fail"]
        deg = lambda v: v * 57.2958
        print("\n%s: %s in %.1f s, %d steps run" % (prod.test_id, eng.outcome, took, len(steps)))
        print("  rotary    swung %+.2f .. %+.2f deg about home (%d square-wave steps)" % (deg(min(seen[0])), deg(max(seen[0])), count.get(1, 0)))
        print("  linear A  swung %+.2f .. %+.2f mm about home (%d square-wave steps)" % (min(seen[1]) * 1000, max(seen[1]) * 1000, count.get(2, 0)))
        print("  linear B  swung %+.2f .. %+.2f mm about home" % (min(seen[2]) * 1000, max(seen[2]) * 1000))
        print("  worst skew between the linears %.2f mm" % (1000 * max(abs(a - b) for a, b in zip(seen[1], seen[2]))))
        last = {}
        for st, res in zip(steps, eng.results):
            if st.move_id in SQUARE:
                last[st.node] = res.t_end
        if len(last) == 2:
            spread = abs(last[1] - last[2])
            print("  the rotary's and the linears' last steps ended %.2f s apart" % spread)
        assert eng.outcome == "PASS", fails
        assert len(last) < 2 or spread < 3.0                 # the checkpoints keep the two lists together to the end
        level = lambda m: abs(m.target) if m.kind == "ramp" else m.plus_limit          # a ramp goes to its target; a clamped step to its + limit
        al, ar = level(moves["mL_R005"]) / 1000.0, level(moves["mR_R005"]) / 57.2958           # each axis reaches both of its levels and stays near them
        assert 0.95 * al < max(seen[1]) < 1.5 * al and 0.95 * al < -min(seen[1]) < 1.5 * al
        assert 0.95 * ar < max(seen[0]) < 1.5 * ar and 0.95 * ar < -min(seen[0]) < 1.5 * ar
    finally:
        for m in masters:
            m.stop()
