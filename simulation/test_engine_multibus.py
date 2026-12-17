"""Headless run over THREE simulated buses (as three NICs): a rotary, a linear (3.0 interface) and a
linear (1.7 SDO-mode interface), each with its own master. Node numbers run across the buses, and a
parallel test runs a move on every node at once."""
import sys, os, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from src.master import AxonMaster
from test_sim_backend import SimBackend
from src.motion import Move
from src.testplan import Test, Step, TestEngine
from src.runner import MotionRunner


def test_engine_multibus():
    logs = []
    flavours = [("sim-rotary", SimBackend()), ("sim-linear", SimBackend(linear=True)), ("sim-linear17", SimBackend(linear=True, legacy=True))]
    masters = []
    for name, b in flavours:
        m = AxonMaster(b, log=logs.append); m.bus_name = name; m.multi_bus = True
        m.open_and_scan(); masters.append(m)
    def get_master(node=None):
        return masters[(node or 1) - 1]
    r = MotionRunner(get_master, lambda: masters[0], logs.append)
    lim_r = {"max_velocity_radps": 1.0, "max_kp": 200.0, "max_kd": 5.0, "max_spring_nm": 8.0, "max_motor_current_a": 3.0}
    lim_l = {"max_kp": 1e6, "max_kd": 1e4, "max_spring_nm": 1e6, "max_motor_current_a": 1e3, "max_velocity_radps": 10}
    moves = {m.move_id: m for m in (
        Move("R01", "step +5 deg", kind="step", node=1, amplitude=5.0, plus_limit=90, minus_limit=90, timeout_s=5, tolerance=1.5, kp=150, kd=1.25),
        Move("L01", "step +5 mm", kind="step", node=2, motor_type="linear", units="mm", amplitude=5.0, plus_limit=30, minus_limit=30, timeout_s=5, tolerance=0.5, kp=20000, kd=300),
        Move("L02", "step -3 mm", kind="step", node=3, motor_type="linear", units="mm", amplitude=-3.0, plus_limit=30, minus_limit=30, timeout_s=5, tolerance=0.5, kp=20000, kd=300))}
    steps = [Step("connect")]
    for n in (1, 2, 3):
        steps += [Step("select", n), Step("limits", n, params=(lim_r if n == 1 else lim_l)), Step("enable", n), Step("hold", n)]
    steps += [Step("move", 1, move_id="R01"), Step("move", 2, move_id="L01"), Step("move", 3, move_id="L02")]
    seq = Test("MB01", "three buses, sequential", steps=steps)
    eng = TestEngine(get_master, r, logs.append)
    assert eng.start(seq, moves)
    t0 = time.time()
    while eng.running and time.time() - t0 < 120:
        time.sleep(0.1)
    try:
        assert eng.outcome == "PASS", [(x.label, x.status, x.detail) for x in eng.results]
        # the three moves, at the same time, on the three buses
        par = Test("MB02", "three buses, parallel", type="parallel",
                   steps=[Step("move", 1, move_id="R01"), Step("move", 2, move_id="L01"), Step("move", 3, move_id="L02"), Step("deenergize", 1), Step("deenergize", 2), Step("deenergize", 3)])
        assert eng.start(par, moves)
        t0 = time.time()
        while eng.running and time.time() - t0 < 60:
            time.sleep(0.1)
        assert eng.outcome == "PASS", [(x.label, x.status, x.detail) for x in eng.results]
        assert masters[0].motor_type == "rotary" and masters[1].motor_type == "linear" and masters[2].ctrl_profile == "sdo_mode"
    finally:
        for m in masters:
            m.stop()


if __name__ == "__main__":
    test_engine_multibus(); print("ok test_engine_multibus")
