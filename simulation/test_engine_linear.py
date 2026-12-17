"""Headless run against the LINEAR simulator: connect through de-energize, every step in mm."""
import sys, os, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from src.master import AxonMaster
from test_sim_backend import SimBackend
from src.motion import Move
from src.testplan import Test, Step, TestEngine
from src.runner import MotionRunner


def test_engine_linear():
    logs = []; st = {"m": None}
    def mk():
        st["m"] = AxonMaster(SimBackend(linear=True), log=logs.append); return st["m"]
    r = MotionRunner(lambda: st["m"], mk, logs.append)
    moves = {m.move_id: m for m in (
        Move("L01", "find center", kind="find_center", motor_type="linear", units="mm", speed=5.0, timeout_s=60, kp=20000, kd=300),
        Move("L02", "ramp +20 mm", kind="ramp", motor_type="linear", units="mm", target=20.0, speed=30.0, accel=100.0, plus_limit=40, minus_limit=40, timeout_s=10, tolerance=0.5, kp=20000, kd=300),
        Move("L03", "step -5 mm", kind="step", motor_type="linear", units="mm", amplitude=-5.0, plus_limit=40, minus_limit=40, timeout_s=5, tolerance=0.5, kp=20000, kd=300))}
    t = Test("L900", "linear smoke", steps=[Step("connect"), Step("select", 1),
             Step("limits", params={"max_kp": 1e6, "max_kd": 1e4, "max_spring_nm": 1e6, "max_motor_current_a": 1e3, "max_velocity_radps": 10}),
             Step("enable"), Step("move", move_id="L01"), Step("move", move_id="L02"), Step("move", move_id="L03"),
             Step("home", params={"speed": 30, "tolerance": 0.5}), Step("deenergize")])
    eng = TestEngine(lambda: st["m"], r, logs.append)
    assert eng.start(t, moves)
    t0 = time.time()
    while eng.running and time.time() - t0 < 100:
        time.sleep(0.1)
    try:
        assert st["m"].motor_type == "linear"
        assert eng.outcome == "PASS", [(x.label, x.status, x.detail) for x in eng.results]
    finally:
        st["m"].stop()


if __name__ == "__main__":
    test_engine_linear(); print("ok test_engine_linear")
