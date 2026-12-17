"""Headless run of the test engine against the simulator: connect through disable, all steps pass."""
import sys, os, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from src.master import AxonMaster
from test_sim_backend import SimBackend
from src.motion import Move
from src.testplan import Test, Step, TestEngine
from src.runner import MotionRunner


def test_engine_smoke(tmp_root=None):
    logs = []; state = {"m": None}
    def make():
        state["m"] = AxonMaster(SimBackend(), log=logs.append); return state["m"]
    runner = MotionRunner(lambda: state["m"], make, logs.append)
    moves = {m.move_id: m for m in (
        Move("m001", "find center", kind="find_center", speed=20.0, timeout_s=60),
        Move("m002", "ramp", kind="ramp", target=30.0, speed=30.0, accel=60.0, timeout_s=10, tolerance=0.5),
        Move("m003", "step", kind="step", amplitude=5.0, timeout_s=5, tolerance=0.3),
        Move("m004", "sweep", kind="sweep", plus_limit=40, minus_limit=40, speed=60.0, completion="continuous", timeout_s=2))}
    t = Test("t900", "engine smoke", steps=[Step("connect"), Step("select", 1), Step("enable"), Step("move", move_id="m001"),
                                            Step("move", move_id="m002"), Step("dwell", duration_s=0.3), Step("move", move_id="m003"),
                                            Step("move", move_id="m004"), Step("hold"), Step("disable")])
    eng = TestEngine(lambda: state["m"], runner, logs.append)
    assert eng.start(t, moves)
    t0 = time.time()
    while eng.running and time.time() - t0 < 90:
        time.sleep(0.1)
    try:
        assert eng.outcome == "PASS", [(r.label, r.status, r.detail) for r in eng.results]
    finally:
        state["m"].stop()
        for p in (runner.nodes and os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "nodes.json"),):
            pass


if __name__ == "__main__":
    test_engine_smoke(); print("ok test_engine_smoke")


def test_the_run_files_are_named_for_the_run(tmp_path, monkeypatch):
    """0.8.97: every file of a test run is test_results/<start stamp>_<serial>_<what>_<NNN>.<ext>; the run number counts up in
    test_results/run_counter.txt; the test id stands in for a serial the test does not ask for."""
    import re
    from src import testplan as TP
    monkeypatch.setattr(TP, "results_dir", lambda: str(tmp_path))
    assert TP.next_run_no() == 1 and TP.next_run_no() == 2 and open(str(tmp_path / "run_counter.txt")).read().strip() == "2"
    eng = TP.TestEngine(lambda: None, None, lambda m: None)
    t = TP.Test("t_X", "a test", steps=[TP.Step("dwell", 1, duration_s=0.01)])
    assert eng.start(t, {}, dut_serial="SN 12/3")
    eng.thread.join(10.0)
    assert eng.run_no == 3 and re.match(r"^\d{8}_\d{6}_SN_12_3$", eng.run_base), eng.run_base
    folder = tmp_path / (eng.run_base + "_003_" + ("PASSED" if eng.outcome == "PASS" else "FAILED"))      # one folder per run, the outcome appended at the end (0.8.98)
    assert folder.is_dir() and not (tmp_path / (eng.run_base + "_003")).exists()
    assert eng.csv_path == str(folder / (eng.run_base + "_report_003.csv")) and eng.result_path == str(folder / (eng.run_base + "_report_003.json"))
    assert eng.run_file("status_log", "txt") == str(folder / (eng.run_base + "_status_log_003.txt")) and eng.run_file("ML_001_monitor", "csv") == str(folder / (eng.run_base + "_ML_001_monitor_003.csv"))
    assert eng.run_file("find home all_track", ".csv").endswith("_find_home_all_track_003.csv")
    import os
    assert os.path.exists(eng.csv_path) and os.path.exists(eng.result_path)
    eng2 = TP.TestEngine(lambda: None, None, lambda m: None)
    assert eng2.start(t, {}) and eng2.thread.join(10.0) is None and eng2.run_no == 4 and eng2.run_base.endswith("_t_X")
