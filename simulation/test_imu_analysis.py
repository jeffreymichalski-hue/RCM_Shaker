"""imu_analysis: the metrics of a recording, the step response, the criteria; and the engine judging a test's criteria at its end."""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src import imu_analysis as IA, imu_track as IT, sensors as S    # noqa: E402
from src.testplan import TestEngine, Test, Step                      # noqa: E402

G = S.G


def test_the_catalog_names_every_metric_with_a_unit():
    names = [k for k, _, _ in IA.CATALOG]
    assert len(names) == len(set(names)) and "imu.gl.vec.max" in names and "step.overshoot_pct.max" in names and "imu.att.pitch.range" in names
    assert IA.UNITS["imu.gl.vec.max"] == "g" and IA.UNITS["step.settle_s.mean"] == "s" and IA.UNITS["imu.rate.vec.max"] == "deg/s"
    assert "gravity removed" in IA.LABELS["imu.gl.x.min"] and "over the step moves" in IA.LABELS["step.rise_s.max"]


def test_imu_metrics_from_a_recording():
    t = [i * 0.01 for i in range(300)]
    cols = {"g_x": [0.0] * 300, "g_y": [0.0] * 300, "g_z": [1.0 + (0.5 if 100 <= i < 200 else 0.0) for i in range(300)],
            "g_vec": [1.0 + (0.5 if 100 <= i < 200 else 0.0) for i in range(300)],
            "gl_x": [0.2 * math.sin(i * 0.1) for i in range(300)], "gl_y": [0.0] * 300, "gl_z": [0.0] * 300, "gl_vec": [abs(0.2 * math.sin(i * 0.1)) for i in range(300)],
            "att_pitch": [10.0 if i >= 150 else 0.0 for i in range(300)], "att_roll": [0.0] * 300, "att_yaw": [float("nan")] * 300,
            "rate_x": [0.0] * 300, "rate_y": [30.0 if 148 <= i < 152 else 0.0 for i in range(300)], "rate_z": [0.0] * 300}
    m = IA.imu_metrics(t, cols)
    assert m["imu.g.z.max"] == 1.5 and m["imu.g.z.min"] == 1.0 and abs(m["imu.g.z.mean"] - 1.1667) < 1e-3 and m["imu.g.vec.range"] == 0.5
    assert abs(m["imu.gl.vec.max"] - 0.2) < 1e-3 and m["imu.gl.y.max"] == 0.0 and "imu.gl.x.range" not in m
    assert m["imu.att.pitch.max"] == 10.0 and m["imu.att.pitch.range"] == 10.0 and "imu.att.yaw.max" not in m                  # all-NaN: no metric
    assert m["imu.rate.y.max"] == 30.0 and m["imu.rate.vec.max"] == 30.0 and m["imu.samples"] == 300 and abs(m["imu.span_s"] - 2.99) < 1e-9
    m2 = IA.imu_metrics(t, cols, t_from=2.0)                                                                                   # a window: after the step only
    assert m2["imu.g.z.max"] == 1.0 and m2["imu.att.pitch.min"] == 10.0 and m2["imu.samples"] == 100
    assert IA.imu_metrics([], {}) == {} and IA.imu_metrics(t, cols, t_from=99.0) == {}


def _second_order(t, t_step, A, wn=12.0, zeta=0.4):
    """An underdamped second-order step response: the IMU's attitude after a step of A degrees commanded at t_step."""
    out = []
    for ti in t:
        if ti < t_step:
            out.append(0.0); continue
        tau = ti - t_step; wd = wn * math.sqrt(1 - zeta * zeta)
        out.append(A * (1 - math.exp(-zeta * wn * tau) * (math.cos(wd * tau) + zeta / math.sqrt(1 - zeta * zeta) * math.sin(wd * tau))))
    return out


def test_the_step_response_figures():
    t = [i * 0.002 for i in range(2000)]                                       # 4 s at 500 Hz
    y = _second_order(t, 0.5, 10.0)
    r = IA.step_response(t, y, 0.5)
    assert abs(r["final_deg"] - 10.0) < 0.02 and abs(r["change_deg"] - 10.0) < 0.02
    assert abs(r["overshoot_pct"] - 25.4) < 1.5                                 # zeta 0.4: exp(-pi zeta / sqrt(1 - zeta^2)) = 25.4 %
    assert abs(r["peak_s"] - math.pi / (12.0 * math.sqrt(1 - 0.16))) < 0.01     # pi / wd
    assert 0.05 < r["rise_s"] < 0.2 and 0.5 < r["settle_s"] < 1.2 and r["peak_deg"] > 12.0 and r["sse_deg"] < 0.05
    # a negative step, and a critically damped one with no overshoot
    r2 = IA.step_response(t, [-v for v in y], 0.5); assert abs(r2["change_deg"] + 10.0) < 0.02 and abs(r2["overshoot_pct"] - r["overshoot_pct"]) < 0.01 and r2["peak_deg"] < -12.0
    y3 = _second_order(t, 0.5, 10.0, zeta=0.99); r3 = IA.step_response(t, y3, 0.5); assert r3["overshoot_pct"] < 0.5 and r3["settle_s"] < r["settle_s"] + 0.5
    assert IA.step_response(t[:4], y[:4], 0.5) == {} and IA.step_response(t, [0.0] * 2000, 0.5)["overshoot_pct"] == 0.0
    # over repeats: max / min / mean
    m = IA.step_metrics([r, r3])
    assert m["step.overshoot_pct.max"] == r["overshoot_pct"] and m["step.overshoot_pct.min"] == r3["overshoot_pct"] and m["step.count"] == 2
    assert abs(m["step.final_deg.mean"] - (r["final_deg"] + r3["final_deg"]) / 2) < 1e-9
    cols = {"att_pitch": y, "att_roll": [0.0] * 2000, "att_yaw": [1.0] * 2000}
    assert IA.pick_attitude_channel(cols, range(2000)) == "att_pitch"


def test_the_criteria_are_judged_on_the_metrics():
    m = {"imu.gl.vec.max": 1.23, "step.overshoot_pct.max": 12.0}
    rows = IA.evaluate([{"metric": "imu.gl.vec.max", "min": 1.0}, {"metric": "imu.gl.vec.max", "min": 1.5}, {"metric": "step.overshoot_pct.max", "max": 10.0},
                        {"metric": "step.settle_s.max", "max": 1.0}, {"metric": "imu.gl.vec.max", "min": 1.0, "max": 1.3}], m)
    assert [r["ok"] for r in rows] == [True, False, False, False, True]
    assert rows[0]["text"] == "imu.gl.vec.max = 1.23 g (min 1)" and "not measured" in rows[3]["text"] and "(min 1 max 1.3)" in rows[4]["text"]
    assert IA.evaluate([], m) == [] and IA.evaluate(None, m) == []
    lines = IA.g_table_lines({"imu.g.z.max": 1.5, "imu.g.z.min": 1.0, "imu.g.z.mean": 1.2, "imu.gl.vec.max": 0.2})
    assert lines[0].startswith("G force, gravity included") and any(l.strip().startswith("Z") and "1.500" in l for l in lines) and any("Vector" in l and "0.200" in l for l in lines)


def test_a_criterion_names_its_imu():
    """0.8.117: a criterion with "imu" is judged on that IMU of the run; one without, on the test's own IMU as before."""
    m = {"imu.gl.vec.max": 0.83, "imus": [
        {"kind": "livox_imu", "serial": "47MDMBL0030075", "label": "Livox Mid-360 IMU 47MDMBL0030075", "primary": True, "metrics": {"imu.gl.vec.max": 0.83}},
        {"kind": "vn100_serial", "serial": "0100133994", "label": "VN-100 0100133994", "metrics": {"imu.gl.vec.max": 0.33, "imu.gl.y.max": 0.07}}]}
    rows = IA.evaluate([{"metric": "imu.gl.vec.max", "imu": "usb", "min": 0.2}, {"metric": "imu.gl.vec.max", "imu": "livox", "min": 0.17},
                        {"metric": "imu.gl.y.max", "imu": "usb", "min": 0.08}, {"metric": "imu.gl.vec.max", "imu": "133994", "max": 0.3},
                        {"metric": "imu.gl.vec.max", "imu": "sim", "min": 0.1}, {"metric": "imu.gl.x.max", "imu": "livox", "min": 0.1},
                        {"metric": "imu.gl.vec.max", "min": 0.5}], m)
    assert [r["ok"] for r in rows] == [True, True, False, False, False, False, True]
    assert rows[0]["text"] == "imu.gl.vec.max [VN-100 0100133994] = 0.33 g (min 0.2)" and rows[0]["imu"] == "usb" and rows[0]["imu_label"] == "VN-100 0100133994"
    assert rows[1]["value"] == 0.83 and "Livox" in rows[1]["text"]
    assert "no sim IMU in the run" in rows[4]["text"] and "not measured" in rows[5]["text"] and "imu" not in rows[6]
    assert IA.imu_matches("usb", "vn100_sim", "100426") and IA.imu_matches("sim", "vn100_sim", "") and not IA.imu_matches("sim", "vn100_serial", "")
    assert IA.imu_matches("LIVOX", "livox_imu", "") and not IA.imu_matches("", "livox_imu", "47") and IA.imu_matches("47mdm", "livox_imu", "47MDMBL0030075")
    assert IA.evaluate([{"metric": "imu.gl.vec.max", "imu": "usb", "min": 0.2}], {})[0]["ok"] is False          # no IMUs at all


def test_the_engine_judges_the_criteria_at_the_end():
    """The criteria become result rows after the steps; a failing one fails the test; without an analysis every criterion fails as
    'not measured'; an aborted run is not judged."""
    def run(eng, t):
        assert eng.start(t, {}); t0 = time.time()
        while eng.running and time.time() - t0 < 10:
            time.sleep(0.05)
    class Mo:
        def connect(self): return True, ""
    t = Test("t905", "criteria", steps=[Step("connect", 1)], criteria=[{"metric": "imu.gl.vec.max", "min": 1.0}, {"metric": "imu.att.pitch.range", "max": 20.0}])
    eng = TestEngine(lambda: None, Mo(), lambda s: None, metrics=lambda e: {"imu.gl.vec.max": 1.4, "imu.att.pitch.range": 12.0})
    run(eng, t)
    assert eng.outcome == "PASS" and len(eng.results) == 3 and eng.results[1].status == "pass" and eng.results[1].label.startswith("criterion: G force vec")
    assert eng.results[2].detail == "imu.att.pitch.range = 12 deg (max 20)" and eng.metrics["imu.gl.vec.max"] == 1.4 and len(eng.criteria_results) == 2
    eng = TestEngine(lambda: None, Mo(), lambda s: None, metrics=lambda e: {"imu.gl.vec.max": 0.6, "imu.att.pitch.range": 12.0})
    run(eng, t); assert eng.outcome == "FAIL" and eng.results[1].status == "fail" and eng.results[2].status == "pass"
    eng = TestEngine(lambda: None, Mo(), lambda s: None)                                     # no analysis: not measured
    run(eng, t); assert eng.outcome == "FAIL" and all(r.status == "fail" and "not measured" in r.detail for r in eng.results[1:])
    import json
    d = json.load(open(eng.result_path)); assert len(d["criteria"]) == 2 and d["criteria"][0]["ok"] is False and d["metrics"] == {}
    # 0.8.119: a run that stopped at a failed step is not judged - one cause, one failed row; the criteria rows say why they were skipped
    class Bad:
        def connect(self): return False, "no slave answered"
    called = []
    eng = TestEngine(lambda: None, Bad(), lambda s: None, metrics=lambda e: called.append(1) or {"imu.gl.vec.max": 9.0, "imu.att.pitch.range": 1.0})
    run(eng, t)
    assert eng.outcome == "FAIL" and [r.status for r in eng.results] == ["fail", "skipped", "skipped"] and not called and eng.criteria_results == []
    assert eng.results[1].detail == "not judged: the run stopped at step 1 (connect)" and eng.results[1].label.startswith("criterion: G force vec")
    t2 = Test("t906", "no criteria", steps=[Step("connect", 1)])
    eng = TestEngine(lambda: None, Mo(), lambda s: None, metrics=lambda e: {"imu.gl.vec.max": 0.6})
    run(eng, t2); assert eng.outcome == "PASS" and len(eng.results) == 1 and eng.metrics == {}       # no criteria: no analysis asked for
    # the file round trip and the validation
    t.save(); back = Test.load(t.path()); assert back.criteria == t.criteria
    bad = Test("t907", "bad", steps=[Step("connect", 1)], criteria=[{"metric": "nothing.here", "min": 1}, {"metric": "imu.g.x.max"}])
    errs = bad.validate({}); assert len(errs) == 2 and "unknown metric" in errs[0] and "needs a min or a max" in errs[1]
    for p in (t.path(),):
        try:
            os.remove(p)
        except OSError:
            pass


def test_a_step_test_in_the_simulator_is_judged_on_the_imu():
    """End to end without Tk: the simulated rotary runs +5 / -5 deg steps (held 3 s, continuous), its board IMU pitches with the motor
    (imu_follow_motor, as the Test page sets it for a run), an ImuTrack records it, the engine's analysis callback computes the step
    response over the repeats and judges the criteria, and the run's ULog is written."""
    import tempfile
    from src.master import AxonMaster
    from test_sim_backend import SimBackend
    from src.motion import Move
    from src.runner import MotionRunner
    from src import imu_track as IT, ulog as UL
    logs = []; state = {"m": None}
    def make():
        state["m"] = AxonMaster(SimBackend(linear=False), log=logs.append); return state["m"]
    runner = MotionRunner(lambda: state["m"], make, logs.append)
    moves = {m.move_id: m for m in (Move("mF", "find center", kind="find_center", speed=20.0, timeout_s=60),
                                    Move("mS+", "step +5", kind="step", amplitude=5.0, completion="continuous", timeout_s=2.5, tolerance=1.0, kp=600.0, kd=20.0),
                                    Move("mS-", "step -5", kind="step", amplitude=-5.0, completion="continuous", timeout_s=2.5, tolerance=1.0, kp=600.0, kd=20.0))}
    t = Test("t908", "sim step", steps=[Step("connect"), Step("select", 1), Step("enable"), Step("move", move_id="mF"), Step("imu_track_clear", 1),
                                        Step("move", move_id="mS+"), Step("dwell", duration_s=0.5), Step("move", move_id="mS-"), Step("dwell", duration_s=0.5),
                                        Step("move", move_id="mS+"), Step("move", move_id="mS-"), Step("hold"), Step("disable")],
             criteria=[{"metric": "step.overshoot_pct.max", "max": 60.0}, {"metric": "step.final_deg.mean", "min": -6.0, "max": 6.0}, {"metric": "step.count", "min": 4}])
    cap = []; track = {"tr": None}
    def clear(node, params):
        if track["tr"] is not None:
            track["tr"].reset()
        return True, "cleared"
    def metrics(eng):
        tr = track["tr"]
        if tr is None:
            return {}
        t_, cols = tr.hist.rows(None, None); m = IA.imu_metrics(t_, cols); resp = []
        for r in eng.results:
            s = eng.test.steps[r.index] if r.index < len(eng.test.steps) else None
            mv = eng.moves.get(s.move_id) if s is not None and s.op == "move" else None
            if mv is None or mv.kind != "step" or not r.t_start or not r.t_end:
                continue
            ts, cs = tr.hist.rows(r.t_start - 0.3, r.t_end); idx = [i for i, ti in enumerate(ts) if ti >= r.t_start]
            if len(idx) >= 6:
                ch = IA.pick_attitude_channel(cs, idx); rr = IA.step_response(ts, cs[ch], r.t_start)
                if rr:
                    rr["channel"] = ch; resp.append(rr)
        m.update(IA.step_metrics(resp)); m["step.responses"] = resp
        return m
    eng = TestEngine(lambda: state["m"], runner, logs.append, imu_track_clear=clear, metrics=metrics)
    assert eng.start(t, moves)
    # the IMU: the board's, recorded once the master is up; the body pitches with the rotary from where it stood at the start
    t0 = time.time()
    while state["m"] is None or not state["m"].running:
        time.sleep(0.05); assert time.time() - t0 < 20
    time.sleep(0.3)
    b = state["m"].b; b.imu_follow_base = b.pos; b.imu_follow_motor = True
    imu = S.find_imus([{"master": state["m"], "cfg": None, "node": 1}])[0]
    tr = IT.ImuTrack(imu, rate_hz=200.0); tr.set_mode("free"); tr.taps.append(lambda v: cap.append(dict(v))); tr.start(); track["tr"] = tr
    try:
        while eng.running and time.time() - t0 < 120:
            time.sleep(0.1)
    finally:
        tr.stop(); b.imu_follow_motor = False; state["m"].stop()
    rows = [(r.label, r.status, r.detail) for r in eng.results]
    assert eng.outcome == "PASS", rows
    m = eng.metrics; resp = m["step.responses"]
    assert m["step.count"] == 4 and len({r["channel"] for r in resp}) == 1, [(r["channel"], r.get("change_deg")) for r in resp]   # one channel: roll here (the board's IMU is mounted turned 90, nothing stored)
    assert all(abs(abs(r["change_deg"]) - 5.0) < 1.0 for r in resp), [r["change_deg"] for r in resp]          # each step moved the IMU by 5 deg
    assert 0.0 <= m["step.overshoot_pct.max"] < 60.0 and m["step.rise_s.max"] < 1.5 and m["step.settle_s.max"] < 2.5, m
    crit = [r for r in eng.results if r.label.startswith("criterion")]; assert len(crit) == 3 and all(r.status == "pass" for r in crit), rows
    # the ULog of the run, as the Test page writes it
    tmp = tempfile.mkdtemp(); path = os.path.join(tmp, "imu_data", "run.ulg")
    n = UL.write_imu_log(path, cap, cap[0]["t"], time.time(), info={"test_id": "t908"}, steps=[(r.label, r.status, r.t_start, r.t_end) for r in eng.results])
    d = UL.read_ulog(path); assert n == len(cap) > 500 and len(d["topics"]["axondrive_imu"]) == n and any("step pass: move mS+" in l[2] for l in d["lines"])
    ch = resp[0]["channel"]; sw = [r[ch] for r in d["topics"]["axondrive_imu"]]; assert max(sw) - min(sw) > 4.0     # the steps are in the log
