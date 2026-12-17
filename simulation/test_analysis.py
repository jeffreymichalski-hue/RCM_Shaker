"""The signal catalog, the session recorder and the analysis (no Tk)."""
import json, math, os, sys, tempfile, threading, time, types
from collections import deque
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from src import signals as SIG, analysis as AN, fleetlink as FL


def test_catalog_groups_and_drive_kinds():
    names = ["actuator__position__fxp_rad", "actuator__velocity__fxp_radps", "actuator__effort__fxp_nm", "motor__effort__a__fxp", "vbus_current__a__fxp",
             "motor__voltage__fxp_v", "driver_fet_temp_A_c", "cmd:cmd__actuator__position__rad", "cmd:gain__actuator_impedance_kp__fxp_nmprad", "cmd:control_mode",
             "status_word", "diag__faults_0__x", "A1339_angle", "A1339_field_strength_mT", "ecat_miss_count", "slow:bus_voltage__fxp_v", "something_new"]
    c = SIG.catalog(names, "rotary")
    assert list(c) == ["Physical", "Mechanical", "Electrical", "Temperature", "Command", "Encoders / Feedback", "Status"]
    assert [d["label"] for d in c["Physical"]["Position"]] == ["Output position"] and c["Physical"]["Position"][0]["unit"] == "rad"
    assert [d["label"] for d in c["Mechanical"]["Effort"]] == ["Output effort"]
    assert [d["label"] for d in c["Electrical"]["Currents"]] == ["Bus current", "Motor current (q)"] and [d["label"] for d in c["Electrical"]["Voltages"]] == ["Bus voltage (slow)", "Motor voltage"]
    assert [d["label"] for d in c["Temperature"]["Drive"]] == ["FET A temperature"]
    assert [d["label"] for d in c["Command"]["Position"]] == ["Commanded position"] and c["Command"]["Gains"][0]["label"] == "Stiffness Kp" and c["Command"]["Mode"][0]["label"] == "Control mode"
    assert [d["label"] for d in c["Encoders / Feedback"]["Absolute encoder"]] == ["Encoder angle (A1339)", "Encoder field strength"]
    assert "Something new" in [d["label"] for d in c["Status"]["Other"]] and "Status word" in [d["label"] for d in c["Status"]["Status words"]]
    lin = SIG.catalog(names, "linear")
    assert "Encoders / Feedback" not in lin                                                                      # rotary-only signals are left out
    assert lin["Physical"]["Position"][0]["unit"] == "m" and lin["Mechanical"]["Effort"][0]["unit"] == "N" and lin["Command"]["Gains"][0]["unit"] == "N/m"
    assert [d["label"] for g in SIG.catalog(names, "rotary", "current").values() for v in g.values() for d in v] == ["Bus current", "Motor current (q)"]
    assert SIG.preset("Faults", names) == ["diag__faults_0__x", "status_word", "ecat_miss_count"]
    ex = SIG.export_rules(); assert ex["categories"][0] == "Physical" and len(ex["rules"]) == len(SIG._RULES) and ex["rules"][0]["pattern"].startswith("^cmd__actuator__position")


class M:
    def __init__(self, label, n=400 * 3):
        self.lock = threading.RLock(); self.label = label; self.node = 1; self.motor_type = "rotary"
        self.hist_t = deque(maxlen=400 * 120); self.hist = {"actuator__position__fxp_rad": deque(maxlen=400 * 120), "cmd:cmd__actuator__position__rad": deque(maxlen=400 * 120)}
        self.t = 0.0
        self.feed(n)
    def feed(self, n):
        with self.lock:
            for _ in range(n):
                self.t += 0.0025; self.hist_t.append(self.t)
                self.hist["cmd:cmd__actuator__position__rad"].append(math.sin(self.t)); self.hist["actuator__position__fxp_rad"].append(math.sin(self.t) + 0.01)


def test_recorder_captures_the_whole_test_and_analysis_finds_the_tracking_error():
    tmp = tempfile.mkdtemp(); stem = os.path.join(tmp, "reports", "20261109-t_R001-x")
    m = M("ML_001")
    rec = FL.SessionRecorder([m], stem); rec.start()
    for _ in range(3):
        time.sleep(0.4); m.feed(400)                                    # the test runs on: 1 s more each time
    files = rec.stop()
    f = files["ML_001"]; assert f["path"].endswith("_monitor_ML_001.csv") and f["rows"] == 1200 and f["drive"] == "rotary"      # only what happened during the test
    t, cols = AN.read_csv(f["path"]); assert len(t) == 1200 and abs(t[-1] - 2.9975) < 1e-6 and set(cols) == set(m.hist)
    head = open(f["path"]).readline().strip().split(","); assert head[-2:] == ["t_mono_s", "t_epoch_s"]               # 0.8.86: the clocks per row, dropped by read_csv
    row = open(f["path"]).read().splitlines()[1].split(","); assert float(row[-1]) - float(row[-2]) > 1.7e9
    a = AN.analyze(t, cols, "rotary")
    tr = a["tracking"]["actuator__position__fxp_rad"]
    assert abs(tr["max_abs"] - 0.01) < 1e-6 and abs(tr["rms"] - 0.01) < 1e-6 and tr["label"] == "Output position tracking error" and tr["unit"] == "rad"
    s = a["signals"]["actuator__position__fxp_rad"]; assert s["label"] == "Output position" and s["max"] <= 1.01 and s["n"] == 1200 and a["rate_hz"] == 400.0
    assert "tracking error: max 0.01 rad" in "; ".join(AN.summary_lines(a))
    t2, c2 = AN.read_csv(f["path"], every=8); assert len(t2) == 150
    ana = FL.analyze_session(files); assert ana["ML_001"]["samples"] == 1200
    a2 = AN.analyze([], {}, "rotary"); assert a2["samples"] == 0 and a2["signals"] == {}


def test_drive_kind_comes_from_the_configuration_and_is_stated():
    a = AN.analyze([0.0, 0.0025, 0.005], {"actuator__position__fxp_rad": [0.0, 0.001, 0.002]}, drive="linear")
    assert a["drive"] == "linear" and a["signals"]["actuator__position__fxp_rad"]["unit"] == "m"
    m = M("ML_001", n=10); m.motor_type = "rotary"; m.drive_kind = "linear"                        # the field names say rotary; the configuration says linear
    rec = FL.SessionRecorder([m], os.path.join(tempfile.mkdtemp(), "x")); rec.start(); m.feed(5); rec._drain()
    assert rec.stop()["ML_001"]["drive"] == "linear"


def test_history_tail_and_window_are_bounded_and_the_recorder_sees_every_sample_once():
    from src.master import AxonMaster
    from test_sim_backend import SimBackend
    m = AxonMaster(SimBackend(linear=False)); m.open_and_scan(); m.select(0); assert m.start()
    try:
        time.sleep(1.2)
        ts, cols = m.history_tail(["actuator__position__fxp_rad"], 50)
        assert len(ts) == 50 and len(cols["actuator__position__fxp_rad"]) == 50 and ts == sorted(ts)
        tr, ser = m.history_window(["actuator__position__fxp_rad"], 0.0, 0.1)
        assert 20 <= len(tr) <= 60 and tr[-1] == 0.0                                       # a 0.1 s window: about 40 samples, not the ring
        rec = FL.SessionRecorder([m], os.path.join(tempfile.mkdtemp(), "x")); m.label = "MR_003"; rec.start()
        c0 = m.hist_count; time.sleep(1.1); rec._drain(); r1 = rec._state["MR_003"]["rows"]
        assert 300 <= r1 <= 600 and abs(r1 - (m.hist_count - c0)) <= 60                   # one second of samples, counted, none twice
        time.sleep(0.6); files = rec.stop(); assert files["MR_003"]["rows"] > r1
        t, c = AN.read_csv(files["MR_003"]["path"]); assert len(t) == files["MR_003"]["rows"] and all(b > a for a, b in zip(t, t[1:]))
    finally:
        m.stop()


def test_recorder_copies_only_the_new_tail_under_the_lock():
    """The recorder takes the samples since its last pass through master.history_tail (a copy bounded by their count): the whole-ring
    copy under the lock held the cycle thread off and let real drives fault (0.8.61)."""
    src = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src", "fleetlink.py")).read()
    assert "m.history_tail(st[\"keys\"], new)" in src and "add_tap" not in src
    m = M("ML_001", n=400 * 120)                                                  # a full ring
    rec = FL.SessionRecorder([m], os.path.join(tempfile.mkdtemp(), "x")); rec.start()
    m.feed(400); rec._drain()
    assert rec._state["ML_001"]["rows"] == 400                                    # one second of new samples, nothing older
    assert rec.stop()["ML_001"]["rows"] == 400


if __name__ == "__main__":
    for n, f in sorted(globals().items()):
        if n.startswith("test_") and callable(f):
            f(); print("ok", n)


def test_history_tail_walks_in_from_the_end_of_a_full_ring():
    """0.8.100: the tail copy cost the whole two-minute ring per column (islice from the front) under the master's lock - ~100 ms per
    master every recorder pass, during which that bus's cycle thread could not exchange, and a coupled pair skewed by whichever member's
    bus was stalled. Walking in from the end costs the tail's length: a full ring's tail of 500 samples over 80 columns in a few ms."""
    from collections import deque
    from src.master import _tail
    d = deque(range(48000), maxlen=48000)
    assert _tail(d, 3) == [47997, 47998, 47999] and _tail(d, 0) == [] and _tail(deque(), 5) == []
    m = M("ML_001", n=400 * 120)                                                  # a full ring
    for k in range(78):
        m.hist["col_%02d" % k] = deque(m.hist["actuator__position__fxp_rad"], maxlen=400 * 120)
    from src.master import AxonMaster
    t0 = time.perf_counter(); ts, cols = AxonMaster.history_tail(m, sorted(m.hist), 500); dt = time.perf_counter() - t0
    assert len(ts) == 500 and len(cols) == 80 and all(len(v) == 500 for v in cols.values()) and ts[-1] == m.hist_t[-1]
    assert dt < 0.05, "the tail of a full ring took %.0f ms" % (dt * 1000)         # was ~20 ms here and ~100 ms on the station


def test_recorder_follows_the_run_folder_rename_and_the_analysis_lands_beside_the_report():
    """0.8.98 renamed the run's folder _PASSED/_FAILED at the verdict while the recorder's files were open there: the files moved with the
    folder but the recorder reported their old paths, the analysis could not read them and its JSON went to the old folder (0.8.100)."""
    tmp = tempfile.mkdtemp(); run = os.path.join(tmp, "20261127_1_S_017"); os.makedirs(run)
    folder = {"d": run}
    name_fn = lambda what: os.path.join(folder["d"], "20261127_1_S_%s_017.csv" % what)
    m = M("ML_001")
    rec = FL.SessionRecorder([m], os.path.join(run, "20261127_1_S_report_017"), name_fn=lambda lab: name_fn(lab + "_monitor")); rec.start()
    m.feed(400); rec._drain()
    os.rename(run, run + "_PASSED"); folder["d"] = run + "_PASSED"                  # the verdict renames the folder under the open file
    files = rec.stop()
    assert files["ML_001"]["path"] == os.path.join(run + "_PASSED", "20261127_1_S_ML_001_monitor_017.csv") and os.path.exists(files["ML_001"]["path"])
    assert FL.analyze_session(files)["ML_001"]["samples"] == files["ML_001"]["rows"] >= 400

    class Eng:
        run_file = staticmethod(lambda what, ext: os.path.join(folder["d"], "20261127_1_S_%s_017.%s" % (what, ext)))
    class App:
        log = staticmethod(lambda s: None)
    fl = FL.FleetLink.__new__(FL.FleetLink); fl.app = App(); fl.recorder = rec; fl.last_session = (None, None)
    rec2 = FL.SessionRecorder([m], os.path.join(run, "x"), name_fn=lambda lab: name_fn(lab + "_monitor")); rec2.start(); m.feed(50); fl.recorder = rec2
    files2, ana = fl.end_session_recording(Eng())
    assert fl.recorder is None and files2["ML_001"]["rows"] >= 50 and fl.last_session == (files2, ana)
    assert os.path.exists(os.path.join(run + "_PASSED", "20261127_1_S_report_analysis_017.json"))
