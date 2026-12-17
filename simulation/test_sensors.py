"""The sensor layer: IMU detection, the VN100 decode, the firmware's read/write/verify commands against the simulator, and the
QGroundControl-style calibration math (mount orientations, six-side fit, gyro bias, level trim)."""
import math
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src import sensors as S
from src.master import AxonMaster
from test_sim_backend import SimBackend


def test_detection_and_fields():
    assert S.detect(["actuator__position__fxp_rad", "imu__quaternion_w__x"]) == "vn100"
    assert S.detect(["imu__accel_x__mps2", "imu__gyro_z__radps"]) == "spi_imu"
    assert S.detect(["actuator__position__fxp_rad"]) is None
    assert all(n in S.ALL_FIELDS for n in ("imu__delta_vel_x__mps", "imu__quaternion_w__x", "imu__accel_x__mps2"))


def test_math():
    for name, R in S.MOUNT_ORIENTATIONS.items():
        assert S.is_rotation(R), name
    assert [round(v, 6) for v in S.quat_to_rpy(*S.rpy_to_quat(12.5, -7.0, 110.0))] == [12.5, -7.0, 110.0]
    # the six-side fit recovers a known mounting from noisy gravity captures
    R = S.MOUNT_ORIENTATIONS["ROTATION_PITCH_90"]
    random.seed(3)
    expected = [e for _, _, e in S.SIX_SIDES]
    measured = [[v + random.gauss(0, 0.03) for v in S.apply(S.transpose(R), e)] for e in expected]
    F = S.fit_rotation(measured, expected)
    assert S.is_rotation(F) and max(abs(F[i][j] - R[i][j]) for i in range(3) for j in range(3)) < 0.01
    # level trim takes a slightly tilted gravity to straight down
    g = S.apply(S.level_trim([0.5, -0.3, 9.7]), [0.5, -0.3, 9.7]); assert abs(g[0]) < 1e-6 and abs(g[1]) < 1e-6 and g[2] > 9.7
    assert S.gyro_bias([(0.01, -0.02, 0.0), (0.03, 0.0, 0.0)]) == (0.02, -0.01, 0.0)
    assert S.stillness([(0, 0, 0.1), (0, 0, 0.12)]) < 0.03
    try:
        S.fit_rotation([[1, 0, 0]], [[1, 0, 0]]); raise AssertionError("one capture accepted")
    except ValueError:
        pass


def test_mount_orientation_from_three_dropdowns():
    """Roll, pitch and yaw in 90-degree steps compile to QGroundControl's name and label, and a stored matrix reads back."""
    assert S.mount_name(0, 0, 0) == "ROTATION_NONE" and S.mount_label(0, 0, 0) == "No rotation"
    assert S.mount_name(180, 0, 90) == "ROTATION_ROLL_180_YAW_90" and S.mount_label(180, 0, 90) == "Roll 180\u00b0, Yaw 90\u00b0"
    assert S.mount_name(0, 90, 0) == "ROTATION_PITCH_90" and S.mount_label(90, 90, 270) == "Roll 90\u00b0, Pitch 90\u00b0, Yaw 270\u00b0"
    for name, R in S.MOUNT_ORIENTATIONS.items():                                   # the composed matrices are QGroundControl's
        parts = name.replace("ROTATION_", "").split("_"); ang = {"ROLL": 0, "PITCH": 0, "YAW": 0}
        for k in range(0, len(parts) - 1, 2):
            ang[parts[k]] = int(parts[k + 1])
        if name != "ROTATION_NONE":
            M = S.mount_rotation(ang["ROLL"], ang["PITCH"], ang["YAW"])
            assert max(abs(M[i][j] - R[i][j]) for i in range(3) for j in range(3)) < 1e-9, name
    for r in S.MOUNT_ANGLES:
        for p in S.MOUNT_ANGLES:
            for y in S.MOUNT_ANGLES:
                assert S.is_rotation(S.mount_rotation(r, p, y))
    (r, p, y), d = S.mount_from_matrix(S.mount_rotation(180, 0, 90)); assert (r, p, y) == (180, 0, 90) and d < 1e-9      # not Pitch 180, Yaw 270
    (r, p, y), d = S.mount_from_matrix(S.mount_rotation(0, 180, 0)); assert (r, p, y) == (0, 180, 0) and d < 1e-9
    (r, p, y), d = S.mount_from_matrix(S.MOUNT_ORIENTATIONS["ROTATION_NONE"]); assert (r, p, y) == (0, 0, 0)
    near = S._mul(S.mount_rotation(0, 0, 90), S._rot("x", 1.5))                        # the simulator's true mounting: yaw 90 with a 1.5 deg error
    (r, p, y), d = S.mount_from_matrix(near); assert (r, p, y) == (0, 0, 90) and 0.02 < d < 0.05


def test_six_side_calibration_detects_sides_in_any_order():
    """The accelerometer calibration: it detects the side the IMU rests on, waits for it to be held still, captures it after the
    hold time, restarts a side that moves, takes the sides in any order and fits the mounting."""
    # the IMU reports in its stored mount orientation (set from the drop-downs first, as QGroundControl has it); what is left to find is the
    # small error of the mounting, here 1.5 degrees of roll
    R = S._rot("x", 1.5)
    cal = S.SixSideCalibration(hold_s=1.0, window_s=0.2)
    assert cal.next_side() == "level" and not cal.done
    order = ["nose down", "level", "right side", "upside down", "left side", "nose up"]
    t = 0.0
    for name in order:
        e = dict((n, g) for n, _, g in S.SIX_SIDES)[name]
        felt = S.apply(S.transpose(R), e)
        # it arrives moving: no capture while the gyro is loud
        for _ in range(10):
            t += 0.02; st = cal.feed(t, felt, (0.5, 0.0, 0.0))
        assert st["detected"] == name and not st["still"] and st["hold"] == 0.0
        # held still for half the hold time, then a jolt: the segment starts over
        for _ in range(32):                                                            # the 0.2 s window must clear first
            t += 0.02; st = cal.feed(t, felt, (0.001, 0.0, 0.0))
        assert 0.3 < st["hold"] < 0.7 and st["still"]
        t += 0.02; st = cal.feed(t, felt, (0.3, 0.0, 0.0)); assert st["moved"] and st["hold"] == 0.0
        # held still for the hold time: captured
        just = None
        for _ in range(70):
            t += 0.02; st = cal.feed(t, [v + 0.01 for v in felt], (0.001, 0.0, 0.0))
            just = just or st["just"]
            if just:
                break
        assert just == name and name in st["captured"], (name, st)
    assert cal.done and st["next"] is None
    F, resid = cal.fit()
    assert resid < 0.05 and max(abs(F[i][j] - R[i][j]) for i in range(3) for j in range(3)) < 0.01
    # a tilted pose between two sides is no side
    cal2 = S.SixSideCalibration(); st = cal2.feed(0.0, [S.G * 0.7, 0.0, S.G * 0.7], (0, 0, 0)); assert st["detected"] is None
    # an IMU that reports the specific force (-g on z at rest) is read with sign -1
    cal3 = S.SixSideCalibration(sign=-1); st = cal3.feed(0.0, [0.0, 0.0, -S.G], (0, 0, 0)); assert st["detected"] == "level"


def test_still_capture_restarts_when_moved_and_can_demand_level():
    sc = S.StillCapture(1.0, window_s=0.2)
    t = 0.0; st = None
    for _ in range(20):
        t += 0.05; st = sc.feed(t, [0, 0, S.G], (0.01, 0.0, 0.0))
    assert st["still"] and 0.6 < st["frac"] < 1.0 and not st["done"]
    t += 0.05; st = sc.feed(t, [0, 0, S.G], (0.5, 0.0, 0.0)); assert st["moved"] and st["frac"] == 0.0 and sc.restarts == 1
    for _ in range(30):
        t += 0.05; st = sc.feed(t, [0, 0, S.G], (0.01, 0.0, 0.0))
        if st["done"]:
            break
    assert st["done"]
    acc, gy, samples = sc.result(); assert abs(acc[2] - S.G) < 1e-9 and abs(gy[0] - 0.01) < 1e-9 and len(samples) > 15
    lv = S.StillCapture(0.5, level=True, sign=-1)
    st = lv.feed(0.1, [0, 0, -S.G], (0, 0, 0), rpy=(20.0, 0.0, 0.0)); assert st["tilted"] and st["frac"] == 0.0
    st = lv.feed(0.2, [0, 0, -S.G], (0, 0, 0), rpy=(0.5, -0.3, 0.0)); assert not st["tilted"] and lv.result()[0][2] > 0    # the sign makes it gravity


def test_zero_attitude_makes_the_pose_read_zero():
    m = AxonMaster(SimBackend(linear=False)); m.open_and_scan(); m.select(0); assert m.start()
    try:
        time.sleep(0.3)
        imu = S.find_imus([{"master": m, "cfg": None, "node": 1}])[0]
        m.b.imu_pose = [10.0, -20.0, 170.0]; time.sleep(0.1)
        rpys = [imu.read()["rpy"] for _ in range(20)]
        mean = S.mean_rpy(rpys); assert abs(mean[2]) > 90                                            # the sim's true yaw-90 mounting adds to the pose yaw
        new = S.zero_attitude(mean, imu.read_ref_frame())
        assert S.is_rotation(new) and imu.write_ref_frame(new); time.sleep(0.1)
        after = S.mean_rpy([imu.read()["rpy"] for _ in range(20)])
        assert all(abs(v) < 0.5 for v in after), after                                                 # this pose now reads 0, 0, 0
        m.b.imu_pose = [10.0, -20.0, 180.0]; time.sleep(0.1)
        after = S.mean_rpy([imu.read()["rpy"] for _ in range(20)]); assert abs(after[2] - 10.0) < 0.5    # and a 10 degree turn reads 10
    finally:
        m.stop()
    # the quaternion mean does not fold across +-180
    assert abs(abs(S.mean_rpy([(0, 0, 179.0), (0, 0, -179.0)])[2]) - 180.0) < 0.01


def _avg(imu, n=15):
    acc = [0.0, 0.0, 0.0]; gy = [0.0, 0.0, 0.0]; r = None
    for _ in range(n):
        r = imu.read(); acc = [a + b for a, b in zip(acc, r["accel"])]; gy = [a + b for a, b in zip(gy, r["gyro"])]; time.sleep(0.01)
    return [a / n for a in acc], [g / n for g in gy], r["rpy"]


def test_vn100_on_the_simulator_is_a_bench_to_calibrate():
    """The simulated IMU is mounted yawed 90 deg with a 1.5 deg roll error and has a gyro bias, none of which the stored calibration knows:
    the six placements recover the mounting, the hold-still capture the bias, and the level trim the residual."""
    m = AxonMaster(SimBackend(linear=False)); m.open_and_scan(); m.select(0); assert m.start()
    try:
        time.sleep(0.3)
        imus = S.find_imus([{"master": m, "cfg": None, "node": 1}])
        assert len(imus) == 1 and imus[0].kind == "vn100"
        imu = imus[0]; r = imu.read()
        assert r["ok"] and r["config"] == 1 and r["faults"] == [] and imu.identity()["serial"] == 100425
        acc, gy, rpy = _avg(imu)
        assert abs(acc[2] - S.G) < 0.1 and abs(rpy[0] - 1.5) < 0.3 and abs(rpy[2] - 90) < 0.5     # uncalibrated: the true mounting shows
        assert abs(gy[0] - 0.012) < 0.003 and abs(gy[1] + 0.008) < 0.003                               # the true bias shows
        assert S.flat(imu.read_ref_frame()) == [1, 0, 0, 0, 1, 0, 0, 0, 1]
        # six placements, as the page's buttons set them
        poses = S.SIDE_POSES
        meas = []
        for name, _, e in S.SIX_SIDES:
            m.b.imu_pose = list(poses[name]); time.sleep(0.05); meas.append(_avg(imu)[0])
        R = S.fit_rotation(meas, [e for _, _, e in S.SIX_SIDES])
        assert max(abs(R[i][j] - m.b.imu_true_mount[i][j]) for i in range(3) for j in range(3)) < 0.01
        assert imu.write_ref_frame(R) and abs(m.b.imu_nvm["imu__ref_frame__r01"] - R[0][1]) < 1e-6
        m.b.imu_pose = [0, 0, 0]; time.sleep(0.05); acc, gy, rpy = _avg(imu)
        assert abs(rpy[0]) < 0.3 and abs(rpy[1]) < 0.3 and abs(rpy[2]) < 0.5                            # calibrated: level reads level
        m.b.imu_pose = [10, 5, 30]; time.sleep(0.05); _, _, rpy = _avg(imu)
        assert [round(v) for v in rpy] == [10, 5, 30]
        # gyro bias
        gain = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        bias_sens = S.apply(S.transpose(imu.read_ref_frame()), list(gy))                                      # the compensation works in the sensor's axes, before the stored frame
        assert imu.write_gyro_cal(gain, bias_sens); time.sleep(0.05); _, gy2, _ = _avg(imu, 30)
        assert all(abs(v) < 0.002 for v in gy2)
        # the firmware's commands round-trip and the guard holds
        assert imu.verify_ref_frame()
        try:
            imu.write_ref_frame([[1, 0, 0], [0, 1, 0], [0, 0, 2]]); raise AssertionError("a non-rotation was written")
        except ValueError:
            pass
    finally:
        m.stop()


def test_signal_catalog_has_the_imu():
    from src import signals as SIG
    c = SIG.catalog(["imu__delta_vel_x__mps", "imu__c1_gyro_x__radps__c2_delta_theta_x__deg", "imu__quaternion_w__x", "imu__packets_dropped__x", "actuator__position__fxp_rad"], "rotary")
    assert "Sensors" in c and [g for g in c["Sensors"]] == ["IMU acceleration", "IMU rate", "IMU attitude", "IMU health"]
    assert c["Sensors"]["IMU rate"][0]["label"] == "IMU gyro x" and c["Sensors"]["IMU rate"][0]["unit"] == "rad/s"
    assert SIG.preset("IMU", [n for n, _, _ in S.FIELDS_VN100]) == ["imu__delta_vel_x__mps", "imu__delta_vel_y__mps", "imu__delta_vel_z__mps",
                                                                       "imu__c1_gyro_x__radps__c2_delta_theta_x__deg", "imu__c1_gyro_y__radps__c2_delta_theta_y__deg",
                                                                       "imu__c1_gyro_z__radps__c2_delta_theta_z__deg"]


if __name__ == "__main__":
    for n, f in sorted(globals().items()):
        if n.startswith("test_") and callable(f):
            f(); print("ok", n)


def test_the_two_side_models_are_kept_apart():
    """A real IMU keeps the body-sides model proven on the bench (0.8.64): nose = the reported +X end, left / right the -Y / +Y
    flanks, pictures pitched. The simulated IMU has the sensor's own sides: nose = the chamfered +Y end, left / right the +X / -X
    flanks. Same names, same order, so the page's bars and buttons serve both."""
    body, bposes = S.side_tables(False); sensor, sposes = S.side_tables(True)
    assert body is S.BODY_SIDES and sensor is S.SENSOR_SIDES and S.SIX_SIDES is S.BODY_SIDES and S.SIDE_POSES is S.BODY_POSES
    assert [n for n, _, _ in body] == [n for n, _, _ in sensor] == ["level", "nose up", "left side", "right side", "nose down", "upside down"]
    g = dict((n, e) for n, _, e in body)
    assert g["nose up"] == (-S.G, 0, 0) and g["nose down"] == (S.G, 0, 0) and g["left side"] == (0, -S.G, 0) and g["right side"] == (0, S.G, 0)
    assert bposes["nose up"] == (0, 90, 0) and bposes["left side"] == (-90, 0, 0)
    g = dict((n, e) for n, _, e in sensor)
    assert g["nose up"] == (0, -S.G, 0) and g["nose down"] == (0, S.G, 0) and g["left side"] == (S.G, 0, 0) and g["right side"] == (-S.G, 0, 0)
    assert sposes["nose up"] == (-90, 0, 0) and sposes["left side"] == (0, -90, 0)
    # each table agrees with its own pictures: the pose's gravity in the body frame is the side's expected gravity
    for sides, poses in ((body, bposes), (sensor, sposes)):
        for name, _, e in sides:
            Rm = S.rpy_to_matrix(*poses[name]); gb = S.apply(S.transpose(Rm), (0.0, 0.0, S.G))                  # body <- world applied to (0, 0, g), as the simulator does
            assert max(abs(gb[i] - e[i]) for i in range(3)) < 1e-6, (name, gb, e)


def test_zero_imu_is_the_test_steps_synchronous_zero():
    """sensors.zero_imu, behind the imu_zero test step: waits for the IMU to be still, stores the zero (a board IMU through its frame,
    a VN-100 on USB through its tare), reads the attitude after. A moving IMU times out; an abort stops it."""
    import threading
    m = AxonMaster(SimBackend(linear=False)); m.open_and_scan(); m.select(0); assert m.start()
    try:
        time.sleep(0.3)
        imu = S.find_imus([{"master": m, "cfg": None, "node": 1}])[0]
        m.b.imu_pose = [10.0, -20.0, 170.0]; time.sleep(0.1)
        logs = []
        ok, detail, info = S.zero_imu(imu, hold_s=0.4, timeout_s=10.0, log=logs.append)
        assert ok and "zero attitude set on node 1" in detail and S.is_rotation(info["frame"]) and len(info["before"]) == 3
        assert all(abs(v) < 0.5 for v in info["after"]) and any("stored in the IMU" in l for l in logs)
        after = S.mean_rpy([imu.read()["rpy"] for _ in range(20)]); assert all(abs(v) < 0.5 for v in after), after
        # not still: the hold starts over until the timeout
        stop = threading.Event()
        def shake():
            t0 = time.monotonic()
            while not stop.is_set():                                                                    # a 2 Hz, 20 deg roll swing: the gyro sees it on every cycle
                m.b.imu_pose = [10.0 + 20.0 * math.sin(2 * math.pi * 2.0 * (time.monotonic() - t0)), -20.0, 170.0]; time.sleep(0.004)
        th = threading.Thread(target=shake, daemon=True); th.start()
        try:
            ok, detail, info = S.zero_imu(imu, hold_s=0.5, timeout_s=1.5)
            assert not ok and "not still" in detail and info == {}
            ab = threading.Event(); ab.set()
            ok, detail, _ = S.zero_imu(imu, hold_s=0.5, timeout_s=5.0, abort=ab); assert not ok and detail == "aborted"
        finally:
            stop.set(); th.join(1.0)
    finally:
        m.stop()
    # the simulated VN100 (no board) and a VN-100 on USB (its tare) go the same way
    sim = S.SimImu(); sim.imu_pose = [5.0, 3.0, 40.0]
    ok, detail, info = S.zero_imu(sim, hold_s=0.3); assert ok and all(abs(v) < 0.5 for v in info["after"]) and "simulator" in detail
    class Tare:
        kind = "vn100_serial"; host = "VN-100 on fake"
        def __init__(self): self.tared = 0; self.rpy = (1.0, 2.0, 3.0)
        def read(self): return {"ok": True, "rpy": self.rpy, "accel": [0.0, 0.0, -S.G], "gyro": [0.0, 0.0, 0.0]}
        def tare(self): self.tared += 1; self.rpy = (0.0, 0.0, 0.0); return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    t = Tare(); ok, detail, info = S.zero_imu(t, hold_s=0.3)
    assert ok and t.tared == 1 and info["before"] == [1.0, 2.0, 3.0] and info["after"] == [0.0, 0.0, 0.0]


def test_the_imu_zero_step_in_the_engine():
    """The engine's imu_zero op calls the GUI's callback (node, params, abort) and fails plainly without one."""
    from src.testplan import TestEngine, Test, Step
    calls = []
    eng = TestEngine(lambda: None, None, lambda s: None, imu_zero=lambda node, params, abort: (calls.append((node, params)) or (True, "zeroed")))
    t = Test("t901", "imu zero", steps=[Step("imu_zero", 3, params={"imu": "any", "hold_s": 1.0})])
    assert eng.start(t, {}); t0 = time.time()
    while eng.running and time.time() - t0 < 10:
        time.sleep(0.05)
    assert eng.outcome == "PASS" and calls == [(3, {"imu": "any", "hold_s": 1.0})] and eng.results[0].detail == "zeroed"
    assert t.steps[0].label() == "imu_zero: reset the IMU to the origin (any, node 3)"
    eng2 = TestEngine(lambda: None, None, lambda s: None)
    assert eng2.start(t, {}); t0 = time.time()
    while eng2.running and time.time() - t0 < 10:
        time.sleep(0.05)
    assert eng2.outcome != "PASS" and "needs the GUI" in eng2.results[0].detail


def test_the_imu_zero_step_runs_before_the_lanes_of_a_parallel_test():
    from src.testplan import TestEngine, Test, Step, SETUP_OPS
    order = []
    class Mo:
        def connect(self): order.append("connect"); return True, ""
    eng = TestEngine(lambda: None, Mo(), lambda s: None, imu_zero=lambda node, params, abort: (order.append("imu_zero") or (True, "zeroed")))
    t = Test("t903", "zero then lanes", type="parallel", steps=[Step("imu_zero", 2, params={"imu": "any"}), Step("connect", 2), Step("connect", 1)])
    assert eng.start(t, {}); t0 = time.time()
    while eng.running and time.time() - t0 < 10:
        time.sleep(0.05)
    assert eng.outcome == "PASS" and order[0] == "imu_zero" and sorted(order[1:]) == ["connect", "connect"] and "imu_zero" in SETUP_OPS


def test_the_imu_track_clear_step_in_the_engine():
    from src.testplan import TestEngine, Test, Step, SETUP_OPS
    calls = []
    eng = TestEngine(lambda: None, None, lambda s: None, imu_track_clear=lambda node, params: (calls.append(node) or (True, "cleared")))
    t = Test("t904", "clear", steps=[Step("imu_track_clear", 1, params={})])
    assert eng.start(t, {}); t0 = time.time()
    while eng.running and time.time() - t0 < 10:
        time.sleep(0.05)
    assert eng.outcome == "PASS" and calls == [1] and "imu_track_clear" not in SETUP_OPS                 # a lane step, not a setup one: it runs where it is put
    assert t.steps[0].label().startswith("imu_track_clear: clear the Monitor's IMU track")
    eng2 = TestEngine(lambda: None, None, lambda s: None); assert eng2.start(t, {}); t0 = time.time()
    while eng2.running and time.time() - t0 < 10:
        time.sleep(0.05)
    assert eng2.outcome != "PASS" and "needs the GUI" in eng2.results[0].detail
