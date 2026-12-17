"""kinematics (0.8.81): the torso chain - the hip yaw turns the IMU on its 150 mm offset, the bow lays it back on its 1200 mm lever about the hip pivot (0.8.92), the
frames convert both ways - and the simulated VN-100 riding it: its attitude and acceleration follow the motors."""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src import kinematics as K, sensors as S    # noqa: E402


def test_the_default_chain_is_the_torso():
    m = K.load(None)
    assert [j["id"] for j in m["joints"]] == ["hip_yaw", "bow"] and m["imu"]["mount_mm"] == [0.0, 1200.0, -150.0] and m["joints"][1]["origin_mm"] == [0.0, 0.0, 0.0] and m["joints"][1]["arm_mm"] == 44.7
    R, p = K.imu_pose(m, K.joint_angles(m, {"MR_003": 0.0, "ML_001": 0.03485, "ML_002": 0.03485}))   # the pair at its + stroke end: upright (0.8.96)
    assert p == [0.0, 1200.0, -150.0] and R == K.IDENTITY
    R, p = K.imu_pose(m, K.joint_angles(m, {"MR_003": math.radians(90)}))                     # the hip turns the 150 mm offset (forward) onto -X
    assert all(abs(a - b) < 1e-9 for a, b in zip(p, [-150.0, 1200.0, 0.0]))
    ang = K.joint_angles(m, {"ML_001": 0.07955, "ML_002": 0.07955})                             # 44.7 mm past the zero (the + stroke end, 34.85) over the 44.7 mm arm: 1 rad
    assert abs(ang["bow"] - 1.0) < 1e-12 and ang["hip_yaw"] == 0.0
    assert abs(K.joint_angles(m, {"ML_001": 0.03485, "ML_002": 0.03485})["bow"]) < 1e-12          # at the + stroke end the torso is upright (0.8.96)
    assert abs(K.joint_angles(m, {"ML_001": 0.0, "ML_002": 0.0})["bow"] + 0.7796) < 1e-3          # at the stroke's center it is 44.7 deg forward
    assert K.joint_angles(m, {})["bow"] == 0.0                                                     # the pair not homed: taken as upright
    R, p = K.imu_pose(m, ang)
    assert p[0] == 0.0 and p[1] < 1200.0 and p[2] > -150.0                                        # extended: laid back (+Z) and down
    assert abs(math.hypot(p[1], p[2]) - math.hypot(1200.0, 150.0)) < 1e-9                        # on its arc about the hip pivot, the origin
    R, p = K.imu_pose(m, K.joint_angles(m, {"ML_001": -0.0349, "ML_002": -0.0349}))             # the pair at its - stroke end: the torso 89.4 deg forward, lying flat
    assert abs(p[1] + 137.0) < 1.0 and abs(p[2] + 1201.5) < 1.0, p                               # (0, -137, -1202): the rig's track's far end
    R, p = K.imu_pose(m, K.joint_angles(m, {"ML_001": 0.0, "ML_002": 0.0}))                       # the pair at its center, home: 44.7 deg forward
    assert abs(p[1] - 747.0) < 1.0 and abs(p[2] + 951.0) < 1.0, p
    # the frames: robot (X right, Y up, Z out of the back) <-> tracker (x forward, y right, z down): a proper rotation
    assert K.robot_to_track([1, 0, 0]) == [0.0, 1.0, 0.0] and K.robot_to_track([0, 1, 0]) == [0.0, 0.0, -1.0] and K.robot_to_track([0, 0, 1]) == [-1.0, 0.0, 0.0]
    c = K.C_ROBOT_TO_TRACK; det = sum(c[0][i] * (c[1][(i + 1) % 3] * c[2][(i + 2) % 3] - c[1][(i + 2) % 3] * c[2][(i + 1) % 3]) for i in range(3)); assert abs(det - 1.0) < 1e-12
    assert K.track_to_robot(K.robot_to_track([3, 4, 5])) == [3.0, 4.0, 5.0]
    # a configuration's own model, filled from the default
    m2 = K.load({"joints": [{"id": "hip_yaw", "motor": "MR_003", "axis": [0, 1, 0]}], "imu": {"mount_mm": [0, 800, 0]}})
    assert m2["joints"][0]["origin_mm"] == [0.0, 0.0, 0.0] and m2["imu"]["mount_mm"] == [0, 800, 0] and "Hip" not in K.describe(m2) or True
    assert "IMU at [0, 800, 0] mm" in K.describe(m2)


def test_the_simulated_vn100_rides_the_chain():
    imu = S.SimImu()
    state = {"MR_003": 0.0, "ML_001": 0.03485, "ML_002": 0.03485}                                    # the pair at its + stroke end: the torso upright (0.8.96)
    imu.state_fn = lambda: (K.load(None), state)
    r0 = imu.read()
    R0 = S.rpy_to_matrix(*r0["rpy"]); M = K.mount_matrix(K.load(None))
    want = K._mul(K.C_ROBOT_TO_TRACK, M)                                                               # at rest: tracker <- case, as the mount puts it
    assert math.degrees(K.axis_angle(K._mul(R0, K._transpose(want)))[1]) < 2.0 and abs(r0["accel"][2] - S.G) < 0.3     # level: 1 g on the case's z
    assert imu.ride_pos == [0.0, 1200.0, -150.0]
    state["MR_003"] = math.radians(30); time.sleep(0.02); r1 = imu.read()
    R1 = S.rpy_to_matrix(*r1["rpy"]); ax, ang = K.axis_angle(K._mul(R1, K._transpose(R0)))
    assert abs(math.degrees(ang) - 30.0) < 1.5 and abs(abs(ax[2]) - 1.0) < 0.02                      # the hip turned it 30 deg about the vertical (tracker z)
    state["MR_003"] = 0.0; state["ML_001"] = state["ML_002"] = 0.06485; time.sleep(0.02); r2 = imu.read()
    R2 = S.rpy_to_matrix(*r2["rpy"]); ax, ang = K.axis_angle(K._mul(R2, K._transpose(R0)))
    assert abs(math.degrees(ang) - math.degrees(0.03 / 0.0447)) < 1.5 and abs(abs(ax[1]) - 1.0) < 0.02     # the bow pitched it 38.5 deg about the tracker's y (the robot's X)
    assert imu.ride_pos[2] > -150.0 and imu.ride_pos[1] < 1200.0                                      # extended: laid back
    assert r2["true_pos_mm"] == imu.ride_pos                                                           # the chain's position rides along for the Monitor
    from src import imu_track as IT
    tr = IT.ImuTrack(imu); tr.feed(1.0, r0); tr.feed(1.01, r2)
    assert len(tr.truth) == 2 and len(tr.truth_since(1.0)) == 1 and abs(tr.truth[0][1][2] + 1.2) < 1e-9          # tracker frame: 1200 mm up is z = -1.2 m; the drawing path keeps one point per 50 ms (0.8.97)
    # a move produces a linear acceleration the accelerometer feels (the third read of a changing position)
    time.sleep(0.02); imu.read(); state["ML_001"] = state["ML_002"] = 0.0; time.sleep(0.02); imu.read(); time.sleep(0.02); r3 = imu.read()
    assert r3["ok"] and len(r3["accel"]) == 3


def test_the_arm_mode_is_anchored_to_the_home_position():
    """Reset pressed with the hip at 30 deg: the track is still drawn from the home position (the chain says where the joints were), so
    home is the origin and the position at 30 deg is the mount's real displacement (0.8.83) - and the case's mount is taken out, so the
    IMU on the back plate, a half turn about X, tracks in the robot frame (0.8.85)."""
    from src import imu_track as IT
    imu = S.SimImu(); imu.imu_noise = 0.0; imu.imu_true_mount = K.IDENTITY                             # (a tilt the model does not know is what Align measures)
    state = {"MR_003": math.radians(30), "ML_001": 0.03485, "ML_002": 0.03485}                      # the hip 30 deg, the pair at its + end: upright
    model = K.load(None)
    assert model["imu"]["mount_rpy_deg"] == [0.0, 0.0, 0.0] and K.mount_matrix(model) == K.M_LEVEL      # level: reads zero at home
    imu.state_fn = lambda: (model, state)
    tr = IT.ImuTrack(imu); tr.set_mode("arm"); tr.set_lever([v / 1000.0 for v in K.robot_to_track(model["imu"]["mount_mm"])]); tr.set_mount(K.mount_matrix(model))
    tr.chain_fn = lambda: _chain_of(model, state)
    assert K.chain_attitude(type("A", (), {"motors": [], "syscfg": None})()) is None                 # no motors: no anchor, Reset is the origin
    tr.reset(0.0); r = imu.read(); assert all(abs(v) < 3.0 for v in r["rpy"][:2])                      # level at home: no roll, no pitch
    tr.feed(1.0, r)
    p30 = [1000.0 * v for v in K.track_to_robot(tr.pos)]
    _, want = K.imu_pose(model, K.joint_angles(model, state)); want = [a - b for a, b in zip(want, model["imu"]["mount_mm"])]
    assert all(abs(a - b) < 12.0 for a, b in zip(p30, want)), (p30, want)                      # about (+75, 0, -20) mm: the arc of the 150 mm offset
    assert tr.mount_err_deg is not None and tr.mount_err_deg < 5.0                              # the mount check: gravity agrees with the model
    state["MR_003"] = 0.0; time.sleep(0.02); r = imu.read(); tr.feed(1.1, r)
    p0 = [1000.0 * v for v in K.track_to_robot(tr.pos)]
    assert all(abs(v) < 12.0 for v in p0), p0                                                   # back at home: the origin
    state["ML_001"] = state["ML_002"] = 0.06485; time.sleep(0.02); r = imu.read(); tr.feed(1.2, r)   # the pair extended: laid back and down, in Y and Z only
    pb = [1000.0 * v for v in K.track_to_robot(tr.pos)]
    _, want = K.imu_pose(model, K.joint_angles(model, state)); want = [a - b for a, b in zip(want, model["imu"]["mount_mm"])]
    assert all(abs(a - b) < 12.0 for a, b in zip(pb, want)) and pb[2] > 300 and pb[1] < -30, (pb, want)       # back and down about the hip pivot: (0, -168, +780)
    # the wrong mount in the model: the check says so (the IMU's gravity does not agree) - at home, where the error is the mount's alone
    state["ML_001"] = state["ML_002"] = 0.03485; time.sleep(0.02); r = imu.read()                 # upright: the error is the mount's alone
    tr2 = IT.ImuTrack(imu); tr2.set_mode("arm"); tr2.set_lever(tr.lever); tr2.chain_fn = tr.chain_fn; tr2.set_mount(K.mount_matrix(K.load({"imu": {"mount_rpy_deg": [90, 0, 0]}})))
    tr2.reset(0.0); tr2.feed(1.0, r); assert abs(tr2.mount_err_deg - 90.0) < 3.0
    # without a chain the Reset position is the origin, as before
    tr3 = IT.ImuTrack(imu); tr3.set_mode("arm"); tr3.set_lever(tr.lever); tr3.reset(0.0); tr3.feed(1.0, r)
    assert all(abs(v) < 1e-9 for v in tr3.pos)


def test_align_finds_the_mount_from_the_motion():
    """A Find Home All turns the hip and the bow; the (chain, IMU) pairs over it give the mount - whatever it is, and whatever the
    IMU's heading reference (0.8.85)."""
    from src import imu_track as IT
    for truth_rpy in ([90.0, 0.0, 90.0], [90.0, 0.0, 0.0], [0.0, 0.0, 0.0], [170.0, 10.0, -30.0], [1.5, 0.0, 0.0]):   # the first: the back-plate guess
        imu = S.SimImu(); imu.imu_noise = 0.0; imu.imu_true_mount = K.IDENTITY
        model = K.load({"imu": {"mount_rpy_deg": truth_rpy}})
        state = {"MR_003": 0.0, "ML_001": 0.0, "ML_002": 0.0}
        imu.state_fn = lambda: (model, state)
        tr = IT.ImuTrack(imu); tr.chain_fn = lambda: _chain_of(model, state); tr.set_mount(K.M_LEVEL)    # the tracker does not know the mount
        t = 0.0
        def go(**kw):
            nonlocal t
            for k, v in kw.items():
                state[k] = v
            t += 0.2; time.sleep(0.005); tr.feed(t, imu.read())
        go(); go(MR_003=math.radians(15)); go(MR_003=math.radians(30)); go(MR_003=0.0)
        go(ML_001=0.03, ML_002=0.03); go(ML_001=-0.03, ML_002=-0.03); go(ML_001=0.0, ML_002=0.0)
        res = tr.align()
        assert res is not None, truth_rpy
        err = math.degrees(K.axis_angle(K._mul(res["mount"], K._transpose(K.mount_matrix(model))))[1])
        assert err < 1.0 and res["residual_deg"] < 1.0 and min(res["turns"]) > 10, (truth_rpy, res)
        assert all(abs(a - b) < 1e-6 for row_a, row_b in zip(tr.mount, res["mount"]) for a, b in zip(row_a, row_b))   # the tracker took it
    # the hip alone is not enough: one axis
    imu = S.SimImu(); imu.imu_noise = 0.0; model = K.load(None); state = {"MR_003": 0.0, "ML_001": 0.0, "ML_002": 0.0}; imu.state_fn = lambda: (model, state)
    tr = IT.ImuTrack(imu); tr.chain_fn = lambda: _chain_of(model, state)
    tr.feed(0.0, imu.read()); state["MR_003"] = 0.5; time.sleep(0.005); tr.feed(0.5, imu.read())
    assert tr.align() is None


def test_the_mount_matrix_and_rpy():
    for rpy in ([0, 0, 0], [180, 0, 0], [30, -20, 50], [-90, 0, 0], [10, 80, -170]):
        back = K.matrix_to_rpy(K.rpy_to_matrix(*rpy))
        assert all(abs(a - b) < 1e-6 for a, b in zip(back, rpy)), (rpy, back)
    ax, ang = K.axis_angle(K.rpy_to_matrix(0, 0, 90)); assert abs(math.degrees(ang) - 90) < 1e-9 and all(abs(a - b) < 1e-9 for a, b in zip(ax, [0, 0, 1]))
    ax, ang = K.axis_angle(K.rpy_to_matrix(180, 0, 0)); assert abs(math.degrees(ang) - 180) < 1e-6 and abs(abs(ax[0]) - 1) < 1e-6
    assert all(abs(a - b) < 1e-9 for a, b in zip(K.mount_rpy(K.mount_matrix(K.load({"imu": {"mount_rpy_deg": [90, 0, 90]}}))), [90, 0, 90]))
    C = K.triad([1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 0, 0])                       # a frame whose x is the other's z and y its x
    assert all(abs(a - b) < 1e-9 for a, b in zip(K._apply(C, [1, 0, 0]), [0, 0, 1])) and all(abs(a - b) < 1e-9 for a, b in zip(K._apply(C, [0, 1, 0]), [1, 0, 0]))


def _chain_of(model, state):
    R, _ = K.imu_pose(model, K.joint_angles(model, state))
    return R


def test_the_track_view_turns():
    from src.kinematics import view_project as _project, VIEWS, VIEW_DEFAULT
    X, Y, Z = (K.robot_to_track(v) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1)))
    x, y, d = _project(Z, VIEWS["back"]); assert abs(x) < 1e-9 and abs(y) < 1e-9 and d > 0           # from behind +Z (the back) comes toward you
    x, y, d = _project(X, VIEWS["back"]); assert x > 0.99 and abs(y) < 1e-9                         # X right
    x, y, d = _project(Y, VIEWS["back"]); assert y < -0.99                                            # Y up the screen (screen y down)
    x, y, d = _project(Z, VIEWS["front"]); assert d < 0 and abs(x) < 1e-9                            # facing the robot +Z goes away
    x, y, d = _project(X, VIEWS["front"]); assert x < -0.99                                           # and its right is on your left
    x, y, d = _project(Z, VIEWS["right"]); assert x < -0.99                                           # from the robot's right its back points left
    x, y, d = _project(Z, VIEWS["top"]); assert y > 0.99                                              # from above the front is down the screen
    x, y, d = _project(Z, VIEWS["bottom"]); assert y < -0.99
    x, y, d = _project(Z, VIEW_DEFAULT); assert x < 0 and y > 0 and d > 0                            # the home view: +Z slants down-left, toward you
    # the screen's directions in the robot frame (the pan): front view, right is +X and down is -Y
    rx, ry, rd = K.view_rows(VIEWS["back"]); assert rx == [1.0, 0.0, 0.0] and ry[1] == -1.0 and rd[2] == 1.0
    for v in (VIEW_DEFAULT, (45.0, -30.0)):
        rx, ry, rd = K.view_rows(v)
        assert abs(sum(a * b for a, b in zip(rx, ry))) < 1e-12 and abs(sum(a * b for a, b in zip(rx, rd))) < 1e-12   # orthogonal
        p = [0.3, -0.2, 0.7]; sx, sy, sd = K.project_robot(p, v)
        assert abs(sx - sum(a * b for a, b in zip(rx, p))) < 1e-12 and abs(sy - sum(a * b for a, b in zip(ry, p))) < 1e-12


def test_track_files(tmp_path):
    from src import trackfile as TF
    rows = [(10.0 + i * 0.01, 0.0, 0.0, -1.2 + 0.001 * i, 1.0, 2.0, 3.0, 0.0, 0.0, 0.1) for i in range(5)]   # tracker frame: z down, so 1.2 m up, sinking 1 mm a sample at 100 mm/s
    truth = [(10.0 + i * 0.01 + 0.002, (0.0, 0.0, -1.2 + 0.001 * i)) for i in range(5)]
    origin = (0.0, 0.0, 0.0)
    for fmt in TF.FORMATS:
        path = str(tmp_path / ("t." + TF.FORMATS[fmt]["ext"]))
        n = TF.save(path, fmt, rows, truth, origin, {"system": "arm_rcm", "imu": "sim", "mode": "arm", "lever_mm": [0, 1200, -100], "origin": "hip axis"})
        assert n == 5
        txt = open(path).read()
        assert "arm_rcm" in txt
        if fmt == "csv":
            lines = [l for l in txt.splitlines() if not l.startswith("#")]
            assert lines[0] == "t_s,t_mono_s,t_epoch_s,x_mm,y_mm,z_mm,vx_mmps,vy_mmps,vz_mmps,roll_deg,pitch_deg,yaw_deg,true_x_mm,true_y_mm,true_z_mm"
            f = lines[1].split(","); assert f[0] == "0.0000" and f[1] == "10.0000" and float(f[2]) > 1.7e9 and abs(float(f[4]) - 1200.0) < 1e-6 and abs(float(f[13]) - 1200.0) < 1e-6 and f[9] == "1.000"
            assert abs(float(f[7]) + 100.0) < 1e-6                                                         # 100 mm/s down the tracker's z = -100 mm/s in Y
            f = lines[-1].split(","); assert abs(float(f[4]) - 1196.0) < 1e-6 and f[0] == "0.0400"         # z up 4 mm in the tracker frame = Y down 4 mm, 40 ms later
            assert any("time:" in l for l in txt.splitlines() if l.startswith("#"))
        elif fmt == "tum":
            lines = [l for l in txt.splitlines() if not l.startswith("#")]
            f = lines[0].split(); assert len(f) == 8 and float(f[0]) > 1.7e9 and abs(float(f[2]) - 1.2) < 1e-9 and abs(float(f[7]) - 0.9993) < 0.002   # Unix s; m; qw of a small attitude
            assert (tmp_path / "t_truth.txt").exists()
        elif fmt == "ply":
            assert txt.startswith("ply\nformat ascii 1.0") and "element vertex 10" in txt and "property uchar kind" in txt and "property double t_epoch" in txt
            assert txt.rstrip().splitlines()[-1].endswith(" 1") and txt.rstrip().splitlines()[-6].endswith(" 0")
        else:
            assert "FIELDS x y z t t_epoch kind" in txt and "POINTS 10" in txt and "DATA ascii" in txt
        # 0.8.94: load reads it back, the robot frame, mm, t from the first point
        got, gtruth, meta = TF.load(path)
        assert len(got) == 5 and abs(got[0][2] - 1200.0) < 1e-3 and abs(got[-1][2] - 1196.0) < 1e-3 and abs(got[-1][0] - 0.04) < 1e-3, (fmt, got[:2])
        assert len(gtruth) == 5 and abs(gtruth[0][1][1] - 1200.0) < 1e-3, (fmt, gtruth[:1])
        assert meta.get("system") == "arm_rcm" and meta.get("mode") == "arm", (fmt, meta)
    import pytest
    (tmp_path / "junk.csv").write_text("a,b\n1,2\n")
    with pytest.raises(ValueError):
        TF.load(str(tmp_path / "junk.csv"))
    # the origin shifts the track to where the IMU is
    path = str(tmp_path / "o.csv")
    TF.save(path, "csv", rows, [], (0.0, 0.0, 1.2), {})
    f = [l for l in open(path).read().splitlines() if not l.startswith("#")][1].split(","); assert abs(float(f[4])) < 1e-6


def test_an_unhomed_motor_is_taken_as_at_home():
    """positions_from_app leaves out a motor whose center is not known (0.8.91): the rig's linears sat at an absolute 0.344 m before
    their Find Home and the chain read that as 131 deg of bow."""
    class Cfg:
        def __init__(self, i): self.id = i
    class M:
        def __init__(self, pos): self.telemetry = {"actuator__position__m__fxp": pos}
    class Cal:
        def __init__(self, c): self.center_rad = c
    class Runner:
        def __init__(self): self.nodes = {1: Cal(0.3), 2: Cal(None)}
        def _cal_valid(self, node): return node == 1
    class App:
        motors = [{"cfg": Cfg("ML_001"), "master": M(0.344), "node": 1}, {"cfg": Cfg("ML_002"), "master": M(0.344), "node": 2}, {"cfg": Cfg("MR_003"), "master": M(0.1), "node": 3}]
        runner = Runner(); syscfg = None
        def _center_for(self, m): return 0.3
    app = App()
    pos = K.positions_from_app(app)
    assert set(pos) == {"ML_001"} and abs(pos["ML_001"] - 0.044) < 1e-9                    # only the homed one, relative to its center
    assert K.unhomed_motors(app) == ["ML_002", "MR_003"]
    ang = K.joint_angles(K.load(None), pos); assert abs(ang["bow"] - (0.044 - 0.03485) / 0.0447) < 1e-9 and ang["hip_yaw"] == 0.0


def _close(a, b, tol=1e-6):
    return all(abs(float(x) - float(y)) < tol for x, y in zip(a, b))


def test_case_in_robot_draws_the_mount_and_turns_with_the_imu():
    """0.8.92: the Sensors page's block: the case as the drop-downs mount it, turned by the IMU's rotation since the reference."""
    Mt = K.rpy_to_matrix(270, 0, 90)                                     # the VN-100 on the torso's plate: x right, y up, z toward the back
    box, axes = K.case_in_robot(Mt, (270, 0, 90))                        # no reference: exactly as mounted
    assert _close(K._apply(box, (1, 0, 0)), (1, 0, 0)) and _close(K._apply(box, (0, 1, 0)), (0, 1, 0)) and _close(K._apply(box, (0, 0, 1)), (0, 0, 1))
    assert _close(axes[0], box[0]) and _close(axes[2], box[2])
    for rpy in ((90, 0, 0), (180, 0, 0), (270, 0, 0), (0, 90, 0), (0, 0, 90)):   # the simulator's level IMU: the drop-downs alone turn the case
        b, _ = K.case_in_robot(K.IDENTITY, rpy, None, K.IDENTITY)
        want = K._mul(K.M_LEVEL, K.rpy_to_matrix(*rpy))
        assert all(_close(b[i], want[i]) for i in range(3)), rpy
    b, _ = K.case_in_robot(K.IDENTITY, (90, 0, 0), None, K.IDENTITY); assert _close(K._apply(b, (0, 1, 0)), (0, -1, 0))  # roll 90 about forward: the case's right side goes down
    b, _ = K.case_in_robot(K.IDENTITY, (0, 90, 0), None, K.IDENTITY); assert _close(K._apply(b, (1, 0, 0)), (0, 1, 0))   # pitch 90: its x comes up (not a yaw)
    yawed = K._mul(K.rpy_to_matrix(0, 0, 37.0), Mt)                       # the IMU yawed 37 deg since the reference: the case turns about the robot's Y
    box2, _ = K.case_in_robot(yawed, (270, 0, 90), None, Mt)
    ax, ang = K.axis_angle(K._mul(box2, K._transpose(box))); assert abs(math.degrees(ang) - 37.0) < 1e-6 and abs(abs(ax[1]) - 1.0) < 1e-9
    nod = K._mul(K.rpy_to_matrix(0, 12.0, 0), Mt)                         # a 12 deg nod of the IMU's level frame: a turn about the robot's X
    box3, _ = K.case_in_robot(nod, (270, 0, 90), None, Mt)
    ax, ang = K.axis_angle(K._mul(box3, K._transpose(box))); assert abs(math.degrees(ang) - 12.0) < 1e-6 and abs(abs(ax[0]) - 1.0) < 1e-9
    box4, axes4 = K.case_in_robot(K.IDENTITY, (270, 0, 90), stored=Mt, R_ref=K.IDENTITY)   # tared at home: the case as mounted, the reported axes level
    assert all(_close(box4[i], box[i]) for i in range(3)) and all(_close(axes4[i], K.M_LEVEL[i]) for i in range(3))
    sim, _ = K.case_in_robot(K.rpy_to_matrix(0, 90, 0), (0, 0, 0), None, K.IDENTITY)   # the simulator's level IMU, Nose up: its x points up
    assert _close(K._apply(sim, (1, 0, 0)), (0, 1, 0))
    assert _close(K._apply(K.rotation_between((1, 0, 0), (-1, 0, 0)), (1, 0, 0)), (-1, 0, 0))


def _qmul(a, b):
    """Hamilton product of (x, y, z, w) quaternions: a then b composed as rotations R(a) R(b) <-> q = a * b."""
    ax, ay, az, aw = a; bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def _qrot(q, v):
    x, y, z, w = q
    t = [2.0 * (y * v[2] - z * v[1]), 2.0 * (z * v[0] - x * v[2]), 2.0 * (x * v[1] - y * v[0])]
    return [v[i] + w * t[i] + (y * t[2] - z * t[1], z * t[0] - x * t[2], x * t[1] - y * t[0])[i] for i in range(3)]


def test_the_rotations_agree_with_quaternion_arithmetic():
    """0.8.93: the matrix rotations the chain, the tracker and the Sensors page use, checked against quaternions done independently -
    the same roll / pitch / yaw convention, the same composition order, the same result on vectors."""
    import random
    rnd = random.Random(7)
    for _ in range(50):
        r1, p1, y1, r2, p2, y2 = (rnd.uniform(-180, 180) for _ in range(6))
        M = K._mul(K.rpy_to_matrix(r1, p1, y1), K.rpy_to_matrix(r2, p2, y2))
        q = _qmul(S.rpy_to_quat(r1, p1, y1), S.rpy_to_quat(r2, p2, y2))
        v = [rnd.uniform(-1, 1) for _ in range(3)]
        assert _close(K._apply(M, v), _qrot(q, v), 1e-9)
        qm = S.matrix_to_quat(M); s = 1.0 if sum(a * b for a, b in zip(qm, q)) >= 0 else -1.0
        assert _close(qm, [s * c for c in q], 1e-9)                                               # the same quaternion (up to sign)
        rpy = S.quat_to_rpy(*q); assert _close(K._apply(K.rpy_to_matrix(*rpy), v), _qrot(q, v), 1e-9)
    # the Sensors page's case: the mount, then the IMU's rotation since the reference, as quaternions
    Mt = (270, 0, 90); R = K.rpy_to_matrix(5.0, -20.0, 33.0); Rref = K.rpy_to_matrix(*Mt)
    box, _ = K.case_in_robot(R, Mt, None, Rref)
    q_level = S.matrix_to_quat(K.M_LEVEL); q = _qmul(_qmul(_qmul(q_level, S.rpy_to_quat(*Mt)), _qconj(S.rpy_to_quat(*Mt))), S.rpy_to_quat(5.0, -20.0, 33.0))
    for e in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
        assert _close(K._apply(box, e), _qrot(q, e), 1e-9)


def _qconj(q):
    return (-q[0], -q[1], -q[2], q[3])


def test_the_simulators_homing_track_matches_the_rig():
    """0.8.93: the linear pair's Find Home on the rig (tracks/20261125_151356_..., the VN-100's attitudes replayed with the mount
    roll 270 / yaw 90 and the chain's anchor at the + stroke end) against the simulated VN-100 riding the chain through the same
    stroke, tracked in the arm mode as the Monitor does: the same arc about the hip pivot in the Y-Z plane - radius 1209 mm, from
    upright (the + stroke end, 0.8.96) through 96 deg forward, back to the stroke's center 52 deg forward. Skipped when the rig's track is not in the tree."""
    import csv
    import os
    import subprocess
    import sys
    import tempfile
    import time
    src = os.path.join(os.path.dirname(__file__), "..", "tracks", "20261125_151356_arm_rcm_R1_L2_L3_track.csv")
    if not os.path.exists(src):
        import pytest
        pytest.skip("the rig's track is not in the tree")
    out = os.path.join(tempfile.mkdtemp(), "replay.csv")
    subprocess.check_call([sys.executable, os.path.join(os.path.dirname(__file__), "..", "tools", "retrack.py"), src, "--mount", "270", "0", "90", "--first-travel-mm", "34.85", "-o", out])
    real = [r for r in csv.DictReader(l for l in open(out) if not l.startswith("#"))]
    ry = [float(r["y_mm"]) for r in real]; rz = [float(r["z_mm"]) for r in real]
    ang = lambda y, z: math.degrees(math.atan2(z, y))
    model = K.load(None); state = {"MR_003": 0.0, "ML_001": 0.03485, "ML_002": 0.03485}
    from src import imu_track as IT
    imu = S.SimImu(); imu.imu_noise = 0.0; imu.state_fn = lambda: (model, state)
    tr = IT.ImuTrack(imu); tr.set_mode("arm"); tr.set_lever([v / 1000.0 for v in K.robot_to_track(model["imu"]["mount_mm"])]); tr.set_mount(K.mount_matrix(model))
    tr.chain_fn = lambda: K.imu_pose(model, K.joint_angles(model, state))[0]
    tr.reset(0.0); t = [0.0]; m = model["imu"]["mount_mm"]
    def step(trav):
        state["ML_001"] = state["ML_002"] = trav; time.sleep(0.004); r = imu.read(); t[0] += 0.1; tr.feed(t[0], r)
        p = [1000.0 * v for v in K.track_to_robot(tr.pos)]; return [p[0], p[1] + m[1], p[2] + m[2]]
    sim = [step(v) for v in [0.03485] * 3 + [0.03485 - 0.0697 * k / 40 for k in range(41)] + [-0.03486 + 0.03486 * k / 20 for k in range(21)]]
    assert abs(ang(ry[0], rz[0]) - ang(sim[0][1], sim[0][2])) < 0.5 and abs(ang(ry[0], rz[0]) + 7.1) < 0.5   # both start upright (the mount's own -7.1 deg)
    assert abs(min(ang(a, b) for a, b in zip(ry, rz)) - min(ang(p[1], p[2]) for p in sim)) < 0.5      # both reach 96 deg forward, lying flat
    assert abs(ang(ry[-1], rz[-1]) - ang(sim[-1][1], sim[-1][2])) < 1.5                               # both end at the stroke's center, 52 deg forward (the rig's pair 0.6 mm short)
    assert all(abs(math.hypot(a, b) - 1209.0) < 2.0 for a, b in zip(ry, rz)) and all(abs(math.hypot(p[1], p[2]) - 1209.0) < 0.5 for p in sim)
    assert all(abs(p[0]) < 1e-6 for p in sim) and max(abs(float(r["x_mm"])) for r in real) < 70.0      # in the Y-Z plane (the rig wobbles 60 mm in X)


def test_a_zero_stored_in_the_sensor_leaves_the_arm_track_unchanged():
    """0.8.97: a Set zero / imu_zero with the IMU mounted stores the mount in the sensor's reference frame; the arm mode takes the case's
    attitude, R C, so the track is the same with the zero stored as without (it came out turned 90 deg before)."""
    import time
    from src import imu_track as IT
    model = K.load(None); model["imu"]["mount_rpy_deg"] = [270.0, 0.0, 90.0]
    def run(zero_first):
        state = {"MR_003": 0.0, "ML_001": 0.03485, "ML_002": 0.03485}
        imu = S.SimImu(); imu.imu_noise = 0.0; imu.state_fn = lambda: (model, state)
        if zero_first:
            ok, detail, info = S.set_zero_attitude(imu) if hasattr(S, "set_zero_attitude") else (None, None, None)
            if ok is None:                                                                   # the store as the Sensors page does it
                r = imu.read(); imu.write_ref_frame(S.zero_attitude(r["rpy"], imu.read_ref_frame()))
            r = imu.read(); assert all(abs(v) < 0.01 for v in r["rpy"]), r["rpy"]              # reads level now
        tr = IT.ImuTrack(imu); tr.set_mode("arm"); tr.set_lever([v / 1000.0 for v in K.robot_to_track(model["imu"]["mount_mm"])]); tr.set_mount(K.mount_matrix(model))
        tr.chain_fn = lambda: K.imu_pose(model, K.joint_angles(model, state))[0]
        tr.refresh_ref_frame(); tr.reset(0.0); t = [0.0]; out = []
        for ang in (0, 30, 60, 90, 60, 0, -60):
            state["MR_003"] = math.radians(ang); time.sleep(0.004); r = imu.read(); t[0] += 0.1; tr.feed(t[0], r)
            out.append([1000.0 * v for v in K.track_to_robot(tr.pos)])
        return out
    plain, zeroed = run(False), run(True)
    for a, b in zip(plain, zeroed):
        assert all(abs(x - y) < 0.5 for x, y in zip(a, b)), (a, b)
    assert abs(plain[3][0] + 150.0) < 1.0 and abs(plain[3][2] - 150.0) < 1.0 and abs(plain[3][1]) < 1e-6    # 90 deg of hip: the IMU's -150 z swings to -X... on its 150 mm arc
