"""The Livox Mid-360's mount on the robot (0.8.103): the angles worked out from how it is bolted on, the robot model's entry for the
Livox IMU beside the VN-100's, the 45 degree ORIENTATION steps, the simulated lidar riding the chain, the lidar_connect test step
and the tool that writes the mount into the configurations and the tests."""
import copy, math, os, sys, threading, time, types
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from src import kinematics as K, livox as LX, sensors as S, testplan as TP

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import livox_mount as TOOL


def _wait(cond, seconds=5.0):
    t0 = time.time()
    while time.time() - t0 < seconds:
        if cond():
            return True
        time.sleep(0.05)
    return bool(cond())


def test_the_torso_mount_is_worked_out_from_how_the_lidar_is_bolted_on():
    """At (0, 1000, -100) mm, the connector along the robot's +X, rolled 45 deg about the lidar's own X: the IMU is roll 45, pitch 0,
    yaw 270 from level and the lidar's extrinsics in the robot frame are roll 135, pitch 0, yaw 180."""
    m = K.lidar_mount("+x", 45.0, 0.0, 0.0, (0.0, 1000.0, -100.0))
    assert m["mount_rpy_deg"] == [45.0, 0.0, 270.0] and m["mount_mm"] == [0.0, 1000.0, -100.0]
    assert m["extrinsic"] == [135.0, 0.0, 180.0, 0.0, 1000.0, -100.0]
    x, y, z = m["axes"]                                                  # the lidar's axes in the robot frame (X right, Y up, Z back)
    assert x == [-1.0, 0.0, 0.0]                                         # X points away from the connector: to the robot's left
    assert abs(z[1] - math.sqrt(0.5)) < 1e-3 and abs(z[2] + math.sqrt(0.5)) < 1e-3 and z[0] == 0.0     # the dome's axis: up and 45 deg toward the front (-Z)
    # Livox's own definition gives the same axes back: p_robot = Rz(yaw) Ry(pitch) Rx(roll) p_lidar + t
    R = K.rpy_to_matrix(*m["extrinsic"][0:3])
    assert all(abs(R[i][j] - (x, y, z)[j][i]) < 1e-3 for i in range(3) for j in range(3))
    back = K.mount_from_extrinsic(m["extrinsic"]); assert back == {"mount_rpy_deg": [45.0, 0.0, 270.0], "mount_mm": [0.0, 1000.0, -100.0]}
    # the default model carries it, and it is what DEFAULTS holds for the Lidars page
    model = K.load(None)
    assert model["imus"]["livox"]["mount_rpy_deg"] == [45.0, 0.0, 270.0] and K.lidar_extrinsic(model) == LX.DEFAULTS["extrinsic"]
    # with no roll the dome is straight up; rolled the other way it leans toward the back
    assert K.lidar_mount("+x")["axes"][2] == [0.0, 1.0, 0.0] and K.lidar_mount("+x", -45.0)["axes"][2][2] > 0.7
    assert K.lidar_mount("-z")["axes"][0] == [0.0, 0.0, 1.0]            # connector to the front: X to the back


def test_the_robot_model_keeps_a_mount_for_the_livox_imu_beside_the_vn100s():
    cfg = types.SimpleNamespace(robot_model={"imu": {"mount_rpy_deg": [270.0, 0.0, 90.0]}}, lidars={})
    app = types.SimpleNamespace(syscfg=cfg)
    lx = types.SimpleNamespace(kind="livox_imu"); vn = types.SimpleNamespace(kind="vn100_serial")
    assert K.mount_key(lx) == "livox" and K.mount_key("livox") == "livox" and K.mount_key(vn) == "" and K.mount_key(None) == ""
    assert K.model_for(app, vn)["imu"]["mount_rpy_deg"] == [270.0, 0.0, 90.0] and K.model_for(app, vn)["imu"]["mount_mm"] == [0.0, 1200.0, -150.0]
    mine = K.model_for(app, lx)
    assert mine["imu"]["mount_rpy_deg"] == [45.0, 0.0, 270.0] and mine["imu"]["mount_mm"] == [0.0, 1000.0, -100.0] and mine["imu_key"] == "livox"
    # the chain puts each where its own mount is
    _, p = K.imu_pose(mine, {}); assert p == [0.0, 1000.0, -100.0]
    # writing one leaves the other; the lidar's extrinsics in the configuration follow the Livox mount
    K.set_mount(app, lx, mount_rpy_deg=[90, 0, 270])
    assert cfg.robot_model["imus"]["livox"]["mount_rpy_deg"] == [90.0, 0.0, 270.0] and cfg.robot_model["imu"]["mount_rpy_deg"] == [270.0, 0.0, 90.0]
    assert cfg.lidars["livox"]["extrinsic"][0:3] == [180.0, 0.0, 180.0] and cfg.lidars["livox"]["extrinsic"][3:] == [0.0, 1000.0, -100.0]
    K.set_mount(app, vn, mount_rpy_deg=[0, 0, 0])
    assert cfg.robot_model["imu"]["mount_rpy_deg"] == [0.0, 0.0, 0.0] and cfg.robot_model["imus"]["livox"]["mount_rpy_deg"] == [90.0, 0.0, 270.0]
    # a configuration file's entry is read back, parts it leaves out filled in
    m = K.load({"imus": {"livox": {"mount_rpy_deg": [0, 0, 180]}}})
    assert m["imus"]["livox"] == {"mount_mm": [0.0, 1000.0, -100.0], "link": "bow", "mount_rpy_deg": [0, 0, 180]}
    assert "livox IMU at" in K.describe(m)


def test_the_orientation_drop_downs_step_by_45_degrees():
    assert S.MOUNT_ANGLES == (0, 45, 90, 135, 180, 225, 270, 315)
    assert S.mount_label(45, 0, 270) == "Roll 45°, Yaw 270°" and S.mount_name(45, 0, 270) == "ROTATION_ROLL_45_YAW_270"
    (r, p, y), d = S.mount_from_matrix(S.mount_rotation(45, 0, 270)); assert (r, p, y) == (45, 0, 270) and d < 1e-9
    (r, p, y), d = S.mount_from_matrix(S.mount_rotation(180, 0, 90)); assert (r, p, y) == (180, 0, 90)             # the quarter turns are named as before
    for name, R in S.MOUNT_ORIENTATIONS.items():                         # every one of QGroundControl's, the 45 degree yaws too, is found exactly
        assert S.mount_from_matrix(R)[1] < 1e-9, name
    src = open(os.path.join(os.path.dirname(__file__), "..", "src", "gui_sensors.py")).read()
    assert "v / 45.0)) * 45 % 360" in src and "/ 90.0)) * 90" not in src  # the drop-downs follow a model mount in 45 degree steps


def test_the_simulated_lidar_rides_the_robot_at_its_mount():
    """With a robot selected the simulated lidar sits on the torso as the model's Livox mount says: at home it reads the mount's 45 deg
    roll and reports where the chain puts it. With no robot it is a level sensor on the bench."""
    class App:
        simulate = True
        syscfg = types.SimpleNamespace(robot_model={}, lidars={})
        motors = []
        def log(self, m): pass
    app = App()
    m = LX.LivoxManager(app, simulate=True)
    try:
        m.connect(simulated=True)
        imu = m.imu
        assert _wait(lambda: imu.read()["ok"])
        time.sleep(1.0); r = imu.read()
        assert abs(r["rpy"][0]) < 1.0 and abs(r["rpy"][1]) < 1.0 and "true_pos_mm" not in r      # the bench
        app.motors = [{"cfg": None, "master": None}]                         # a robot is selected (its joints at home)
        assert _wait(lambda: abs(imu.read()["rpy"][0] - 45.0) < 1.5 and abs(imu.read()["rpy"][1]) < 1.5, 8.0), imu.read()["rpy"]
        assert imu.read()["true_pos_mm"] == [0.0, 1000.0, -100.0]
        _ts, gyro, acc = m.client.last_imu                                   # the lidar's own axes: gravity split between its Y and Z, none on X
        assert abs(acc[0]) < 0.03 and abs(acc[1] - math.sqrt(0.5)) < 0.03 and abs(acc[2] - math.sqrt(0.5)) < 0.03, acc
        K.set_mount(app, "livox", mount_rpy_deg=[0, 0, 270])                 # the model changed: the simulated lidar follows it
        assert _wait(lambda: abs(imu.read()["rpy"][0]) < 1.5, 8.0), imu.read()["rpy"]
    finally:
        m.shutdown()


def test_the_lidar_connect_step():
    assert "lidar_connect" in TP.OPS and TP.SETUP_OPS == ("system", "lidar_connect", "imu_connect", "imu_zero")
    s = TP.Step("lidar_connect", 1, params={"lidar": "sim"}); assert s.label() == "lidar_connect: connect the Livox lidar and its IMU (sim)"
    got = []
    eng = TP.TestEngine(lambda: None, None, lambda m: None, lidar_connect=lambda node, params, abort: (got.append((node, params)) or True, "ok"))
    assert eng._do(s) == (True, "ok") and got == [(1, {"lidar": "sim"})]
    eng2 = TP.TestEngine(lambda: None, None, lambda m: None)
    ok, detail = eng2._do(s); assert not ok and "needs the GUI" in detail


def test_the_tool_writes_the_mount_into_tests_and_configurations_once():
    mount = K.lidar_mount("+x", 45.0, 0.0, 0.0, (0.0, 1000.0, -100.0))
    test = {"test_id": "t", "steps": [{"op": "imu_zero", "node": 2, "move_id": "", "duration_s": 0.0, "start_s": 0.0, "params": {"imu": "any"}},
                                      {"op": "system", "node": 2, "move_id": "", "duration_s": 0.0, "start_s": 0.0, "params": {"config": "a.json"}},
                                      {"op": "enable", "node": 2, "move_id": "", "duration_s": 0.0, "start_s": 0.0, "params": {}}],
            "monitor": {"source": "imu:serial:100426", "group": "Attitude", "signals": ["att_roll"], "window_s": 10.0}}
    notes = TOOL.patch_test(test, "sim", TOOL.SIM_SERIAL, mount)
    assert len(notes) == 3 and [s["op"] for s in test["steps"]] == ["imu_zero", "system", "lidar_connect", "imu_zero", "enable"]
    assert test["steps"][2]["params"] == {"lidar": "sim", "mount": {"mount_mm": [0.0, 1000.0, -100.0], "mount_rpy_deg": [45.0, 0.0, 270.0]}} and test["steps"][2]["node"] == 2
    assert test["steps"][3]["params"] == {"imu": "livox", "hold_s": 1.5} and test["steps"][0]["params"] == {"imu": "any"}
    assert test["monitor"] == {"source": "imu:serial:47MCPSIM000001", "group": "Attitude", "signals": ["att_roll"], "window_s": 10.0}
    assert TOOL.patch_test(test, "sim", TOOL.SIM_SERIAL, mount) == []                        # again: nothing to do
    for s in test["steps"]:                                                                  # and the test loads
        TP.Step(**s)
    other = K.lidar_mount("+x", 90.0, 0.0, 0.0, (0.0, 900.0, -100.0))                         # the lidar moved: the step's mount follows
    assert len(TOOL.patch_test(test, "sim", TOOL.SIM_SERIAL, other)) == 1 and test["steps"][2]["params"]["mount"]["mount_mm"] == [0.0, 900.0, -100.0]
    cfg = {"version": 1, "motors": [], "lidars": {"livox": {"lidar_ip": "192.168.1.77"}}}
    notes = TOOL.patch_system(cfg, mount)
    assert cfg["robot_model"]["imus"]["livox"] == {"mount_mm": [0.0, 1000.0, -100.0], "link": "bow", "mount_rpy_deg": [45.0, 0.0, 270.0]}
    assert cfg["lidars"]["livox"]["extrinsic"] == [135.0, 0.0, 180.0, 0.0, 1000.0, -100.0] and cfg["lidars"]["livox"]["lidar_ip"] == "192.168.1.77"
    assert TOOL.patch_system(cfg, mount) == []
    from src.syscfg import SystemConfig                                                       # the application reads both back
    import json, tempfile
    path = os.path.join(tempfile.mkdtemp(), "a.json"); json.dump(cfg, open(path, "w"))
    c = SystemConfig.load(path)
    assert K.load(c.robot_model)["imus"]["livox"]["mount_rpy_deg"] == [45.0, 0.0, 270.0] and c.lidars["livox"]["extrinsic"][0] == 135.0


def test_two_imus_on_one_link_report_the_same_link_attitude():
    """0.8.104: the link_pitch / link_roll / link_yaw channels are the link's attitude in the robot frame, worked out from each IMU's
    own attitude and mount. The VN-100 (roll 270, yaw 90, zeroed where it sits) and the lidar's IMU (roll 45, yaw 270, not zeroed) ride
    the torso at different places and report different attitudes of their own - and the same link attitude, in every track mode."""
    from src import imu_track as IT
    base = K.load({"imu": {"mount_rpy_deg": [270.0, 0.0, 90.0]}})
    app = types.SimpleNamespace(syscfg=types.SimpleNamespace(robot_model=base, lidars={}))
    state = {"MR_003": 0.0, "ML_001": 0.03485, "ML_002": 0.03485}
    out = {}
    for name, who, zero, mode in (("vn", "", True, "shaker"), ("livox", "livox", False, "arm")):
        model = K.model_for(app, who)
        imu = S.SimImu(); imu.imu_noise = 0.0; imu.state_fn = lambda model=model: (model, state)
        if zero:
            r = imu.read(); imu.write_ref_frame(S.zero_attitude(r["rpy"], imu.read_ref_frame()))
        tr = IT.ImuTrack(imu); tr.set_mode(mode); tr.set_mount(K.mount_matrix(model)); tr.ref_frame = imu.read_ref_frame()
        tr.chain_fn = lambda model=model: K.imu_pose(model, K.joint_angles(model, state))[0]
        tr.reset(0.0)
        out[name] = (imu, tr, [])
    t = 0.0
    poses = [(0.0, 0.03485)] * 3 + [(math.radians(3.0 * k), 0.03485 - 0.0005 * k) for k in range(1, 21)]      # the hip turns 60 deg while the torso bows 13 deg
    for hip, trav in poses:
        state["MR_003"] = hip; state["ML_001"] = state["ML_002"] = trav; time.sleep(0.004); t += 0.1
        for name, (imu, tr, rows) in out.items():
            v = tr.feed(t, imu.read()); rows.append((v["link_roll"], v["link_pitch"], v["link_yaw"], v["att_roll"], v["att_pitch"], v["att_yaw"]))
    vn, lx = out["vn"][2], out["livox"][2]
    wrap = lambda d: (d + 180.0) % 360.0 - 180.0
    assert all(abs(wrap(a[i] - b[i])) < 0.05 for a, b in zip(vn, lx) for i in range(3)), max(abs(wrap(a[i] - b[i])) for a, b in zip(vn, lx) for i in range(3))
    assert max(abs(wrap(a[i] - b[i])) for a, b in zip(vn, lx) for i in (3, 4, 5)) > 20.0             # their own attitudes do not compare
    assert all(abs(v) < 0.05 for v in vn[0][:3])                                                    # at home the link is level in the robot frame
    bow = math.degrees((0.03485 - 0.0005 * 20 - 0.03485) / 0.0447)                                  # the model's bow for that travel, about -12.8 deg
    assert abs(abs(vn[-1][2]) - 60.0) < 0.2 and abs(abs(vn[-1][1]) - abs(bow)) < 1.5, (vn[-1], bow)  # the hip's 60 deg is the link's yaw
    assert "link_pitch" in IT.NAMES and IT.BY_NAME["link_yaw"]["unit"] == "angle" and "link_roll" in __import__("src.ulog", fromlist=["x"]).IMU_NAMES
    # without a chain there is no link attitude to give
    lone = IT.ImuTrack(S.SimImu()); v = lone.feed(0.1, lone.imu.read()); assert v["link_pitch"] != v["link_pitch"]
