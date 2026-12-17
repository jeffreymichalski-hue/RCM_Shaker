"""Which motors and joints a test exercises, and the headings the tests are listed under (0.8.111)."""
import json, os, sys, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from src import testgroups as TG
from src.testplan import Test, Step
from src.motion import Move


def _systems():
    d = tempfile.mkdtemp()
    json.dump({"robot": "torso_arm", "motors": [{"id": "MR_003", "type": "rotary", "group": ""}, {"id": "ML_001", "type": "linear", "group": "A"}, {"id": "ML_002", "type": "linear", "group": "A"}]},
              open(os.path.join(d, "rig.json"), "w"))                         # the robot model is the default: MR_003 the waist yaw, the pair the waist pitch
    json.dump({"motors": [{"id": "MR_001", "type": "rotary"}]}, open(os.path.join(d, "bench.json"), "w"))
    json.dump({"motors": [{"id": "MK_1", "type": "linear"}, {"id": "MS_1", "type": "rotary"}],
               "robot_model": {"joints": [{"id": "k", "fru_joint": "left_leg.knee", "motor": "MK_1"}, {"id": "s", "fru_joint": "left_arm.shoulder", "motor": "MS_1"}]}},
              open(os.path.join(d, "two.json"), "w"))
    return d


def test_what_a_test_exercises():
    d = _systems()
    t = Test("t1", "rotary", steps=[Step("imu_zero", 2), Step("system", 1, params={"config": "rig.json"}), Step("enable", 1), Step("move", 1, move_id="m")])
    i = TG.info(t, {}, d)
    assert i == {"system": "rig.json", "motors": ["MR_003"], "types": ["rotary"], "joints": ["torso.waist_yaw"], "bench": False}   # imu_zero's node is a place holder
    t2 = Test("t2", "pair", steps=[Step("system", 2, params={"config": "rig.json"}), Step("find_center", 2)])
    assert TG.info(t2, {}, d)["motors"] == ["ML_001", "ML_002"] and TG.info(t2, {}, d)["joints"] == ["torso.waist_pitch"]          # node 2 brings its coupled partner
    t3 = Test("t3", "all", steps=[Step("system", 1, params={"config": "rig.json"}), Step("enable", 2), Step("enable", 1)])
    assert TG.info(t3, {}, d)["joints"] == ["torso.waist_yaw", "torso.waist_pitch"] and TG.info(t3, {}, d)["motors"] == ["MR_003", "ML_001", "ML_002"]
    b = Test("t4", "bench", steps=[Step("enable", 1), Step("move", 1, move_id="mL")])
    assert TG.info(b, {"mL": Move("mL", "x", motor_type="linear")}, d) == {"system": "", "motors": [], "types": ["linear"], "joints": [], "bench": True}
    gone = Test("t5", "lost", steps=[Step("system", 1, params={"config": "no_such.json"}), Step("enable", 1)])
    assert TG.info(gone, {}, d)["bench"] and TG.info(gone, {}, d)["motors"] == []
    assert TG.system("rig.json", d)["joint_of"] == {"MR_003": "torso.waist_yaw", "ML_001": "torso.waist_pitch", "ML_002": "torso.waist_pitch"}
    assert TG.system("", d) is None and TG.system("no_such", d) is None
    # the file changed: read again
    p = os.path.join(d, "bench.json"); assert TG.system("bench", d)["motors"] == [("MR_001", "rotary", "")]
    json.dump({"motors": [{"id": "MR_009", "type": "rotary"}]}, open(p, "w")); os.utime(p, (1, 1))
    assert TG.system("bench", d)["motors"] == [("MR_009", "rotary", "")]


def test_the_headings_and_their_order():
    d = _systems()
    mv = {"mR": Move("mR", "x", motor_type="rotary"), "mL": Move("mL", "x", motor_type="linear")}
    S = lambda cfg, *nodes: [Step("system", 1, params={"config": cfg})] + [Step("enable", n) for n in nodes]
    tests = [Test("b_lin", "", steps=[Step("move", 1, move_id="mL")]), Test("b_rot", "", steps=[Step("move", 1, move_id="mR")]),
             Test("knee", "", steps=S("two.json", 1)), Test("both", "", steps=S("two.json", 1, 2)), Test("pitch", "", steps=S("rig.json", 2)),
             Test("torso", "", steps=S("rig.json", 1, 3)), Test("yaw", "", steps=S("rig.json", 1)), Test("yaw2", "", steps=S("rig.json", 1)),
             Test("mr1", "", steps=S("bench.json", 1)), Test("none", "", steps=[Step("dwell", 1)])]
    g = TG.grouped(tests, mv, d)
    assert [(k, [t.test_id for t in ts]) for k, _l, ts in g] == [
        ("joint:torso.waist_yaw", ["yaw", "yaw2"]), ("joint:torso.waist_pitch", ["pitch"]), ("fru:torso", ["torso"]), ("joint:left_leg.knee", ["knee"]),
        ("frus", ["both"]), ("bench:rotary", ["b_rot", "mr1"]), ("bench:linear", ["b_lin"]), ("other", ["none"])]
    labels = {k: l for k, l, _ in g}
    assert labels["joint:torso.waist_yaw"] == "Torso  >  Waist yaw" and labels["fru:torso"] == "Torso  >  Waist yaw + Waist pitch (bow)"
    assert labels["joint:left_leg.knee"] == "Left Leg  >  Left Knee" and labels["frus"] == "Several FRUs  >  Left Arm + Left Leg"
    assert labels["bench:rotary"] == "Bench  >  Rotary actuator" and labels["other"] == "Other"
    assert sum(len(ts) for _k, _l, ts in g) == len(tests)                                        # every test once
    # the sidebar's lists: under a joint, under a motor
    assert [t.test_id for t in TG.for_joint(tests, "torso", "waist_yaw", mv, d)] == ["torso", "yaw", "yaw2"]
    assert [t.test_id for t in TG.for_joint(tests, "left_arm", "elbow", mv, d)] == []
    assert [t.test_id for t in TG.for_motor(tests, "MR_003", "rotary", mv, d)] == ["b_rot", "torso", "yaw", "yaw2"]     # its system tests and the rotary bench test
    assert [t.test_id for t in TG.for_motor(tests, "ML_002", "linear", mv, d)] == ["b_lin", "pitch", "torso"]
    assert [t.test_id for t in TG.for_motor(tests, "MR_001", "rotary", mv, d)] == ["b_rot", "mr1"]


def test_the_saved_tests_all_find_a_heading():
    tests = list(Test.load_all().values()); moves = Move.load_all()
    g = TG.grouped(tests, moves)
    assert sum(len(ts) for _k, _l, ts in g) == len(tests) and not any(k == "other" for k, _l, _ in g)
    by = {t.test_id: k for k, _l, ts in g for t in ts}
    assert by["t_R001_L1_L2_R3"] == "fru:torso" and by["t_R001_R1_L2_L3"] == "fru:torso" and by["tR_R001"] == "joint:torso.waist_yaw" and by["tL_R001"] == "joint:torso.waist_pitch"
