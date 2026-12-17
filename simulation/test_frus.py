"""The robot's FRUs and their joints (0.8.110): the table behind the sidebar's FRU-Joints and the FRU-Joints page."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from src import frus as FR, kinematics as K, config_pages as CP


def test_the_frus_and_their_joints():
    assert [f.label for f in FR.FRUS] == ["Torso", "Head", "Left Arm", "Right Arm", "Left Leg", "Right Leg", "Wheelbase"]
    lab = lambda fid: [j.label for j in FR.BY_ID[fid].joints]
    assert lab("torso") == ["Waist yaw", "Waist pitch (bow)", "Waist roll"] and lab("head") == ["Neck pitch", "Neck yaw"]
    assert lab("left_arm") == ["Left Shoulder", "Left Elbow", "Left Wrist", "Left Hand"] and lab("right_arm") == ["Right Shoulder", "Right Elbow", "Right Wrist", "Right Hand"]
    assert lab("left_leg") == ["Left Hip", "Left Knee", "Left Ankle", "Left Foot"] and lab("right_leg")[0] == "Right Hip"
    assert lab("wheelbase") == ["Z stage", "Wheel drives"]
    # the axes of the design note: an arm 7, a leg 6 (the foot is a node), the waist 3, the neck 2
    assert FR.axes(FR.BY_ID["left_arm"]) == 7 and FR.axes(FR.BY_ID["right_leg"]) == 6 and FR.axes(FR.BY_ID["torso"]) == 3 and FR.axes(FR.BY_ID["head"]) == 2
    assert FR.describe(FR.joint("left_arm", "shoulder")) == "3 axes" and FR.describe(FR.joint("left_leg", "foot")) == "node" and FR.describe(FR.joint("head", "neck_yaw")) == "1 axis"
    assert FR.joint("left_arm", "knee") is None and FR.joint("nothing", "x") is None
    ids = [(f.id, j.id) for f in FR.FRUS for j in f.joints]; assert len(ids) == len(set(ids))


def test_the_frus_follow_the_robot_picked():
    ids = lambda rid: [f.id for f in FR.frus_for(rid)]
    assert ids("") == [f.id for f in FR.FRUS] and ids("no such robot") == ids("")                     # no robot picked: every FRU
    assert ids("a2_biped") == ["torso", "head", "left_arm", "right_arm", "left_leg", "right_leg"]     # walking: legs, no wheelbase
    assert ids("a3") == ids("a2_biped")
    assert ids("a2_5_wheelbase") == ["torso", "head", "left_arm", "right_arm", "wheelbase"]           # wheelbase: no legs
    assert ids("a3_wheelbase") == ids("a2_5_wheelbase")
    assert ids("torso_arm") == ["torso", "left_arm", "right_arm"]                                     # an arm on a torso, on a fixed mount


def test_the_motors_of_a_joint_come_from_the_robot_model():
    d = FR.motors_of(K.load(None))                                                                    # the torso rig's model
    assert d == {"torso.waist_yaw": ["MR_003"], "torso.waist_pitch": ["ML_001", "ML_002"]}
    d = FR.motors_of({"joints": [{"id": "knee_l", "fru_joint": "left_leg.knee", "motor": "ML_010"}, {"id": "bow", "motors": ["ML_001", "ML_001", "ML_002"]},
                                 {"id": "unknown", "motor": "MR_9"}]})
    assert d == {"left_leg.knee": ["ML_010"], "torso.waist_pitch": ["ML_001", "ML_002"]}
    assert FR.motors_of(None) == {} and FR.motors_of({}) == {}


def test_the_sidebar_item_is_fru_joints():
    it = CP.BY_ID["joint"]
    assert it.label == "FRU-Joints" and it.page == CP.PAGE["joint"]
    assert [i.id for i in CP.search("fru", True)] == ["joint"] and "joint" in [i.id for i in CP.search("ankle", True)]
