"""The robot's field-replaceable units (FRUs) and the joints in each (0.8.110): what the sidebar lists under FRU-Joints and what the
FRU-Joints page shows. A FRU is a part of the robot that is swapped as one - the torso, the head, an arm, a leg, the wheelbase; a
joint is what moves in it, with one axis or several (the shoulder has three). No tkinter here.

The table follows documentation/Distributed_IMU_Joint_Architecture_Design_Vision.md: head - neck pitch and yaw; an arm - shoulder (3),
elbow, wrist (2), hand; a leg - hip (3; its actuators sit in the pelvis but belong to the leg), knee, ankle (2), foot (force sensor
and IMU: a node of the leg, not an axis); torso - the waist (3). On the torso rig the waist's yaw is the rotary called "hip rotation"
and its pitch is the torso bow; on the whole robot "hip" is the legs', so the menu says waist.

Which motors drive a joint comes from the system configuration's robot model: a joint there (kinematics: id, motor / motors) is tied
to a joint here by MODEL (hip_yaw is the torso's waist yaw, bow its waist pitch), or by its own "fru_joint": "<fru id>.<joint id>".
"""
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


@dataclass(frozen=True)
class Joint:
    id: str
    label: str
    axes: int = 1            # how many axes (actuated degrees of freedom) the joint has; 0: a node without one (the foot)
    note: str = ""


@dataclass(frozen=True)
class Fru:
    id: str
    label: str
    joints: Tuple[Joint, ...] = ()
    kinds: Tuple[str, ...] = ()      # the robot categories it belongs to ("Arm", "Walking", "Wheelbase"); empty: every robot


def _arm(side: str) -> Fru:
    s = side.lower()
    return Fru("%s_arm" % s, "%s Arm" % side, (
        Joint("shoulder", "%s Shoulder" % side, 3, "pitch, roll, yaw; the IMU on the upper arm"),
        Joint("elbow", "%s Elbow" % side, 1, "the IMU on the forearm"),
        Joint("wrist", "%s Wrist" % side, 2, "the IMU on the hand link"),
        Joint("hand", "%s Hand" % side, 1, "the gripper")))


def _leg(side: str) -> Fru:
    s = side.lower()
    return Fru("%s_leg" % s, "%s Leg" % side, (
        Joint("hip", "%s Hip" % side, 3, "yaw, roll, pitch; drives the thigh - the actuators sit in the pelvis and belong to the leg"),
        Joint("knee", "%s Knee" % side, 1, "the IMU on the shank"),
        Joint("ankle", "%s Ankle" % side, 2, "pitch and roll, a pair of linear actuators"),
        Joint("foot", "%s Foot" % side, 0, "force sensor and IMU: a node of the leg, no axis of its own")), kinds=("Walking",))


FRUS: List[Fru] = [
    Fru("torso", "Torso", (
        Joint("waist_yaw", "Waist yaw", 1, "the torso rig's hip rotation"),
        Joint("waist_pitch", "Waist pitch (bow)", 1, "the torso rig's bow: a pair of linear actuators"),
        Joint("waist_roll", "Waist roll", 1))),
    Fru("head", "Head", (Joint("neck_pitch", "Neck pitch"), Joint("neck_yaw", "Neck yaw")), kinds=("Walking", "Wheelbase")),
    _arm("Left"), _arm("Right"),
    _leg("Left"), _leg("Right"),
    Fru("wheelbase", "Wheelbase", (Joint("z_stage", "Z stage", 1, "the lift"), Joint("wheel_drives", "Wheel drives", 2, "the driven wheels")), kinds=("Wheelbase",)),
]
BY_ID: Dict[str, Fru] = {f.id: f for f in FRUS}

# a robot model's joint (kinematics) -> the joint here it is
MODEL = {"hip_yaw": "torso.waist_yaw", "bow": "torso.waist_pitch"}


def frus_for(robot_id: str = "") -> List[Fru]:
    """The FRUs of a robot type (robots.ROBOTS id): a walking robot has legs and no wheelbase, a wheelbase robot the other way round,
    an arm on a fixed mount neither and no head. With no robot picked, every FRU."""
    try:
        from .robots import robot
        r = robot(robot_id)
    except Exception:
        r = None
    if r is None:
        return list(FRUS)
    return [f for f in FRUS if not f.kinds or r.category in f.kinds]


def joint(fru_id: str, joint_id: str) -> Optional[Joint]:
    f = BY_ID.get(fru_id)
    return next((j for j in f.joints if j.id == joint_id), None) if f else None


def axes(fru: Fru) -> int:
    return sum(j.axes for j in fru.joints)


def motors_of(model: Optional[dict]) -> Dict[str, List[str]]:
    """{"<fru id>.<joint id>": [motor ids]} from a robot model's joints (kinematics.load's dict)."""
    out: Dict[str, List[str]] = {}
    for mj in (model or {}).get("joints", []) or []:
        key = str(mj.get("fru_joint") or MODEL.get(str(mj.get("id", "")), ""))
        if not key:
            continue
        ms = list(mj.get("motors") or ([mj["motor"]] if mj.get("motor") else []))
        got = out.setdefault(key, [])
        for m in ms:
            if str(m) not in got:
                got.append(str(m))
    return out


def describe(j: Joint) -> str:
    return "node" if j.axes == 0 else "1 axis" if j.axes == 1 else "%d axes" % j.axes
