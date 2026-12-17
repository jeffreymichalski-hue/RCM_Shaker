"""A2 RCM Shaker robot types and the system configurations that go with them.

Like QGroundControl's Airframe setup, where a frame type (Quadrotor, Plane, ...) holds the airframes you can choose, a robot type
here (Torso Arm, A2 Biped, ...) holds the system configurations (the files in systems/) that belong to it. A configuration says which
robot it is for with a "robot" entry in its file (SystemConfig.robot); a file with none is "not assigned" and can be assigned from the
Robots page. Choosing a robot's configuration loads it the way the Connection page's Load does: it must match the motors found.

No Tk here, so the registry and the file handling are tested headless (simulation/test_robots.py). The pictures are in robot_icons.py.
"""
import json
import os
from dataclasses import dataclass
from typing import Dict, List, Optional

from .syscfg import SYSCFG_DIR, SystemConfig

CATEGORIES = ("Arm", "Walking", "Wheelbase")


@dataclass(frozen=True)
class RobotType:
    id: str             # stored in a configuration file's "robot" entry: never change one that is in use
    name: str           # shown on the card
    category: str       # the filter chip it is under (CATEGORIES)
    summary: str        # one line
    tag: str = ""       # a short label drawn in its picture


ROBOTS: List[RobotType] = [
    RobotType("torso_arm", "Torso Arm", "Arm", "An arm on a torso, on a fixed mount.", ""),
    RobotType("a2_biped", "A2 Biped", "Walking", "Apollo 2, walking on two legs.", "A2"),
    RobotType("a2_5_wheelbase", "A2.5 Wheelbase", "Wheelbase", "Apollo 2.5 on a wheeled base.", "A2.5"),
    RobotType("a3", "A3", "Walking", "Apollo 3, walking on two legs.", "A3"),
    RobotType("a3_wheelbase", "A3 Wheelbase", "Wheelbase", "Apollo 3 on a wheeled base.", "A3"),
]
BY_ID: Dict[str, RobotType] = {r.id: r for r in ROBOTS}


def robot(rid: str) -> Optional[RobotType]:
    return BY_ID.get(rid or "")


def robot_name(rid: str) -> str:
    """The display name of a robot id; an unknown id is shown as it is, and "" as ''."""
    r = robot(rid)
    return r.name if r else (rid or "")


@dataclass
class ConfigInfo:
    path: str
    file: str               # the file name
    name: str               # the file name without .json
    robot: str              # the robot id in the file ("" = not assigned)
    motors: int
    valid: bool = True
    error: str = ""


def list_configs(directory: str = SYSCFG_DIR) -> List[ConfigInfo]:
    """Every .json file in the systems folder, by name. A file that cannot be read is listed as not valid so it is not silently lost."""
    out: List[ConfigInfo] = []
    if not os.path.isdir(directory):
        return out
    for f in sorted(os.listdir(directory), key=str.lower):
        if not f.lower().endswith(".json"):
            continue
        path = os.path.join(directory, f)
        try:
            with open(path, encoding="utf-8") as fh:
                data = json.load(fh)
            out.append(ConfigInfo(path, f, f[:-5], str(data.get("robot", "") or ""), len(data.get("motors", []))))
        except (OSError, ValueError, AttributeError, TypeError) as e:
            out.append(ConfigInfo(path, f, f[:-5], "", 0, False, str(e)))
    return out


def configs_for(rid: str, directory: str = SYSCFG_DIR) -> List[ConfigInfo]:
    return [c for c in list_configs(directory) if c.robot == rid]


def matching_configs(found, directory: str = SYSCFG_DIR) -> List[ConfigInfo]:
    """Identify the robot: the saved system configurations whose motors fit what was found on the buses. found is a list of (type, part) in
    bus order, as the discovery makes it; a configuration fits when it has the same number of motors of the same types and parts in the same order.
    One match identifies the robot (and its build); several mean more than one version or make fits; none mean no saved build fits."""
    out: List[ConfigInfo] = []
    for c in list_configs(directory):
        if not c.valid or not found or c.motors != len(found):
            continue
        try:
            cfg = SystemConfig.load(c.path)
        except Exception:
            continue
        if not cfg.mismatch(list(found)):
            out.append(c)
    return out


def unassigned(directory: str = SYSCFG_DIR) -> List[ConfigInfo]:
    """Files with no robot, or a robot id this version does not know."""
    return [c for c in list_configs(directory) if c.valid and c.robot not in BY_ID]


def counts(directory: str = SYSCFG_DIR) -> Dict[str, int]:
    """Configurations per robot id (every known robot is a key), and "" for the unassigned ones."""
    out = {r.id: 0 for r in ROBOTS}
    out[""] = 0
    for c in list_configs(directory):
        if c.valid:
            out[c.robot if c.robot in BY_ID else ""] += 1
    return out


def tag_file(path: str, rid: str):
    """Write a robot id into a configuration file ("" removes it). The rest of the file is kept as it is."""
    if rid and rid not in BY_ID:
        raise ValueError("unknown robot type %r" % rid)
    with open(path, encoding="utf-8") as fh:
        data = json.load(fh)
    if not isinstance(data, dict):
        raise ValueError("%s is not a system configuration" % path)
    data.pop("robot", None)
    if rid:
        out = {}
        for k, v in data.items():                       # keep "version" first, then "robot", then the rest
            out[k] = v
            if k == "version":
                out["robot"] = rid
        if "robot" not in out:
            out = dict({"robot": rid}, **out)
        data = out
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=2)
    os.replace(tmp, path)
