"""Application settings: how A2 RCM Shaker starts and looks (default mode, units, color theme).

These belong to the program on this computer, not to a robot, so they are NOT parameters: parameters (Kp, Kd, feed-forward, limits, home,
the motor and sensor setup) describe a robot and are saved with its system configuration (systems/*.json), and one day versioned and
shared by AxonFleet. The settings here live in a2_rcm_shaker_settings.json next to the program and are the same for every robot.

Only the stdlib is needed to import this file.
"""
from dataclasses import dataclass
from typing import Dict, Tuple

from . import motion as _motion


@dataclass(frozen=True)
class AppSetting:
    key: str                  # the key in a2_rcm_shaker_settings.json
    label: str
    group: str                # General | Units | Appearance | Files
    choices: Tuple[str, ...]
    default: str
    short: str
    when: str = "now"         # now | restart: when a change takes effect


SETTINGS: Tuple[AppSetting, ...] = (
    AppSetting("monitor_on_test", "Monitor in tests", "Test", ("off", "on"), "off",
               "Whether a test opens the Monitor window when its file asks for it (off overrides the file). The motors and IMUs are recorded "
               "and judged all the same, on or off."),
    AppSetting("units", "Angle unit", "Units", ("deg", "rad"), "deg",
               "Degrees or radians for every angle and angular speed an operator types or reads. Positions are stored in radians either way."),
    AppSetting("units_linear", "Length unit", "Units", ("mm", "in"), "mm",
               "Millimeters or inches for every length and linear speed. Positions are stored in meters either way."),
    AppSetting("theme", "Color theme", "Appearance", ("dark", "light"), "dark",
               "Dark matches the launch screen; light is a bright version for daylight and print. AXONDRIVE_THEME overrides it.", "restart"),
    AppSetting("track_format", "Track file format", "Files", ("csv", "tum", "ply", "pcd"), "csv",
               "What the Monitor's Save track writes to tracks/: csv (t, x, y, z, attitude, true path; mm - for spreadsheets and pandas), "
               "tum (t x y z qx qy qz qw in m - the trajectory format evo and other SLAM tools evaluate), ply or pcd (point clouds for CloudCompare, "
               "MeshLab, Open3D or PCL, with t and kind per point). The file is named <date_time>_<system>_track.<ext>."),
)
BY_KEY: Dict[str, AppSetting] = {s.key: s for s in SETTINGS}
GROUPS = ("Test", "Units", "Appearance", "Files")


def get(key: str) -> str:
    s = BY_KEY[key]
    v = str(_motion.load_settings().get(key, s.default)).strip().lower()
    return v if v in s.choices else s.default


def monitor_in_tests() -> bool:
    """May a test open the Monitor window (0.1.4)? Off unless Settings says on: the setting overrides the test file's steps."""
    return get("monitor_on_test") == "on"


def is_default(key: str) -> bool:
    return get(key) == BY_KEY[key].default


def changed() -> Dict[str, str]:
    """The settings that differ from their defaults."""
    return {s.key: get(s.key) for s in SETTINGS if not is_default(s.key)}


def set_value(key: str, value: str):
    """Validate and save one setting. Returns (ok, message)."""
    s = BY_KEY.get(key)
    if s is None:
        return False, "no such setting: %s" % key
    v = str(value).strip().lower()
    if v not in s.choices:
        return False, "%s must be one of: %s" % (s.label, ", ".join(s.choices))
    _motion.save_settings({key: v})
    return True, "%s: %s%s" % (s.label, v, " - takes effect at the next start" if s.when == "restart" else "")


def reset_all() -> int:
    n = 0
    for s in SETTINGS:
        if not is_default(s.key):
            _motion.save_settings({s.key: s.default}); n += 1
    return n
