#!/usr/bin/env python3
"""Work out the Livox Mid-360's mount on the robot and save it in the system configurations, the tests and the settings file.

  python tools/livox_mount.py                 the torso rig's mount, written to the two RCM tests and their system configurations
  python tools/livox_mount.py --check         work it out and show what would change; nothing is written
  python tools/livox_mount.py --position 0 1000 -100 --connector +x --roll 45 --pitch 0 --yaw 0
  python tools/livox_mount.py --sim-test t_R001_L1_L2_R3 --real-test t_R001_R1_L2_L3 --serial 47MCP370030100

The mount is described the way it is bolted on: where the lidar is in the robot frame (mm; origin at the hip rotary's center of
rotation, X right, Y up, Z out of the back), which way its connector points with the dome up (+x right, -x left, +z back, -z
front), and then its roll, pitch and yaw in degrees about its OWN axes (roll about the axis through the connector, right-handed
about the lidar's X, which points away from the connector). From that it works out

  - the IMU's mount, roll / pitch / yaw from level, for the robot model:  robot_model.imus.livox  (the Livox IMU page's ORIENTATION)
  - the lidar's extrinsics in the robot frame, Livox's six numbers:        lidars.livox.extrinsic  (the Lidars page's EXTRINSICS)

and writes them to
  - the system configuration each test's `system` step names (systems/*.json),
  - the tests: a `lidar_connect` step (the simulated lidar in --sim-test, the real one in --real-test) carrying the mount, an
    `imu_zero` step for the Livox IMU after it, and the test's Monitor selection set to the Livox IMU,
  - AxonDrive's settings file ("livox": {"extrinsic": [...]}).
Running it again changes nothing that is already right. Close AxonDrive first, or load the configuration again afterwards.
"""
import argparse
import json
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)
from src import kinematics as K          # noqa: E402
from src import livox as LX              # noqa: E402

SIM_SERIAL = "47MCPSIM000001"            # the simulated Mid-360's serial number (livox.SimMid360)


def _load(path):
    with open(path) as fh:
        return json.load(fh)


def _save(path, d):
    with open(path, "w") as fh:
        json.dump(d, fh, indent=2)


def patch_system(d, mount):
    """The system configuration's dict with the mount in: returns the lines of what changed."""
    notes = []
    rm = d.setdefault("robot_model", {})
    ent = {"mount_mm": mount["mount_mm"], "link": "bow", "mount_rpy_deg": mount["mount_rpy_deg"]}
    if (rm.get("imus") or {}).get("livox") != ent:
        rm.setdefault("imus", {})["livox"] = ent
        notes.append("robot_model.imus.livox = mount_mm %s, mount_rpy_deg %s" % (ent["mount_mm"], ent["mount_rpy_deg"]))
    lid = d.setdefault("lidars", {}).setdefault("livox", {})
    if lid.get("extrinsic") != mount["extrinsic"]:
        lid["extrinsic"] = mount["extrinsic"]
        notes.append("lidars.livox.extrinsic = %s" % mount["extrinsic"])
    for k, v in LX.DEFAULTS.items():                         # the connection settings the Lidars page keeps, where the file has none yet
        if k not in lid:
            lid[k] = v; notes.append("lidars.livox.%s = %r" % (k, v))
    return notes


def patch_test(d, which, serial, mount):
    """The test's dict with the lidar in: a lidar_connect step after the system step (the first step when there is none), an imu_zero
    for the Livox IMU after it, the Monitor selection on the Livox IMU. Returns the lines of what changed."""
    notes = []
    steps = d.setdefault("steps", [])
    params = {"lidar": which, "mount": {"mount_mm": mount["mount_mm"], "mount_rpy_deg": mount["mount_rpy_deg"]}}
    at = next((i for i, s in enumerate(steps) if s.get("op") == "lidar_connect"), None)
    if at is None:
        sys_i = next((i for i, s in enumerate(steps) if s.get("op") == "system"), None)
        like = dict(steps[sys_i]) if sys_i is not None else (dict(steps[0]) if steps else {"node": 1})
        base = {k: like[k] for k in like if k in ("node", "motor")}
        base.update({"move_id": "", "duration_s": 0.0, "start_s": 0.0})
        at = (sys_i + 1) if sys_i is not None else 0
        steps.insert(at, dict(base, op="lidar_connect", params=params))
        notes.append("step %d: lidar_connect (%s) with the mount" % (at + 1, which))
    elif steps[at].get("params") != params:
        steps[at]["params"] = params
        notes.append("step %d: lidar_connect set to %s with the mount" % (at + 1, which))
    if not any(s.get("op") == "imu_zero" and str((s.get("params") or {}).get("imu", "")).startswith("livox") for s in steps):
        base = {k: steps[at][k] for k in steps[at] if k not in ("op", "params")}
        steps.insert(at + 1, dict(base, op="imu_zero", params={"imu": "livox", "hold_s": 1.5}))
        notes.append("step %d: imu_zero for the Livox IMU" % (at + 2))
    src = "imu:serial:%s" % serial
    mon = d.get("monitor") if isinstance(d.get("monitor"), dict) else None
    if mon is None:
        d["monitor"] = {"source": src, "group": "Attitude", "signals": ["att_pitch", "att_roll", "att_yaw"], "window_s": 10.0}
        notes.append("monitor: %s (Attitude)" % src)
    elif mon.get("source") != src:
        notes.append("monitor.source: %s -> %s" % (mon.get("source"), src))
        mon["source"] = src
    return notes


def main(argv=None):
    ap = argparse.ArgumentParser(description="Work out the Livox Mid-360's mount and save it in the system configurations, the tests and the settings")
    ap.add_argument("--position", nargs=3, type=float, default=[0.0, 1000.0, -100.0], metavar=("X", "Y", "Z"), help="where the lidar is, mm in the robot frame")
    ap.add_argument("--connector", default="+x", choices=sorted(K.CONNECTOR_DIRS), help="which way the connector points with the dome up")
    ap.add_argument("--roll", type=float, default=45.0, help="deg about the lidar's own X (the axis through the connector)")
    ap.add_argument("--pitch", type=float, default=0.0, help="deg about the lidar's own Y")
    ap.add_argument("--yaw", type=float, default=0.0, help="deg about the lidar's own Z (the dome's axis)")
    ap.add_argument("--sim-test", default="t_R001_L1_L2_R3", help="the test that connects the SIMULATED lidar ('' for none)")
    ap.add_argument("--real-test", default="t_R001_R1_L2_L3", help="the test that connects the REAL lidar ('' for none)")
    ap.add_argument("--serial", default="47MCP370030100", help="the real lidar's serial number (the test's Monitor selection names its IMU by it)")
    ap.add_argument("--system", action="append", default=[], help="another system configuration file to write the mount to (systems/<name>.json); may be repeated")
    ap.add_argument("--check", action="store_true", help="show what would change; write nothing")
    a = ap.parse_args(argv)

    mount = K.lidar_mount(a.connector, a.roll, a.pitch, a.yaw, a.position)
    ax = mount["axes"]
    print("Livox Mid-360 at %s mm, connector toward the robot's %s, roll %g, pitch %g, yaw %g deg about its own axes" % (mount["mount_mm"], a.connector, a.roll, a.pitch, a.yaw))
    print("  the lidar's axes in the robot frame (X right, Y up, Z back):  X (away from the connector) %s   Y %s   Z (the dome's axis) %s" % (ax[0], ax[1], ax[2]))
    print("  IMU mount from level   (robot_model.imus.livox.mount_rpy_deg): roll %g, pitch %g, yaw %g deg" % tuple(mount["mount_rpy_deg"]))
    print("  lidar extrinsics       (lidars.livox.extrinsic):               roll %g, pitch %g, yaw %g deg; x %g, y %g, z %g mm" % tuple(mount["extrinsic"]))
    if any(abs(v / 45.0 - round(v / 45.0)) > 1e-6 for v in mount["mount_rpy_deg"]):
        print("  note: the IMU mount is not in 45 degree steps; the ORIENTATION drop-downs will show the nearest and the line under them the exact angles")

    tests_dir = os.path.join(ROOT, "tests"); sys_dir = os.path.join(ROOT, "systems")
    systems = [s if s.endswith(".json") else s + ".json" for s in a.system]
    missing = 0
    for test_id, which, serial in ((a.sim_test, "sim", SIM_SERIAL), (a.real_test, "real", a.serial)):
        if not test_id:
            continue
        path = os.path.join(tests_dir, test_id + ".json")
        if not os.path.exists(path):
            print("MISSING  tests/%s.json - not changed" % test_id); missing += 1
            continue
        d = _load(path)
        cfg = next(((s.get("params") or {}).get("config") for s in d.get("steps", []) if s.get("op") == "system" and (s.get("params") or {}).get("config")), None)
        if cfg and cfg not in systems:
            systems.append(cfg)
        notes = patch_test(d, which, serial, mount)
        print("%s  tests/%s.json (%s lidar%s)" % ("unchanged" if not notes else "would change" if a.check else "changed  ", test_id, which, ", system %s" % cfg if cfg else ""))
        for n in notes:
            print("           " + n)
        if notes and not a.check:
            _save(path, d)
    for name in systems:
        path = os.path.join(sys_dir, name)
        if not os.path.exists(path):
            print("MISSING  systems/%s - not changed" % name); missing += 1
            continue
        d = _load(path)
        notes = patch_system(d, mount)
        print("%s  systems/%s" % ("unchanged" if not notes else "would change" if a.check else "changed  ", name))
        for n in notes:
            print("           " + n)
        if notes and not a.check:
            _save(path, d)
    try:
        from src import motion as M
        cur = dict(M.load_settings().get("livox") or {})
        if cur.get("extrinsic") != mount["extrinsic"]:
            print("%s  %s: livox.extrinsic = %s" % ("would change" if a.check else "changed  ", os.path.basename(M.settings_path()), mount["extrinsic"]))
            if not a.check:
                cur["extrinsic"] = mount["extrinsic"]; M.save_settings({"livox": cur})
        else:
            print("unchanged  %s" % os.path.basename(M.settings_path()))
    except Exception as e:
        print("the settings file was not written: %s" % e)
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
