#!/usr/bin/env python3
"""Replay a saved track CSV with another IMU mount (0.8.92): the positions are recomputed from the attitudes in the file, as the
Monitor's arm mode does - the lever turned by the case's rotation since the first point, with the mount taken out - so a track
recorded with the wrong mount_rpy_deg can be seen as it would have been. Standard library only.

  python3 tools/retrack.py tracks/20261125_151356_arm_rcm_R1_L2_L3_track.csv --mount 270 0 90
  python3 tools/retrack.py in.csv --mount 270 0 90 --lever 0 1200 -150 -o out.csv
  python3 tools/retrack.py in.csv --mount 270 0 90 --first-travel-mm 34.85       # the track started at the pair's + stroke end

The first point is taken as the home position unless --first-travel-mm / --first-hip-deg say where the joints were (the chain's anchor,
as the Monitor's Reset uses it once the centers are known); the lever is the IMU's
mount position in the robot frame, mm (the file's lever_mm header unless --lever says otherwise). The output is the same CSV with the
x, y, z (and velocity) columns recomputed and a header line saying so; the true_* columns are left as they were."""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from src import kinematics as K   # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("csv")
    ap.add_argument("--mount", nargs=3, type=float, metavar=("ROLL", "PITCH", "YAW"), required=True, help="the case's mount from level, deg (robot_model.imu.mount_rpy_deg)")
    ap.add_argument("--lever", nargs=3, type=float, metavar=("X", "Y", "Z"), help="the IMU's mount position, robot frame, mm (default: the file's lever_mm)")
    ap.add_argument("--first-travel-mm", type=float, default=None, metavar="MM", help="the linear pair's travel from its center at the first point (the chain's "
                    "anchor, as the Monitor's Reset uses it after a Find Home; default: the first point is home). +34.85 for a track that starts at the + stroke end")
    ap.add_argument("--first-hip-deg", type=float, default=0.0, metavar="DEG", help="the hip's angle from its center at the first point (default 0)")
    ap.add_argument("--model", metavar="SYSTEM.json", help="the system configuration whose robot model anchors the chain (default: the built-in torso rig)")
    ap.add_argument("-o", "--out", help="output file (default: <name>_mount_<r>_<p>_<y>.csv)")
    a = ap.parse_args()
    head, rows = [], []
    with open(a.csv) as f:
        for line in f:
            (head if line.startswith("#") else rows).append(line.rstrip("\n"))
    if not rows:
        sys.exit("no rows")
    cols = rows[0].split(","); data = [r.split(",") for r in rows[1:] if r.strip()]
    ix = {c: i for i, c in enumerate(cols)}
    for c in ("t_s", "x_mm", "y_mm", "z_mm", "roll_deg", "pitch_deg", "yaw_deg"):
        if c not in ix:
            sys.exit("not a track CSV: no %s column" % c)
    lever = a.lever
    if lever is None:
        for h in head:
            if h.startswith("# lever_mm:"):
                lever = [float(v) for v in h.split(":", 1)[1].strip().strip("[]").split(",")]
    if lever is None:
        lever = [0.0, 1200.0, -150.0]
    M = K.mount_matrix({"imu": {"mount_rpy_deg": list(a.mount)}})
    R0 = K.rpy_to_matrix(float(data[0][ix["roll_deg"]]), float(data[0][ix["pitch_deg"]]), float(data[0][ix["yaw_deg"]]))
    model = K.load(None)
    if a.model:
        import json
        with open(a.model) as f:
            model = K.load(json.load(f).get("robot_model"))
    pos = {"MR_003": math.radians(a.first_hip_deg)}
    if a.first_travel_mm is not None:
        pos["ML_001"] = pos["ML_002"] = a.first_travel_mm / 1000.0
    Rc0, _ = K.imu_pose(model, K.joint_angles(model, pos))                           # robot <- link at the first point, from the chain
    C = K._mul(K._mul(Rc0, M), K._transpose(R0))                                    # robot <- the IMU's world (the Monitor's Reset: C = Rc M R^T)
    out_rows, prev = [], None
    for r in data:
        R = K.rpy_to_matrix(float(r[ix["roll_deg"]]), float(r[ix["pitch_deg"]]), float(r[ix["yaw_deg"]]))
        p = K._apply(K._mul(K._mul(C, R), K._transpose(M)), lever)
        t = float(r[ix["t_s"]])
        r = list(r)
        r[ix["x_mm"]], r[ix["y_mm"]], r[ix["z_mm"]] = ("%.3f" % p[0], "%.3f" % p[1], "%.3f" % p[2])
        if all(c in ix for c in ("vx_mmps", "vy_mmps", "vz_mmps")):
            if prev is not None and t > prev[0]:
                v = [(p[i] - prev[1][i]) / (t - prev[0]) for i in range(3)]
                r[ix["vx_mmps"]], r[ix["vy_mmps"]], r[ix["vz_mmps"]] = ("%.3f" % v[0], "%.3f" % v[1], "%.3f" % v[2])
            else:
                r[ix["vx_mmps"]] = r[ix["vy_mmps"]] = r[ix["vz_mmps"]] = ""
        prev = (t, p); out_rows.append(",".join(r))
    out = a.out or (os.path.splitext(a.csv)[0] + "_mount_%g_%g_%g.csv" % tuple(a.mount))
    with open(out, "w") as f:
        for h in head:
            if not h.startswith("# mount_rpy_deg:"):
                f.write(h + "\n")
        f.write("# mount_rpy_deg: [%g, %g, %g] (replayed by tools/retrack.py from the attitudes; lever_mm %s; the first point at %s)\n"
                % (a.mount[0], a.mount[1], a.mount[2], [round(v, 3) for v in lever],
                   "home" if a.first_travel_mm is None and not a.first_hip_deg else "pair travel %g mm, hip %g deg" % (a.first_travel_mm or 0.0, a.first_hip_deg)))
        f.write(rows[0] + "\n")
        for r in out_rows:
            f.write(r + "\n")
    print("wrote %s (%d points)" % (out, len(out_rows)))


if __name__ == "__main__":
    main()
