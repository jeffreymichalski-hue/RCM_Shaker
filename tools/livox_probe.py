#!/usr/bin/env python3
"""Check a Livox Mid-360 from the terminal, with AxonDrive's own protocol code (src/livox.py) and nothing else.

  python tools/livox_probe.py --find                      look for lidars on the network
  python tools/livox_probe.py --lidar 192.168.1.3         device information, then the streams measured for five seconds
  python tools/livox_probe.py --lidar 192.168.1.3 --host 192.168.1.50 --seconds 20 --no-claim
  python tools/livox_probe.py --sim                       the same against the simulated lidar (no hardware)

Close Livox Viewer and AxonDrive first: the lidar sends its data to one program at a time. By default the lidar is told to send its
data to this computer if it sends it elsewhere (as AxonDrive's Connect and Livox Viewer do; the lidar keeps that); --no-claim only
reads. Exit status 0 when the IMU and the point stream both arrive, 1 otherwise.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from src import livox as LX          # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description="Check a Livox Mid-360 with AxonDrive's protocol code")
    ap.add_argument("--find", action="store_true", help="look for lidars and stop")
    ap.add_argument("--lidar", default="", help="the lidar's IP address")
    ap.add_argument("--host", default="", help="this computer's address on the lidar's network (found from the lidar's when left out)")
    ap.add_argument("--seconds", type=float, default=5.0, help="how long to measure the streams")
    ap.add_argument("--no-claim", action="store_true", help="do not change where the lidar sends its data")
    ap.add_argument("--sim", action="store_true", help="use the simulated lidar on the loopback")
    a = ap.parse_args(argv)
    log = lambda m: print("  " + m)

    if a.find:
        print("this computer's addresses: " + ", ".join("%s (%s)" % (ip, n) for n, ip in LX.local_ipv4() if n != "lo"))
        found = []
        for host in ([a.host] if a.host else [ip for n, ip in LX.local_ipv4() if n != "lo"] or [""]):
            for d in LX.discover(host, timeout=2.5):
                if d["serial"] not in [f["serial"] for f in found]:
                    d["via"] = host; found.append(d)
        if not found:
            print("no Livox lidar answered. Check its power and cable, that Livox Viewer is closed, and that this computer has an address on its network.")
            return 1
        for d in found:
            print("found %s  serial %s  at %s  (%s, through %s)" % (d["type"], d["serial"] or "?", d["ip"], d["how"], d["via"] or "any address"))
        return 0

    sim = None
    if a.sim:
        sim = LX.SimMid360().start()
        c = LX.LivoxClient("127.0.0.1", "127.0.0.1", lidar_ports=sim.lidar_ports(), host_ports={k: 0 for k in LX.HOST_PORTS}, log=log)
    else:
        if not a.lidar:
            ap.error("give --lidar <ip>, or --find, or --sim")
        host = a.host or LX.host_for(a.lidar)
        if not host:
            print("this computer has no address on %s.x; give one with --host or set one on the lidar's Ethernet port" % ".".join(a.lidar.split(".")[:3]))
            return 1
        c = LX.LivoxClient(host, a.lidar, log=log)
    ok = False
    try:
        c.open()
        info = c.read_all()
        print("%s  serial %s  firmware %s  hardware %s  MAC %s" % (info.get("product_info"), info.get("sn"), info.get("version_app"), info.get("version_hardware"), info.get("mac")))
        temp = info.get("core_temp")
        print("state %s (work mode %s)  IMU data %s  point data %s  core %s  power-ups %s" % (
            LX.WORK_STATES.get(info.get("cur_work_state"), info.get("cur_work_state")), info.get("work_tgt_mode"), "on" if info.get("imu_data_en") else "OFF",
            LX.PCL_TYPES.get(info.get("pcl_data_type"), info.get("pcl_data_type")), ("%.1f C" % (temp / 100.0)) if isinstance(temp, int) else "?", info.get("powerup_cnt")))
        print("lidar address %s   install attitude (roll, pitch, yaw deg; x, y, z mm) %s" % (info.get("lidar_ipcfg"), info.get("install_attitude")))
        for k in ("pointcloud_host_ipcfg", "imu_host_ipcfg", "state_info_host_ipcfg"):
            print("  %-24s -> %s:%s" % (k, (info.get(k) or ("?", "?"))[0], (info.get(k) or ("?", "?"))[1]))
        if a.no_claim and not a.sim:
            print("--no-claim: the lidar's data addresses are left as they are (this computer %s gets data only if they point at it)" % c.host_ip)
        else:
            for line in c.claim():
                print("changed: " + line)
        imu = LX.LivoxImu(c, store=LX.CalStore(os.devnull), sim=sim)
        c.show_points(True); c.keep_every = 1
        c.rates(); t0 = time.monotonic(); n0 = dict(c.n)
        while time.monotonic() - t0 < a.seconds:
            time.sleep(1.0)
            r = imu.read(); rt = c.rates()
            _ts, gyro, acc = c.last_imu or (0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))        # the lidar's own axes (X forward, Y left, Z up), as Livox Viewer shows them
            print("%4.0f s  IMU %4.0f /s  points %5.0f packets/s (%6.0f points/s)  lost %d  bad %d   roll %+6.1f pitch %+6.1f   lidar axes: acc %+5.2f %+5.2f %+5.2f g  gyro %+6.3f %+6.3f %+6.3f rad/s" % (
                time.monotonic() - t0, rt["imu"], rt["point"], rt["points"], c.n["lost"], c.n["bad"], r["rpy"][0], r["rpy"][1], acc[0], acc[1], acc[2], gyro[0], gyro[1], gyro[2]))
        dt = time.monotonic() - t0
        imu_hz = (c.n["imu"] - n0["imu"]) / dt; pt_hz = (c.n["point"] - n0["point"]) / dt
        ok = imu_hz > 150 and pt_hz > 50
        print("time stamps: %s" % LX.TIME_TYPES.get(c.time_type, "?"))
        print("IMU    : %s (%.0f packets/s; 200 expected)" % ("PASS" if imu_hz > 150 else "FAIL", imu_hz))
        print("POINTS : %s (%.0f packets/s; about 2000 expected from a Mid-360, %d lost)" % ("PASS" if pt_hz > 50 else "FAIL", pt_hz, c.n["lost"] - n0["lost"]))
    except LX.LivoxError as e:
        print("FAILED: %s" % e)
    finally:
        c.close()
        if sim is not None:
            sim.stop()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
