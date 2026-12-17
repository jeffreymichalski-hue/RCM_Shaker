#!/usr/bin/env python3
"""Probe a bus for IMU fields without the GUI: which slaves are there, what each publishes under imu__, and the IMU's stored calibration.

    python tools/imu_probe.py enp129s0              # scan, list the slaves, print every imu__ entry of each (MISO, parameters, services)
    python tools/imu_probe.py enp129s0 --read 2     # also read the IMU calibration from slave 2 (1-based) and 3 s of live telemetry
    python tools/imu_probe.py --sim                 # the same on the built-in simulator (its rotary carries a VN100)
    python tools/imu_probe.py --serial /dev/ttyUSB0 auto       # a VN-100 on its USB adapter: find the baud rate, identity, 3 s of VNYMR, the calibration
    python tools/imu_probe.py --serial /dev/ttyUSB0 460800     # at a known rate (the Apptronik firmware runs the sensor at 460800)

What to look for: the imu__ names under MISO must match sensors.FIELDS_VN100; the parameters must have imu__ref_frame__r00..r22 and
imu__gyro_cal__*; the services imu__ref_frame__rw_cmd and imu__gyro_cal__rw_cmd. The --read step then tells whether the firmware's
command values (sensors.CMD) are right: the command must return to IDLE and the parameters must change.
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src import axon_defs as D                      # noqa: E402
from src import sensors as S                        # noqa: E402
from src.master import AxonMaster, SimBackend       # noqa: E402

GROUPS = {D.IDX_MISO: "MISO", D.IDX_MOSI: "MOSI", D.IDX_PARAMS: "params", D.IDX_SERVICES: "services"}


def probe_serial(port, baud):
    from src import vn100_serial as V
    ports = V.list_ports()
    print("serial ports:", ", ".join(ports) or "none found (/dev/ttyUSB*, /dev/ttyACM*)")
    if not port:
        if not ports:
            return 1
        port = ports[0]
    if baud == "auto":
        print("finding the baud rate on %s ..." % port)
        b, note = V.find_baud(port, log=lambda m: print("  " + m))
        if b is None:
            print("no rate answered a register read: %s" % note)
            print("  check that nothing else holds the port (another program, a modem manager) and that the adapter is the sensor's UART; try again")
            return 1
        print("answered at %d (model %s)" % (b, note)); baud = b
    baud = int(baud)
    print("opening %s at %d" % (port, baud))
    try:
        imu = V.SerialVN100(port, baud, log=lambda m: print("  " + m))
    except Exception as e:
        print("could not open %s: %s" % (port, e))
        print("  if it is a permission error: sudo usermod -aG dialout $USER (then log out and in), or sudo chmod a+rw %s for now" % port)
        return 1
    try:
        time.sleep(0.5)
        print("session setup (binary outputs off for this session, VNYMR at 40 Hz): %s" % ", ".join(imu.session_setup(40)))
        time.sleep(0.5)
        print("identity: model %s, serial %s, firmware %s" % (imu.model, imu.serial, imu.firmware))
        if imu.model is None:
            print("  no answer to the register reads: wrong port or baud rate? (115200 is the VN-100 default; 921600 on some adapters)")
        r = imu.read()
        if not r["ok"]:
            print("no VNYMR stream after 1 s (%d ascii lines, %d binary frames, %d bad): setting async output to VNYMR at 40 Hz for this session"
                  % (imu.n_lines, imu.n_binary, imu.n_bad))
            try:
                imu.set_async(40)
            except Exception as e:
                print("  set_async: %s" % e)
            time.sleep(0.6)
        for k in range(6):
            r = imu.read()
            print("  accel %s  gyro %s  rpy %s  ok %s  ascii %d binary %d bad %d" % ([round(v, 3) for v in r["accel"]], [round(v, 4) for v in r["gyro"]], [round(v, 1) for v in r["rpy"]], r["ok"], imu.n_lines, imu.n_binary, imu.n_bad))
            time.sleep(0.5)
        try:
            rf = imu.read_ref_frame()
        except Exception as e:
            print("reference frame read failed: %s" % e); return 1
        print("reference frame (register 26):")
        for row in rf:
            print("   ", " ".join("%+8.4f" % v for v in row))
        print("is a rotation:", S.is_rotation(rf))
        gain, bias = imu.read_gyro_cal(); print("gyro compensation (register 84): gain rows", [[round(v, 4) for v in row] for row in gain], "bias", [round(v, 5) for v in bias])
        return 0
    finally:
        imu.close()


def main(argv):
    if not argv or argv[0] in ("-h", "--help"):
        print(__doc__); return 0
    if argv[0] == "--serial":
        return probe_serial(argv[1] if len(argv) > 1 else None, (argv[2] if len(argv) > 2 else "auto"))
    sim = argv[0] == "--sim"
    read_pos = int(argv[argv.index("--read") + 1]) - 1 if "--read" in argv else None
    if sim:
        m = AxonMaster(SimBackend(linear=False))
    else:
        from src.master import PysoemBackend
        m = AxonMaster(PysoemBackend(argv[0]))
    slaves = m.open_and_scan()
    print("%d slave(s) on %s" % (len(slaves), "the simulator" if sim else argv[0]))
    for s in slaves:
        print("  %d: %-28s man 0x%08X id 0x%08X rev 0x%08X %s %s" % (s.pos + 1, s.name, s.man, s.id, s.rev, getattr(s, "node_type", ""), getattr(s, "motor_type", "")))
    for s in slaves:
        try:
            od = m.b.od_names(s.pos)
        except Exception as e:
            print("\nslave %d: object dictionary not readable: %s" % (s.pos + 1, e)); continue
        imu = [(i, sub, n, dt) for (i, sub), (n, dt) in sorted(od.items()) if "imu" in n.lower() or n.startswith("diag__status_1")]
        print("\nslave %d (%s): %d OD entries, %d IMU-related" % (s.pos + 1, s.name, len(od), len(imu)))
        for i, sub, n, dt in imu:
            print("   %-8s 0x%04X:%02X  %-48s dtype 0x%04X" % (GROUPS.get(i, "0x%04X" % i), i, sub, n, dt))
        kind = S.detect([n for (i, _), (n, _) in od.items() if i == D.IDX_MISO])
        print("   detected IMU kind: %s" % (kind or "none"))
        missing = [n for n in S.REF_FRAME + S.GYRO_GAIN + S.GYRO_BIAS if n not in [x for (i, _), (x, _) in od.items() if i == D.IDX_PARAMS]]
        if kind == "vn100":
            print("   calibration parameters missing: %s" % (", ".join(missing) if missing else "none"))
            svcs = [x for (i, _), (x, _) in od.items() if i == D.IDX_SERVICES]
            for sv in ("imu__ref_frame__rw_cmd", "imu__gyro_cal__rw_cmd", "imu__serial_number", "imu__firmware_version"):
                print("   service %-28s %s" % (sv, "present" if sv in svcs else "MISSING"))
    if read_pos is not None:
        print("\nreading slave %d" % (read_pos + 1))
        m.select(read_pos)
        if not m.start():
            print("could not reach OP: %s" % m.last_error); return 1
        time.sleep(0.5)
        imu = S.Imu(m, S.detect([f.name for f in m.layout_in.fields]) or "vn100", "slave %d" % (read_pos + 1))
        print("identity:", imu.identity())
        for k in range(6):
            r = imu.read()
            print("  accel %s  gyro %s  rpy %s  config %s  ok %s  faults %s  packets %s" % (
                [round(v, 3) for v in r["accel"]], [round(v, 4) for v in r["gyro"]], [round(v, 1) for v in r["rpy"]], r.get("config"), r["ok"], r.get("faults"), r.get("packets")))
            time.sleep(0.5)
        t0 = time.monotonic(); rf = imu.read_ref_frame(); dt = time.monotonic() - t0
        print("ref frame (READ took %.1f s; the command must have returned to IDLE):" % dt)
        for row in rf:
            print("   ", " ".join("%+8.4f" % v for v in row))
        print("is a rotation:", S.is_rotation(rf))
        gain, bias = imu.read_gyro_cal(); print("gyro gain rows:", [[round(v, 4) for v in row] for row in gain], "bias:", [round(v, 5) for v in bias])
        print("verify:", imu.verify_ref_frame())
        m.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
