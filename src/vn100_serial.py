"""A VectorNav VN-100 on a serial port (its USB adapter shows up as /dev/ttyUSB0 or /dev/ttyACM0): the sensor's own ASCII protocol,
with the same calibration roles the hosting-board firmware gives it, so the Sensors page treats both the same way.

Protocol (VN-100 user manual): commands are $VNxxx,...*CS with an 8-bit XOR checksum of everything between $ and *; the sensor answers
with the same frame, or $VNERR,code. Registers used:
    1 model, 2 hardware revision, 3 serial number, 4 firmware version
    6 async data output type (14 = VNYMR), 7 async output frequency (Hz)
    9  attitude as a quaternion (x, y, z, w)
    26 reference frame rotation, 3x3 row-major (needs $VNWNV and $VNRST to take effect)
    35 VPE basic control: Enable, HeadingMode (0 absolute, 1 relative, 2 indoor), FilteringMode, TuningMode
    36 VPE magnetometer basic tuning: BaseTuning xyz, AdaptiveTuning xyz, AdaptiveFiltering xyz (0 .. 10); all zero = the
       magnetometer has no say in the attitude ("no magnet": the heading comes from the gyro alone, relative to where it started)
    27 yaw, pitch, roll, magnetic, acceleration, angular rate (the $VNYMR message)
    84 gyro compensation: 3x3 gain C row-major and bias B (rad/s)
    $VNWNV writes the settings to non-volatile memory; $VNRST resets the sensor; $VNTAR makes the attitude now the zero (tare).
The driver reads the async $VNYMR stream on a thread and keeps the latest sample; the quaternion is polled from register 9 every second.
"""
import glob
import math
import os
import threading
import time
from typing import Dict, List, Optional

from . import sensors as S


def list_ports(usb_only: bool = True) -> List[str]:
    """The serial ports a VN-100's USB adapter can show up as; usb_only leaves out the machine's own UARTs (/dev/ttyS*)."""
    out = []
    for pat in ("/dev/ttyUSB*", "/dev/ttyACM*", "/dev/tty.usbserial*", "/dev/tty.usbmodem*", "/dev/cu.usbserial*"):
        out += sorted(glob.glob(pat))
    if not usb_only:
        try:
            import serial.tools.list_ports as lp
            out += [p.device for p in lp.comports() if p.device not in out]
        except Exception:
            pass
    return out


def find_sensor(bauds=None, log=None):
    """Every USB serial port, every rate: the first (port, baud, model) where a VN-100 answers, or (None, None, note)."""
    ports = list_ports()
    if not ports:
        return None, None, "no USB serial port (/dev/ttyUSB*, /dev/ttyACM*)"
    notes = []
    for port in ports:
        if log:
            log("trying %s" % port)
        b, note = find_baud(port, bauds or BAUDS, log=log)
        if b is not None:
            return port, b, note
        notes.append("%s: %s" % (port, note))
    return None, None, "; ".join(notes)


def checksum(body: str) -> str:
    x = 0
    for ch in body.encode("ascii", "ignore"):
        x ^= ch
    return "%02X" % x


def frame(body: str) -> bytes:
    return ("$" + body + "*" + checksum(body) + "\r\n").encode("ascii")


def _same_register(body: str, reply: List[str]) -> bool:
    """A reply belongs to the command when its register number matches; the sensor echoes it zero-padded ($VNRRG,01,...)."""
    sent = body.split(",")
    if len(sent) < 2 or len(reply) < 2:
        return True                                              # $VNWNV, $VNRST: no register in either
    try:
        return int(sent[1]) == int(reply[1])
    except ValueError:
        return sent[1] == reply[1]


def parse(line: str) -> Optional[List[str]]:
    """'$VNYMR,...*CS' -> its fields (checksum verified), or None."""
    line = line.strip()
    if not line.startswith("$") or "*" not in line:
        return None
    body, cs = line[1:].split("*", 1)
    if cs[:2].upper() != checksum(body):
        return None
    return body.split(",")


# ----------------------------------------------------------------------------------------------------------------------- the serial transports
class _PySerialPort:
    def __init__(self, port, baud):
        import serial
        self.s = serial.Serial(port, baud, timeout=0.05)

    def write(self, data: bytes):
        self.s.write(data)

    def readline(self) -> bytes:
        return self.s.readline()

    def drop_input(self):
        try:
            self.s.reset_input_buffer()
        except Exception:
            pass

    def close(self):
        self.s.close()


class _TermiosPort:
    """Linux without pyserial: termios, 8N1, no flow control."""
    def __init__(self, port, baud):
        import select
        import termios
        self._select = select; self._termios = termios
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        rate = getattr(termios, "B%d" % baud)
        attrs[0] = termios.IGNBRK; attrs[1] = 0; attrs[2] = termios.CS8 | termios.CLOCAL | termios.CREAD; attrs[3] = 0
        attrs[4] = rate; attrs[5] = rate
        attrs[6][termios.VMIN] = 0; attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        self.buf = b""

    def write(self, data: bytes):
        os.write(self.fd, data)

    def readline(self) -> bytes:
        t0 = time.monotonic()
        while b"\n" not in self.buf and time.monotonic() - t0 < 0.05:
            r, _, _ = self._select.select([self.fd], [], [], 0.02)
            if r:
                try:
                    self.buf += os.read(self.fd, 4096)
                except BlockingIOError:
                    pass
        if b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            return line + b"\n"
        return b""

    def drop_input(self):
        try:
            self._termios.tcflush(self.fd, self._termios.TCIFLUSH)
        except Exception:
            pass
        self.buf = b""

    def close(self):
        os.close(self.fd)


BAUDS = (460800, 115200, 921600, 230400, 57600, 38400, 19200, 9600)      # the robot's rate first, then the sensor's default


def find_baud(port, bauds=BAUDS, settle=0.6, log=None):
    """Open the port at each rate and ask for register 1; the first rate that answers wins. Returns (baud, model) or (None, note)."""
    notes = []
    for b in bauds:
        try:
            imu = SerialVN100(port, b, log=lambda m: None, identify=False)
        except Exception as e:
            return None, "could not open %s: %s" % (port, e)
        try:
            time.sleep(settle)
            try:
                model = imu.read_reg(1)[0]
                return b, model
            except Exception:
                notes.append("%d: %d ascii, %d binary frames, %d bad lines" % (b, imu.n_lines, imu.n_binary, imu.n_bad))
        finally:
            imu.close()
        if log:
            log(notes[-1])
    return None, "; ".join(notes)


def open_port(port, baud):
    try:
        return _PySerialPort(port, baud)
    except ImportError:
        return _TermiosPort(port, baud)


# ----------------------------------------------------------------------------------------------------------------------- the sensor
class SerialVN100:
    """Same interface as sensors.Imu (read, read_ref_frame, write_ref_frame, verify_ref_frame, read_gyro_cal, write_gyro_cal, identity),
    for a VN-100 on a serial port. The page never touches Tk from here; the blocking calls run on its worker threads."""
    kind = "vn100_serial"

    def __init__(self, port: str, baud: int = 115200, transport=None, log=None, identify=True):
        self.port = port; self.baud = baud
        self.host = "VN-100 on %s" % os.path.basename(port)
        self.log = log or (lambda s: None)
        self.p = transport or open_port(port, baud)
        self.lock = threading.Lock()                 # one command at a time; the reader thread parses what is not a command answer
        self.last = {}
        self._ymr = None; self._quat = None; self._t_ymr = 0.0; self._q_t = 0.0; self.quat_period = 1.0
        self._replies = []                           # command answers the reader hands over
        self._stop = threading.Event()
        self.n_lines = 0; self.n_bad = 0; self.n_binary = 0     # binary async frames (0xFA sync), the output the Apptronik firmware configures
        self._rate_n = 0; self._rate_t = time.monotonic(); self.rate_hz = 0.0   # measured VNYMR lines per second
        self.model = self.serial = self.firmware = None
        self._thread = threading.Thread(target=self._reader, daemon=True); self._thread.start()
        if identify:
            try:
                self.identity()
            except Exception as e:
                self.log("vn100: identity: %s" % e)

    # ---- the stream
    def _reader(self):
        while not self._stop.is_set():
            try:
                raw = self.p.readline()
            except Exception:
                time.sleep(0.1); continue
            if not raw:
                continue
            if b"\xfa" in raw and b"$VN" not in raw:
                self.n_binary += raw.count(b"\xfa"); continue
            try:
                line = raw.decode("ascii", "ignore")
            except Exception:
                continue
            f = parse(line)
            if f is None:
                if line.strip():
                    self.n_bad += 1
                continue
            self.n_lines += 1
            if f[0] == "VNYMR" and len(f) >= 13:
                try:
                    self._ymr = [float(x) for x in f[1:13]]; self._t_ymr = time.monotonic()
                    self._rate_n += 1
                    if self._t_ymr - self._rate_t >= 1.0:
                        self.rate_hz = self._rate_n / (self._t_ymr - self._rate_t); self._rate_n = 0; self._rate_t = self._t_ymr
                except ValueError:
                    self.n_bad += 1
            else:
                self._replies.append(f)
                del self._replies[:-20]

    def _cmd(self, body: str, want: str = None, timeout: float = 2.5) -> List[str]:
        """Send a command and return the answer's fields ($VNERR raises). The input backlog is dropped first: a sensor streaming at
        800 lines/s keeps a second of data queued in the OS buffer, and the answer would sit behind it."""
        with self.lock:
            drop = getattr(self.p, "drop_input", None)
            if drop:
                drop()
            self._replies.clear()
            self.p.write(frame(body))
            t0 = time.monotonic()
            while time.monotonic() - t0 < timeout:
                for f in list(self._replies):
                    if f[0] == "VNERR":
                        raise RuntimeError("VN-100 error %s to %s" % (f[1] if len(f) > 1 else "?", body))
                    if want is None or (f[0] == want and _same_register(body, f)):
                        return f
                time.sleep(0.02)
        raise TimeoutError("no answer from the VN-100 to %s" % body)

    def read_reg(self, n: int) -> List[str]:
        return self._cmd("VNRRG,%d" % n, "VNRRG")[2:]

    def write_reg(self, n: int, values) -> List[str]:
        return self._cmd("VNWRG,%d,%s" % (n, ",".join(str(v) for v in values)), "VNWRG", timeout=2.5)[2:]

    # ---- the Imu interface
    def read(self) -> Dict:
        now = time.monotonic()
        if now - self._q_t > self.quat_period:                          # a register read drops the stream's backlog: the Analyze recorder spaces them out
            try:
                q = [float(x) for x in self.read_reg(9)[:4]]; self._quat = q
            except Exception:
                pass
            self._q_t = now
        y = self._ymr
        out = {"kind": self.kind, "host": self.host, "ok": y is not None and now - self._t_ymr < 1.0, "faults": [], "config": "YMR"}
        if y is None:
            out.update({"accel": [0.0, 0.0, 0.0], "gyro": [0.0, 0.0, 0.0], "rpy": (0.0, 0.0, 0.0), "quat": None, "mag": [0, 0, 0]})
        else:
            yaw, pitch, roll = y[0], y[1], y[2]
            out["mag"] = y[3:6]; out["accel"] = y[6:9]; out["gyro"] = y[9:12]
            out["rpy"] = (roll, pitch, yaw); out["quat"] = self._quat
        out["packets"] = (self.n_lines, self.n_bad, self.n_binary); out["rate_hz"] = self.rate_hz
        if not out["ok"]:
            out["no_data"] = True
        self.last = out
        return out

    def read_ref_frame(self):
        return S.unflat([float(v) for v in self.read_reg(26)[:9]])

    def write_ref_frame(self, matrix) -> bool:
        if not S.is_rotation(matrix):
            raise ValueError("not a rotation matrix")
        # the sensor checks that register 26 holds a rotation: write the nearest exact one (a fit times read-back frames is one only to
        # the six digits the sensor printed), with enough digits that the rounding does not break it again
        exact = S.nearest_rotation(matrix); vals = ["%.8f" % v for v in S.flat(exact)]
        try:
            self.write_reg(26, vals)
        except RuntimeError as e:
            if "error 7" in str(e):
                raise RuntimeError("the sensor refused the reference frame (error 7, invalid parameter): %s" % ",".join(vals))
            raise
        self._cmd("VNWNV", "VNWNV", timeout=4.0)
        self.log("vn100: reference frame written and saved; the sensor applies it after a reset ($VNRST)")
        try:
            self._cmd("VNRST", "VNRST", timeout=2.0)
            time.sleep(1.5)                             # the sensor re-boots and resumes its async output
        except Exception as e:
            self.log("vn100: reset: %s" % e)
        return True

    def tare(self):
        """The sensor's own zero: $VNTAR makes the attitude it has now the zero (it rotates its reference frame register itself), saved
        with $VNWNV. Returns the reference frame the sensor holds afterwards."""
        self._cmd("VNTAR", "VNTAR", timeout=2.5)
        self._cmd("VNWNV", "VNWNV", timeout=4.0)
        time.sleep(0.3)
        self.log("vn100: tare: the attitude now is the zero (reference frame rotated by the sensor, saved)")
        return self.read_ref_frame()

    def verify_ref_frame(self) -> bool:
        return S.is_rotation(self.read_ref_frame())

    # ---- the magnetometer's say in the heading: "no magnet" for a bench and a robot full of motors and steel
    VPE_DEFAULT = ["1", "1", "1", "1"]                                             # register 35 factory default
    MAG_TUNING_DEFAULT = ["4", "4", "4", "5", "5", "5", "5.5", "5.5", "5.5"]        # register 36 factory default

    def read_heading_mode(self) -> Dict:
        """{"vpe": register 35 fields, "mag_tuning": register 36 fields, "no_magnet": True when the magnetometer's weight is zero}."""
        vpe = self.read_reg(35)[:4]; tun = self.read_reg(36)[:9]
        no_mag = len(tun) >= 6 and all(abs(float(v)) < 1e-9 for v in tun[:6])
        return {"vpe": vpe, "mag_tuning": tun, "no_magnet": no_mag}

    def set_no_magnet(self, on: bool, restore: Dict = None) -> Dict:
        """on: relative heading (register 35) and the magnetometer's base and adaptive tuning at zero (register 36) - the attitude
        filter then takes the heading from the gyro alone, which drifts slowly instead of jumping with every motor and steel
        plate. off: the fields the sensor had before (restore, as read_heading_mode gave them) or the factory defaults. Saved to
        non-volatile memory; no reset needed. Returns read_heading_mode() afterwards."""
        if on:
            vpe = self.read_reg(35)[:4]
            if len(vpe) < 4:
                vpe = list(self.VPE_DEFAULT)
            vpe[1] = "1"
            self.write_reg(35, vpe); self.write_reg(36, ["0"] * 9)
        else:
            vpe = list((restore or {}).get("vpe") or self.VPE_DEFAULT); tun = list((restore or {}).get("mag_tuning") or self.MAG_TUNING_DEFAULT)
            if len(tun) < 6 or all(abs(float(v)) < 1e-9 for v in tun[:6]):
                tun = list(self.MAG_TUNING_DEFAULT)                                 # never "restore" the no-magnet state itself
            self.write_reg(35, vpe); self.write_reg(36, tun)
        self._cmd("VNWNV", "VNWNV", timeout=4.0)
        self.log("vn100: magnetometer %s for the heading (saved)" % ("ignored - no magnet" if on else "in use"))
        return self.read_heading_mode()

    def read_gyro_cal(self):
        v = [float(x) for x in self.read_reg(84)[:12]]
        return S.unflat(v[:9]), v[9:12]

    def write_gyro_cal(self, gain, bias) -> bool:
        self.write_reg(84, ["%.6f" % v for v in S.flat(gain)] + ["%.6f" % v for v in bias])
        self._cmd("VNWNV", "VNWNV", timeout=4.0)
        return True

    def identity(self) -> Dict:
        for attempt in range(3):                                  # the first commands after opening can go unanswered while the sensor flushes
            try:
                self.model = self.read_reg(1)[0]; self.serial = self.read_reg(3)[0]; self.firmware = self.read_reg(4)[0]; break
            except Exception as e:
                if attempt == 2:
                    self.log("vn100: identity: %s" % e)
        return {"serial": self.serial, "firmware": self.firmware, "model": self.model}

    def set_async(self, hz: int = 40):
        """VNYMR at hz (the default is YMR at 40 Hz already; called when the stream is silent)."""
        self.write_reg(6, [14]); self.write_reg(7, [int(hz)])

    def quiet_binary(self) -> List[str]:
        """Switch the three binary outputs (registers 75, 76, 77) off for this session: a sensor set up by the robot's firmware streams a
        400 Hz binary group message that drowns the ASCII replies. Not saved to NVM, so the robot's setting is untouched; the sensor is
        back to it at the next power cycle. Returns what each register answered."""
        notes = []
        for reg in (75, 76, 77):
            done = False
            for body in ("VNWRG,%d,0,0,0" % reg, "VNWRG,%d,0,1,0" % reg):
                for attempt in range(3):                              # the first commands fight the flood
                    try:
                        self._cmd(body, "VNWRG", timeout=1.5); done = True; break
                    except TimeoutError:
                        continue
                    except RuntimeError as e:                         # VNERR: try the other form
                        notes.append("%d: %s" % (reg, e)); break
                if done:
                    break
            notes.append("%d: %s" % (reg, "off" if done else "no answer"))
        self.n_bad = 0; self.n_binary = 0
        return notes

    def session_setup(self, hz: int = 40) -> List[str]:
        """What the page and the probe do right after opening: the stream slowed to hz first (so the answers are not queued behind it),
        binary outputs off, identity."""
        notes = []
        time.sleep(0.3)
        for attempt in range(4):
            try:
                self.write_reg(7, [int(hz)]); notes.append("VNYMR at %d Hz" % hz); break
            except Exception as e:
                if attempt == 3:
                    notes.append("rate: %s" % e)
        notes += self.quiet_binary()
        try:
            self.write_reg(6, [14])
        except Exception as e:
            notes.append("output type: %s" % e)
        self.identity()
        return notes

    def close(self):
        self._stop.set()
        try:
            self.p.close()
        except Exception:
            pass
