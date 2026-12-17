"""Sensors page: the robot's IMUs, live and calibrated the way QGroundControl's Sensors setup calibrates a flight controller's.

Left, **Live orientation**: the IMU drawn as a box with its +X, +Y and +Z arrows, turning as the sensor turns; ROLL, PITCH and YAW tiles;
the table of IMUs (name, interface, status); the USB row for a VN-100 on a serial adapter. Right, **Calibration**: the mount orientation
composed from three drop-downs (roll, pitch, yaw in 45-degree steps, read back as QGroundControl names it), then the Gyroscope,
Accelerometer and Level horizon cards with their state and a Calibrate button. A calibration runs in the panel under the cards:
the accelerometer one shows the six sides as pictures, detects which side the IMU rests on, boxes that picture while the IMU is held
still, ticks it when captured, and fills a six-segment bar above; the gyroscope and zero-attitude ones ask to keep the robot IMU still.
One tab per IMU (as the Move page has one per motor) when a robot carries several.

Everything that blocks (the firmware's commands, the sample loops) runs on a worker thread and reports back through app.ui_call; the
page opens no window and never drains Tk's idle queue."""
import json
import math
import os
import threading
import time
import tkinter as tk
from tkinter import ttk

from . import kinematics as K
from . import sensors as S
from . import theme as T

OK, WARN, BAD, MUTED = "#2b8a3e", "#c87a1a", "#c92a2a", "#6c757d"
AX_COLORS = {"X": "#ff6b6b", "Y": "#51cf66", "Z": "#4dabf7"}
CANVAS_BG = "#14181c"
HOLD_COLOR, DONE_COLOR, NEXT_COLOR = "#ffd43b", "#51cf66", "#4dabf7"
ACTION_OK, ACTION_BAD = "#1e6b3a", "#8b1e1e"
SIDE_ORDER = [n for n, _, _ in S.SIX_SIDES]


# ------------------------------------------------------------------ drawing
OBLIQUE_F, OBLIQUE_C, OBLIQUE_S = 0.5, math.cos(math.radians(45)), math.sin(math.radians(45))


def _project(v, *_):
    """Oblique (cabinet) projection of a world vector (x forward, y right, z down), as a drafting view: +X is drawn exactly horizontal
    to the right and +Z exactly vertical down, so a box at zero attitude shows no turn at all; depth (+Y, toward you) is drawn as a
    half-length line slanting down-left at 45 degrees. Returns screen x, screen y (down the screen) and a depth for face sorting and
    visibility (the front, the top and the +X end of a box at rest are the visible faces, as in a cabinet drawing)."""
    x, y, z = v
    sx = x - OBLIQUE_F * OBLIQUE_C * y
    sy = z + OBLIQUE_F * OBLIQUE_S * y
    depth = y + 0.35 * x - 0.35 * z
    return sx, sy, depth


def _shade(rgb, f):
    r, g, b = rgb
    return "#%02x%02x%02x" % tuple(max(0, min(255, int(c * f))) for c in (r, g, b))


CHAMFER_RAW = (0.0, 1.0, 0.0)          # the VN-100's chamfered side, in the sensor's own axes: its +Y side


def chamfer_axis(stored):
    """Where the sensor's chamfered side lies in the body frame the IMU reports through: the stored orientation's nearest quarter turn
    applied to the sensor's +Y side. "+y" with nothing stored; "+x" when the stored frame turns the sensor a quarter, as a sensor from a
    robot does."""
    try:
        (r, p, y), _ = S.mount_from_matrix(stored)
        v = S.apply(S.mount_rotation(r, p, y), CHAMFER_RAW)
    except Exception:
        v = CHAMFER_RAW
    i = max(range(3), key=lambda k: abs(v[k]))
    return ("+" if v[i] > 0 else "-") + "xyz"[i]


def draw_box(c, cx, cy, size, R, axes=True, label=None, dim=False, chamfer="+y", wide=False, Rbox=None, faces_named=False):
    """The IMU as a box, z thin, with one end chamfered to a nose; chamfer says where that end lies in the body frame ("+y", "+x",
    "-x", "-y"). Two shapes: the simulated VN100's (wide=False) is long along its chamfered axis with that end chamfered, as the
    VN-100 is along its +Y; a real IMU's (wide=True) is the block as it is held on the bench - long in X with the nose, the
    chamfered edge, at +X, and nearly as wide in Y. Rotated by R (world <- body), its visible faces shaded, the
    +X +Y +Z arrows from its center. size: pixels per body unit. Rbox (0.8.88): the block's own rotation when it differs from the
    axes' - the Sensors page draws the block as the case is mounted (the ORIENTATION drop-downs) while the arrows stay the axes the
    IMU reports; faces_named: TOP and BOTTOM written on those faces, so a mount turned over shows as turned over."""
    hl, hw, hz, ch = (1.0, 0.8, 0.28, 0.32) if wide else (0.95, 0.6, 0.28, 0.32)
    Rb = Rbox if Rbox is not None else R
    base = [(-hl, -hw), (hl - ch, -hw), (hl, -hw + ch), (hl, hw - ch), (hl - ch, hw), (-hl, hw)]        # the nose at +u; counter-clockwise
    turn = {"+x": lambda u, v: (u, v), "-x": lambda u, v: (-u, -v), "+y": lambda u, v: (-v, u), "-y": lambda u, v: (v, -u)}[chamfer if chamfer in ("+x", "-x", "+y", "-y") else "+y"]
    outline = [turn(u, v) for u, v in base]                                                              # a quarter turn keeps the winding
    corners = [(x, y, z) for z in (-hz, hz) for x, y in outline]                                          # 0-5 top (-z, up), 6-11 bottom
    pts = [_project(S.apply(Rb, v)) for v in corners]
    P = [(cx + x * size, cy + y * size, d) for x, y, d in pts]
    faces = [(tuple(range(6)), (0, 0, -1)), (tuple(range(6, 12)), (0, 0, 1))]
    for i in range(6):
        j = (i + 1) % 6; dx, dy = outline[j][0] - outline[i][0], outline[j][1] - outline[i][1]; n = math.hypot(dx, dy) or 1.0
        faces.append(((i, j, 6 + j, 6 + i), (dy / n, -dx / n, 0.0)))                                      # the outward normal of that edge
    base = (92, 112, 134) if not dim else (60, 70, 82)
    order = []
    for idx, n in faces:
        nx, ny, nd = _project(S.apply(Rb, n))
        if nd > 0:
            order.append((sum(P[i][2] for i in idx) / len(idx), idx, nd, n))
    for _, idx, nd, n in sorted(order):
        f = 0.55 + 0.5 * nd
        col = _shade(base, f) if n != (0, 0, -1) else _shade((120, 150, 180), f)        # the top (-z) face a little lighter
        c.create_polygon(*[v for i in idx for v in P[i][:2]], fill=col, outline="#dde3ea" if not dim else "#8a94a0", width=1)
        if faces_named and n in ((0, 0, -1), (0, 0, 1)):
            fx = sum(P[i][0] for i in idx) / len(idx); fy = sum(P[i][1] for i in idx) / len(idx)
            c.create_text(fx, fy, text="TOP" if n == (0, 0, -1) else "BOTTOM", fill="#14181c" if not dim else "#3a4248", font=("TkDefaultFont", 8, "bold"))
    if axes:
        for v, name in (((1, 0, 0), "X"), ((0, 1, 0), "Y"), ((0, 0, 1), "Z")):
            x, y, d = _project(S.apply(R, v)); L = size * 1.55
            col = AX_COLORS[name] if not dim else "#6c7a89"
            c.create_line(cx, cy, cx + x * L, cy + y * L, fill=col, width=3 if d >= 0 else 2, arrow="last", arrowshape=(10, 12, 4))
            c.create_text(cx + x * L * 1.14, cy + y * L * 1.14, text="+" + name, fill=col, font=("TkDefaultFont", 9, "bold"))
    if label:
        c.create_text(cx, cy + size * 1.9, text=label, fill="#e9ecef" if not dim else "#8a94a0", font=("TkDefaultFont", 9))


class ImuView(tk.Canvas):
    """The IMU as the simulator window draws it under the motors: the box with its axes turning with the attitude, acceleration and rate
    as bars, the roll / pitch / yaw and the health line."""

    def __init__(self, parent, height=170):
        super().__init__(parent, height=height, bg=CANVAS_BG, highlightthickness=0)

    def draw(self, r, title=None):
        self.delete("all"); w = int(self.winfo_width() or 520); h = int(self.winfo_height() or 170)
        if w < 80:
            w = 520
        rpy = r.get("rpy", (0, 0, 0))
        bw0 = int(h * 1.3)                                                   # left: the box
        draw_box(self, bw0 / 2 + 4, h / 2 + 4, h * 0.22, S.rpy_to_matrix(*rpy) if r.get("ok") else S.rpy_to_matrix(0, 0, 0), dim=not r.get("ok"))
        if title:
            self.create_text(8, 4, anchor="nw", text="%s - IMU" % title, fill="#e9ecef", font=("TkDefaultFont", 9, "bold"))
        self.create_text(8, h - 4, anchor="sw", text="roll %+.1f  pitch %+.1f  yaw %+.1f" % tuple(rpy), fill="#e9ecef", font=("TkFixedFont", 9))
        # right: acceleration and rate as bars, the health line
        x0 = bw0 + 14; bw = w - x0 - 12
        if bw > 60:
            acc = r.get("accel", [0, 0, 0]); gy = r.get("gyro", [0, 0, 0])
            for k, (lab, vals, full, unit) in enumerate((("accel", acc, 12.0, "m/s\u00b2"), ("gyro", gy, 0.05, "rad/s"))):
                top = 6 + k * ((h - 8) / 2)
                self.create_text(x0, top, anchor="nw", text="%s (%s)" % (lab, unit), fill="#adb5bd", font=("TkFixedFont", 8))
                for i, v in enumerate(vals):
                    yy = top + 16 + i * 14; mid = x0 + 14 + (bw - 14) / 2; col = AX_COLORS["XYZ"[i]]
                    self.create_text(x0, yy, anchor="w", text="XYZ"[i], fill=col, font=("TkDefaultFont", 8, "bold"))
                    self.create_line(x0 + 14, yy, x0 + bw, yy, fill="#2b3640"); self.create_line(mid, yy - 5, mid, yy + 5, fill="#3a4a5a")
                    f = max(-1.0, min(1.0, v / full)); self.create_rectangle(mid, yy - 4, mid + f * (bw - 14) / 2, yy + 4, fill=col, outline="")
                    self.create_text(x0 + bw, yy - 9, anchor="e", text="%+.3f" % v, fill="#e9ecef", font=("TkFixedFont", 8))
            st = "streaming" if r.get("ok") else "no data"
            if r.get("faults"):
                st += "  " + ", ".join(r["faults"])
            self.create_text(x0, h - 4, anchor="sw", text=st, fill="#51cf66" if r.get("ok") else "#ff6b6b", font=("TkFixedFont", 8))


CARDS = (("gyro", "GYROSCOPE", "Measures the gyroscope offset while the robot IMU is still."),
         ("accel", "ACCELEROMETER", "Hold the robot IMU on each of its six sides."),
         ("zero", "ZERO ATTITUDE", "Makes the pose the robot IMU is in now read pitch, roll and yaw 0 (tare)."))
SIDE_LABELS = {"level": "Lying flat", "nose up": "Nose up", "left side": "Left side", "right side": "Right side", "nose down": "Nose down", "upside down": "On its back"}


def records_path():
    from . import motion as _motion
    return os.path.join(_motion.project_dir(), "axddata", "imu_calibrations.json")


def load_records():
    try:
        with open(records_path()) as fh:
            return json.load(fh)
    except Exception:
        return {}


def save_records(rec):
    try:
        os.makedirs(os.path.dirname(records_path()), exist_ok=True)
        with open(records_path(), "w") as fh:
            json.dump(rec, fh, indent=1, sort_keys=True)
    except Exception:
        pass


class SensorsPage(ttk.Frame):
    """QGroundControl's Sensors setup for the robot IMU: the sensor cards (a filled circle when calibrated, Calibrate beside it, the
    calibration's date under it) to the left of the live view; the accelerometer calibration turns the live view into the six
    positions with a six-bar progress above it; the gyroscope and zero-attitude ones run in their card with a bar and "keep still"."""

    def __init__(self, parent, app, family="vn100"):
        super().__init__(parent)
        self.app = app
        self.family = family                            # "vn100": the boards' IMUs and a VN-100 on USB; "livox": the Livox Mid-360's own IMU (0.8.101)
        self._cfg = "sensors" if family == "vn100" else "livox"     # the suffix of this page's Save System Config row among the application's
        self.imus = []
        self.cur = None
        self._busy = False
        self._cal = None                                # the running calibration: {"stop": Event, "machine": ..., "kind": ...}
        self._stored = None                             # the mount orientation the IMU stores, as (roll, pitch, yaw), once read
        self._view_ref = None                           # the live view's reference attitude (0.8.92): the case is drawn as mounted at it, and turns with the IMU from it
        self._stored_m = None                           # and the matrix itself
        self.cal_state = {"gyro": None, "accel": None, "zero": None}    # from what the IMU stores: None unknown, True, False
        self.records = load_records()                   # when each IMU was calibrated here, by serial number
        self.sim_imu = None                             # the standalone simulated IMU (--sim), made on the first refresh
        self._motors_key = None
        self._wiz_view = {}                             # the accelerometer calibration's state for the live view
        self._build()
        self._tick()

    # ------------------------------------------------------------------ layout
    def _build(self):
        # ---- the USB row (the lidar's network row on the Livox page) and the table of IMUs
        ser = ttk.Frame(self); ser.pack(fill="x")
        if self.family == "livox":
            self._build_livox_row(ser)
        else:
            self._build_usb_row(ser)
        self.lbl_busy = ttk.Label(ser, text="", foreground=WARN); self.lbl_busy.pack(side="left", padx=(12, 0))
        self.btn_monitor = ttk.Button(ser, text="Monitor this IMU", style="BigSel.TButton", command=self._open_monitor)     # the Monitor on this IMU (0.8.79)
        self.btn_monitor.pack(side="right")
        self.serial_imus = []
        self._auto_tried = False
        self._build_body()

    def _build_livox_row(self, ser):
        """The Livox page's connection row: this computer's address on the lidar's network, the lidar's address, Find, Connect,
        Disconnect. The connection is the Lidars page's too (livox.LivoxManager): connected on one, it is connected on both."""
        from . import livox as LX
        self.lx = LX.manager(self.app)
        st = self.lx.settings()
        ttk.Button(ser, text="Find", command=self._lx_find).pack(side="left")
        ttk.Label(ser, text="   This computer:").pack(side="left")
        self.v_host = tk.StringVar(value=st.get("host_ip", "")); self.v_lidar = tk.StringVar(value=st.get("lidar_ip", ""))
        self.cmb_host = ttk.Combobox(ser, textvariable=self.v_host, width=15, postcommand=self._lx_list_hosts); self.cmb_host.pack(side="left", padx=4)
        ttk.Label(ser, text="lidar").pack(side="left")
        ttk.Entry(ser, textvariable=self.v_lidar, width=15).pack(side="left", padx=(2, 6))
        self.btn_ser = ttk.Button(ser, text="Connect", command=self._lx_connect); self.btn_ser.pack(side="left")
        self.btn_ser_off = ttk.Button(ser, text="Disconnect", command=self._lx_disconnect); self.btn_ser_off.pack(side="left", padx=4)
        self.v_port = tk.StringVar(value=""); self.v_baud = tk.StringVar(value=""); self.v_rate = tk.StringVar(value="200")

    def _build_usb_row(self, ser):
        ttk.Button(ser, text="Rescan", command=self._rescan).pack(side="left")
        ttk.Label(ser, text="   USB:").pack(side="left")
        self.v_port = tk.StringVar(value=""); self.v_baud = tk.StringVar(value="auto")
        self.cmb_port = ttk.Combobox(ser, textvariable=self.v_port, width=14, postcommand=self._list_ports); self.cmb_port.pack(side="left", padx=4)
        ttk.Label(ser, text="baud").pack(side="left")
        ttk.Entry(ser, textvariable=self.v_baud, width=7).pack(side="left", padx=(2, 6))
        ttk.Label(ser, text="rate").pack(side="left")
        self.v_rate = tk.StringVar(value="40")
        ttk.Combobox(ser, textvariable=self.v_rate, values=("20", "40", "50", "100", "200"), width=4, state="readonly").pack(side="left", padx=(2, 6))
        self.btn_ser = ttk.Button(ser, text="Connect", command=self._serial_connect); self.btn_ser.pack(side="left")
        self.btn_ser_off = ttk.Button(ser, text="Disconnect", command=self._serial_disconnect); self.btn_ser_off.pack(side="left", padx=4)
        ttk.Button(ser, text="Set rate", command=lambda: self._run(self._do_stream, "Set rate")).pack(side="left")

    def _build_body(self):
        # one tab per IMU, as the Move page has one per motor: the tab names the IMU and its interface; the line under it is its status
        self.tabs = ttk.Notebook(self, height=1); self.tabs.pack(fill="x", pady=(6, 0))
        self.tabs.bind("<<NotebookTabChanged>>", lambda e: self._pick())
        self._syncing_tabs = False
        self.lbl_status = ttk.Label(self, text="", foreground=MUTED); self.lbl_status.pack(anchor="w", pady=(2, 0))
        self.lbl_none = ttk.Label(self, text="", foreground=MUTED, wraplength=900, justify="left"); self.lbl_none.pack(anchor="w")

        main = ttk.Frame(self); main.pack(fill="both", expand=True, pady=(6, 0))
        # ---- left: the sensor cards, then the orientation
        left = ttk.Frame(main); left.pack(side="left", fill="y", padx=(0, 8))
        self.badges = {}; self.radios = {}; self.cal_buttons = {}; self.cardp = {}; self.lbl_when = {}
        for key, name, desc in CARDS:
            card = tk.Frame(left, bg=T.PANEL2, padx=10, pady=6, highlightthickness=1, highlightbackground=T.EDGE); card.pack(fill="x", pady=(0, 4))
            tk.Label(card, text=name, bg=T.PANEL2, fg=T.TEXT, font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
            row = tk.Frame(card, bg=T.PANEL2); row.pack(fill="x", pady=(2, 0))
            st = tk.Frame(row, bg=T.PANEL2); st.pack(side="left")
            rb = tk.Canvas(st, width=18, height=18, bg=T.PANEL2, highlightthickness=0); rb.pack(anchor="w")
            lab = tk.Label(st, text="Unknown", bg=T.PANEL2, fg=T.MUTED, font=("TkDefaultFont", 8)); lab.pack(anchor="w")
            self.radios[key] = rb; self.badges[key] = lab
            start = {"gyro": self._start_gyro, "accel": self._start_accel, "zero": self._start_zero}[key]
            self.cal_buttons[key] = ttk.Button(row, text="Set zero" if key == "zero" else "Calibrate", command=start); self.cal_buttons[key].pack(side="left", padx=(16, 0), anchor="n")
            tk.Label(card, text=desc, bg=T.PANEL2, fg=T.MUTED, wraplength=300, justify="left", font=("TkDefaultFont", 8)).pack(anchor="w", pady=(2, 0))
            # the card's own progress (gyroscope and zero attitude run here): a bar, the instruction, Cancel
            pf = tk.Frame(card, bg=T.PANEL2)
            pb = ttk.Progressbar(pf, length=200, mode="determinate", maximum=1.0); pb.pack(side="left")
            ttk.Button(pf, text="Cancel", width=7, command=self._wizard_close).pack(side="left", padx=(6, 0))
            msg = tk.Label(card, text="", bg=T.PANEL2, fg=HOLD_COLOR, wraplength=300, justify="left", font=("TkDefaultFont", 9, "bold"))
            self.cardp[key] = {"frame": pf, "bar": pb, "msg": msg}
            self.lbl_when[key] = tk.Label(card, text="", bg=T.PANEL2, fg=T.MUTED, font=("TkDefaultFont", 8)); self.lbl_when[key].pack(anchor="w")
        for key, _, _ in CARDS:
            self._draw_radio(key, None)
        # orientation: three drop-downs compiled into QGroundControl's name
        ori = tk.Frame(left, bg=T.PANEL2, padx=10, pady=6, highlightthickness=1, highlightbackground=T.EDGE); ori.pack(fill="x", pady=(2, 0))
        tk.Label(ori, text="ORIENTATION", bg=T.PANEL2, fg=T.TEXT, font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
        mnt = tk.Frame(ori, bg=T.PANEL2); mnt.pack(fill="x", pady=(2, 0))
        self.v_roll = tk.StringVar(value="0"); self.v_pitch = tk.StringVar(value="0"); self.v_yaw = tk.StringVar(value="0")
        self.v_mount = tk.StringVar(value="ROTATION_NONE")
        for lab, var in (("Roll", self.v_roll), ("Pitch", self.v_pitch), ("Yaw", self.v_yaw)):
            tk.Label(mnt, text=lab, bg=T.PANEL2, fg=T.TEXT).pack(side="left", padx=(0, 2))
            cb = ttk.Combobox(mnt, textvariable=var, values=[str(a) for a in S.MOUNT_ANGLES], width=4, state="readonly"); cb.pack(side="left", padx=(0, 8))
            cb.bind("<<ComboboxSelected>>", lambda e: self._mount_chosen())
        ttk.Button(mnt, text="Save orientation", style="Green.TButton", command=self._save_orientation).pack(side="left", padx=(4, 0))   # beside Yaw (0.8.90)
        self.lbl_mount = tk.Label(ori, text="No rotation", bg=T.PANEL2, fg=T.TEXT, font=("TkDefaultFont", 10, "bold")); self.lbl_mount.pack(anchor="w", pady=(2, 0))
        self.lbl_mount_stored = tk.Label(ori, text="stored in the IMU: not read yet", bg=T.PANEL2, fg=T.MUTED, wraplength=335, justify="left", font=("TkDefaultFont", 8)); self.lbl_mount_stored.pack(anchor="w")
        # 0.8.106: two lines under the orientation's name, no more - what the IMU stores and what the robot model holds. What the
        # orientation means and where Save orientation / Write to IMU put it is in the help (Configure > Sensors).
        self.lbl_model_mount = tk.Label(ori, text="robot model: level", bg=T.PANEL2, fg=T.MUTED, wraplength=335, justify="left", font=("TkDefaultFont", 8)); self.lbl_model_mount.pack(anchor="w")
        self._model_mount_key = None
        mb = tk.Frame(ori, bg=T.PANEL2); mb.pack(fill="x", pady=(4, 0))
        ttk.Button(mb, text="Write to IMU", command=lambda: self._run(self._do_mount, "Write to IMU")).pack(side="left")
        ttk.Button(mb, text="Read from IMU", command=lambda: self._run(self._do_read, "Read from IMU")).pack(side="left", padx=4)
        ttk.Button(mb, text="Verify", command=lambda: self._run(self._do_verify, "Verify")).pack(side="left")
        # the orientation (and the No magnet choice) go into the system configuration too, saved as on the Motors and Failsafes pages (0.8.75)
        srow = tk.Frame(ori, bg=T.PANEL2); srow.pack(fill="x", pady=(4, 0))
        btn = ttk.Button(srow, text="Save System Config", style="Green.TButton", width=18, command=self._save_syscfg, state="disabled")
        btn.pack(side="left")
        lab = tk.Label(srow, text="", bg=T.PANEL2, fg=OK, font=("TkDefaultFont", 9, "bold")); lab.pack(side="left", padx=6)
        self.lbl_cfg_saved = lab
        setattr(self.app, "row_cfg_" + self._cfg, srow); setattr(self.app, "btn_save_cfg_" + self._cfg, btn); setattr(self.app, "lbl_cfg_saved_" + self._cfg, lab)
        # heading: the magnetometer's say, for a VN-100 on USB (0.8.72). Off by default: the sensor is left as it is until the box is ticked
        self.hdg = tk.Frame(left, bg=T.PANEL2, padx=10, pady=6, highlightthickness=1, highlightbackground=T.EDGE)
        tk.Label(self.hdg, text="HEADING", bg=T.PANEL2, fg=T.TEXT, font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
        self.v_nomag = tk.BooleanVar(value=False)
        self.chk_nomag = tk.Checkbutton(self.hdg, text="No magnet: heading from the gyro alone", variable=self.v_nomag, command=self._nomag_toggled,
                                        bg=T.PANEL2, fg=T.TEXT, selectcolor=T.PANEL2, activebackground=T.PANEL2, activeforeground=T.TEXT, anchor="w")
        self.chk_nomag.pack(anchor="w", pady=(2, 0))
        self.lbl_nomag = tk.Label(self.hdg, text="stored in the IMU: not read yet", bg=T.PANEL2, fg=T.MUTED, wraplength=300, justify="left", font=("TkDefaultFont", 8)); self.lbl_nomag.pack(anchor="w")
        tk.Label(self.hdg, text="Ticked, the magnetometer has no say in the heading (yaw from the gyro alone); saved in the sensor.", bg=T.PANEL2, fg=T.MUTED, font=("TkDefaultFont", 8)).pack(anchor="w")
        self._nomag_known = None                                               # what the sensor holds, as last read (None: not read)

        # ---- right: the live view; during the accelerometer calibration the six bars above it and the six positions in it
        right = ttk.Frame(main); right.pack(side="left", fill="both", expand=True)
        self.right = right
        self.segbar = tk.Canvas(right, height=22, bg=T.BG, highlightthickness=0)                  # packed only during the accelerometer calibration
        self.banner = ttk.Label(right, text="", font=("TkDefaultFont", 11, "bold"), wraplength=1000, justify="left")
        self.banner2 = ttk.Label(right, text="", wraplength=1000, justify="left")
        self.box = tk.Canvas(right, width=600, height=300, bg=CANVAS_BG, highlightthickness=0); self.box.pack(fill="both", expand=True)
        tiles = ttk.Frame(right); tiles.pack(fill="x", pady=(4, 0))
        self.tiles = {}
        for k, name in (("pitch", "PITCH"), ("roll", "ROLL"), ("yaw", "YAW")):
            t = tk.Frame(tiles, bg=T.PANEL2, padx=10, pady=3); t.pack(side="left", fill="x", expand=True, padx=2)
            tk.Label(t, text=name, bg=T.PANEL2, fg=T.MUTED, font=("TkDefaultFont", 8)).pack(anchor="w")
            v = tk.Label(t, text="-", bg=T.PANEL2, fg=T.TEXT, font=("TkFixedFont", 14, "bold")); v.pack(anchor="w")
            self.tiles[k] = v
        self.lbl_health = ttk.Label(right, text="", foreground=MUTED); self.lbl_health.pack(anchor="w", pady=(2, 0))
        # the result of the last action on the IMU (write, read, verify, a calibration's store): dark green when it succeeded, red when not
        self.lbl_action = tk.Label(right, text="", anchor="w", padx=8, pady=4, bg=T.PANEL2, fg=T.TEXT, wraplength=1000, justify="left"); self.lbl_action.pack(fill="x", pady=(4, 0))
        # simulator only: place and tilt the simulated body (it is mounted yawed 90 deg with a 1.5 deg roll error and its gyro has a
        # bias, so the calibrations have something to find)
        self.simrow = ttk.LabelFrame(right, text="Simulated IMU", padding=2)
        pl = ttk.Frame(self.simrow); pl.pack(fill="x")
        for name, _, _ in S.SIX_SIDES:
            ttk.Button(pl, text=SIDE_LABELS[name], width=10, command=lambda n=name: self._sim_side(n)).pack(side="left", padx=1)
        tl = ttk.Frame(self.simrow); tl.pack(fill="x", pady=(3, 0))                          # the three sliders on their own line, so they fit
        self.v_sim_roll = tk.DoubleVar(value=0.0); self.v_sim_pitch = tk.DoubleVar(value=0.0); self.v_sim_yaw = tk.DoubleVar(value=0.0)
        self.sim_sliders = {}
        for lab, var, lim in (("pitch", self.v_sim_pitch, 90), ("roll", self.v_sim_roll, 180), ("yaw", self.v_sim_yaw, 180)):
            ttk.Label(tl, text=lab, width=5, anchor="e").pack(side="left", padx=(6, 2))
            sc = ttk.Scale(tl, from_=-lim, to=lim, variable=var, command=lambda e: self._sim_tilt()); sc.pack(side="left", fill="x", expand=True)
            self.sim_sliders[lab] = sc
        self.lbl_sim_pose = ttk.Label(tl, text="pitch 0  roll 0  yaw 0", width=24); self.lbl_sim_pose.pack(side="left", padx=(8, 0))
        self.txt = tk.Text(self, height=4, width=48, font=("TkFixedFont", 9), bg=T.FIELD, fg=T.TEXT, relief="flat"); self.txt.pack(fill="x", pady=(6, 0))

    def _action(self, ok, text):
        """The action box: what was just done to the IMU and whether it worked."""
        self.lbl_action.configure(text="%s %s   (%s)" % ("\u2713" if ok else "\u2717", text, time.strftime("%H:%M:%S")), bg=ACTION_OK if ok else ACTION_BAD, fg="white")

    # ------------------------------------------------------------------ the cards' state
    def _rec_key(self, imu=None):
        imu = imu or self.cur
        if imu is None:
            return None
        sn = getattr(imu, "serial_no", None) or getattr(imu, "serial", None)
        return ("serial:%s" % sn) if sn else ("host:%s" % getattr(imu, "host", "?"))

    def _mark(self, key, extra=None):
        """Record that this IMU's calibration was done here, now."""
        rk = self._rec_key()
        if rk is None:
            return
        rec = self.records.setdefault(rk, {})
        rec[key] = dict(extra or {}, when=time.strftime("%Y-%m-%d %H:%M"))
        save_records(self.records)
        self.cal_state[key] = True
        self._refresh_cards(self.cur.last if self.cur else {})

    def _draw_radio(self, key, state):
        c = self.radios[key]; c.delete("all")
        col = OK if state is True else BAD if state == "bad" else MUTED
        c.create_oval(2, 2, 16, 16, outline=col, width=2, fill=OK if state is True else "")

    def _refresh_cards(self, r):
        faults = set(r.get("faults", []))
        rec = self.records.get(self._rec_key() or "", {}) if self.cur is not None else {}
        for key, _, _ in CARDS:
            when = rec.get(key, {}).get("when")
            if key == "accel" and faults & {"IMU_REF_FRAME_MISSING", "IMU_REF_FRAME_INVALID", "IMU_REF_FRAME_UNKNOWN"}:
                state, text = "bad", "Uncalibrated (reference frame fault)"
            elif key == "accel" and "IMU_REF_FRAME_MISMATCH" in faults:
                state, text = "bad", "Mismatch with the board"
            elif self.cur is None:
                state, text = None, "No IMU"
            elif when or self.cal_state.get(key) is True:
                state, text = True, "Calibrated"
            elif self.cal_state.get(key) is False or (key == "zero" and self.cal_state.get("accel") is not None):
                state, text = False, "Uncalibrated"
            else:
                state, text = None, "Unknown"
            self._draw_radio(key, state)
            self.badges[key].configure(text=text, fg=OK if state is True else BAD if state == "bad" else T.MUTED)
            self.lbl_when[key].configure(text=("Calibrated %s" % when) if when else "")

    def _chamfer(self):
        """Where the box's bevelled end is drawn, and its shape, for the IMU shown. One shape for both (0.8.94): the VN-100's case, a
        little longer in X than in Y, the bevelled end at +X - on the torso (roll 270, yaw 90) it stands on its side, the bevel to the
        right, the BOTTOM showing from behind - the label on TOP. (The simulated IMU was drawn long in Y with its nose at +Y until
        0.8.93, the real one with the bevel at -X in 0.8.92-0.8.93.)"""
        return ("+x", True)

    # ------------------------------------------------------------------ mount orientation from the drop-downs
    def _mount_angles(self):
        try:
            return tuple(int(v.get() or 0) for v in (self.v_roll, self.v_pitch, self.v_yaw))
        except ValueError:
            return (0, 0, 0)

    def _compile_mount(self):
        r, p, y = self._mount_angles()
        self.v_mount.set(S.mount_name(r, p, y))
        self.lbl_mount.configure(text="%s   (%s)" % (S.mount_label(r, p, y), S.mount_name(r, p, y)))
        return S.mount_rotation(r, p, y)

    # the orientation chosen is remembered per IMU (serial number) in the calibration records, so it comes back on the next session
    # and is not guessed from the stored frame (after a zero or a fit the frame is no longer a plain quarter turn): 0.8.73
    def _mount_chosen(self):
        self._compile_mount(); self._remember_mount()
        try:
            self._draw_live((self.cur.last if self.cur is not None else None) or {})
        except Exception:
            pass

    def _remember_mount(self, imu=None):
        rk = self._rec_key(imu)
        if rk is None:
            return
        r, p, y = self._mount_angles()
        rec = self.records.setdefault(rk, {})
        if rec.get("mount") != [r, p, y]:
            rec["mount"] = [r, p, y]; save_records(self.records)
            self.app.log("sensors: orientation %s remembered for this IMU" % S.mount_label(r, p, y))
        cfg = getattr(self.app, "syscfg", None)
        if cfg is not None and hasattr(cfg, "imus"):
            entry = cfg.imus.setdefault(rk, {})
            if entry.get("mount") != [r, p, y]:
                entry["mount"] = [r, p, y]
                if hasattr(self.app, "_set_cfg_dirty"):
                    self.app._set_cfg_dirty(True)                              # Save System Config lights up, as on the other pages

    def _remembered_mount(self, imu=None):
        """The orientation kept for this IMU: the system configuration's entry first (the robot's file), else the per-IMU record."""
        rk = self._rec_key(imu)
        if rk is None:
            return None
        cfg = getattr(self.app, "syscfg", None)
        for m in ((getattr(cfg, "imus", {}) or {}).get(rk, {}).get("mount") if cfg is not None else None, (self.records.get(rk, {}) or {}).get("mount")):
            if isinstance(m, (list, tuple)) and len(m) == 3 and all(int(v) in S.MOUNT_ANGLES for v in m):
                return tuple(int(v) for v in m)
        return None

    def apply_syscfg(self):
        """A system configuration was loaded: the orientation it carries for the IMU shown goes into the drop-downs."""
        if self.cur is None:
            return
        kept = self._remembered_mount()
        if kept is not None:
            r, p, y = kept
            self.v_roll.set(str(r)); self.v_pitch.set(str(p)); self.v_yaw.set(str(y)); self._compile_mount()

    def _save_orientation(self):
        """Save orientation (0.8.88): the drop-downs' roll, pitch, yaw go into the system configuration's robot model as the IMU's mount
        (robot_model.imu.mount_rpy_deg, from level - the same angles Align mount measures), the per-IMU entry is kept as before, and the
        configuration is written. If the same rotation is already stored in the sensor, the sensor reports level and the model gets
        level instead, so it is not applied twice."""
        from .kinematics import set_mount
        r, p, y = self._mount_angles()
        cfg = getattr(self.app, "syscfg", None)
        if cfg is None:
            return
        who = self._mount_who()                                                    # the Livox IMU has a mount of its own in the model (0.8.103)
        stored = getattr(self, "_stored", None)
        if stored is not None and tuple(int(v) % 360 for v in stored) == (r % 360, p % 360, y % 360) and (r or p or y):
            set_mount(self.app, who, mount_rpy_deg=[0.0, 0.0, 0.0])
            self.app.log("sensors: %s is stored in the IMU, which then reports level - the robot model's mount is saved as level (not applied twice)" % S.mount_label(r, p, y))
        else:
            set_mount(self.app, who, mount_rpy_deg=[float(r), float(p), float(y)])
            self.app.log("sensors: orientation %s saved as the %s mount in the robot model" % (S.mount_label(r, p, y), "Livox IMU's" if who else "IMU's"))
        try:
            self.app._set_cfg_dirty()
        except Exception:
            pass
        self._show_model_mount()
        self._save_syscfg()

    def _mount_who(self):
        """Whose mount in the robot model this page's ORIENTATION is: "livox" on the Livox Mid-360 IMU page, "" (the robot's IMU) else."""
        return "livox" if getattr(self, "family", "") == "livox" else ""

    def _show_model_mount(self):
        """The line under the drop-downs says what the loaded configuration's robot model holds; when that changes (a configuration
        loaded, Align mount) the drop-downs follow it (0.8.90) - exactly when the angles are multiples of 45 deg (0.8.103; 90 before), else they show the
        nearest and the line carries the exact values."""
        try:
            from .kinematics import model_for
            rpy = [float(v) for v in model_for(self.app, self._mount_who())["imu"].get("mount_rpy_deg", [0, 0, 0])]
            key = (tuple(round(v, 2) for v in rpy), getattr(getattr(self.app, "syscfg", None), "path", ""))
            txt = "level" if not any(abs(v) > 1e-9 for v in rpy) else "roll %g, pitch %g, yaw %g" % tuple(rpy)
            name = os.path.basename(key[1]) if key[1] else ""
            name = (" (%s)" % (name if len(name) <= 18 else name[:17] + "\u2026")) if name else ""
            self.lbl_model_mount.configure(text="robot model%s: %s" % (name, txt))
            if key != self._model_mount_key:
                self._model_mount_key = key
                snapped = [int(round(v / 45.0)) * 45 % 360 for v in rpy]
                if all(abs((v - sn + 180) % 360 - 180) < 0.5 for v, sn in zip(rpy, snapped)):
                    for var, v in zip((self.v_roll, self.v_pitch, self.v_yaw), snapped):
                        var.set(str(v))
                    self._compile_mount()
                    if self.cur is not None:
                        self._draw_live(self.cur.last or {})
        except Exception:
            pass

    def _save_syscfg(self):
        """Save System Config on this page: the orientation (and the No magnet choice) of the IMU shown go into the configuration, then
        the whole configuration is written as on the Motors and Failsafes pages. Without motors there is no configuration to save -
        the orientation is remembered per IMU serial number anyway."""
        rk = self._rec_key()
        cfg = getattr(self.app, "syscfg", None)
        if rk is not None and cfg is not None and hasattr(cfg, "imus"):
            r, p, y = self._mount_angles()
            entry = cfg.imus.setdefault(rk, {}); entry["mount"] = [r, p, y]
            if self._nomag_known is not None:
                entry["no_magnet"] = bool(self._nomag_known)
        if not getattr(self.app, "motors", None):
            self.lbl_cfg_saved.configure(text="no motors selected: no system configuration to save (the orientation is remembered per IMU)")
            return
        self.app._save_syscfg()

    def _show_stored_mount(self, m):
        (r, p, y), d = S.mount_from_matrix(m)
        if d < 0.02:
            text = "stored in the IMU: %s" % S.mount_label(r, p, y)
        elif d < 0.3:
            text = "stored in the IMU: ~%s (%.1f° off)" % (S.mount_label(r, p, y), math.degrees(d / math.sqrt(2)))   # fitted by the accelerometer calibration
        else:
            text = "stored in the IMU: not a 45° rotation"
        kept = self._remembered_mount()
        if kept is not None:                                                   # the orientation chosen for this IMU, remembered: not guessed from the frame
            r, p, y = kept; text += "; remembered"                               # the drop-downs and the name above show it
        self.v_roll.set(str(r)); self.v_pitch.set(str(p)); self.v_yaw.set(str(y)); self._compile_mount()
        self.lbl_mount_stored.configure(text=text); self._stored = (r, p, y); self._stored_m = [row[:] for row in m]
        if self._mount_who():                                                  # the lidar stores no orientation: its drop-downs show the robot model's Livox
            self._model_mount_key = None; self._show_model_mount()             # mount (0.8.103), which Save orientation writes

    # ------------------------------------------------------------------ the Livox page's connection (shared with the Lidars page)
    def _lx_list_hosts(self):
        from . import livox as LX
        self.cmb_host["values"] = ["%s  (%s)" % (ip, name) for name, ip in LX.local_ipv4() if name != "lo"]

    def _lx_host(self):
        return (self.v_host.get().split() or [""])[0]

    def _lx_find(self):
        """Look for a lidar on the network (a worker; the page keeps painting): the first found fills the address boxes."""
        from . import livox as LX
        if self._busy:
            return
        host = self._lx_host()                                      # with --sim too: the simulated lidar is listed beside a real one (0.8.102)
        self._busy = "looking for a Livox lidar"; self.lbl_busy.configure(text=self._busy + " ...")
        def work():
            try:
                found = LX.discover(host, timeout=2.5)
            except Exception as e:
                found = []; self.app.log("sensors: Livox search: %s" % e)
            def done():
                self._busy = False; self.lbl_busy.configure(text="")
                if not found:
                    self.app.log("sensors: no Livox lidar answered (check its power, the cable, and that this computer has an address on its network)")
                    self.lbl_none.configure(text="No Livox lidar answered the search. Check its power and cable, and that this computer has an address on the lidar's "
                                                 "network (a Mid-360 ships as 192.168.1.1xx and expects this computer at 192.168.1.5 or .50).")
                    return
                for d in found:
                    self.app.log("sensors: found %s, serial %s, at %s (%s)" % (d["type"], d["serial"] or "?", d["ip"], d["how"]))
                self.v_lidar.set(found[0]["ip"])
                if not self._lx_host():
                    h = LX.host_for(found[0]["ip"])
                    if h:
                        self.v_host.set(h)
            self.app.ui_call(done)
        threading.Thread(target=work, daemon=True).start()

    def _lx_connect(self, simulated=False):
        """Connect opens the lidar at the address in the boxes - with --sim too, where the simulated lidar (opened by itself, simulated=True)
        stays listed beside it, as the simulated VN-100 stays beside a VN-100 on USB."""
        if self._busy:
            return
        host, lidar = self._lx_host(), self.v_lidar.get().strip()
        claim = bool(self.lx.settings().get("claim", True))
        self._busy = "opening the simulated lidar" if simulated else "connecting to the lidar at %s" % (lidar or "?")
        self.lbl_busy.configure(text=self._busy + " ...")
        def work():
            try:
                notes = self.lx.connect("" if simulated else host, "" if simulated else lidar, claim=claim, simulated=bool(simulated), activate=not simulated)
                def done():
                    self._busy = False; self.lbl_busy.configure(text="")
                    for n in notes:
                        self.app.log("sensors: Livox: " + n)
                    if not simulated:
                        c = self.lx.links["real"]["client"]
                        self.v_host.set(c.host_ip); self.lx.save_settings({"host_ip": c.host_ip, "lidar_ip": c.lidar_ip})
                    self.refresh()
                    if not simulated and self.lx.is_open("real"):
                        self.show_imu(self.lx.links["real"]["imu"])     # the lidar just connected is the tab shown
                self.app.ui_call(done)
            except Exception as e:
                self.app.ui_call(self._done, None, "connect to the lidar: %s" % e, "Connect")
        threading.Thread(target=work, daemon=True).start()

    def _lx_disconnect(self):
        if self._cal is not None:
            self._wizard_close()
        self._auto_tried = True                                     # Disconnect means disconnected: the simulated lidar is not opened again by itself
        self.lx.disconnect("real" if self.lx.is_open("real") else "sim")     # the lidar on the network first; the simulated one when it is the only one
        self.refresh()

    # ------------------------------------------------------------------ discovery and selection
    def _list_ports(self):
        from . import vn100_serial as V
        self.cmb_port["values"] = V.list_ports()

    def _serial_auto(self):
        """Scan the USB serial ports for a VN-100 and connect to the first that answers (a worker; the page keeps painting)."""
        from . import vn100_serial as V
        if self._busy or self.serial_imus:
            return
        self._busy = "looking for a VN-100 on the USB ports"; self.lbl_busy.configure(text=self._busy + " ...")
        def work():
            port, baud, note = V.find_sensor(log=lambda m: self.app.log("sensors: " + m))
            def done():
                self._busy = False; self.lbl_busy.configure(text="")
                if port is None:
                    self.app.log("sensors: no VN-100 found (%s)" % note); return
                self.v_port.set(port); self.v_baud.set(str(baud))
                self.app.log("sensors: VN-100 (%s) answers on %s at %d" % (note, port, baud))
                self._serial_connect()
            self.app.ui_call(done)
        threading.Thread(target=work, daemon=True).start()

    def _serial_connect(self):
        from . import vn100_serial as V
        port = self.v_port.get().strip()
        if not port:
            self._serial_auto(); return
        try:
            baud = int(self.v_baud.get() or "auto")
        except ValueError:
            baud = "auto"
        if self._busy:
            return
        self._busy = "opening %s" % port; self.lbl_busy.configure(text=self._busy + " ...")
        def work():
            try:
                b = baud
                if b == "auto":
                    b, note = V.find_baud(port, log=lambda m: self.app.log("sensors: " + m))
                    if b is None:
                        raise RuntimeError("no baud rate answered (%s)" % note)
                    self.app.ui_call(self.v_baud.set, str(b))
                imu = V.SerialVN100(port, b, log=self.app.log, identify=False)
                time.sleep(0.4)
                try:
                    hz = int(self.v_rate.get())
                except ValueError:
                    hz = 40
                self.app.log("sensors: VN-100 session setup: " + ", ".join(imu.session_setup(hz)))
                time.sleep(0.6)
                r = imu.read()
                def done():
                    self._busy = False; self.lbl_busy.configure(text="")
                    self.serial_imus.append(imu); self.refresh()
                    self.app.log("sensors: VN-100 on %s: model %s, serial %s, firmware %s, %s" % (port, imu.model, imu.serial, imu.firmware,
                                 "streaming" if r["ok"] else "no VNYMR stream yet (press Set rate)"))
                self.app.ui_call(done)
            except Exception as e:
                self.app.ui_call(self._done, None, "open %s: %s" % (port, e))
        threading.Thread(target=work, daemon=True).start()

    def connect_usb(self, port="", baud="auto", hz=40, abort=None):
        """Connect the VN-100 on USB and return it - for a worker thread (the `imu_connect` test step, 0.8.113); it does what Auto and
        Connect do, and waits for it. A VN-100 already connected is returned as it is. With no port every USB serial port is tried at
        every rate. Raises RuntimeError with the reason when no sensor answers. Tk is touched only through app.ui_call."""
        from . import vn100_serial as V
        t0 = time.monotonic()
        while self._busy and time.monotonic() - t0 < 25.0:              # the page's own scan or connect is under way: let it finish
            if abort is not None and abort.is_set():
                raise RuntimeError("aborted")
            time.sleep(0.1)
        if self.serial_imus:
            imu0 = self.serial_imus[0]
            t1 = time.monotonic()
            while time.monotonic() - t1 < 1.5 and not imu0.read().get("ok"):
                time.sleep(0.05)
            if imu0.read().get("ok"):
                return imu0, "already connected"
            # 0.8.119: connected earlier but silent now (unplugged, or powered down, since): drop it and look for the sensor again
            self.app.log("sensors: the VN-100 connected earlier sends no data - closing it and looking for the sensor again")
            done0 = threading.Event()
            def drop():
                try:
                    self._serial_disconnect()
                finally:
                    done0.set()
            self.app.ui_call(drop); done0.wait(5.0)
        if self._busy:
            raise RuntimeError("the Sensors page is busy (%s)" % self._busy)
        self._busy = "a test is connecting the VN-100 on USB"           # the page's automatic scan stays off the port meanwhile
        self._auto_tried = True
        try:
            log = lambda m: self.app.log("sensors: " + m)
            if not port:
                port, b, note = V.find_sensor(log=log)
                if port is None:
                    raise RuntimeError("no VN-100 found on USB - is it plugged in? (%s)" % note)
            else:
                b = baud
                if b in ("auto", "", None):
                    b, note = V.find_baud(port, log=log)
                    if b is None:
                        raise RuntimeError("%s: no baud rate answered (%s)" % (port, note))
            imu = V.SerialVN100(port, int(b), log=self.app.log, identify=False)
            time.sleep(0.4)
            self.app.log("sensors: VN-100 session setup: " + ", ".join(imu.session_setup(int(hz))))
            time.sleep(0.6)
            r = imu.read()
            done = threading.Event()
            def put():
                try:
                    self._busy = False
                    try:
                        self.lbl_busy.configure(text=""); self.v_port.set(port); self.v_baud.set(str(b))
                    except Exception:
                        pass
                    self.serial_imus.append(imu); self.refresh()
                    self.app.log("sensors: VN-100 on %s: model %s, serial %s, firmware %s, %s" % (port, imu.model, imu.serial, imu.firmware,
                                 "streaming" if r["ok"] else "no VNYMR stream yet"))
                finally:
                    done.set()
            self.app.ui_call(put)
            done.wait(5.0)
            return imu, "%s at %s" % (port, b)
        finally:
            if self._busy == "a test is connecting the VN-100 on USB":
                self._busy = False

    def _serial_disconnect(self):
        for imu in self.serial_imus:
            try:
                imu.close()
            except Exception:
                pass
        self.serial_imus = []; self.refresh()

    def _do_stream(self, imu):
        if getattr(imu, "kind", "") != "vn100_serial":
            return "Set rate applies to a serial VN-100."
        try:
            hz = int(self.v_rate.get())
        except ValueError:
            hz = 40
        imu.set_async(hz); time.sleep(1.5); r = imu.read()
        return "VNYMR at %d Hz requested; measured %.0f lines/s: %s" % (hz, r.get("rate_hz", 0.0), "streaming" if r["ok"] else "no data; check the port and the baud rate")

    @staticmethod
    def _interface(imu):
        if getattr(imu, "kind", "") == "vn100_serial":
            return "USB %s @ %s" % (getattr(imu, "port", "?"), getattr(imu, "baud", "?"))
        if getattr(imu, "kind", "") == "vn100_sim":
            return "simulator"
        if getattr(imu, "kind", "") == "livox_imu":
            return "simulated lidar" if getattr(imu, "sim", None) is not None else "Ethernet, lidar at %s" % getattr(getattr(imu, "c", None), "lidar_ip", "?")
        return "EtherCAT, %s (%s)" % (imu.host, S.KINDS.get(imu.kind, {}).get("bus", ""))

    @staticmethod
    def _imu_name(imu):
        if getattr(imu, "kind", "") == "livox_imu":
            return "Simulated Mid-360 IMU" if getattr(imu, "sim", None) is not None else "Livox Mid-360 IMU"
        return {"vn100": "VectorNav VN100", "vn100_serial": "VectorNav VN-100", "vn100_sim": "Simulated VN100", "spi_imu": "SPI IMU"}.get(getattr(imu, "kind", ""), "IMU")

    def _open_monitor(self):
        """Monitor this IMU: the Monitor (the page in developer mode, the window in user mode) showing the IMU of the tab, recording it."""
        if self.cur is None:
            self.lbl_status.configure(text="no IMU on this page to monitor", foreground=WARN); return
        try:
            self.app.open_monitor_for(self.cur)
        except Exception as e:
            self.app.log("sensors: Monitor: %s" % e)

    def _rescan(self):
        """The Rescan button: the boards, and the USB ports again (the automatic scan runs once, when the page is first shown)."""
        self._auto_tried = False
        self.refresh()

    def _refresh_livox(self):
        """The Livox page's list: the IMU of every open lidar - the simulated one first, then the one on the network. With --sim the
        simulated lidar is opened by itself the first time."""
        if not self._auto_tried and not self.lx.is_open("sim") and not self._busy and getattr(self.app, "simulate", False):
            self._auto_tried = True
            self.after(200, lambda: self._lx_connect(simulated=True))
        return list(self.lx.imus())

    def refresh(self):
        if self.family == "livox":
            self.imus = self._refresh_livox()
            self._show_imus(); return
        if not self._auto_tried and not getattr(self, "serial_imus", []) and not self._busy and not getattr(self.app, "simulate", False):
            self._auto_tried = True                              # with --sim only the simulated IMU is shown: a real sensor on USB is left alone (Connect opens it by hand)
            from . import vn100_serial as V
            if V.list_ports():                                   # a USB serial port is there: see whether a VN-100 answers on it
                self.after(300, self._serial_auto)
        sim_imus = []
        if getattr(self.app, "simulate", False):                 # with --sim a simulated IMU is there as soon as the page opens, no robot needed
            if self.sim_imu is None:
                self.sim_imu = S.SimImu()
                from . import kinematics as K
                self.sim_imu.state_fn = lambda: (K.model_of(self.app), K.positions_from_app(self.app))   # it rides the torso: hip yaw, bow (0.8.81)
                try:
                    from . import motion as _motion
                    e = _motion.load_settings().get("sim_imu_errors") or {}                           # the simulator window's IMU errors panel (0.8.90)
                    if e:
                        self.sim_imu.set_errors(e.get("tilt_rpy_deg", (0, 0, 0)), e.get("offset_mm", (0, 0, 0)), e.get("gyro_bias", (0, 0, 0)), e.get("noise", 0.0))
                except Exception:
                    pass
            sim_imus = [self.sim_imu]
        self.imus = sim_imus + S.find_imus(getattr(self.app, "motors", []) or []) + list(getattr(self, "serial_imus", []))
        self._show_imus()

    def show_imu(self, imu):
        """Show an IMU's tab (the lidar just connected, beside the simulated one)."""
        if imu in self.imus:
            i = self.imus.index(imu)
            try:
                self.tabs.select(i)
            except Exception:
                pass
            self._pick(index=i)

    def _show_imus(self):
        """The tabs, one per IMU of self.imus, and the first one shown."""
        self._syncing_tabs = True
        try:
            for t in self.tabs.tabs():
                self.tabs.forget(t)
            for imu in self.imus:
                self.tabs.add(ttk.Frame(self.tabs), text="%s  -  %s" % (self._imu_name(imu), self._interface(imu)))
        finally:
            self._syncing_tabs = False
        self.cal_state = {"gyro": None, "accel": None, "zero": None}
        if self.imus:
            self.lbl_none.configure(text="")
            self.cur = None; self._pick(auto_read=False, index=0)
            for imu in self.imus:                                    # serial number and firmware of each, the stored calibration of the shown one
                self._run_on(imu, self._do_identify, "reading serial number and firmware version", quiet=True)
        else:
            self.lbl_status.configure(text="")
            if self.family == "livox":
                self.lbl_none.configure(text="No lidar connected. Find looks for a Mid-360 on the network; or type its address and press Connect (with --sim "
                                             "too: the simulated lidar is listed beside it). The connection is the Lidars page's too. The lidar must have IMU data "
                                             "switched on (Lidars page, Configuration).")
            else:
                self.lbl_none.configure(text="No IMU yet. A board that publishes imu__ fields appears here once its motors are selected (Robots page); a VN-100 on a USB "
                                             "adapter is found by Rescan (the ports are scanned at every baud rate) or opened by Connect with the port and baud below.")
            self.cur = None
            self.lbl_mount_stored.configure(text="stored in the IMU: not read yet"); self._stored = None
            self._refresh_cards({"ok": False, "faults": [], "rpy": (0, 0, 0)})
        self._show_simrow(); self._show_heading()

    def _show_heading(self):
        """The HEADING card is a VN-100 on USB's: the board IMUs and the simulated one have no magnetometer setting here."""
        if self.cur is not None and getattr(self.cur, "kind", "") == "vn100_serial":
            self.hdg.pack(fill="x", pady=(2, 0))
        else:
            self.hdg.pack_forget()

    def _nomag_toggled(self):
        """The box was ticked or cleared: write it to the sensor (restored to the box's old state if the write fails)."""
        imu = self.cur
        if imu is None or getattr(imu, "kind", "") != "vn100_serial":
            self.v_nomag.set(False); return
        want = bool(self.v_nomag.get())
        def fn(imu):
            try:
                if want:
                    before = imu.read_heading_mode()
                    if not before["no_magnet"]:
                        self.app.ui_call(self._mark, "magnet", {"vpe": before["vpe"], "mag_tuning": before["mag_tuning"]})   # what to put back
                    now = imu.set_no_magnet(True)
                else:
                    rec = (self.records.get(self._rec_key() or "", {}) or {}).get("magnet") or {}
                    now = imu.set_no_magnet(False, restore=rec)
            except Exception:
                self.app.ui_call(lambda: (self.v_nomag.set(not want), None))
                raise
            self.app.ui_call(self._show_heading_state, imu, now)
            return "magnetometer %s (register 35 %s, register 36 %s)" % ("ignored - no magnet" if now["no_magnet"] else "in use", ",".join(now["vpe"]), ",".join(now["mag_tuning"]))
        self._run(fn, "No magnet" if want else "Magnetometer back on")

    def _show_heading_state(self, imu, hm):
        if imu is not self.cur:
            return
        self._nomag_known = bool(hm.get("no_magnet")); self.v_nomag.set(self._nomag_known)
        self.lbl_nomag.configure(text="stored in the IMU: %s" % ("magnetometer ignored (no magnet, relative heading)" if self._nomag_known else "magnetometer in use (heading mode %s)" % {"0": "absolute", "1": "relative", "2": "indoor"}.get((hm.get("vpe") or ["", ""])[1], "?")))

    def _show_simrow(self):
        """The Simulated IMU controls belong to a simulated IMU's tab only; a real sensor's tab hides them."""
        b = self._sim_backend(self.cur) if self.cur is not None else None
        if b is not None:
            self.simrow.pack(fill="x", pady=(4, 0))
            pose = list(getattr(b, "imu_pose", [0, 0, 0]))
            self.v_sim_roll.set(float(pose[0])); self.v_sim_pitch.set(float(pose[1])); self.v_sim_yaw.set(float(pose[2]))
            self.lbl_sim_pose.configure(text="pitch %.0f  roll %.0f  yaw %.0f" % (float(pose[1]), float(pose[0]), float(pose[2])))
        else:
            self.simrow.pack_forget()

    def _pick(self, auto_read=True, index=None):
        """The tab chosen names the IMU the page shows and calibrates."""
        if self._syncing_tabs:
            return
        if index is None:
            try:
                index = self.tabs.index(self.tabs.select())
            except Exception:
                index = 0
            if not isinstance(index, int):
                index = 0
        new = self.imus[index] if self.imus and 0 <= index < len(self.imus) else None
        if new is not self.cur:
            if self._cal is not None:
                self._wizard_close()                                   # a calibration belongs to the IMU it started on
            self.cur = new; self._view_ref = None
            self.cal_state = {"gyro": None, "accel": None, "zero": None}
            self._stored = None; self._stored_m = None; self.lbl_mount_stored.configure(text="stored in the IMU: not read yet")
            self._refresh_cards(new.last if new is not None else {})
            self._show_simrow()
            self.v_nomag.set(False); self.lbl_nomag.configure(text="stored in the IMU: not read yet"); self._nomag_known = None; self._show_heading()
            if auto_read and new is not None:                              # queued behind whatever is running (a quiet read waits its turn)
                if getattr(new, "serial_no", None) is None:                 # not identified yet: identity, then the stored calibration
                    self._run_on(new, self._do_identify, "reading serial number and firmware version", quiet=True)
                else:
                    self._run_on(new, self._do_read, "reading the IMU's stored calibration", quiet=True)

    @staticmethod
    def _status_line(imu, r):
        st = "OK" if r.get("ok") else "NO DATA"
        if r.get("faults"):
            st += ": " + ", ".join(f.replace("IMU_REF_FRAME_", "ref frame ").lower() for f in r["faults"])
        if r.get("dropped"):
            st += " (packets dropped)"
        if getattr(imu, "kind", "") in ("vn100_serial", "livox_imu"):
            st += ", %.0f Hz" % r.get("rate_hz", 0.0)
        return "%s   status %s   serial %s   firmware %s" % (SensorsPage._interface(imu), st, getattr(imu, "serial_no", None) or getattr(imu, "serial", None) or "-",
                                                           getattr(imu, "firmware_no", None) or getattr(imu, "firmware", None) or "-")

    def _simulated(self, imu=None):
        """True for a simulated IMU (the standalone simulated VN100, a simulated board's IMU): its six sides are the sensor's own
        (S.SENSOR_SIDES), read in the sensor's own axes. A real IMU keeps the model proven on the bench: the body's sides
        (S.BODY_SIDES), read in the frame it reports through. The two are kept apart so that neither can put the other off."""
        return self._sim_backend(imu if imu is not None else self.cur) is not None

    def _sides(self, imu=None):
        return S.side_tables(self._simulated(imu))

    @staticmethod
    def _sim_side_pose(b, name):
        """The body pose that puts the simulated SENSOR on that side (it is mounted on the body by b.imu_true_mount): the sides are the
        sensor's own, as on the bench."""
        want = S.rpy_to_matrix(*S.SENSOR_POSES[name])                    # world <- sensor for that side
        true = getattr(b, "imu_true_mount", None) or [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        pose = S._mul(want, S.transpose(true))                             # world <- body = (world <- sensor) (sensor <- body)
        return list(S.quat_to_rpy(*S.matrix_to_quat(pose)))

    def _sim_side(self, name):
        b = self._sim_backend(self.cur) if self.cur is not None else None
        if b is not None:
            self._sim_place(self._sim_side_pose(b, name))

    def _sim_tilt(self):
        """The three sliders: roll, pitch and yaw of the simulated body the page shows."""
        self._sim_place((float(self.v_sim_roll.get()), float(self.v_sim_pitch.get()), float(self.v_sim_yaw.get())), from_sliders=True)

    def _sim_place(self, pose, from_sliders=False):
        """Place the simulated body the page shows (a button or the sliders); the sliders follow a button."""
        b = self._sim_backend(self.cur) if self.cur is not None else None
        if b is None:
            return
        b.imu_pose = list(pose)
        if not from_sliders:
            self.v_sim_roll.set(float(pose[0])); self.v_sim_pitch.set(float(pose[1])); self.v_sim_yaw.set(float(pose[2]))
        self.lbl_sim_pose.configure(text="pitch %.0f  roll %.0f  yaw %.0f" % (float(pose[1]), float(pose[0]), float(pose[2])))

    # ------------------------------------------------------------------ the live tick
    def _tick(self):
        try:
            self._show_model_mount()
            key = tuple(id(mo["master"]) for mo in (getattr(self.app, "motors", []) or [])) + tuple(id(x) for x in getattr(self, "serial_imus", []))
            if self.family == "livox":
                key = tuple(id(x) for x in self.lx.imus())           # the lidar connected or dropped (here or on the Lidars page)
            if key != self._motors_key:                  # the selection changed (a select or a disconnect): rescan by itself
                self._motors_key = key
                if self.winfo_ismapped() or self.imus:
                    self.refresh()
            if self.winfo_ismapped() and self.cur is not None:
                imu = self.cur
                r = imu.last if (self._cal is not None and imu.last) else imu.read()   # a running calibration reads it on its worker
                self.lbl_status.configure(text=self._status_line(imu, r), foreground=OK if r.get("ok") else BAD)
                self._show(r)
        except Exception:
            pass
        finally:
            self.after(200, self._tick)

    def _show(self, r):
        rpy = r.get("rpy", (0, 0, 0))
        for k, v in zip(("roll", "pitch", "yaw"), rpy):
            self.tiles[k].configure(text="%+7.1f°" % v if r.get("ok") else "-")
        acc = r.get("accel", [0, 0, 0]); gy = r.get("gyro", [0, 0, 0])
        self.lbl_health.configure(text=("streaming   accel %+6.2f %+6.2f %+6.2f m/s²   gyro %+6.3f %+6.3f %+6.3f rad/s" % (tuple(acc) + tuple(gy))) if r.get("ok") else "no data",
                                  foreground=OK if r.get("ok") else BAD)
        self._refresh_cards(r)
        if self._cal is not None and self._cal.get("kind") == "accel":
            self._draw_sides(self._wiz_view, r)
        else:
            self._draw_live(r)

    def _draw_live(self, r):
        c = self.box; c.delete("all"); w = int(c.winfo_width() or 600); h = int(c.winfo_height() or 300)
        if w < 50 or h < 50:
            w, h = 600, 300
        rpy = r.get("rpy", (0, 0, 0))
        R = S.rpy_to_matrix(*rpy) if r.get("ok") else S.rpy_to_matrix(0, 0, 0)
        ch, wide = self._chamfer()
        mr, mp, my = self._mount_angles()
        # 0.8.92: the robot frame, seen from behind the torso (X right, Y up, Z toward you - the Track's Back view, the photographs'):
        # the case as the ORIENTATION mounts it on the back plate, tilted as the gravity the IMU reports says; the arrows its axes
        if not r.get("ok"):
            self._view_ref = None                                                  # the reference: the attitude when the IMU was first seen (as mounted); Set zero and a change of IMU start it over
        elif self._view_ref is None:
            self._view_ref = R
        Rbox, Rax = K.case_in_robot(R, (mr, mp, my), getattr(self, "_stored_m", None), self._view_ref)
        draw_box(c, w / 2, h / 2 - 14, min(w, h) * 0.25, K._mul(K.DRAW_FROM_BEHIND, Rax), dim=not r.get("ok"), chamfer=ch, wide=wide,
                 Rbox=K._mul(K.DRAW_FROM_BEHIND, Rbox), faces_named=True)
        c.create_text(8, 6, anchor="nw", text=self._imu_name(self.cur) if self.cur else "IMU", fill="#adb5bd", font=("TkFixedFont", 9))
        c.create_text(w - 8, 6, anchor="ne", text="orientation %s" % S.mount_label(mr, mp, my), fill="#adb5bd", font=("TkFixedFont", 8))
        c.create_text(8, h - 6, anchor="sw", width=max(120, w - 16), fill="#6c7a89", font=("TkFixedFont", 8),      # 0.8.117: under the block, wrapped - it ran over the name
                      text="robot frame from behind: +X right  +Y up  +Z toward you   (block: the case as the ORIENTATION mounts it, turning with the IMU from where it was when first seen; arrows: the axes it reports)")
        if not r.get("ok"):
            c.create_text(w / 2, h - 44, text="no data", fill="#ff6b6b", font=("TkDefaultFont", 9))

    def _draw_sides(self, view, r=None):
        """The accelerometer calibration's live view: the robot IMU as it lies, large, with the side it is on named under it; to the
        right the six positions, each with its picture, name and state (Suggested / Waiting / Hold still / Done, a circle that fills green)."""
        c = self.box; c.delete("all"); w = int(c.winfo_width() or 600); h = int(c.winfo_height() or 300)
        if w < 50 or h < 50:
            w, h = 600, 300
        r = r or (self.cur.last if self.cur else {}) or {}
        rpy = r.get("rpy", (0, 0, 0))
        lw = w * 0.5
        ch, wide = self._chamfer()
        draw_box(c, lw / 2, h / 2 - 6, min(lw, h) * 0.3, S.rpy_to_matrix(*rpy) if r.get("ok") else S.rpy_to_matrix(0, 0, 0), dim=not r.get("ok"), chamfer=ch, wide=wide)
        captured = set(view.get("captured", [])); det = view.get("detected"); nxt = view.get("next"); hold = view.get("hold", 0.0); still = view.get("still")
        caption = SIDE_LABELS.get(det, "") if det else ("Start here" if not captured else "")
        c.create_text(lw / 2, h - 14, text=caption, fill="#e9ecef", font=("TkDefaultFont", 12, "bold"))
        rh = h / 6.0; x0 = lw + 6
        sides, poses = self._sides()
        for i, (name, instr, _) in enumerate(sides):
            y0 = i * rh; cy = y0 + rh / 2
            if name in captured:
                col, text, fill = DONE_COLOR, "Done", DONE_COLOR
            elif det == name:
                col, text, fill = HOLD_COLOR, ("Hold still ... %d%%" % int(hold * 100)) if still else "Keep it still", ""
            elif nxt == name:
                col, text, fill = NEXT_COLOR, "Suggested", ""
            else:
                col, text, fill = "#3a4a5a", "Waiting", ""
            c.create_rectangle(x0, y0 + 2, w - 4, y0 + rh - 2, outline=col, width=2 if (name in captured or det == name or nxt == name) else 1)
            draw_box(c, x0 + 36, cy, rh * 0.3, S.rpy_to_matrix(*poses[name]), axes=False, dim=name in captured, chamfer=ch, wide=wide)
            c.create_text(x0 + 72, cy, anchor="w", text=SIDE_LABELS[name], fill="#e9ecef", font=("TkDefaultFont", 10, "bold"))
            c.create_text(w - 36, cy, anchor="e", text=text, fill=col if col != "#3a4a5a" else "#8a94a0", font=("TkDefaultFont", 8))
            rr = min(9, rh * 0.22)
            c.create_oval(w - 30, cy - rr, w - 30 + 2 * rr, cy + rr, outline=col, width=2, fill=fill)
            if det == name and name not in captured and hold > 0:
                c.create_arc(w - 30, cy - rr, w - 30 + 2 * rr, cy + rr, start=90, extent=-360 * hold, fill=HOLD_COLOR, outline="")

    def _draw_segments(self, n, fracs, colors):
        """The six outlined bars above the live view: one per side, filled solid green when that side is done (yellow while it is held)."""
        c = self.segbar; c.delete("all"); w = int(c.winfo_width() or 1000); h = int(c.winfo_height() or 22)
        if w < 50:
            w = 1000
        gap = 6; sw = (w - gap * (n - 1)) / n
        for i in range(n):
            x0 = i * (sw + gap)
            c.create_rectangle(x0 + 1, 2, x0 + sw - 1, h - 2, outline="#6c7a89", width=1, fill="")
            if fracs[i] > 0:
                c.create_rectangle(x0 + 1, 2, x0 + 1 + (sw - 2) * fracs[i], h - 2, fill=colors[i], outline="")
            if n == len(S.SIX_SIDES):
                c.create_text(x0 + sw / 2, h / 2, text=SIDE_LABELS[S.SIX_SIDES[i][0]], fill="#14181c" if fracs[i] >= 0.5 else "#adb5bd", font=("TkDefaultFont", 8))

    # ------------------------------------------------------------------ workers
    def _run(self, fn, what, quiet=False):
        """fn runs on a worker thread with the current IMU; it returns a text for the data panel or raises. Never blocks the window."""
        if self.cur is None:
            if not quiet:
                self.app.log("sensors: no IMU selected")
            return
        self._run_on(self.cur, fn, what, quiet)

    def _run_on(self, imu, fn, what, quiet=False):
        if self._busy:
            if quiet and imu in self.imus:                              # a quiet read waits its turn rather than being dropped
                self.after(300, lambda: self._run_on(imu, fn, what, quiet))
            elif not quiet:
                self.app.log("sensors: busy (%s)" % self._busy)
            return
        self._busy = what; self.lbl_busy.configure(text=what + " ...")
        def work():
            try:
                text = fn(imu)
                self.app.ui_call(self._done, text, None, what, quiet)
            except Exception as e:
                self.app.ui_call(self._done, None, "%s: %s" % (what, e), what, quiet)
        threading.Thread(target=work, daemon=True).start()

    def _done(self, text, err, what="", quiet=False):
        self._busy = False; self.lbl_busy.configure(text="")
        if err:
            self.app.log("sensors: " + err); self._put("ERROR " + err)
            if not quiet:
                self._action(False, err)
        elif text:
            self._put(text)
            if not quiet:
                self._action(True, "%s: %s" % (what, text.splitlines()[0] if text else "done"))

    def _put(self, text):
        self.txt.delete("1.0", "end"); self.txt.insert("1.0", text)

    @staticmethod
    def _fmt_matrix(m, title):
        return title + "\n" + "\n".join("  " + " ".join("%+8.4f" % v for v in row) for row in m)

    def _do_identify(self, imu):
        ident = imu.identity() if getattr(imu, "kind", "") != "vn100_serial" else {"serial": imu.serial, "firmware": imu.firmware}
        if ident.get("serial"):
            imu.serial_no = ident["serial"]                     # the key of this IMU's calibration record
        if ident.get("firmware"):
            imu.firmware_no = ident["firmware"]
        if imu is self.cur:
            return self._do_read(imu)
        return None

    def _do_read(self, imu):
        rf = imu.read_ref_frame(); gain, bias = imu.read_gyro_cal()
        hm = None
        if getattr(imu, "kind", "") == "vn100_serial":
            try:
                hm = imu.read_heading_mode()
            except Exception as e:
                self.app.log("sensors: heading mode not read: %s" % e)
        def put():
            if hm is not None:
                self._show_heading_state(imu, hm)
            if imu is not self.cur:                                        # the tab changed meanwhile: this belongs to another IMU
                return
            if S.is_rotation(rf):
                self._show_stored_mount(rf)
                _, d = S.mount_from_matrix(rf)                                 # a frame that is exactly a quarter turn is an orientation set, not a calibration done
                self.cal_state["accel"] = (d > 1e-4) or self.cal_state.get("accel") or False
            else:
                self.lbl_mount_stored.configure(text="stored in the IMU: not a rotation (invalid)")
                self.cal_state["accel"] = False
            self.cal_state["gyro"] = any(abs(v) > 1e-9 for v in bias)
            self._refresh_cards(imu.last or {})
        self.app.ui_call(put)
        self.app.log("sensors: read the IMU's stored calibration (%s)" % imu.host)
        (r, p, y), d = S.mount_from_matrix(rf) if S.is_rotation(rf) else ((0, 0, 0), 9.0)
        head = "reference frame %s%s, gyro bias %s rad/s" % ("" if d < 0.02 else "near " if d < 0.3 else "not a 90\u00b0 rotation, nearest ", S.mount_label(r, p, y), " ".join("%+.5f" % v for v in bias))
        return head + "\n" + self._fmt_matrix(rf, "Mount orientation (reference frame) stored in the IMU") + "\n\n" + self._fmt_matrix(gain, "Gyro gain") + \
            "\nGyro bias  " + " ".join("%+8.5f" % v for v in bias) + " rad/s"

    def _do_verify(self, imu):
        ok = imu.verify_ref_frame()
        self.app.log("sensors: verify %s" % ("done" if ok else "did not complete"))
        if not ok:
            raise RuntimeError("the firmware did not complete the verify (the command never went back to IDLE)")
        faults = [f for f in (imu.read().get("faults") or []) if "REF_FRAME" in f]
        if faults:
            raise RuntimeError("the IMU's reference frame and the board's copy disagree: " + ", ".join(faults))
        return "the IMU's reference frame agrees with the board's copy\n(the firmware compared them; no reference-frame fault is set)"

    def _do_mount(self, imu):
        r, p, y = self._mount_angles(); R = S.mount_rotation(r, p, y); name = S.mount_name(r, p, y); label = S.mount_label(r, p, y)
        ok = imu.write_ref_frame(R)
        self.app.log("sensors: mount orientation %s (%s) written to %s (%s)" % (label, name, imu.host, "stored" if ok else "no confirmation from the firmware"))
        if not ok:
            raise RuntimeError("%s was sent but the firmware gave no confirmation" % label)
        def put():
            self.lbl_mount_stored.configure(text="stored in the IMU: %s" % label); self._stored = (r, p, y); self._stored_m = [row[:] for row in R]
            self._remember_mount(imu); self._refresh_cards(imu.last or {})
        self.app.ui_call(put)
        return "%s (%s) stored in the IMU\n" % (label, name) + self._fmt_matrix(R, "reference frame")

    # ------------------------------------------------------------------ the calibrations (QGroundControl's three)
    def _gravity_sign(self, imu, r):
        """+1 when the IMU reports gravity, -1 when it reports the specific force; the table's convention, checked against the
        attitude the sensor reports when it is near level (z must then read down)."""
        sign = S.GRAVITY_SIGN.get(getattr(imu, "kind", ""), 1)
        rpy = r.get("rpy", (0, 0, 0)); acc = r.get("accel", [0, 0, 0])
        if r.get("ok") and abs(rpy[0]) < 15 and abs(rpy[1]) < 15 and abs(acc[2]) > 0.5 * S.G:
            seen = 1 if acc[2] > 0 else -1
            if seen != sign:
                self.app.log("sensors: the IMU reports %s at rest (z %+.1f while level); using that" % ("gravity" if seen > 0 else "the specific force", acc[2]))
                sign = seen
        return sign

    def _wizard_open(self, kind):
        """A calibration starts: the other Calibrate buttons wait; the card shows its bar (gyro, zero) or the live view turns into
        the six positions with the bars above it (accel)."""
        self._wiz_view = {"kind": kind}
        for b in self.cal_buttons.values():
            b.state(["disabled"])
        if kind == "accel":
            self.segbar.pack(fill="x", before=self.box); self.banner.pack(anchor="w", before=self.box); self.banner2.pack(anchor="w", before=self.box)
            self.banner.configure(text="Ready to calibrate", foreground=T.TEXT)
            self.banner2.configure(text="Put the robot IMU on each of its sides, in any order, and hold it still on each. Cancel in the Accelerometer card stops it.")
        else:
            cp = self.cardp[kind]
            cp["bar"].configure(value=0.0); cp["frame"].pack(fill="x", pady=(4, 0), before=self.lbl_when[kind]); cp["msg"].pack(anchor="w", before=self.lbl_when[kind])
        self.cal_buttons[kind].configure(text="Cancel", command=self._wizard_close); self.cal_buttons[kind].state(["!disabled"])

    def _wizard_close(self):
        if self._cal is not None:
            self._cal["stop"].set(); self._cal = None
        self._busy = False; self.lbl_busy.configure(text="")
        self.segbar.pack_forget(); self.banner.pack_forget(); self.banner2.pack_forget()
        for key, cp in self.cardp.items():
            cp["frame"].pack_forget(); cp["msg"].pack_forget(); cp["msg"].configure(text="")
            self.cal_buttons[key].configure(text="Set zero" if key == "zero" else "Calibrate", command={"gyro": self._start_gyro, "accel": self._start_accel, "zero": self._start_zero}[key])
            self.cal_buttons[key].state(["!disabled"])
        self._wiz_view = {}
        if self.cur is not None:
            self._draw_live(self.cur.last or {})

    def _cal_loop(self, imu, machine, on_state, on_done, rate_hz=50.0, feed=None, kind=None):
        """The worker of a calibration: reads the IMU at rate_hz, feeds the state machine, reports its state to the page about ten
        times a second and the result when it is done or stopped."""
        stop = threading.Event(); self._cal = {"stop": stop, "machine": machine, "kind": kind}
        def work():
            t0 = time.monotonic(); last = 0.0
            try:
                while not stop.is_set():
                    r = imu.read(); t = time.monotonic() - t0
                    st = feed(machine, t, r) if feed else machine.feed(t, r.get("accel", [0, 0, 0]), r.get("gyro", [0, 0, 0]))
                    if st.get("done") or st.get("just") or st.get("moved") or t - last > 0.1:
                        last = t; self.app.ui_call(on_state, dict(st), r)
                    if st.get("done"):
                        self.app.ui_call(on_done, machine); return
                    time.sleep(1.0 / rate_hz)
            except Exception as e:
                self.app.ui_call(self._cal_error, "%s" % e)
        threading.Thread(target=work, daemon=True).start()

    def _cal_error(self, msg):
        self.app.log("sensors: calibration stopped: " + msg)
        kind = (self._cal or {}).get("kind")
        self._cal = None
        if kind in self.cardp:
            self.cardp[kind]["msg"].configure(text="Stopped: " + msg, fg=BAD)
        else:
            self.banner.configure(text="Calibration stopped: " + msg, foreground=BAD)

    def _can_start(self):
        if self.cur is None:
            self.app.log("sensors: no IMU selected"); return False
        if self._busy or self._cal is not None:
            self.app.log("sensors: busy (%s)" % (self._busy or "a calibration is running")); return False
        r = self.cur.last or self.cur.read()
        if not r.get("ok"):
            self.app.log("sensors: the IMU sends no data; nothing to calibrate"); return False
        return True

    # ---- accelerometer: the six sides, detected, held still, captured; the fit stored
    def _start_accel(self):
        if not self._can_start():
            return
        if self._stored_m is None:
            self.app.log("sensors: the IMU's stored frame is not read yet (Read from IMU), so the sides cannot be placed"); self.bell(); return
        imu = self.cur; r = imu.last or imu.read(); sign = self._gravity_sign(imu, r)
        simulated = self._simulated(imu); sides, _ = self._sides(imu); rdd = self._compile_mount()
        if simulated:
            # the simulated IMU: the six sides are the sensor's own - nose up is its chamfered +Y end up, left and right its +X and
            # -X flanks - read in the sensor's own axes: whatever the IMU stores (an orientation, a zero-attitude tilt and heading,
            # an earlier fit) is taken out first. The ORIENTATION drop-downs say how the result is written: on top of the fit
            correct = S.transpose(self._stored_m)
        else:
            # a real IMU, as proven on the bench with the VN-100 (0.8.64, not changed since): the sides are the body's, read in the
            # frame the IMU reports through - the orientation it stores (the ORIENTATION drop-downs, which a read sets to it); what is
            # taken out first is only the part of the stored frame that is not that quarter turn (a zero-attitude tilt and heading
            # folded in, an earlier fit), so a zero never puts the sides off. The fit then writes the drop-down orientation corrected
            correct = S._mul(rdd, S.transpose(self._stored_m))
        if max(abs(correct[i][j] - (1.0 if i == j else 0.0)) for i in range(3) for j in range(3)) < 1e-6:
            correct = None
        elif simulated:
            self.app.log("sensors: simulated IMU: the sides are read in the sensor's own axes (what the IMU stores now is taken out)")
        else:
            r_, p_, y_ = self._mount_angles()
            self.app.log("sensors: the sides are read in the sensor's frame turned by %s; the rest of the stored frame (a zero, a fit) is taken out" % S.mount_label(r_, p_, y_))
        self._wizard_open("accel")
        self._busy = "accelerometer calibration"; self.lbl_busy.configure(text="")
        machine = S.SixSideCalibration(sides=sides, sign=sign, correct=correct); machine.simulated = simulated
        self._wiz_view.update({"captured": [], "detected": None, "next": SIDE_ORDER[0], "hold": 0.0})
        self._draw_segments(6, [0.0] * 6, [DONE_COLOR] * 6); self._draw_sides(self._wiz_view, r)
        self._cal_loop(imu, machine, self._accel_state, self._accel_done, kind="accel")
        self._sim_drive(imu, machine)

    @staticmethod
    def _sim_backend(imu):
        """What holds a simulated IMU's pose: the standalone simulated IMU itself, or the simulator backend behind a simulated board."""
        if getattr(imu, "kind", "") == "vn100_sim":
            return imu
        if getattr(imu, "kind", "") == "livox_imu":                # the simulated lidar's body is reached through its IMU (imu_pose, imu_true_mount)
            return imu if getattr(imu, "sim", None) is not None else None
        b = getattr(getattr(imu, "m", None), "b", None)
        return b if getattr(b, "imu", False) else None

    def _sim_drive(self, imu, machine):
        """With the simulator the calibration pretends the robot IMU is being handled: a thread turns the simulated body onto each of
        the six poses, holds each until the calibration captures a side there (whichever side the stored frame makes of it: with the
        wrong orientation set the poses still each give one side), goes round again if any is missing, and lays it flat at the end."""
        b = self._sim_backend(imu)
        if b is None or self._cal is None:
            return
        stop = self._cal["stop"]
        self.app.log("sensors: simulator: turning the IMU onto its six sides")
        def work():
            for _round in range(3):
                for name, _, _ in S.SENSOR_SIDES:
                    if stop.is_set() or machine.done:
                        break
                    b.imu_pose = self._sim_side_pose(b, name); n0 = len(machine.captured); t0 = time.monotonic()
                    while not stop.is_set() and len(machine.captured) == n0 and time.monotonic() - t0 < 6.0:
                        time.sleep(0.05)
                    time.sleep(0.4)
                if stop.is_set() or machine.done:
                    break
            if not stop.is_set():
                b.imu_pose = [0.0, 0.0, 0.0]
        threading.Thread(target=work, daemon=True).start()

    def _accel_state(self, st, r):
        if self._cal is None:
            return
        self._wiz_view.update(st)
        captured = st.get("captured", []); det = st.get("detected"); hold = st.get("hold", 0.0)
        fr = [1.0 if n in captured else (hold if det == n else 0.0) for n in SIDE_ORDER]
        cols = [DONE_COLOR if n in captured else HOLD_COLOR for n in SIDE_ORDER]
        self._draw_segments(6, fr, cols); self._draw_sides(self._wiz_view, r)
        if det and det not in captured:
            self.banner.configure(text="%s - hold the robot IMU still" % SIDE_LABELS[det], foreground=HOLD_COLOR)
        elif det in captured and st.get("next"):
            self.banner.configure(text="%s done. Next: %s" % (SIDE_LABELS[det], SIDE_LABELS[st["next"]]), foreground=T.TEXT)
        else:
            self.banner.configure(text="Put the robot IMU on a side: %s" % SIDE_LABELS.get(st.get("next"), ""), foreground=T.TEXT)
        self.banner2.configure(text="%d of 6 sides done, in any order; the suggested next side is outlined blue, a side being held fills yellow, a done side is green." % len(captured))
        if st.get("just"):
            self.app.log("sensors: side captured: %s" % st["just"])
        if st.get("moved"):
            self.app.log("sensors: moved while holding %s; that side starts over" % det)

    def _accel_done(self, machine):
        if self._cal is None:
            return
        self._cal = None
        try:
            R, resid = machine.fit()
        except Exception as e:
            self.banner.configure(text="The fit failed: %s" % e, foreground=BAD); self._busy = False; return
        self._draw_segments(6, [1.0] * 6, [DONE_COLOR] * 6)
        good = S.is_rotation(R) and resid < 1.0
        err = math.degrees(math.acos(max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1.0) / 2.0))))      # the angle of the correction
        self._put(self._fmt_matrix(R, "Fitted correction to the stored mount orientation (%.2f deg, residual %.3f m/s², rotation %s)" % (err, resid, "ok" if S.is_rotation(R) else "NOT a rotation")))
        if not good:
            self.banner.configure(text="All six sides captured, but the fit is poor (residual %.2f m/s²): press Calibrate again." % resid, foreground=BAD)
            self._busy = False; self.cal_buttons["accel"].configure(text="Calibrate", command=self._start_accel); return
        rdd = self._compile_mount(); r_, p_, y_ = self._mount_angles(); simulated = getattr(machine, "simulated", False)
        if simulated:
            self.banner.configure(text="All six sides captured: the sensor's axes are %.2f\u00b0 off (residual %.2f m/s\u00b2); storing %s with that correction in the IMU ..." % (err, resid, S.mount_label(r_, p_, y_)), foreground=OK)
        else:
            self.banner.configure(text="All six sides captured: %.2f\u00b0 off %s (residual %.2f m/s\u00b2); storing the corrected orientation in the IMU ..." % (err, S.mount_label(r_, p_, y_), resid), foreground=OK)
        def fn(imu):
            cur = imu.read_ref_frame()                                          # the IMU reports through cur (and the sides were read through correct): the fit corrects that
            fix = S._mul(R, S._mul(machine.correct, cur)) if machine.correct is not None else S._mul(R, cur)
            new = S._mul(rdd, fix) if simulated else fix                       # simulated: the ORIENTATION on top of the sensor's fit; real: = R * (drop-down orientation)
            try:
                ok = imu.write_ref_frame(new)
            except Exception:
                self.app.ui_call(self._wizard_close)                           # the store failed: the calibration ends, the card offers Calibrate again
                raise
            if not ok:
                self.app.ui_call(self._wizard_close)
                raise RuntimeError("the corrected mount orientation was sent but the firmware gave no confirmation")
            def put():
                self._remember_mount(); self._show_stored_mount(new)         # the orientation the calibration used is the one kept for this IMU
                self._mark("accel", {"residual": round(resid, 4), "correction_deg": round(err, 3), "ref_frame": [[round(v, 8) for v in row] for row in new]})
                self.app.log("sensors: accelerometer calibrated, mounting stored in the IMU")
                self._wizard_close()
            self.app.ui_call(put)
            if simulated:
                return "accelerometer calibrated: the sensor's axes %.2f\u00b0 off, residual %.2f m/s\u00b2; %s written on top\n" % (err, resid, S.mount_label(r_, p_, y_)) + self._fmt_matrix(new, "Reference frame written to the IMU")
            return "accelerometer calibrated: %.2f\u00b0 off %s, residual %.2f m/s\u00b2; the corrected orientation is stored\n" % (err, S.mount_label(r_, p_, y_), resid) + self._fmt_matrix(new, "Reference frame written to the IMU")
        self._busy = False; self._run(fn, "Accelerometer calibration")

    # ---- gyroscope: keep still, then the bias is stored
    def _start_gyro(self):
        if not self._can_start():
            return
        imu = self.cur
        self._wizard_open("gyro")
        self._busy = "gyroscope calibration"
        self.cardp["gyro"]["msg"].configure(text="Keep the robot IMU still", fg=T.TEXT)
        machine = S.StillCapture(5.0)
        self._cal_loop(imu, machine, self._still_state, self._gyro_done, feed=lambda m, t, r: m.feed(t, r.get("accel", [0, 0, 0]), r.get("gyro", [0, 0, 0]), r.get("rpy", (0, 0, 0))), kind="gyro")

    def _still_state(self, st, r):
        if self._cal is None:
            return
        cp = self.cardp[self._cal["kind"]]; zero = self._cal["kind"] == "zero"
        cp["bar"].configure(value=st.get("frac", 0.0))
        if st.get("moved"):
            cp["msg"].configure(text="It moved - hold the robot IMU still; starting over", fg=HOLD_COLOR)
        elif st.get("still"):
            cp["msg"].configure(text="Hold the robot IMU still in its zero pose ..." if zero else "Keep the robot IMU still ...", fg=T.TEXT)
        else:
            cp["msg"].configure(text="Hold the robot IMU still in the pose that is to read zero" if zero else "Keep the robot IMU still", fg=HOLD_COLOR)

    def _gyro_done(self, machine):
        if self._cal is None:
            return
        self._cal = None
        _, bias, samples = machine.result(); still = S.stillness(samples)
        self._put("Gyro bias  %s rad/s  (stillness %.4f rad/s peak to peak over 5 s)" % (" ".join("%+8.5f" % v for v in bias), still))
        self.cardp["gyro"]["msg"].configure(text="Storing the bias in the IMU ...", fg=T.TEXT)
        gain = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
        def fn(imu):
            # the bias was measured in the axes the IMU reports through (its stored reference frame); the compensation register works
            # in the sensor's own axes, before that frame, on top of what it already holds: bias_new = bias_old + C^T * measured
            try:
                C = imu.read_ref_frame(); _, old = imu.read_gyro_cal()
            except Exception:
                C, old = None, [0.0, 0.0, 0.0]
            meas = S.apply(S.transpose(C), list(bias)) if (C is not None and S.is_rotation(C)) else list(bias)
            store = [float(old[i]) + meas[i] for i in range(3)]
            ok = imu.write_gyro_cal(gain, store)
            if not ok:
                self.app.ui_call(self._wizard_close)
                raise RuntimeError("the gyro bias was sent but the firmware gave no confirmation")
            def put():
                self._mark("gyro", {"bias": [round(v, 6) for v in store], "measured": [round(v, 6) for v in bias]})
                self.app.log("sensors: gyroscope calibrated, bias %s stored in the IMU (measured %s in the reported axes)" % (" ".join("%+.5f" % v for v in store), " ".join("%+.5f" % v for v in bias)))
                self._wizard_close()
            self.app.ui_call(put)
            return "gyroscope calibrated: bias %s rad/s stored in the IMU (sensor axes)" % " ".join("%+.5f" % v for v in store)
        self._busy = False; self._run(fn, "Gyroscope calibration")

    # ---- zero attitude: hold still in the pose that is to read zero; the attitude is folded into the reference frame (a tare)
    def _start_zero(self):
        if not self._can_start():
            return
        imu = self.cur
        self._wizard_open("zero")
        self._busy = "zero attitude"
        self.cardp["zero"]["msg"].configure(text="Hold the robot IMU still in the pose that is to read zero", fg=T.TEXT)
        machine = S.StillCapture(1.5)
        self._cal_loop(imu, machine, self._still_state, self._zero_done, feed=lambda m, t, r: m.feed(t, r.get("accel", [0, 0, 0]), r.get("gyro", [0, 0, 0]), r.get("rpy", (0, 0, 0))), kind="zero")

    def _zero_done(self, machine):
        if self._cal is None:
            return
        self._cal = None
        before = machine.mean_rpy()
        self._view_ref = None                                          # the zero changes what the IMU reports: the live view's reference starts over
        self.cardp["zero"]["msg"].configure(text="Storing the zero in the IMU ...", fg=T.TEXT)
        def fn(imu):
            if hasattr(imu, "tare"):                                   # a VN-100 on USB zeroes itself ($VNTAR) and reports the frame it made
                new = imu.tare()
            else:                                                      # a board-hosted IMU: the attitude composed onto the stored frame
                cur = imu.read_ref_frame(); new = S.zero_attitude(before, cur)
                if not S.is_rotation(new):
                    raise RuntimeError("the zero did not compose to a rotation (the stored frame is invalid: write the orientation first)")
                ok = imu.write_ref_frame(new); time.sleep(0.3)
                if not ok:
                    self.app.ui_call(self._wizard_close)
                    raise RuntimeError("the zero was sent but the firmware gave no confirmation")
            t0 = time.monotonic()                                      # the stream resumes before the "after" is read (a VN-100 is silent after a write)
            while time.monotonic() - t0 < 4.0 and not imu.read().get("ok"):
                time.sleep(0.1)
            time.sleep(0.3)
            after = S.mean_rpy([imu.read()["rpy"] for _ in range(10) if not time.sleep(0.03)])
            self.app.log("sensors: zero attitude: roll %+.2f pitch %+.2f yaw %+.2f before, %+.2f %+.2f %+.2f after; stored in the IMU" % (tuple(before) + tuple(after)))
            def put():
                self._show_stored_mount(new)
                self._mark("zero", {"before": [round(v, 3) for v in before], "after": [round(v, 3) for v in after]})
                self._wizard_close()
            self.app.ui_call(put)
            return "zero attitude set: roll %+.2f pitch %+.2f yaw %+.2f now read %+.2f %+.2f %+.2f\n" % (tuple(before) + tuple(after)) + \
                self._fmt_matrix(new, "New reference frame written to the IMU")
        self._busy = False; self._run(fn, "Zero attitude")
