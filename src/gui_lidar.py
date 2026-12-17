"""Lidars page: the Livox Mid-360 - its connection, its configuration, and a live view of the points it streams.

Top, the **connection**: this computer's address on the lidar's network, the lidar's address, Find, Connect, Disconnect (the connection
is shared with the Livox Mid-360 IMU page - livox.LivoxManager). Left, the **device** (serial number, firmware, state, where it sends its
data), its **configuration** (work mode, point format, scan pattern, IMU data), its **network address**, and its **extrinsics** (the
install attitude the lidar stores: roll, pitch, yaw and x, y, z of the lidar on the robot). Right, the **data view**: the point cloud of
the last frame, turned with the mouse or the view buttons, colored by distance, reflectivity or height, with the stream's rates and the
distance to what is ahead, behind, to each side and above.

Everything that talks to the lidar runs on a worker thread and reports back through app.ui_call. The picture is drawn into an image on
its own thread (never on Tk's) and only handed to the window, so a dense cloud cannot stall the display; the page opens no window and
never drains Tk's idle queue. The point stream is read only while the view is running and the page is showing."""
import math
import threading
import time
import tkinter as tk
from tkinter import ttk

from . import livox as LX
from . import sensors as S
from . import theme as T

try:
    from PIL import Image, ImageDraw, ImageTk
except ImportError:                                  # no Pillow: the page has no picture
    Image = ImageDraw = ImageTk = None

OK, WARN, BAD, MUTED = "#2b8a3e", "#c87a1a", "#c92a2a", "#6c757d"
CANVAS_BG = (20, 24, 28)
VIEWS = {"Top": (0.0, 90.0), "Behind": (0.0, 0.0), "Right": (90.0, 0.0), "Oblique": (-35.0, 35.0)}
COLOR_MODES = ("distance", "reflectivity", "height")
FRAME_MS = ("100", "200", "500", "1000", "3000")
DENSITY = {"all packets": 1, "1 in 2": 2, "1 in 4": 4, "1 in 8": 8}
NCOL = 32
CONE_COS = math.cos(math.radians(6.0))               # the half-angle of the cones the distances ahead / behind / ... are read in
DIRS = (("ahead", (1, 0, 0)), ("behind", (-1, 0, 0)), ("left", (0, 1, 0)), ("right", (0, -1, 0)))
UP_SIN = math.sin(math.radians(35.0))                # returns more than 35 degrees above the horizon give the ceiling's height (a Mid-360 sees to 52,
                                                     # not straight up, so the ceiling is read from their height above the lidar, taking it as flat)


def ramp(f, mode="distance"):
    """The color of a value 0..1: green - yellow - red for distance and height (as Livox Viewer draws depth), blue - cyan - green -
    yellow - red for reflectivity."""
    f = max(0.0, min(1.0, f))
    if mode == "reflectivity":
        stops = ((0, 0, 160), (0, 200, 255), (0, 220, 80), (255, 230, 0), (255, 40, 0))
    else:
        stops = ((60, 220, 0), (255, 230, 0), (255, 30, 0))
    x = f * (len(stops) - 1); i = min(int(x), len(stops) - 2); t = x - i
    return tuple(int(stops[i][k] + (stops[i + 1][k] - stops[i][k]) * t) for k in range(3))


PALETTES = {m: [ramp(i / (NCOL - 1.0), m) for i in range(NCOL)] for m in COLOR_MODES}


def camera(az_deg, el_deg):
    """The view's right and up vectors in the lidar's frame (x forward, y left, z up). az 0, el 90 looks down with forward up the
    picture; az 0, el 0 looks forward from behind; az 90, el 0 looks from the right with forward to the right."""
    a, e = math.radians(az_deg), math.radians(el_deg)
    return (math.sin(a), -math.cos(a), 0.0), (math.cos(a) * math.sin(e), math.sin(a) * math.sin(e), math.cos(e))


def extrinsic_matrix(roll, pitch, yaw):
    """Livox's extrinsic rotation: roll about X, then pitch about Y, then yaw about Z, each about the fixed (world) axes -
    R = Rz(yaw) Ry(pitch) Rx(roll), as Livox Viewer 2's manual defines it and livox_ros_driver2 builds it."""
    return S.rpy_to_matrix(roll, pitch, yaw)


def render(chunks, size, az, el, scale, pan=(0.0, 0.0), mode="distance", max_range=10.0, max_points=8000, extrinsic=None, point_px=1,
           pause=None):
    """Draw the points into an image. chunks: lists of (x, y, z, reflectivity) in metres. Returns (image, stats): how many points the
    frame held and were drawn, the nearest return, the median range inside a 6 degree cone ahead, behind, left and right, and the
    ceiling: the median height above the lidar of the returns more than 35 degrees above the horizon.
    No Tk here: it runs on the page's drawing thread and in the tests. `pause` is called now and then to let other threads run."""
    w, h = size
    img = Image.new("RGB", (w, h), CANVAS_BG); d = ImageDraw.Draw(img)
    r, u = camera(az, el)
    cx, cy = w / 2.0 + pan[0], h / 2.0 + pan[1]
    total = sum(len(c) for c in chunks)
    step = max(1, int(math.ceil(total / float(max(1, max_points)))))
    R = t = None
    if extrinsic is not None:
        R = extrinsic_matrix(*extrinsic[0:3]); t = [v / 1000.0 for v in extrinsic[3:6]]
    # the grid: rings every metre to 5 m, then every 5 m, in the lidar's horizontal plane; the axes one metre long
    for ring in [1, 2, 3, 4, 5] + list(range(10, int(max(10, max_range)) + 1, 5)):
        pts = []
        for k in range(73):
            a = math.radians(k * 5.0); x, y = ring * math.cos(a), ring * math.sin(a)
            pts.append((cx + scale * (x * r[0] + y * r[1]), cy - scale * (x * u[0] + y * u[1])))
        d.line(pts, fill=(52, 60, 68) if ring % 5 else (78, 88, 98), width=1)
    for vec, col in (((1, 0, 0), (255, 107, 107)), ((0, 1, 0), (81, 207, 102)), ((0, 0, 1), (77, 171, 247))):
        d.line([(cx, cy), (cx + scale * (vec[0] * r[0] + vec[1] * r[1] + vec[2] * r[2]), cy - scale * (vec[0] * u[0] + vec[1] * u[1] + vec[2] * u[2]))],
               fill=col, width=2)
    buckets = [[] for _ in range(NCOL)]
    cones = {name: [] for name, _ in DIRS}; cones["ceiling"] = []
    nearest = None; drawn = 0; i = 0
    r0, r1, r2 = r; u0, u1, u2 = u
    inv = (NCOL - 1) / float(max_range if max_range > 0 else 1.0)
    for n, chunk in enumerate(chunks):
        if pause is not None and n % 24 == 23:
            pause()
        for x, y, z, refl in chunk:
            i += 1
            if i % step:
                continue
            if R is not None:
                x, y, z = (R[0][0] * x + R[0][1] * y + R[0][2] * z + t[0], R[1][0] * x + R[1][1] * y + R[1][2] * z + t[1],
                           R[2][0] * x + R[2][1] * y + R[2][2] * z + t[2])
            rng = math.sqrt(x * x + y * y + z * z)
            if rng <= 0.0:
                continue
            if nearest is None or rng < nearest:
                nearest = rng
            for name, v in DIRS:
                if (x * v[0] + y * v[1] + z * v[2]) > CONE_COS * rng:
                    cones[name].append(rng)
            if z > UP_SIN * rng:
                cones["ceiling"].append(z)
            sx = cx + scale * (x * r0 + y * r1 + z * r2); sy = cy - scale * (x * u0 + y * u1 + z * u2)
            if 0 <= sx < w and 0 <= sy < h:
                if mode == "reflectivity":
                    idx = refl * (NCOL - 1) // 255
                elif mode == "height":
                    idx = int((z + 0.5 * max_range * 0.4) / (max_range * 0.4) * (NCOL - 1))       # -0.2 .. +0.2 of the range about the lidar's height
                else:
                    idx = int(rng * inv)
                buckets[0 if idx < 0 else NCOL - 1 if idx >= NCOL else idx].append((sx, sy))
                drawn += 1
    pal = PALETTES.get(mode, PALETTES["distance"])
    for idx, pts in enumerate(buckets):
        if pts:
            d.point(pts, fill=pal[idx])
            if point_px > 1:
                d.point([(x + 1, y) for x, y in pts], fill=pal[idx]); d.point([(x, y + 1) for x, y in pts], fill=pal[idx])
                d.point([(x + 1, y + 1) for x, y in pts], fill=pal[idx])
    stats = {"total": total, "drawn": drawn, "nearest": nearest}
    for name, vals in cones.items():
        vals.sort()
        stats[name] = vals[len(vals) // 2] if len(vals) >= 3 else None
    return img, stats


class LidarPage(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent)
        self.app = app
        self.lx = LX.manager(app)
        self._busy = False
        self._auto_tried = False
        self._view_on = False                           # Start was pressed
        self._visible = False                           # the page is showing (set on Tk's thread, read by the drawing thread)
        self._draw_thread = None
        self._stop = threading.Event()
        self._size = (640, 420)
        self._view = {"az": VIEWS["Top"][0], "el": VIEWS["Top"][1], "scale": 40.0, "pan": [0.0, 0.0]}
        self._drag = None
        self._photo = None
        self._stats = {}
        self._client_seen = None
        self._max_points = 8000
        self._build()
        self.apply_syscfg()
        self._tick()

    # ------------------------------------------------------------------ layout
    def _build(self):
        st = self.lx.settings()
        con = ttk.Frame(self); con.pack(fill="x")
        ttk.Button(con, text="Find", command=self._find).pack(side="left")
        ttk.Label(con, text="   This computer:").pack(side="left")
        self.v_host = tk.StringVar(value=st.get("host_ip", "")); self.v_lidar = tk.StringVar(value=st.get("lidar_ip", ""))
        self.cmb_host = ttk.Combobox(con, textvariable=self.v_host, width=15, postcommand=self._list_hosts); self.cmb_host.pack(side="left", padx=4)
        ttk.Label(con, text="lidar").pack(side="left")
        ttk.Entry(con, textvariable=self.v_lidar, width=15).pack(side="left", padx=(2, 6))
        self.v_claim = tk.BooleanVar(value=bool(st.get("claim", True)))
        ttk.Checkbutton(con, text="send the lidar's data to this computer", variable=self.v_claim).pack(side="left", padx=(0, 8))
        self.btn_connect = ttk.Button(con, text="Connect", style="Green.TButton", command=self._connect); self.btn_connect.pack(side="left")
        self.btn_disconnect = ttk.Button(con, text="Disconnect", command=self._disconnect); self.btn_disconnect.pack(side="left", padx=4)
        ttk.Button(con, text="Save settings", command=self._save_settings).pack(side="left", padx=(8, 0))
        self.lbl_saved = ttk.Label(con, text="", foreground=OK); self.lbl_saved.pack(side="left", padx=6)          # the note every Save button has
        self.lbl_busy = ttk.Label(con, text="", foreground=WARN); self.lbl_busy.pack(side="left", padx=(6, 0))
        srow = ttk.Frame(self); srow.pack(fill="x", pady=(4, 0))
        ttk.Label(srow, text="Showing").pack(side="left")           # which open lidar the page shows: with --sim the simulated one and one on the network
        self.v_link = tk.StringVar(value="")                        # can be open together, as the Sensors page lists a simulated VN-100 beside a real one (0.8.102)
        self.cmb_link = ttk.Combobox(srow, textvariable=self.v_link, values=[], width=36, state="readonly"); self.cmb_link.pack(side="left", padx=(4, 10))
        self.cmb_link.bind("<<ComboboxSelected>>", self._link_chosen)
        self._link_keys = []
        self.lbl_status = ttk.Label(srow, text="not connected", foreground=MUTED); self.lbl_status.pack(side="left")
        self.lbl_action = tk.Label(self, text="", anchor="w", padx=8, pady=3, bg=T.PANEL2, fg=T.TEXT, wraplength=1100, justify="left"); self.lbl_action.pack(fill="x", pady=(2, 0))

        main = ttk.Frame(self); main.pack(fill="both", expand=True, pady=(6, 0))
        left = ttk.Frame(main); left.pack(side="left", fill="y", padx=(0, 8))
        # ---- device
        dev = self._card(left, "DEVICE")
        self.lbl_dev = tk.Label(dev, text="-", bg=T.PANEL2, fg=T.TEXT, justify="left", anchor="w", font=("TkFixedFont", 9)); self.lbl_dev.pack(anchor="w")
        # ---- configuration
        cfg = self._card(left, "CONFIGURATION")
        self.v_mode = tk.StringVar(value="sampling"); self.v_pcl = tk.StringVar(value=LX.PCL_TYPES[1]); self.v_pattern = tk.StringVar(value=LX.PATTERNS[0])
        self.v_imu = tk.BooleanVar(value=True)
        for lab, var, vals in (("Work mode", self.v_mode, list(LX.WORK_MODES)), ("Point data", self.v_pcl, list(LX.PCL_TYPES.values())),
                               ("Scan pattern", self.v_pattern, list(LX.PATTERNS.values()))):
            row = tk.Frame(cfg, bg=T.PANEL2); row.pack(fill="x", pady=1)
            tk.Label(row, text=lab, bg=T.PANEL2, fg=T.TEXT, width=12, anchor="w").pack(side="left")
            ttk.Combobox(row, textvariable=var, values=vals, width=26, state="readonly").pack(side="left")
        tk.Checkbutton(cfg, text="IMU data (200 Hz) - the Livox Mid-360 IMU page needs it", variable=self.v_imu, bg=T.PANEL2, fg=T.TEXT, selectcolor=T.PANEL2,
                       activebackground=T.PANEL2, activeforeground=T.TEXT, anchor="w").pack(anchor="w")
        row = tk.Frame(cfg, bg=T.PANEL2); row.pack(fill="x", pady=(4, 0))
        ttk.Button(row, text="Read from lidar", command=lambda: self._run(self._do_read, "Read from lidar")).pack(side="left")
        ttk.Button(row, text="Write to lidar", style="Green.TButton", command=lambda: self._run(self._do_write, "Write to lidar")).pack(side="left", padx=4)
        tk.Label(cfg, text="The lidar keeps what is written over a power cycle. Idle stops the laser and the point stream; the IMU keeps sending.",
                 bg=T.PANEL2, fg=T.MUTED, wraplength=320, justify="left", font=("TkDefaultFont", 8)).pack(anchor="w", pady=(2, 0))
        # ---- extrinsics (the install attitude the lidar stores)
        ext = self._card(left, "EXTRINSICS (INSTALL ATTITUDE)")
        ext0 = self.lx.settings().get("extrinsic")                  # the configuration's, until a lidar is read (0.8.103)
        ext0 = ext0 if isinstance(ext0, (list, tuple)) and len(ext0) == 6 else [0] * 6
        self.v_ext = [tk.StringVar(value="%g" % float(v)) for v in ext0]
        for labs, vars_, unit in ((("Roll", "Pitch", "Yaw"), self.v_ext[0:3], "deg"), (("X", "Y", "Z"), self.v_ext[3:6], "mm")):
            row = tk.Frame(ext, bg=T.PANEL2); row.pack(fill="x", pady=1)
            for lab, var in zip(labs, vars_):
                tk.Label(row, text=lab, bg=T.PANEL2, fg=T.TEXT, width=5, anchor="e").pack(side="left")
                ttk.Entry(row, textvariable=var, width=7).pack(side="left", padx=(2, 4))
            tk.Label(row, text=unit, bg=T.PANEL2, fg=T.MUTED).pack(side="left")
        self.v_ext_apply = tk.BooleanVar(value=False)
        tk.Checkbutton(ext, text="Apply to the view (points drawn in the robot's frame)", variable=self.v_ext_apply, bg=T.PANEL2, fg=T.TEXT, selectcolor=T.PANEL2,
                       activebackground=T.PANEL2, activeforeground=T.TEXT, anchor="w").pack(anchor="w")
        row = tk.Frame(ext, bg=T.PANEL2); row.pack(fill="x", pady=(4, 0))
        ttk.Button(row, text="Read", command=lambda: self._run(self._do_read, "Read from lidar")).pack(side="left")
        ttk.Button(row, text="Write to lidar", style="Green.TButton", command=lambda: self._run(self._do_write_ext, "Write extrinsics")).pack(side="left", padx=4)
        row = tk.Frame(ext, bg=T.PANEL2); row.pack(fill="x", pady=(4, 0))
        ttk.Button(row, text="From robot model", command=self._ext_from_model).pack(side="left")                       # 0.8.103
        ttk.Button(row, text="Save to configuration", command=self._ext_save).pack(side="left", padx=4)
        self.lbl_ext_saved = tk.Label(ext, text="", bg=T.PANEL2, fg=T.MUTED, wraplength=320, justify="left", font=("TkDefaultFont", 8)); self.lbl_ext_saved.pack(anchor="w")
        tk.Label(ext, text="Where the lidar sits on the robot: point(robot) = Rz(yaw) Ry(pitch) Rx(roll) point(lidar) + (x, y, z). The Mid-360 only stores "
                           "these six numbers; the points it sends stay in its own frame, and the host applies them (as Livox Viewer and the ROS driver do).",
                 bg=T.PANEL2, fg=T.MUTED, wraplength=320, justify="left", font=("TkDefaultFont", 8)).pack(anchor="w", pady=(2, 0))
        # ---- the lidar's own address
        net = self._card(left, "LIDAR ADDRESS")
        self.v_ip = tk.StringVar(value=""); self.v_mask = tk.StringVar(value="255.255.255.0"); self.v_gw = tk.StringVar(value="")
        row = tk.Frame(net, bg=T.PANEL2); row.pack(fill="x")
        for lab, var, wd in (("IP", self.v_ip, 14), ("mask", self.v_mask, 14), ("gateway", self.v_gw, 14)):
            tk.Label(row, text=lab, bg=T.PANEL2, fg=T.TEXT).pack(side="left", padx=(0, 2))
            ttk.Entry(row, textvariable=var, width=wd).pack(side="left", padx=(0, 6))
        self.v_ip_sure = tk.BooleanVar(value=False)
        row = tk.Frame(net, bg=T.PANEL2); row.pack(fill="x", pady=(4, 0))
        tk.Checkbutton(row, text="I will power the lidar off and on", variable=self.v_ip_sure, command=self._ip_armed, bg=T.PANEL2, fg=T.TEXT,
                       selectcolor=T.PANEL2, activebackground=T.PANEL2, activeforeground=T.TEXT).pack(side="left")
        self.btn_ip = ttk.Button(row, text="Write address", command=lambda: self._run(self._do_write_ip, "Write address"), state="disabled"); self.btn_ip.pack(side="left", padx=6)
        tk.Label(net, text="The new address takes effect when the lidar restarts; this computer then needs an address on the same network.",
                 bg=T.PANEL2, fg=T.MUTED, wraplength=320, justify="left", font=("TkDefaultFont", 8)).pack(anchor="w", pady=(2, 0))

        # ---- right: the data view
        right = ttk.Frame(main); right.pack(side="left", fill="both", expand=True)
        bar = ttk.Frame(right); bar.pack(fill="x")
        self.btn_view = ttk.Button(bar, text="Start", style="Green.TButton", width=7, command=self._toggle_view); self.btn_view.pack(side="left")
        ttk.Label(bar, text="  View").pack(side="left")
        for name in VIEWS:
            ttk.Button(bar, text=name, width=7, command=lambda n=name: self._set_view(n)).pack(side="left", padx=1)
        self.v_color = tk.StringVar(value=st.get("color", "distance")); self.v_frame = tk.StringVar(value=str(st.get("frame_ms", 200)))
        self.v_density = tk.StringVar(value=next((k for k, v in DENSITY.items() if v == int(st.get("keep_every", 2))), "1 in 2"))
        self.v_range = tk.StringVar(value="10"); self.v_big = tk.BooleanVar(value=True)
        bar2 = ttk.Frame(right); bar2.pack(fill="x", pady=(3, 0))          # a second row, so the choices fit a narrow window
        ttk.Label(bar2, text="Color").pack(side="left")
        ttk.Combobox(bar2, textvariable=self.v_color, values=COLOR_MODES, width=11, state="readonly").pack(side="left", padx=2)
        ttk.Label(bar2, text=" range").pack(side="left")
        ttk.Combobox(bar2, textvariable=self.v_range, values=("2", "5", "10", "20", "40", "70"), width=5).pack(side="left", padx=2)
        ttk.Label(bar2, text="m   Frame").pack(side="left")
        ttk.Combobox(bar2, textvariable=self.v_frame, values=FRAME_MS, width=5, state="readonly").pack(side="left", padx=2)
        ttk.Label(bar2, text="ms   Read").pack(side="left")
        ttk.Combobox(bar2, textvariable=self.v_density, values=list(DENSITY), width=10, state="readonly").pack(side="left", padx=2)
        ttk.Checkbutton(bar2, text="large points", variable=self.v_big).pack(side="left", padx=(8, 0))
        self.pic = tk.Label(right, bg="#14181c", bd=0, anchor="center", text="" if ImageTk is not None else "The data view needs Pillow: pip install pillow",
                            fg="#adb5bd"); self.pic.pack(fill="both", expand=True, pady=(4, 0))
        self.pic.bind("<Configure>", self._resized)
        self.pic.bind("<ButtonPress-1>", lambda e: self._drag_start(e, "turn")); self.pic.bind("<B1-Motion>", self._drag_move)
        self.pic.bind("<ButtonPress-3>", lambda e: self._drag_start(e, "pan")); self.pic.bind("<B3-Motion>", self._drag_move)
        for ev in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.pic.bind(ev, self._wheel)
        self.lbl_stream = ttk.Label(right, text="", foreground=MUTED); self.lbl_stream.pack(anchor="w", pady=(2, 0))
        self.lbl_dist = ttk.Label(right, text="", font=("TkFixedFont", 10)); self.lbl_dist.pack(anchor="w")
        ttk.Label(right, text="Distances: the median range within 6 degrees of each direction; ceiling: its height above the lidar (returns above 35 degrees).  "
                              "Rings every metre to 5 m, then every 5 m.  Axes: red +X forward, green +Y left, blue +Z up (out of the dome).  "
                              "Left drag turns, right drag moves, the wheel zooms.", foreground=MUTED, wraplength=900, justify="left").pack(anchor="w")

    def _card(self, parent, title):
        card = tk.Frame(parent, bg=T.PANEL2, padx=10, pady=6, highlightthickness=1, highlightbackground=T.EDGE); card.pack(fill="x", pady=(0, 4))
        tk.Label(card, text=title, bg=T.PANEL2, fg=T.TEXT, font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
        return card

    def _action(self, ok, text):
        self.lbl_action.configure(text="%s %s   (%s)" % ("✓" if ok else "✗", text, time.strftime("%H:%M:%S")), bg="#1e6b3a" if ok else "#8b1e1e", fg="white")

    # ------------------------------------------------------------------ settings
    def _list_hosts(self):
        self.cmb_host["values"] = ["%s  (%s)" % (ip, name) for name, ip in LX.local_ipv4() if name != "lo"]

    def _host(self):
        return (self.v_host.get().split() or [""])[0]

    def _settings_now(self):
        try:
            frame_ms = int(self.v_frame.get())
        except ValueError:
            frame_ms = 200
        return {"host_ip": self._host(), "lidar_ip": self.v_lidar.get().strip(), "claim": bool(self.v_claim.get()), "keep_every": DENSITY.get(self.v_density.get(), 2),
                "frame_ms": frame_ms, "color": self.v_color.get()}

    def _save_settings(self):
        where = self.lx.save_settings(self._settings_now())
        self.lbl_saved.configure(text=("saved in %s at %s" % (where, time.strftime("%H:%M:%S"))) if where else "not saved (see the status log)")

    def apply_syscfg(self):
        """A system configuration was loaded (or the page is being built): the connection and view settings it carries go into the boxes
        - unless the lidar is connected, whose addresses then stand."""
        st = self.lx.settings()
        if not self.lx.is_open("real"):
            self.v_host.set(st.get("host_ip", "")); self.v_lidar.set(st.get("lidar_ip", ""))
        self.v_claim.set(bool(st.get("claim", True)))
        ext = st.get("extrinsic")
        if isinstance(ext, (list, tuple)) and len(ext) == 6 and not self.lx.connected and hasattr(self, "v_ext"):      # a connected lidar shows what it stores
            for var, v in zip(self.v_ext, ext):
                var.set("%g" % float(v))
        try:
            self._max_points = max(500, int(st.get("max_points", 8000) or 8000))
        except (TypeError, ValueError):
            self._max_points = 8000
        self.v_color.set(st.get("color", "distance") if st.get("color") in COLOR_MODES else "distance")
        self.v_frame.set(str(st.get("frame_ms", 200)))
        self.v_density.set(next((k for k, v in DENSITY.items() if v == int(st.get("keep_every", 2) or 2)), "1 in 2"))

    # ------------------------------------------------------------------ connection
    def _find(self):
        if self._busy:
            return
        host = self._host()                                         # with --sim too: Find and Connect are for the lidar on the network
        self._busy = "looking for a Livox lidar"; self.lbl_busy.configure(text=self._busy + " ...")

        def work():
            try:
                found = LX.discover(host, timeout=2.5)
            except Exception as e:
                found = []; self.app.log("lidar: search: %s" % e)

            def done():
                self._busy = False; self.lbl_busy.configure(text="")
                if not found:
                    self._action(False, "Find: no Livox lidar answered. Check its power and cable, and that this computer has an address on the lidar's network "
                                        "(a Mid-360 ships as 192.168.1.1xx, the last two digits of its serial number).")
                    return
                for d in found:
                    self.app.log("lidar: found %s, serial %s, at %s (%s)" % (d["type"], d["serial"] or "?", d["ip"], d["how"]))
                self.v_lidar.set(found[0]["ip"])
                if not self._host():
                    h = LX.host_for(found[0]["ip"])
                    if h:
                        self.v_host.set(h)
                self._action(True, "Find: %s" % ", ".join("%s %s at %s" % (d["type"], d["serial"] or "?", d["ip"]) for d in found))
            self.app.ui_call(done)
        threading.Thread(target=work, daemon=True).start()

    def _connect(self, simulated=False):
        """Connect opens the lidar at the address in the boxes and shows it - with --sim too, where the simulated lidar (opened by itself,
        simulated=True) stays open beside it and `Showing` goes from one to the other."""
        if self._busy:
            return
        host, lidar, claim = self._host(), self.v_lidar.get().strip(), bool(self.v_claim.get())
        self._busy = "connecting"; self.lbl_busy.configure(text="opening the simulated lidar ..." if simulated else "connecting to %s ..." % (lidar or "?"))

        def work():
            try:
                notes = self.lx.connect("" if simulated else host, "" if simulated else lidar, claim=claim, simulated=bool(simulated), activate=not simulated)

                def done():
                    self._busy = False; self.lbl_busy.configure(text="")
                    for n in notes:
                        self.app.log("lidar: " + n)
                    if not simulated and self.lx.is_open("real"):
                        c = self.lx.links["real"]["client"]
                        self.v_host.set(c.host_ip); self.v_lidar.set(c.lidar_ip)
                    self._show_info()
                    self._action(True, ("Simulated lidar: " if simulated else "Connect: ") + (notes[1] if (simulated and len(notes) > 1) else notes[0] if notes else "connected"))
                self.app.ui_call(done)
            except Exception as e:
                self.app.ui_call(self._done, None, "Connect: %s" % e, "Connect")
        threading.Thread(target=work, daemon=True).start()

    def _disconnect(self):
        """Close the lidar the page shows; another that is open (the simulated one) is then shown."""
        if not self.lx.connected:
            self._action(False, "Disconnect: no lidar connected"); return
        name = dict(self.lx.labels()).get(self.lx.active, "the lidar")
        self._stop_view()
        self._auto_tried = True                                     # Disconnect means disconnected: the simulated lidar is not opened again by itself
        self.lx.disconnect()
        self._action(True, "Disconnected %s" % name)

    def _link_chosen(self, _e=None):
        try:
            key = self._link_keys[self.cmb_link.current()]
        except Exception:
            return
        self.lx.select(key)                                         # _tick sees the client change: the old one's points stop being read, the new one's device shows

    def _show_links(self):
        """The `Showing` list follows what is open."""
        labs = self.lx.labels()
        keys = [k for k, _ in labs]
        if keys != self._link_keys:
            self._link_keys = keys
            self.cmb_link["values"] = [n for _, n in labs]
        want = dict(labs).get(self.lx.active, "")
        if self.v_link.get() != want:
            self.v_link.set(want)

    # ------------------------------------------------------------------ workers
    def _run(self, fn, what):
        """fn runs on a worker thread with the client; it returns the text of what it did or raises. The window never waits."""
        c = self.lx.client
        if c is None or not self.lx.connected:
            self._action(False, "%s: no lidar connected" % what); return
        if self._busy:
            self.app.log("lidar: busy (%s)" % self._busy); return
        self._busy = what; self.lbl_busy.configure(text=what + " ...")

        def work():
            try:
                self.app.ui_call(self._done, fn(c), None, what)
            except Exception as e:
                self.app.ui_call(self._done, None, "%s: %s" % (what, e), what)
        threading.Thread(target=work, daemon=True).start()

    def _done(self, text, err, what=""):
        self._busy = False; self.lbl_busy.configure(text="")
        if err:
            self.app.log("lidar: " + err); self._action(False, err)
        else:
            self.app.log("lidar: %s: %s" % (what, text)); self._action(True, "%s: %s" % (what, text))
        self._show_info()

    def _do_read(self, c):
        c.read_all()
        return "configuration read from the lidar"

    def _do_write(self, c):
        pcl = next((k for k, v in LX.PCL_TYPES.items() if v == self.v_pcl.get()), 1)
        pat = next((k for k, v in LX.PATTERNS.items() if v == self.v_pattern.get()), 0)
        want = {"work_tgt_mode": LX.WORK_MODES.get(self.v_mode.get(), 1), "pcl_data_type": pcl, "pattern_mode": pat, "imu_data_en": 1 if self.v_imu.get() else 0}
        cur = c.get(list(want))
        change = {k: v for k, v in want.items() if cur.get(k) != v}
        if not change:
            return "nothing to change: the lidar already holds these settings"
        done, refused = [], []
        for k, v in change.items():                                 # one at a time: a key this firmware refuses does not stop the others
            try:
                c.set({k: v}); done.append(k)
            except LX.LivoxError as e:
                if "did not answer" in str(e):
                    raise
                refused.append("%s (%s)" % (k, e))
        time.sleep(0.3); c.read_all()
        if refused:
            raise LX.LivoxError("written: %s; refused: %s" % (", ".join(done) or "nothing", "; ".join(refused)))
        return "written: " + ", ".join(done)

    def _ext_values(self):
        try:
            return tuple(float(v.get() or 0) for v in self.v_ext)
        except ValueError:
            raise LX.LivoxError("the extrinsics must be numbers (roll, pitch, yaw in degrees; x, y, z in mm)")

    def _ext_from_model(self):
        """From robot model (0.8.103): the six boxes get the lidar's extrinsics in the robot frame, worked out from the Livox IMU's
        mount in the system configuration's robot model (robot_model.imus.livox; kinematics.lidar_extrinsic)."""
        from . import kinematics as K
        ext = K.lidar_extrinsic(K.model_of(self.app))
        for var, v in zip(self.v_ext, ext):
            var.set("%g" % v)
        self.lbl_ext_saved.configure(text="from the robot model: roll %g, pitch %g, yaw %g deg; x %g, y %g, z %g mm (Write to lidar stores them in the lidar)" % tuple(ext))

    def _ext_save(self):
        """Save to configuration (0.8.103): the six boxes go into the settings file and the system configuration (lidars.livox.extrinsic),
        and the Livox IMU's mount in the robot model follows them, so the Monitor and the simulated lidar use the same mount."""
        from . import kinematics as K
        try:
            ext = [float(v) for v in self._ext_values()]
        except LX.LivoxError as e:
            self.lbl_ext_saved.configure(text="not saved: %s" % e); return
        m = K.mount_from_extrinsic(ext)
        K.set_mount(self.app, "livox", mount_rpy_deg=m["mount_rpy_deg"], mount_mm=m["mount_mm"])
        where = self.lx.save_settings({"extrinsic": ext})
        try:
            self.app._set_cfg_dirty(True)
        except Exception:
            pass
        self.lbl_ext_saved.configure(text="saved in %s at %s; the IMU's mount in the robot model is now roll %g, pitch %g, yaw %g deg from level" % (
            ((where or "the robot model"), time.strftime("%H:%M:%S")) + tuple(m["mount_rpy_deg"])))

    def _do_write_ext(self, c):
        ext = self._ext_values()
        c.set({"install_attitude": ext})
        back = c.get(["install_attitude"]).get("install_attitude")
        return "roll %g, pitch %g, yaw %g deg; x %g, y %g, z %g mm stored in the lidar (read back %s)" % (ext + (" ".join("%g" % v for v in back) if back else "?",))

    def _do_write_ip(self, c):
        ip, mask, gw = self.v_ip.get().strip(), self.v_mask.get().strip(), self.v_gw.get().strip()
        gw = gw or ".".join(ip.split(".")[:3] + ["1"])
        for v in (ip, mask, gw):
            LX._ipb(v)
        c.set({"lidar_ipcfg": (ip, mask, gw)})
        self.app.ui_call(lambda: (self.v_ip_sure.set(False), self._ip_armed()))
        return "address %s (mask %s, gateway %s) stored; power the lidar off and on, then connect to %s" % (ip, mask, gw, ip)

    def _ip_armed(self):
        self.btn_ip.state(["!disabled"] if self.v_ip_sure.get() else ["disabled"])

    # ------------------------------------------------------------------ what the lidar reports
    def _show_info(self, fields=True):
        c = self.lx.client
        if c is None or not self.lx.connected:
            self.lbl_dev.configure(text="-"); return
        i = c.info
        host = lambda k: "%s:%s" % tuple((i.get(k) or ("?", "?", 0))[:2])
        temp = i.get("core_temp")
        lines = ["model     %s" % (i.get("product_info") or "?"), "serial    %s" % (i.get("sn") or "?"),
                 "firmware  %s   hardware %s" % (i.get("version_app") or "?", i.get("version_hardware") or "?"), "MAC       %s" % (i.get("mac") or "?"),
                 "address   %s" % ((i.get("lidar_ipcfg") or ("?",))[0]), "sends to  points %s" % host("pointcloud_host_ipcfg"),
                 "          IMU    %s" % host("imu_host_ipcfg"), "          info   %s" % host("state_info_host_ipcfg"),
                 "core      %s   power-ups %s" % (("%.1f C" % (temp / 100.0)) if isinstance(temp, int) else "?", i.get("powerup_cnt", "?")),
                 "time      %s" % LX.TIME_TYPES.get(c.time_type if c.time_type is not None else i.get("time_sync_type"), "?")]
        self.lbl_dev.configure(text="\n".join(lines))
        if not fields:
            return
        self.v_mode.set(next((k for k, v in LX.WORK_MODES.items() if v == i.get("work_tgt_mode")), self.v_mode.get()))
        self.v_pcl.set(LX.PCL_TYPES.get(i.get("pcl_data_type"), self.v_pcl.get())); self.v_pattern.set(LX.PATTERNS.get(i.get("pattern_mode"), self.v_pattern.get()))
        if i.get("imu_data_en") is not None:
            self.v_imu.set(bool(i.get("imu_data_en")))
        att = i.get("install_attitude")
        if isinstance(att, tuple) and len(att) == 6:
            for var, v in zip(self.v_ext, att):
                var.set("%g" % v)
        ipc = i.get("lidar_ipcfg")
        if isinstance(ipc, tuple) and len(ipc) == 3 and not self.v_ip_sure.get():
            self.v_ip.set(ipc[0]); self.v_mask.set(ipc[1]); self.v_gw.set(ipc[2])

    def refresh(self):
        if not self._auto_tried and getattr(self.app, "simulate", False) and not self.lx.is_open("sim") and not self._busy:
            self._auto_tried = True                                 # with --sim the simulated lidar is opened the first time the page shows
            self.after(200, lambda: self._connect(simulated=True))  # (it does not take the page from a lidar on the network that is already shown)
        self._show_info()

    def _tick(self):
        try:
            self._visible = bool(self.winfo_ismapped())
            self._view_options()
            c = self.lx.client if self.lx.connected else None
            self._show_links()
            if c is not self._client_seen:                          # connected, dropped, or another lidar chosen (here or on the Livox IMU page)
                old, self._client_seen = self._client_seen, c
                if old is not None and old.opened and old.points_on:
                    old.show_points(False)                          # the lidar no longer shown: its points are not read
                self._stats = {}
                if c is None:
                    self._stop_view()
                self._show_info()
            if c is None:
                self.lbl_status.configure(text="not connected", foreground=MUTED); self.lbl_stream.configure(text="")
            else:
                want = self._view_on and self._visible
                if c.points_on != want:
                    c.keep_every = DENSITY.get(self.v_density.get(), 2)
                    c.show_points(want)
                if self._visible:
                    r = c.rates(); i = c.info; alive = c.alive()
                    self.lbl_status.configure(
                        text="%s   serial %s   firmware %s   %s   %s" % (i.get("product_info") or "Livox", i.get("sn") or "?", i.get("version_app") or "?",
                                                                       LX.WORK_STATES.get(i.get("cur_work_state"), "state ?"), "receiving" if alive else "NO DATA from the lidar"),
                        foreground=OK if alive else BAD)
                    self.lbl_stream.configure(text="IMU %.0f packets/s   %s   lost %d   bad %d%s" % (
                        r["imu"], ("points %.0f packets/s (%.0f points/s decoded)" % (r["point"], r["points"])) if c.points_on else "points not being read (press Start)",
                        c.n["lost"], c.n["bad"], ("   frame: %d points, %d drawn" % (self._stats.get("total", 0), self._stats.get("drawn", 0))) if (c.points_on and self._stats) else ""))
                    self._show_info(fields=False)
        except Exception:
            pass
        finally:
            self.after(250, self._tick)

    # ------------------------------------------------------------------ the data view
    def _resized(self, e):
        if e.width > 50 and e.height > 50:
            self._size = (int(e.width), int(e.height))

    def _set_view(self, name):
        self._view["az"], self._view["el"] = VIEWS[name]; self._view["pan"] = [0.0, 0.0]
        self._view_options()

    def _drag_start(self, e, kind):
        self._drag = (kind, e.x, e.y, self._view["az"], self._view["el"], list(self._view["pan"]))

    def _drag_move(self, e):
        if self._drag is None:
            return
        kind, x0, y0, az, el, pan = self._drag
        if kind == "turn":
            self._view["az"] = az - (e.x - x0) * 0.4
            self._view["el"] = max(-90.0, min(90.0, el + (e.y - y0) * 0.4))
        else:
            self._view["pan"] = [pan[0] + (e.x - x0), pan[1] + (e.y - y0)]
        self._view_options()

    def _wheel(self, e):
        up = getattr(e, "num", 0) == 4 or getattr(e, "delta", 0) > 0
        self._view["scale"] = max(3.0, min(600.0, self._view["scale"] * (1.2 if up else 1 / 1.2)))
        self._view_options()

    def _toggle_view(self):
        if self._view_on:
            self._stop_view()
        else:
            self._start_view()

    def _start_view(self):
        if ImageTk is None:
            self._action(False, "The data view needs Pillow"); return
        if not self.lx.connected:
            self._action(False, "Start: no lidar connected"); return
        self._view_options()
        self._view_on = True; self.btn_view.configure(text="Stop", style="Red.TButton")
        self._stop.clear()
        if self._draw_thread is None or not self._draw_thread.is_alive():
            self._draw_thread = threading.Thread(target=self._draw_loop, name="lidar-view", daemon=True); self._draw_thread.start()

    def _stop_view(self):
        self._view_on = False; self._stop.set()
        try:
            self.btn_view.configure(text="Start", style="Green.TButton")
            c = self.lx.client
            if c is not None and c.points_on:
                c.show_points(False)
        except Exception:
            pass

    def _draw_loop(self):
        """The drawing thread: about five pictures a second while the view runs and the page shows. It touches no Tk object: the
        options it reads are plain values copied by _view_options on Tk's thread, and the finished image goes back through ui_call."""
        while not self._stop.is_set():
            t0 = time.monotonic()
            opt = self._opt
            c = self.lx.client
            if c is not None and c.points_on and self._visible and opt:
                try:
                    chunks = c.points(opt["frame_s"])
                    img, stats = render(chunks, self._size, opt["az"], opt["el"], opt["scale"], opt["pan"], opt["color"], opt["range"], opt["max_points"],
                                        opt["extrinsic"], 2 if opt["big"] else 1, pause=lambda: time.sleep(0))
                    self.app.ui_call(self._show_image, img, stats)
                except Exception as e:
                    self.app.ui_call(self.app.log, "lidar: view: %s" % e)
                    time.sleep(1.0)
            self._stop.wait(max(0.05, 0.2 - (time.monotonic() - t0)))

    _opt = None

    def _view_options(self):
        """Copy what the drawing thread needs out of the Tk variables (called on Tk's thread, every tick of _opt_tick)."""
        try:
            frame_s = int(self.v_frame.get()) / 1000.0
        except ValueError:
            frame_s = 0.2
        try:
            rng = float(self.v_range.get())
        except ValueError:
            rng = 10.0
        ext = None
        if self.v_ext_apply.get():
            try:
                ext = tuple(float(v.get() or 0) for v in self.v_ext)
            except ValueError:
                ext = None
        self._opt = {"frame_s": frame_s, "az": self._view["az"], "el": self._view["el"], "scale": self._view["scale"], "pan": tuple(self._view["pan"]),
                     "color": self.v_color.get(), "range": max(0.5, rng), "max_points": self._max_points, "extrinsic": ext,
                     "big": bool(self.v_big.get())}

    def _show_image(self, img, stats):
        if not self._view_on:
            return
        if self._photo is None or (self._photo.width(), self._photo.height()) != img.size:
            self._photo = ImageTk.PhotoImage(img); self.pic.configure(image=self._photo)
        else:
            self._photo.paste(img)
        fmt = lambda v: ("%6.2f m" % v) if v is not None else "   -    "
        self.lbl_dist.configure(text="ahead %s  behind %s  left %s  right %s  ceiling %s  nearest %s" % (
            fmt(stats.get("ahead")), fmt(stats.get("behind")), fmt(stats.get("left")), fmt(stats.get("right")), fmt(stats.get("ceiling")), fmt(stats.get("nearest"))))
        self._stats = stats
