"""A2 RCM Shaker - the Axon EtherCAT master GUI, a small Tk application in the AESCANS style:
a numbered step list on the left, one panel per step on the right, a log at the bottom,
and an E-STOP that is always visible.

Steps
  1 Connect    - open the laptop's native Ethernet port (or the simulator), scan the bus,
                 list every slave and flag the Axons; spinner cursor, 20 s timeout
  2 Select     - choose one Axon, read its PDO layout and fixed-point scales
  3 Limits     - set the software limits the master enforces
  4 Enable     - CiA 402 power-on sequence, with fault display
  5 Move       - jog, step and sine moves in impedance / velocity / effort / current modes
  6 Monitor    - live telemetry, strip chart, parameter reader

Run:  python3 run_a2_rcm_shaker.py           (hardware, needs pysoem and raw-socket rights)

A2_RCM_Shaker shows only the Test and Monitor pages and the sensor pages; the others are AxonDrive's and are built only for the unit tests.
There is no simulation mode: the simulated motors, IMU and lidar live in simulation/ and are given to this code by simulation/conftest.py.
"""
import math
import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

from . import axon_defs as D
from .master import AxonMaster, PysoemBackend, Limits
from . import master as _master
from .gui_test import TestPagesMixin
from .syscfg import SystemConfig, SYSCFG_DIR, SYSCFG_TEMPLATE, MODE_GAIN_DEFAULTS

# the pages (frames) of the Configure window are numbered by config_pages.PAGE; the sidebar (gui_config.py) lists them
CONNECT_TIMEOUT_S = 20.0


SETCAP_CMD = "sudo setcap cap_net_raw,cap_net_admin+eip $(readlink -f $(which python3))"


def raw_socket_hint(err) -> str:
    """What to do when no interface could be opened at all (0.8.120): that is not a cable or a motor, it is this program not being
    allowed raw Ethernet - the capability given to Python once with setcap is lost when a system update replaces Python."""
    parts = [p for p in str(err or "").split(";") if p.strip()]
    if parts and all("could not open interface" in p for p in parts):
        return ("A2 RCM Shaker is not allowed to open the network ports (raw Ethernet). A system update that replaced Python removes the "
                "permission. Grant it again in a terminal, then restart A2 RCM Shaker:  " + SETCAP_CMD)
    return ""

from . import theme as T
from . import config_pages as CP
from .theme import ACCENT, OK, BAD, WARN, MUTED, TEXT
BG_DARK, BG_PANEL = T.BG, T.BG


class ActuatorView(tk.Canvas):
    """A drawn Axon, animated from the live telemetry: a rotary (the RB430 housing, output flange and a
    pointer on the output) or a linear stage (the PB body, rod and rod end), with the commanded target
    as a hollow marker, the found stops as red ticks and the center as a green tick."""
    def __init__(self, parent, height=190, **kw):
        super().__init__(parent, width=420, height=height, bg=T.ACTUATOR_BG, highlightthickness=1, highlightbackground=T.EDGE, **kw)

    def draw(self, kind, pos, target, center, stop_neg, stop_pos, unit_name, k, enabled, current_a, lim_neg=None, lim_pos=None, title=None):
        """lim_neg / lim_pos: the move definition's minus/plus limits, SI relative to the center (orange)."""
        self.delete("all")
        W, H = max(int(self.winfo_width()), 200), max(int(self.winfo_height()), 120)
        S = min(W / 420.0, H / 190.0)                      # everything scales with the window
        fs = lambda base: max(7, int(base * S))            # font sizes
        col_body, col_face, col_tgt = "#2b2b2b", "#c9c9c9", "#1a7f9a"
        if pos is None or pos != pos:
            self.create_text(W / 2, H / 2, text="no telemetry", fill=T.MUTED, font=("TkDefaultFont", fs(10))); return
        if kind == "rotary":
            cx, cy, R = W * 0.30, H / 2 + 6 * S, min(H / 2 - 18 * S, W * 0.22)
            # the output is drawn with its center mark at 0 deg (pointing right); angles are relative to the center
            ref = center if center is not None else 0.0
            ang = lambda a: (a - ref)
            # housing: the squared-off RB body behind the round output flange
            self.create_rectangle(cx - R * 1.15, cy - R * 0.95, cx + R * 1.3, cy + R * 0.95, fill=col_body, outline="")
            self.create_oval(cx - R, cy - R, cx + R, cy + R, fill=col_face, outline="#777", width=2)
            self.create_oval(cx - R * 0.55, cy - R * 0.55, cx + R * 0.55, cy + R * 0.55, fill="#e2e2e2", outline="#888")
            b = max(2, R * 0.045)
            for i in range(12):                                       # the bolt circle
                a = i * math.pi / 6
                self.create_oval(cx + R * 0.8 * math.cos(a) - b, cy + R * 0.8 * math.sin(a) - b, cx + R * 0.8 * math.cos(a) + b, cy + R * 0.8 * math.sin(a) + b, fill="#555", outline="")
            def ray(rad, r0, r1, colr, w=3):
                self.create_line(cx + r0 * math.cos(-rad), cy + r0 * math.sin(-rad), cx + r1 * math.cos(-rad), cy + r1 * math.sin(-rad), fill=colr, width=max(1, int(w * S)))
            if lim_neg is not None: ray(lim_neg, R * 0.9, R * 1.14, "#f28c28", 3)             # move limits (orange)
            if lim_pos is not None: ray(lim_pos, R * 0.9, R * 1.14, "#f28c28", 3)
            if stop_neg is not None: ray(ang(stop_neg), R * 0.9, R * 1.08, "#d33", 4)           # hard stops (red)
            if stop_pos is not None: ray(ang(stop_pos), R * 0.9, R * 1.08, "#d33", 4)
            ray(0.0, R * 0.9, R * 1.08, "#2a9d4b" if center is not None else "#aaa", 4)        # the center mark, at 0 deg
            if target is not None: ray(ang(target), 0, R * 0.95, col_tgt, 2)
            ray(ang(pos), 0, R * 0.6, "#111", 6)
            hub = max(3, R * 0.09)
            self.create_oval(cx - hub, cy - hub, cx + hub, cy + hub, fill="#111", outline="")
            info_x = W - 8
        else:
            # linear: body on the left, rod extending to the right; stroke scaled to the drawing
            x0, yc = W * 0.04, H / 2 + 6 * S
            body_w, body_h = W * 0.22, 46 * S
            collar = 18 * S
            self.create_rectangle(x0, yc - body_h / 2, x0 + body_w, yc + body_h / 2, fill=col_body, outline="")
            self.create_rectangle(x0 + body_w, yc - 16 * S, x0 + body_w + collar, yc + 16 * S, fill="#444", outline="")   # knurled collar
            if stop_neg is not None and stop_pos is not None:
                lo, hi = stop_neg, stop_pos
            else:
                # no stops known: range follows the motion seen so far, at least +/-10 mm around it
                self._seen_lo = min(getattr(self, "_seen_lo", pos), pos); self._seen_hi = max(getattr(self, "_seen_hi", pos), pos)
                mid = (self._seen_lo + self._seen_hi) / 2.0
                half = max((self._seen_hi - self._seen_lo) / 2.0 * 1.3, 0.010)
                lo, hi = mid - half, mid + half
            span = max(hi - lo, 1e-6)
            travel_px = W * 0.46
            sx = lambda v: x0 + body_w + collar + (v - lo) / span * travel_px
            self.create_rectangle(x0 + body_w + collar, yc - 7 * S, sx(pos), yc + 7 * S, fill="#bfbfbf", outline="#777")  # rod
            self.create_oval(sx(pos) - 14 * S, yc - 14 * S, sx(pos) + 14 * S, yc + 14 * S, fill="#d0d0d0", outline="#666", width=max(1, int(2 * S)))  # rod end
            self.create_oval(sx(pos) - 6 * S, yc - 6 * S, sx(pos) + 6 * S, yc + 6 * S, fill="#f4f4f4", outline="#666")
            tick = 30 * S
            ref = center if center is not None else pos
            for lim in (lim_neg, lim_pos):
                if lim is not None and lo <= ref + lim <= hi:
                    self.create_line(sx(ref + lim), yc - tick * 1.2, sx(ref + lim), yc + tick * 1.2, fill="#f28c28", width=max(1, int(3 * S)))
            if stop_neg is not None: self.create_line(sx(stop_neg), yc - tick, sx(stop_neg), yc + tick, fill="#d33", width=max(1, int(3 * S)))
            if stop_pos is not None: self.create_line(sx(stop_pos), yc - tick, sx(stop_pos), yc + tick, fill="#d33", width=max(1, int(3 * S)))
            if center is not None: self.create_line(sx(center), yc - tick, sx(center), yc + tick, fill="#2a9d4b", width=max(1, int(3 * S)))
            if target is not None:
                self.create_polygon(sx(target), yc - 34 * S, sx(target) - 6 * S, yc - 44 * S, sx(target) + 6 * S, yc - 44 * S, fill=col_tgt, outline="")
            info_x = W - 8
        rel = (pos - center) if center is not None else pos
        self.create_text(info_x, 16 * S, anchor="ne", text="%s %s%s" % (("%+.2f" % (rel * k)), unit_name, "" if center is not None else " (abs)"), font=("TkFixedFont", fs(12), "bold"), fill=T.ACT_TEXT)
        self.create_text(info_x, 40 * S, anchor="ne", text=("target %+.2f %s" % ((target - (center or 0.0)) * k, unit_name)) if target is not None else "", font=("TkFixedFont", fs(9)), fill=col_tgt)
        self.create_text(info_x, H - 40 * S, anchor="ne", text="%.2f A" % current_a, font=("TkFixedFont", fs(10)), fill=T.ACT_TEXT2)
        self.create_text(info_x, H - 22 * S, anchor="ne", text="ENABLED" if enabled else "off", font=("TkDefaultFont", fs(9), "bold"), fill=T.OK if enabled else T.MUTED)
        self.create_text(8, 6, anchor="nw", text=("%s  -  simulated %s actuator" % (title, kind)) if title else "simulated %s actuator   red: hard stops   orange: move limits   green: center   teal: target" % kind, font=("TkDefaultFont", fs(8)), fill=T.ACT_CAPTION)


class TimeChart(tk.Canvas):
    """Plots named signals against time from the master's 400 Hz history. One band per signal,
    auto-scaled; min/max decimation so single-cycle spikes still show."""
    PALETTE = T.PALETTE

    def __init__(self, parent, width=1000, height=420):
        super().__init__(parent, width=width, height=height, bg=T.PLOT_BG, highlightthickness=1, highlightbackground=T.EDGE)
        self.names = []
        self.autoscale = True                                # Auto zoom: each band fits its visible data; off, the band keeps the range it had (held)
        self.held = {}                                       # name -> (lo, hi) while Auto zoom is off
        self.bind("<Configure>", lambda e: None)

    def set_names(self, names):
        self.names = list(names)

    def set_autoscale(self, on):
        """Auto zoom on: every band fits its data again on each draw. Off: each band holds the range it shows now, so a transient or a
        change of window does not rescale the plot (a value outside the range is drawn at the band's edge)."""
        self.autoscale = bool(on)
        self.held = {}

    def draw(self, t_rel, series, window_s, t_end_offset_s):
        self.delete("all")
        w, h = self.winfo_width() or int(self["width"]), self.winfo_height() or int(self["height"])
        if not self.names:
            self.create_text(w / 2, h / 2, text="select signals to plot", fill=T.PLOT_TEXT); return
        band = h / len(self.names)
        if getattr(self, "stopped", False):
            self.create_text(w - 8, 8, anchor="ne", text="STOPPED - scroll to pan, Run plot to resume", fill=T.BAD, font=("TkDefaultFont", 9, "bold"))
        t_end = -t_end_offset_s
        t_start = t_end - window_s
        tx = lambda t: (t - t_start) / window_s * w
        # time grid
        for k in range(0, 11):
            t = t_start + window_s * k / 10
            xg = tx(t)
            self.create_line(xg, 0, xg, h, fill=T.PLOT_GRID)
            self.create_text(xg + 2, h - 8, anchor="w", text="%.1fs" % t, fill=T.PLOT_TEXT, font=("TkDefaultFont", 7))
        for k, n in enumerate(self.names):
            col = self.PALETTE[k % len(self.PALETTE)]
            y0 = k * band
            self.create_line(0, y0 + band, w, y0 + band, fill=T.PLOT_GRID2)
            vals = series.get(n, [])
            if isinstance(vals, tuple):                      # (t_list, v_list): a series with its own clock (mixed-motor view)
                tv, vals = vals
            else:
                tv = t_rel
            pts = [(t, v) for t, v in zip(tv, vals) if v == v]
            if len(pts) < 2:
                self.create_text(6, y0 + 8, anchor="w", text="%s  (no data)" % getattr(self, "display_names", {}).get(n, n), fill=col, font=("TkDefaultFont", 8)); continue
            lo, hi = min(v for _, v in pts), max(v for _, v in pts)
            if hi - lo < 1e-9:
                hi, lo = hi + 0.5, lo - 0.5
            held = ""
            if not self.autoscale:
                if n not in self.held:
                    self.held[n] = (lo, hi)
                lo, hi = self.held[n]; held = "  held"
            coords = []
            for t, v in pts:
                coords.extend((tx(t), y0 + band - (min(hi, max(lo, v)) - lo) / (hi - lo) * (band - 16) - 8))
            self.create_line(*coords, fill=col, width=1)
            shown = getattr(self, "display_names", {}).get(n, n)
            self.create_text(6, y0 + 8, anchor="w", text="%s  last %.4f  [%.4g .. %.4g]%s" % (shown, pts[-1][1], lo, hi, held), fill=col, font=("TkDefaultFont", 8))


class AxonGui(TestPagesMixin, tk.Tk):
    def __init__(self, simulate=False, launcher=False, board_imu=True):
        """launcher: build the application inside the launch screen's floating window (see launch_screen.py)."""
        super().__init__()
        T.apply(self)                             # dark ttk styles and Tk defaults for every widget built after this
        from . import __version__ as _v
        self.title("A2 RCM Shaker %s  -  EtherCAT master for Apptronik Axon actuators" % _v)
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        gw, gh = max(1000, min(2400, sw - 90)), max(700, min(1500, sh - 100))          # nearly the whole screen: room for the picture, the menu and the status panel
        self.geometry("%dx%d+%d+%d" % (gw, gh, min(70, max(0, sw - gw)), 28))
        self.minsize(1000, 700)
        self.simulate = simulate
        self.master_: AxonMaster = None
        self.logq = queue.Queue()
        self.uiq = queue.Queue()                 # work for the Tk thread from other threads (ui_call)
        self.step = 0
        self.closing = False
        self._connecting = False                  # True from the moment a connect starts until it ends (the top bar shows "Connecting ...")
        self.move_gen = None       # motion generator state (the active motor)
        self.gens = {}             # id(master) -> (master, gen) for the other motors when "All motors" is on
        self.buses = []                 # one entry per opened NIC: {"ifname", "master", "slaves"}
        self.motors = []                # one entry per selected motor: {"node", "bus", "pos", "master", "layout", "frame"}
        self.sim_board_imu = bool(board_imu)   # the simulated rotary's board IMU (tests use it; --sim runs with the external VN-100 alone, 0.8.81)
        self.imu_recorders = {}         # IMU key -> gui_monitor_panel.ImuRecorder: the IMUs recorded for the Monitor and the tests (0.8.79)
        self.monitor_window = None      # gui_monitor.MonitorWindow while it is open (mon_panel is its panel)
        self.analyze_window = None      # gui_analyze.AnalyzeWindow while it is open (0.8.81)
        self.active_node = 1
        self.syscfg = SystemConfig()
        from . import params as _P
        from .motion import settings_path as _settings_path
        self.journal = _P.ChangeJournal(os.path.join(os.path.dirname(_settings_path()), "changelog", "param_changes.jsonl"))
        self.journal.load(300)                  # the earlier sessions' changes, for the Changes window
        self._init_test_support()
        self.fleet = None                       # the AxonFleet link (started after the window is built; off with AXONDRIVE_NO_FLEET=1)
        self.launch = None
        self.host = self                          # where the application's widgets are built
        if launcher:
            try:
                from .launch_screen import LaunchOverlay
                self.launch = LaunchOverlay(self)     # the launch frame; the application goes in its floating window
                self.host = self.launch.body
            except ImportError as e:                  # say what really failed, not a guess
                import traceback
                traceback.print_exc()
                why = ("Pillow is not installed; run 'pip install pillow'" if "PIL" in str(e) else "%s: %s" % (type(e).__name__, e))
                print("axondrive: the launch screen could not start (%s)" % why)
                self.log("the launch screen could not start (%s)" % why)
                self.launch, self.host = None, self
        from .motion import load_settings
        self.units = load_settings().get("units", "deg")
        self.units_linear = load_settings().get("units_linear", "mm")
        self.unit_labels, self.unit_vars = [], []
        self._build()
        self.btn_mode.configure(text="Mode: %s" % self.app_mode.capitalize())
        self.btn_units.configure(text="Units: %s" % self.units)
        self._units_applied = "deg"
        self._apply_units()
        self.after(100, self._apply_mode)
        self.after(250, self._collapse_log_at_start)      # the log starts hidden so the whole Connection page is in view
        icon = self._load_logo(128)
        if icon:
            try:
                self.iconphoto(True, icon)
                self.icon_img = icon
            except tk.TclError:
                pass
        from . import __version__
        from . import master as _m
        if getattr(_m, "__version__", None) != __version__:
            self.log("warning: gui %s and master %s are different versions; copy both files" % (__version__, getattr(_m, "__version__", "<0.1.8")))
        self.after(50, self._tick)
        self._tick_seen = 0
        self.after(1000, self._watchdog)
        self._start_stall_reporter()
        from .trace import watch_main_thread
        watch_main_thread(lambda: getattr(self, "_tick_n", 0))         # AXONDRIVE_TRACE=1: a plain thread that prints where the Tk thread is stuck
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.bind("<F1>", self._on_f1)             # help at the page being worked on

    # ---------------------------------------------------------------- layout
    def _build(self):
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("Step.TLabel", font=("TkDefaultFont", 11), padding=6)
        style.configure("StepActive.TLabel", font=("TkDefaultFont", 11, "bold"), foreground="white", background=T.BTN, padding=6)
        # all buttons teal unless a page says otherwise
        style.configure("TButton", background=T.BTN, foreground="white", bordercolor=T.BTN, lightcolor=T.BTN, darkcolor=T.BTN, padding=4)
        style.map("TButton", background=[("active", T.BTN_HOVER), ("disabled", T.BTN_DISABLED)], foreground=[("disabled", T.BTN_DISABLED_FG)])
        for name, bg, act in (("Green.TButton", "#1e6b3a", "#17542d"), ("Red.TButton", T.RED_BTN, "#a61e1e"), ("Orange.TButton", T.WARN_BTN, "#c94c09")):
            style.configure(name, background=bg, foreground="white", bordercolor=bg, lightcolor=bg, darkcolor=bg, padding=4)
            dis = T.BTN_DISABLED if T.is_dark() else {"Orange.TButton": "#c9b8a8", "Red.TButton": "#c98f8f"}.get(name, "#9aa5ab")
            style.map(name, background=[("active", act), ("disabled", dis)], foreground=[("disabled", T.BTN_DISABLED_FG if T.is_dark() else "#f3f3f3")])
        style.configure("Estop.TButton", font=("TkDefaultFont", 14, "bold"), foreground="white", background=T.RED_BTN, bordercolor=T.RED_BTN, lightcolor=T.RED_BTN, darkcolor=T.RED_BTN)
        style.map("Estop.TButton", background=[("active", "#a61e1e")])
        style.configure("BigSel.TButton", font=("TkDefaultFont", 12, "bold"), padding=8, background=T.BTN, foreground="white", bordercolor=T.BTN, lightcolor=T.BTN, darkcolor=T.BTN)
        style.configure("BigGreen.TButton", font=("TkDefaultFont", 12, "bold"), padding=8, background="#1e6b3a", foreground="white", bordercolor="#1e6b3a", lightcolor="#1e6b3a", darkcolor="#1e6b3a")
        style.map("BigGreen.TButton", background=[("active", "#17542d"), ("disabled", "#9aa5ab")])
        style.configure("Big.TLabel", font=("TkDefaultFont", 13, "bold"))

        # banner first: the logo, "A2 RCM Shaker <window>" and the running figure (banner.py draws it from images/axondrive_banner*.png), scaled
        # to the window width; the title is the window it is in: Configure, Test or Monitor (set_banner_title)
        self.banner_src = None
        self.banner_img = None
        self.lbl_banner = None
        self.banner_title = "Configure" if getattr(self, "app_mode", "developer") == "developer" else "Test"
        try:
            from PIL import Image as _PImage
            from . import banner as _bn
            self._pil_image = _PImage
            self.banner_src = _bn.render(self.banner_title)
        except Exception:
            self._pil_image = None
        if self.banner_src is None:
            try:
                self.banner_img = tk.PhotoImage(file=self._asset(self._banner_file()))
                sw = self.winfo_screenwidth()
                if self.banner_img.width() > sw - 40:        # no Pillow: integer shrink so it fits the screen
                    k = -(-self.banner_img.width() // (sw - 40))
                    self.banner_img = self.banner_img.subsample(k, k)
            except Exception:
                self.banner_img = None
        self.lbl_banner = tk.Label(self.host, image=self.banner_img, bg=T.BANNER_BG, bd=0)
        self.lbl_banner.pack(fill="x", side="top")
        # the cycle / WKC and position readouts sit on the banner, bottom left, under the title (_sync_banner_info feeds them)
        self.banner_info = tk.Frame(self.lbl_banner, bg=T.BANNER_BG, bd=0, highlightthickness=0)
        self.lbl_info_cycle = tk.Label(self.banner_info, text="", bg=T.BANNER_BG, fg=T.MUTED, font=("TkDefaultFont", 9), bd=0, padx=0, pady=0)
        self.lbl_info_cycle.pack(side="left")
        self.lbl_info_pos = tk.Label(self.banner_info, text="", bg=T.BANNER_BG, fg=T.MUTED, font=("TkFixedFont", 9), bd=0, padx=0, pady=0)
        self.lbl_info_pos.pack(side="left", padx=(16, 0))
        self._place_banner_info(1.0)
        self.host.bind("<Configure>", self._on_resize)
        top = ttk.Frame(self.host, padding=6)
        top.pack(fill="x")
        from . import __version__
        ttk.Label(top, text="A2 RCM Shaker", style="Big.TLabel").pack(side="left")
        ttk.Label(top, text="v%s" % __version__, foreground=MUTED, font=("TkDefaultFont", 9)).pack(side="left", padx=(4, 0), pady=(3, 0))
        self.btn_mode = ttk.Button(top, text="Mode: Developer", width=16, command=self._toggle_mode);                                                                      # A2_RCM_Shaker: made but never shown - one mode only
        self.btn_units = ttk.Button(top, text="Units: deg", width=11, command=self._toggle_units); self.btn_units.pack(side="left", padx=2)
        self.btn_simwin = ttk.Button(top, text="Simulator view", width=14, command=self._open_sim_window)   # packed only with the simulator
        self.sim_win = None
        self.sim_views = []                      # one drawing per simulated motor (see _open_sim_window)
        self.lbl_state = ttk.Label(top, text="no bus", foreground=WARN)
        self.lbl_state.pack(side="left", padx=20)
        ttk.Button(top, text="E-STOP", style="Estop.TButton", command=self.estop, width=10).pack(side="right")
        self.lbl_estop = ttk.Label(top, text="ESTOP ?", font=("TkDefaultFont", 11, "bold"), foreground=MUTED)
        self.lbl_estop.pack(side="right", padx=12)
        cyc = ttk.Frame(top)       # not shown: these two labels hold the cycle / WKC and position texts that _tick writes; the banner shows them
        self.lbl_cycle = ttk.Label(cyc, text="")
        self.lbl_pos = ttk.Label(cyc, text="abs ---   rel ---   delta ---", font=("TkFixedFont", 9))

        # vertical split: panels on top, Status Log below. The top pane has a minimum height so the
        # step list and the Connect controls can never be squeezed away; the sash can be dragged.
        TOP_MIN = 560
        self.split = tk.PanedWindow(self.host, orient="vertical", sashwidth=8, sashrelief="raised", bd=0)
        self.split.pack(fill="both", expand=True)
        body = ttk.Frame(self.split)
        self.split.add(body, minsize=TOP_MIN, stretch="never")
        # the sidebar (QGroundControl's Vehicle Configuration list), the subtitle and motor tabs, and the pages
        from .gui_config import ConfigSidebar, PageHeader
        self.page_widgets = {}                       # page number -> the widget that redraws the page when it is shown
        self.sidebar = ConfigSidebar(body, self)
        self.sidebar.pack(side="left", fill="y", padx=(0, 4), pady=6)
        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True)
        self.header = PageHeader(right, self)
        self.header.pack(fill="x", padx=8, pady=(8, 0))
        self.panels = ttk.Frame(right, padding=8)
        self.panels.pack(fill="both", expand=True)
        self.frames = [self._p_interface(), self._p_select(), self._p_limits(), self._p_enable(), self._p_move(), self._p_test(), self._p_monitor(), self._p_parameters(), self._p_robots()] + [self._p_new(n) for n in self._NEW_PAGES]

        logf = ttk.LabelFrame(self.split, text="Status Log", padding=4)
        self.logf = logf
        self.split.add(logf, minsize=160, stretch="always")
        bar = ttk.Frame(logf); bar.pack(fill="x")
        self.log_bar = bar
        self.btn_log_collapse = ttk.Button(bar, text="Hide log", width=11, command=self._toggle_log_collapse); self.btn_log_collapse.pack(side="left", padx=(0, 2))
        self.log_tools = ttk.Frame(bar); self.log_tools.pack(side="left")        # the rest of the bar: hidden with the log (0.8.60), so a collapsed log is one slim row
        ttk.Button(self.log_tools, text="Copy all", command=self._copy_log).pack(side="left", padx=(10, 0))
        ttk.Button(self.log_tools, text="Save ...", command=self._save_log).pack(side="left", padx=4)
        self.row_logbar = self.log_tools
        ttk.Button(self.log_tools, text="Clear", command=self._clear_log).pack(side="left", padx=4)
        self.btn_log_size = ttk.Button(self.log_tools, text="\u25b2 Expand log", width=14, command=self._toggle_log_size); self.btn_log_size.pack(side="left", padx=2)
        self.log_collapsed = False
        self.log_expanded = False
        ttk.Label(bar, text="select with the mouse, Ctrl+C copies; Ctrl+A selects all", foreground=MUTED).pack(side="left", padx=10)
        self.txt_log = tk.Text(logf, height=7, font=("TkFixedFont", 9), bg=T.FIELD, wrap="none", undo=False)
        sb = ttk.Scrollbar(logf, orient="vertical", command=self.txt_log.yview)
        self.log_sb = sb
        self.txt_log.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.txt_log.pack(fill="both", expand=True)
        # read-only without 'disabled' (which breaks Ctrl+C on Linux): swallow every edit key
        self.txt_log.bind("<Key>", self._log_key)
        self.txt_log.bind("<Control-a>", lambda e: (self.txt_log.tag_add("sel", "1.0", "end-1c"), "break")[1])
        self.after(200, lambda: self.split.sash_place(0, 0, TOP_MIN))
        self.goto(0)

    @staticmethod
    def _banner_file():
        """The banner for the active theme, the standard one when the themed file is missing."""
        import os
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        return T.BANNER_FILE if os.path.exists(os.path.join(root, "images", T.BANNER_FILE)) else "a2_rcm_shaker_banner.png"

    @staticmethod
    def _asset(name):
        """Image files live in <project dir>/images (the directory holding run_a2_rcm_shaker.py)."""
        import os
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        return os.path.join(root, "images", name)

    def _load_logo(self, size):
        """AxD icon from the project's images folder; None if the file or PNG support is missing."""
        try:
            return tk.PhotoImage(file=self._asset("a2_rcm_shaker_icon_%d.png" % size))
        except Exception:
            return None

    BANNER_INFO_X = 128            # banner pixels: just right of the logo, under the title

    def _place_banner_info(self, scale):
        self.banner_info.place(x=int(self.BANNER_INFO_X * scale), rely=1.0, y=-2, anchor="sw")

    def _sync_banner_info(self):
        """Copy the cycle / WKC and position readouts onto the banner (the top row no longer shows them)."""
        def col(c):
            return T.TEXT if (not c or str(c) in ("black", "#000000")) else str(c)
        cyc = str(self.lbl_cycle.cget("text")) or "cycles ---   wkc miss ---   cycle --- us"
        pos = str(self.lbl_pos.cget("text")) or "abs ---   rel ---   delta ---"
        color = col(self.lbl_cycle.cget("foreground")) if str(self.lbl_cycle.cget("text")) else T.MUTED
        if (cyc, pos, color) != getattr(self, "_banner_txt", None):          # only touch the labels when the text changed
            self._banner_txt = (cyc, pos, color)
            self.lbl_info_cycle.configure(text=cyc, fg=color)
            self.lbl_info_pos.configure(text=pos)

    def _on_resize(self, event):
        """Scale the banner to the window width (aspect kept) when Pillow is available."""
        if event.widget is not self.host or self.banner_src is None:
            return
        w = max(200, self.host.winfo_width())
        if getattr(self, "_banner_w", 0) == w:
            return
        self._apply_banner(w)

    def set_banner_title(self, title):
        """The banner names the window it is in (Configure, Test, Monitor): the launch frame calls this when it opens one."""
        if title == self.banner_title:
            return
        self.banner_title = title
        if self._pil_image is None:
            return
        try:
            from . import banner as _bn
            self.banner_src = _bn.render(title)
        except Exception:
            return
        self._apply_banner(max(200, self.host.winfo_width()))

    def _apply_banner(self, w):
        """The compact banner (0.8.63): half the height the full-width banner had, so the page under it gets the room; the logo and the
        running figure keep their proportions, the title between them is scaled to the height."""
        self._banner_w = w
        from . import banner as _bn
        h = _bn.compact_height(w)
        self._place_banner_info(h / 105.0)                       # the readouts sit right of the logo, which scales with the height
        try:
            from PIL import ImageTk
            self.banner_img = ImageTk.PhotoImage(_bn.render_sized(self.banner_title, w, h))
            self.lbl_banner.configure(image=self.banner_img)
        except Exception:
            pass

    def goto(self, i):
        """Show a page (see config_pages.PAGE). User mode has only Test and Monitor."""
        if self.app_mode != "developer" and i not in CP.USER_PAGES:
            i = CP.USER_PAGES[0]
        i = max(0, min(len(self.frames) - 1, i))
        if i == CP.PAGE["monitor"] and self.app_mode != "developer":
            self.open_monitor_window(); return             # in the Test window the Monitor is its own window: it never touches the running test (0.8.61)
        if i != 5 and hasattr(self, "result_up") and self.result_up():
            return                                         # the result panel must be acknowledged first (0.8.62)
        for k, f in enumerate(self.frames):
            f.pack_forget()
        self.frames[i].pack(fill="both", expand=True)
        self.step = i
        # the motor tabs on this page follow the active motor: the first motor until one has been
        # chosen, the last chosen one after that; a page seen for the first time starts on the first
        if self.motors:
            idx = next((k for k, mo in enumerate(self.motors) if mo["master"] is self.master_), 0)
            seen = getattr(self, "_pages_seen", set())
            if i not in seen:
                seen.add(i); self._pages_seen = seen
                if not getattr(self, "_motor_chosen", False):
                    idx = 0
            if idx != next((k for k, mo in enumerate(self.motors) if mo["master"] is self.master_), 0):
                self.node_tabs.select(idx)
            else:
                self._sync_strips(idx)
        self.sidebar.select_page(i)
        self.header.show(i)
        w = self.page_widgets.get(i)
        if w is not None:
            w.refresh()                                   # the motors, values, files and robot may have changed since it was last shown

    def ui_call(self, fn, *args):
        """Run fn(*args) on the Tk thread, from any thread. Tkinter must only ever be touched by the thread that runs mainloop: a call
        from another thread (even after()) sometimes works and sometimes wedges Tcl's event loop for good (seen in 0.8.36: a test run
        from a cold window froze the display after its system step). The Tk thread's tick drains this queue every 50 ms."""
        self.uiq.put((fn, args))

    def _drain_ui_calls(self):
        for _ in range(100):
            try:
                fn, args = self.uiq.get_nowait()
            except queue.Empty:
                return
            try:
                fn(*args)
            except Exception as e:
                self.log("ui call failed: %s: %s" % (type(e).__name__, e))

    def log(self, msg):
        line = "%s  %s" % (time.strftime("%H:%M:%S"), msg)
        self.logq.put(line)
        try:
            self.log_lines.append(line)                                  # the log as text, for the run's status_log file (0.8.99: reading the Text widget back took 0.9 s)
            if len(self.log_lines) > 200000:
                del self.log_lines[:50000]
        except AttributeError:
            self.log_lines = [line]
        fl = getattr(self, "fleet", None)
        if fl is not None and not msg.startswith("fleet link:"):
            try:
                fl.note_log(line)
            except Exception:
                pass

    def _set_split(self, body_min, log_min, sash_y):
        """Change the pane minimums first, let Tk apply them, then place the sash. Placing the sash
        in the same event as a minsize change leaves it constrained by the old minimum."""
        body = self.split.panes()[0]
        self.split.paneconfigure(body, minsize=body_min)
        self.split.paneconfigure(self.logf, minsize=log_min)
        self.update_idletasks()
        self.split.sash_place(0, 0, int(sash_y))
        self.update_idletasks()
        self.after(30, lambda: self.split.sash_place(0, 0, int(sash_y)))   # once more after layout settles

    # ---- angular units: degrees or radians for everything the operator types or reads; positions are
    #      shown relative to the node's center (0 = center) when one has been found. Internals stay rad/abs.
    # the stored setting is "deg" or "rad" (SI vs human); a linear actuator shows the same choice as mm vs m
    def _linear(self):
        return bool(self.master_ is not None and getattr(self.master_, "motor_type", "rotary") == "linear")

    @property
    def unit_name(self):
        return self.units_linear if self._linear() else self.units

    def _toggle_units(self):
        """Rotary cycles deg <-> rad, linear cycles mm <-> in; each remembered separately."""
        from .motion import save_settings
        if self._linear():
            self.units_linear = "in" if self.units_linear == "mm" else "mm"
            save_settings({"units_linear": self.units_linear})
        else:
            self.units = "rad" if self.units == "deg" else "deg"
            save_settings({"units": self.units})
        self.btn_units.configure(text="Units: %s" % self.unit_name)
        self._apply_units()

    def _center_rad(self):
        n = int(getattr(self, "active_node", 1) or 1)
        if hasattr(self, "runner") and self.runner._cal_valid(n):
            return self.runner.nodes[n].center_rad
        return 0.0

    UNIT_K = {"deg": 180.0 / math.pi, "rad": 1.0, "mm": 1000.0, "in": 1000.0 / 25.4, "m": 1.0}

    def _k(self):                     # SI (rad | m) -> display factor
        return self.UNIT_K[self.unit_name]

    def u_pos(self, si):             # absolute SI (rad | m) -> display (from center, in units)
        return (si - self._center_rad()) * self._k()

    def u_pos_in(self, val):         # display -> absolute SI
        return val / self._k() + self._center_rad()

    def u_ang(self, si):             # rate / amplitude: no center offset
        return si * self._k()

    def u_ang_in(self, val):
        return val / self._k()

    MANUAL_VARS = (("jog", "var_jog"), ("amplitude", "var_amp"), ("period_s", "var_per"), ("ramp_speed", "var_goto_v"), ("sweep_speed", "var_sweep_v"), ("margin", "var_margin"))

    def _load_manual_fields(self):
        """The active motor's manual-control defaults (jog speed, amplitude, period, ramp and sweep speeds, margin)
        from its configuration entry, else the type defaults."""
        if not hasattr(self, "var_jog"):
            return
        from .syscfg import manual_params
        mc = self._active_cfg() if hasattr(self, "_active_cfg") else None
        mt = getattr(self.master_, "motor_type", "rotary") if self.master_ else "rotary"
        p = manual_params(mt, mc.manual if mc else None)
        self._loading_manual = True
        try:
            for key, var in self.MANUAL_VARS:
                getattr(self, var).set(p[key])
        finally:
            self._loading_manual = False

    def _manual_fields_changed(self, *_):
        """Keep the active motor's manual set in step with the fields (Save System Config persists it)."""
        if getattr(self, "_loading_manual", False) or not hasattr(self, "var_jog"):
            return
        mc = self._active_cfg() if hasattr(self, "_active_cfg") else None
        if mc is None:
            return
        vals = {}
        for key, var in self.MANUAL_VARS:
            try:
                vals[key] = float(getattr(self, var).get())
            except (ValueError, tk.TclError):
                return
        if vals != mc.manual:
            mc.manual = vals; self._set_cfg_dirty()

    def _apply_units(self):
        """Relabel every unit-bearing control and rescale its current value."""
        u = self.unit_name
        for lbl, fmt in getattr(self, "unit_labels", []):
            lbl.configure(text=fmt % {"u": u, "v": u + "/s", "a": u + "/s\u00b2"})
        prev = getattr(self, "_units_applied", "deg")
        same_family = ({prev, u} <= {"deg", "rad"}) or ({prev, u} <= {"mm", "in", "m"})
        if prev != u:
            # rescale the values already typed: factor from the previous display unit to the new one;
            # across actuator types (deg -> mm) the numbers are not convertible, so leave them
            k = (self.UNIT_K[u] / self.UNIT_K[prev]) if same_family else 1.0
            for var in getattr(self, "unit_vars", []):
                try:
                    var.set(round(float(var.get()) * k, 4))
                except (ValueError, tk.TclError):
                    pass
        self._units_applied = u
        if hasattr(self, "btn_units"):
            self.btn_units.configure(text="Units: %s" % u)
        if hasattr(self, "lim_labels"):
            self._relabel_limits()
        if hasattr(self, "mv_unit_labels"):
            self._update_move_units()
            if getattr(self, "_edit_move_id", None) in getattr(self, "moves", {}):
                self._fields_from_move(self.moves[self._edit_move_id])

    ANGULAR = (("position", "rad"), ("velocity", "radps"), ("accel", "radps2"), ("position_rad", ""), ("velocity_radps", ""))

    def disp_kind(self, name):
        """'pos' / 'vel' / 'acc' for angular telemetry fields (and their cmd: twins), else None."""
        n = name.split(":", 1)[-1]
        if "position" in n and ("rad" in n or n == "position_rad" or "__m__fxp" in n or n.endswith("__m")):
            return "pos"
        if "velocity" in n and ("radps" in n or "mps" in n):
            return "vel"
        if "accel" in n:
            return "acc"
        return None

    def disp_value(self, name, v):
        """Convert an angular field to the selected units; positions relative to the center."""
        k = self.disp_kind(name)
        if k is None or not isinstance(v, (int, float)) or v != v:
            return v
        if "motor__" in name:        # motor-side quantities are angular on both actuator types
            return math.degrees(v) if self.units == "deg" else v
        if k == "pos":
            return self.u_pos(v)
        return self.u_ang(v)

    # the same conversions for a motor other than the active one (mixed-motor Monitor view)
    def _unit_name_for(self, mm):
        return self.units_linear if mm.motor_type == "linear" else self.units

    def _center_for(self, mm):
        node = next((mo["node"] for mo in self.motors if mo["master"] is mm), None)
        if node is not None and hasattr(self, "runner") and self.runner._cal_valid(node):
            return self.runner.nodes[node].center_rad
        return 0.0

    def _disp_value_for(self, mm, name, v):
        k = self.disp_kind(name)
        if k is None or not isinstance(v, (int, float)) or v != v:
            return v
        if "motor__" in name:
            return math.degrees(v) if self.units == "deg" else v
        kf = self.UNIT_K[self._unit_name_for(mm)]
        return (v - self._center_for(mm)) * kf if k == "pos" else v * kf

    def _disp_name_for(self, mm, name):
        k = self.disp_kind(name)
        if k is None:
            return name
        u = self._unit_name_for(mm) if "motor__" not in name else self.units
        return "%s [%s%s]" % (name, u, {"pos": " from ctr" if "motor__" not in name else "", "vel": "/s", "acc": "/s\u00b2"}[k])

    def disp_name(self, name):
        k = self.disp_kind(name)
        if k is None:
            return name
        u = self.unit_name if "motor__" not in name else self.units      # motor-side fields stay angular
        return "%s [%s%s]" % (name, u, {"pos": " from ctr" if "motor__" not in name else "", "vel": "/s", "acc": "/s\u00b2"}[k])

    def _ulabel(self, parent, fmt, **kw):
        """A label whose text carries %(u)s / %(v)s / %(a)s unit placeholders, relabelled on a units change."""
        lbl = ttk.Label(parent, text=fmt % {"u": self.unit_name, "v": self.unit_name + "/s", "a": self.unit_name + "/s\u00b2"}, **kw)
        self.unit_labels.append((lbl, fmt))
        return lbl

    # ---- simulator window
    SIM_VIEW_H = 150                                     # the height of one actuator drawing when several are stacked

    def _sim_motors(self):
        """The selected motors that are simulated (their master runs on the built-in simulator): one drawing each."""
        return [mo for mo in self.motors if getattr(getattr(mo["master"], "b", None), "simulated", False)]

    def _sim_unit(self, motor_type):
        """The display unit of one drawing: the Units setting of the motor's kind (degrees or radians for a rotary, millimeters or inches for a linear)."""
        return self.units if motor_type == "rotary" else self.units_linear

    def _open_sim_window(self):
        """A separate, always-on-top window with a drawn actuator for every simulated motor selected (two linear and one rotary for the
        arm); opened when a simulated node is selected, re-openable from the header button, closed with the bus."""
        fresh = self.sim_win is None or not self.sim_win.winfo_exists()
        if fresh:
            w = tk.Toplevel(self); w.title("A2 RCM Shaker simulator"); w.resizable(True, True); w.minsize(300, 250)
            w.geometry("520x%d+%d+%d" % (self._sim_height(max(1, len(self._sim_motors()))), self.winfo_rootx() + self.winfo_width() - 560, self.winfo_rooty() + 100))
            w.attributes("-topmost", True)
            try:
                from .gui_banner import BannerHeader
                self.sim_header = BannerHeader(w, self, "Simulator"); self.sim_header.pack(fill="x", side="top")   # logo, title, running figure, E-STOP
            except Exception as e:                                       # decoration: the actuator views still open without it
                self.sim_header = None
                self.log("the simulator window's banner could not be built (%s: %s)" % (type(e).__name__, e))
            self.sim_body = ttk.Frame(w); self.sim_body.pack(fill="both", expand=True)
            ttk.Label(w, text="red: hard stops   orange: move limits   green: center   teal: target   -   follows the simulated actuators live; leave it open while using the Move or Test page",
                      foreground=MUTED).pack(anchor="w", padx=6, pady=(0, 4))
            self._build_sim_error_panel(w)
            w.protocol("WM_DELETE_WINDOW", w.withdraw)          # hide; the header button brings it back
            self.sim_win = w
            self.sim_views = []
        else:
            self.sim_win.deiconify(); self.sim_win.lift()
        self._sim_sync_views()

    def _sim_imu(self):
        """The simulated external VN-100 (the Sensors page makes it), or None."""
        try:
            from . import config_pages as CP
            return getattr(self.page_widgets[CP.PAGE["sensors"]], "sim_imu", None)
        except Exception:
            return None

    def _build_sim_error_panel(self, w):
        """IMU errors (0.8.90): what the simulated VN-100 gets wrong that the robot model does not know - a mount tilt, a mount offset,
        a gyro bias and noise. All zero by default (a perfect sensor on a perfect mount); Apply injects them and keeps them in the
        settings file for the next start; Zero clears them. The Monitor's mount check and Align mount, and the track against the
        simulator's true path, then show what each error does."""
        from . import motion as _motion
        box = ttk.LabelFrame(w, text="Simulated IMU errors (the model does not know these)"); box.pack(fill="x", padx=6, pady=(0, 6))
        e = (_motion.load_settings().get("sim_imu_errors") or {})
        self.v_sim_err = {}
        rows = (("Mount tilt roll / pitch / yaw (deg)", "tilt_rpy_deg", 3, (0.0, 0.0, 0.0)), ("Mount offset X / Y / Z (mm)", "offset_mm", 3, (0.0, 0.0, 0.0)),
                ("Gyro bias x / y / z (rad/s)", "gyro_bias", 3, (0.0, 0.0, 0.0)), ("Accelerometer noise (m/s², 1 sigma)", "noise", 1, (0.0,)))
        for i, (lab, key, n, dflt) in enumerate(rows):
            ttk.Label(box, text=lab).grid(row=i, column=0, sticky="w", padx=(6, 8), pady=1)
            vals = e.get(key, dflt)
            vals = list(vals) if isinstance(vals, (list, tuple)) else [vals]
            self.v_sim_err[key] = []
            for j in range(n):
                v = tk.StringVar(value="%g" % float(vals[j] if j < len(vals) else 0.0))
                ttk.Entry(box, textvariable=v, width=8).grid(row=i, column=1 + j, padx=2, pady=1)
                self.v_sim_err[key].append(v)
        bar = ttk.Frame(box); bar.grid(row=len(rows), column=0, columnspan=4, sticky="w", padx=6, pady=(4, 4))
        ttk.Button(bar, text="Apply", style="Green.TButton", command=self._apply_sim_errors).pack(side="left")
        ttk.Button(bar, text="Zero", command=self._zero_sim_errors).pack(side="left", padx=6)
        self.lbl_sim_err = ttk.Label(bar, text="", foreground=MUTED); self.lbl_sim_err.pack(side="left", padx=6)
        self._show_sim_errors()

    def _sim_error_values(self):
        out = {}
        for key, vars_ in self.v_sim_err.items():
            vals = []
            for v in vars_:
                try:
                    vals.append(float(v.get() or 0.0))
                except ValueError:
                    vals.append(0.0)
            out[key] = vals[0] if key == "noise" else vals
        return out

    def _apply_sim_errors(self):
        from . import motion as _motion
        e = self._sim_error_values()
        _motion.save_settings({"sim_imu_errors": e})
        imu = self._sim_imu()
        if imu is not None:
            imu.set_errors(e["tilt_rpy_deg"], e["offset_mm"], e["gyro_bias"], e["noise"])
        self.log("simulator: IMU errors %s%s" % (("tilt %s deg, offset %s mm, gyro bias %s rad/s, noise %g m/s2" % (e["tilt_rpy_deg"], e["offset_mm"], e["gyro_bias"], e["noise"])),
                                                 "" if imu is not None else " (kept for when the simulated IMU is made: open the Sensors page)"))
        self._show_sim_errors()

    def _zero_sim_errors(self):
        for vars_ in self.v_sim_err.values():
            for v in vars_:
                v.set("0")
        self._apply_sim_errors()

    def _show_sim_errors(self):
        e = self._sim_error_values()
        perfect = not any(e["tilt_rpy_deg"]) and not any(e["offset_mm"]) and not any(e["gyro_bias"]) and not e["noise"]
        try:
            self.lbl_sim_err.configure(text="perfect sensor, perfect mount" if perfect else "errors injected", foreground=OK if perfect else WARN)
        except Exception:
            pass

    def _sim_height(self, n):
        try:
            cap = max(420, self.winfo_screenheight() - 140)
        except Exception:
            cap = 900
        return min(cap, 290 + n * (self.SIM_VIEW_H + 22))

    def _sim_sync_views(self):
        """One drawing per simulated motor, in selection order, each under its motor's name; rebuilt when the selected motors change."""
        mos = self._sim_motors()
        if [v["mo"] for v in self.sim_views if v.get("mo") is not None] == mos and self.sim_views:
            return
        for v in self.sim_views:
            v["frame"].destroy()
        self.sim_views = []
        if getattr(self, "sim_empty", None) is not None:
            self.sim_empty.destroy(); self.sim_empty = None
        if not mos:
            self.sim_empty = ttk.Label(self.sim_body, text="No simulated motor is selected yet: connect and select the motors (Robots page) and they are drawn here.", foreground=MUTED, wraplength=460)
            self.sim_empty.pack(anchor="w", padx=10, pady=16)
        multi = len(mos) > 1
        for mo in mos:
            fr = ttk.Frame(self.sim_body); fr.pack(fill="both", expand=True, pady=(0, 2))
            view = ActuatorView(fr, height=self.SIM_VIEW_H if multi else 190); view.pack(fill="both", expand=True)
            self.sim_views.append({"mo": mo, "frame": fr, "view": view})
        # the IMU a simulated board carries, under the motors (0.8.54): attitude, gravity and rate from the same simulated IMU the Sensors page reads
        try:
            from . import sensors as _S
            from .gui_sensors import ImuView
            for imu in _S.find_imus(mos):
                fr = ttk.Frame(self.sim_body); fr.pack(fill="both", expand=True, pady=(0, 2))
                view = ImuView(fr, height=self.SIM_VIEW_H); view.pack(fill="both", expand=True)
                self.sim_views.append({"mo": None, "imu": imu, "frame": fr, "view": view})
        except Exception as e:
            self.log("simulator: IMU view: %s" % e)
        n_views = len(self.sim_views)
        if n_views > 1:
            try:                                              # room for every drawing: taller, the same width
                self.sim_win.geometry("%dx%d" % (max(300, int(self.sim_win.winfo_width() or 520)), self._sim_height(n_views)))
            except Exception:
                pass

    def _draw_sim_views(self):
        """Redraw every actuator from its own master's telemetry (the Move page's limits are drawn on the active motor's only)."""
        for v in getattr(self, "sim_views", []):
            if v.get("imu") is not None:
                try:
                    v["view"].draw(v["imu"].read(), title=v["imu"].host)
                except Exception:
                    pass
                continue
            mo = v["mo"]; mm = mo["master"]
            t = mm.telemetry; sw = int(t.get("status_word", 0)); enabled = bool(sw & D.SW_OPERATION_ENABLED)
            n = int(mo.get("node", 1) or 1)
            c = self.runner.nodes.get(n) if (hasattr(self, "runner") and self.runner._cal_valid(n)) else None
            sn, sp = (c.stop_neg_rad, c.stop_pos_rad) if c else (mm.b.STOP_NEG, mm.b.STOP_POS)    # the simulator knows its own stops
            unit = self._sim_unit(mm.motor_type)
            ln = lp = None
            if mm is self.master_:
                try:                                          # the Move page's definition limits, +/- from center
                    fk = self._file_k(mm.motor_type)          # display -> file unit (deg | mm)
                    conv = (lambda x: math.radians(x)) if mm.motor_type == "rotary" else (lambda x: x / 1000.0)
                    ln = -conv(float(self.mv_vars["minus_limit"].get()) * fk)
                    lp = conv(float(self.mv_vars["plus_limit"].get()) * fk)
                except Exception:
                    pass
            mc = mo.get("cfg")
            v["view"].draw(mm.motor_type, mm.position(), mm.targets.position_rad if enabled else None, c.center_rad if c else None, sn, sp,
                           unit, self.UNIT_K[unit], enabled, float(t.get("motor__effort__a__fxp", 0.0)), ln, lp,
                           title=(mc.label() if mc else "node %d" % n) if len(self.sim_views) > 1 else None)

    def _close_sim_window(self, destroy=False):
        """Drop the simulator window's drawings (a disconnect): the window stays open with its hint, so the next connect only fills it
        and never has to map a new toplevel (mapping one while a test ran froze Tk). destroy=True only when the application closes."""
        if self.sim_win is not None and self.sim_win.winfo_exists():
            for v in getattr(self, "sim_views", []):
                try:
                    v["frame"].destroy()
                except Exception:
                    pass
            self.sim_views = []
            if destroy:
                self.sim_win.destroy(); self.sim_win = None
            else:
                self._sim_sync_views()                          # no motors: the hint
        else:
            self.sim_win = None
        self.sim_views = [] if self.sim_win is None else self.sim_views

    def _collapse_log_at_start(self):
        if not self.log_collapsed:
            self._toggle_log_collapse()

    def _toggle_log_collapse(self):
        """Hide: the log text disappears and the page gets the whole height; the bar stays so the log
        can be shown again from any page. Lines keep accumulating while hidden."""
        self.log_collapsed = not self.log_collapsed
        h = self.host.winfo_height()
        if self.log_collapsed:
            self._log_sash_before = self.split.sash_coord(0)[1]
            self.txt_log.pack_forget(); self.log_sb.pack_forget(); self.log_tools.pack_forget()
            self.update_idletasks()
            bar_h = self.btn_log_collapse.winfo_reqheight() + 30      # one button plus the LabelFrame title and padding: a slim row
            self._set_split(120, bar_h, h - bar_h - 6)
            self.btn_log_collapse.configure(text="Show log")
            self.btn_log_size.state(["disabled"])
        else:
            self.log_tools.pack(side="left")
            self.log_sb.pack(side="right", fill="y"); self.txt_log.pack(fill="both", expand=True)
            if self.log_expanded:
                self._set_split(120, 160, h * 0.25)
            else:
                self._set_split(560, 160, max(560, min(getattr(self, "_log_sash_before", 560), h - 190)))
            self.txt_log.see("end")
            self.btn_log_collapse.configure(text="Hide log")
            self.btn_log_size.state(["!disabled"])

    def _toggle_log_size(self):
        """Expand: three quarters of the window to the log (the page shrinks below its usual minimum);
        Contract: back to the normal split."""
        h = self.host.winfo_height()
        self.log_expanded = not self.log_expanded
        if self.log_expanded:
            self._log_sash_normal = self.split.sash_coord(0)[1]
            self._set_split(120, 160, max(120, h * 0.25))
            self.btn_log_size.configure(text="\u25bc Contract log")
        else:
            self._set_split(560, 160, max(560, min(getattr(self, "_log_sash_normal", 560), h - 190)))
            self.btn_log_size.configure(text="\u25b2 Expand log")
        self.txt_log.see("end")

    def _log_key(self, e):
        # allow copy / select / navigation, block everything that would edit
        if e.state & 0x4 and e.keysym.lower() in ("c", "a"):
            return None
        if e.keysym in ("Up", "Down", "Left", "Right", "Prior", "Next", "Home", "End", "Shift_L", "Shift_R", "Control_L", "Control_R"):
            return None
        return "break"

    def _copy_log(self):
        self.clipboard_clear()
        self.clipboard_append(self.txt_log.get("1.0", "end-1c"))
        self.update()

    @staticmethod
    def _data_dir(sub):
        """<project dir>/<sub>, created on demand (the project dir holds run_a2_rcm_shaker.py)."""
        import os
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        d = os.path.join(root, sub)
        os.makedirs(d, exist_ok=True)
        return d

    # ---- "saved" notes: every Save button reports the file it wrote, to the right of its row ----
    def _saved_note(self, row, path, what="saved"):
        """Show 'saved <relative path> at hh:mm:ss' in green at the right end of the button row `row`
        (a ttk.Frame); the note fades after 15 s. Creating the label once per row keeps the layout stable."""
        if row is None or not row.winfo_exists():
            return
        lbl = row.__dict__.get("_saved_lbl") if hasattr(row, "__dict__") else None
        if lbl is None or not lbl.winfo_exists():
            lbl = ttk.Label(row, text="", foreground=OK, font=("TkDefaultFont", 9, "bold"))
            lbl.pack(side="left", padx=(14, 4))
            row._saved_lbl = lbl
        try:
            rel = os.path.relpath(path)
        except Exception:
            rel = str(path)
        lbl.configure(text="%s %s at %s" % (what, rel, time.strftime("%H:%M:%S")))
        token = time.monotonic(); lbl._token = token
        self.after(15000, lambda: lbl.configure(text="") if getattr(lbl, "_token", None) == token and lbl.winfo_exists() else None)

    def _save_log(self):
        """Save the status log straight to status_logs/axondrive_status_<date>_<time>.txt (no dialog;
        every save is a new, uniquely named file)."""
        path = os.path.join(self._data_dir("status_logs"), "axondrive_status_%s.txt" % time.strftime("%Y%m%d_%H%M%S"))
        try:
            with open(path, "w") as fh:
                fh.write(self.txt_log.get("1.0", "end-1c"))
            self.log("status log saved to %s" % path)
            self._saved_note(getattr(self, "row_logbar", None), path)
        except Exception as e:
            self._error("Save log", str(e))

    def _clear_log(self):
        self.txt_log.delete("1.0", "end")

    # ------------------------------------------------------------- panels
    def _panel(self, title):
        f = ttk.Frame(self.panels)
        ttk.Label(f, text=title.lstrip("0123456789 "), style="Big.TLabel").pack(anchor="w", pady=(0, 8))      # the sidebar names the pages: no numbers
        return f

    def _p_parameters(self):
        """8  Parameters: the parameter manager (see params.py and gui_params.py)."""
        f = self._panel("8  Parameters")
        from .gui_params import ParameterManagerFrame
        self.param_frame = ParameterManagerFrame(f, self)
        self.param_frame.pack(fill="both", expand=True)
        self.page_widgets[CP.PAGE["parameters"]] = self.param_frame
        return f

    def _p_robots(self):
        """9  Robots: choose the robot type and its system configuration (see robots.py and gui_robots.py)."""
        outer, f = self._scroll_panel("9  Robots")                   # the photos are tall: the page scrolls on a small window
        self.robots_frame = None
        try:
            from .gui_robots import RobotsFrame
            self.robots_frame = RobotsFrame(f, self)
            self.robots_frame.pack(fill="both", expand=True)
            self.page_widgets[CP.PAGE["robots"]] = self.robots_frame
            self._build_names_box(self.robots_frame.names_host)
            self._build_select_content(self.robots_frame.select_host)
        except ImportError:
            ttk.Label(f, text="The Robots page needs Pillow: pip install pillow", foreground=WARN).pack(anchor="w", pady=10)
            self._build_names_box(f)                                      # the profile controls are still needed without the pictures
            self._build_select_content(f)
        return outer

    # the sidebar's new pages, in page-number order (config_pages.PAGE)
    _NEW_PAGES = [name for name, num in sorted(CP.PAGE.items(), key=lambda kv: kv[1]) if num >= 9]

    def _p_new(self, name):
        """A page of the Configure sidebar made of parameters, or a summary (see gui_config.py)."""
        item = CP.BY_ID[name]
        f = self._panel(item.label)
        try:
            from .gui_config import OverviewFrame, SectionFrame, SensorsFrame
            from .gui_config import JointFrame
            from .gui_sensors import SensorsPage
            if name == "lidars":
                from .gui_lidar import LidarPage
                w = LidarPage(f, self)
            elif name == "imu_livox":
                w = SensorsPage(f, self, family="livox")
            else:
                w = OverviewFrame(f, self) if name == "overview" else SensorsPage(f, self) if name == "sensors" else JointFrame(f, self) if name == "joint" else SectionFrame(f, self, name)
            w.pack(fill="both", expand=True)
            self.page_widgets[CP.PAGE[name]] = w
        except ImportError as e:
            ttk.Label(f, text="This page could not be built (%s)" % e, foreground=WARN).pack(anchor="w", pady=10)
        return f

    def open_monitor_window(self):
        """The Monitor in its own window (gui_monitor.MonitorWindow): one at a time, raised if it is already open."""
        w = getattr(self, "monitor_window", None)
        if w is not None and w.winfo_exists():
            w.deiconify(); w.lift(); return w
        from .gui_monitor import MonitorWindow
        self.monitor_window = MonitorWindow(self)
        return self.monitor_window

    def open_monitor(self):
        """Monitor in the launch menu and the Configure sidebar: the Monitor window beside the application window (which opens on its
        usual page - Configure in developer mode, Test in user mode - if it is not up yet)."""
        if self.launch is not None and not getattr(self.launch, "window_open", False):
            self.launch.show_window("configure" if self.app_mode == "developer" else "test")
        return self.open_monitor_window()

    def open_analyze(self):
        """AxonDrive's Analyze window is not part of this build: run reports are read in AxonDrive (or as the text and CSV files beside each run)."""
        self.log("Analyze is not part of A2 RCM Shaker - open the run's folder, or use AxonDrive's Analyze")
        return None

    def open_monitor_for(self, imu=None):
        """The Sensors page's Monitor button: the Monitor window showing this IMU."""
        panel = self.open_monitor().panel
        if panel is not None and imu is not None:
            panel.show_imu(imu)
        return panel

    def monitor_panels(self):
        """Every Monitor up: the page's and the window's."""
        out = [p for p in (getattr(self, "mon_panel", None),) if p is not None]
        w = getattr(self, "monitor_window", None)
        try:
            if w is not None and w.winfo_exists() and getattr(w, "panel", None) is not None:
                out.append(w.panel)
        except Exception:
            pass
        return out

    def apply_monitor_selection(self, d, why=""):
        """A selection (the system configuration's, a test's) goes to every Monitor up; an IMU source is recorded even with no Monitor
        open (the test's IMU log and criteria need the recording)."""
        if not d or not isinstance(d, dict):
            return
        src = str(d.get("source", ""))
        if src.startswith("imu:"):
            from .gui_monitor_panel import recorder_for, imu_key
            try:
                from . import sensors as S
                page = self.page_widgets.get(CP.PAGE["sensors"])
                imus = list(getattr(page, "imus", []) or []) or S.find_imus(self.motors)
                imus += list(getattr(self.page_widgets.get(CP.PAGE["imu_livox"]), "imus", []) or [])       # the Livox Mid-360's own IMU (0.8.101)
                if getattr(self, "livox", None) is not None:                                                # a lidar a test connected, its page never opened (0.8.103)
                    imus += [i for i in self.livox.imus() if i not in imus]
                imu = next((i for i in imus if "imu:" + imu_key(i) == src), None)
                if imu is not None:
                    recorder_for(self, imu)
            except Exception as e:
                self.log("monitor: the IMU of the selection: %s" % e)
        for p in self.monitor_panels():
            try:
                p.apply_selection(d)
            except Exception as e:
                self.log("monitor: selection%s: %s" % ((" (%s)" % why) if why else "", e))

    def param_changed(self, motor=None):
        """The parameter manager changed a value: show it on the pages. The page set of the active motor is reloaded from the
        configuration (the same reload as switching to its tab), so a later save does not write the old page values back."""
        try:
            self._syscfg_status()
            for mo in self.motors:
                mc = mo.get("cfg")
                if mc is not None and self.master_ is mo["master"] and (motor is None or self.syscfg.motor(motor) is mc):
                    self._activate_motor(mo)
        except Exception as e:
            self.log("parameters: the pages could not be refreshed (%s)" % e)

    def _p_interface(self):
        outer, f = self._scroll_panel("1  Connection")                 # taller than the pane on a small window: it scrolls
        ttk.Label(f, text="Host PC (EtherCAT master) Ethernet interfaces - one EtherCAT bus per ticked NIC; each bus gets its own master and cyclic exchange.", wraplength=900).pack(anchor="w", pady=(4, 2))
        self.var_sim = tk.BooleanVar(value=self.simulate)
        srow = ttk.Frame(f); srow.pack(anchor="w", pady=2)
        ttk.Checkbutton(srow, text="Use the built-in simulator (no hardware): the list below then offers simulated motors instead of NICs", variable=self.var_sim, command=self._refresh_adapters).pack(side="left")
        self.var_sim_type = tk.StringVar(value="rotary")             # kept for the single-motor code paths
        self.if_frame = ttk.LabelFrame(f, text="Interfaces", padding=6); self.if_frame.pack(anchor="w", fill="x", pady=4)
        self.if_vars = {}                                              # ifname -> BooleanVar
        brow = ttk.Frame(f); brow.pack(anchor="w", pady=8)
        self.btn_connect = ttk.Button(brow, text="Connect", style="BigGreen.TButton", command=self._open); self.btn_connect.pack(side="left")
        self.btn_rescan = ttk.Button(brow, text="Rescan", command=lambda: self._open(auto=False), state="disabled"); self.btn_rescan.pack(side="left", padx=6)
        self.lbl_connect = ttk.Label(brow, text=""); self.lbl_connect.pack(side="left", padx=10)
        ttk.Label(f, text="Slaves found on the bus", style="Big.TLabel").pack(anchor="w", pady=(10, 4))
        cols = (("bus", "BUS (NIC)", 110), ("pos", "ECAT NODE #", 90), ("mid", "MOTOR #", 80), ("mname", "MOTOR NAME", 120), ("node", "NODE TYPE", 90), ("motor", "MOTOR TYPE", 100), ("hw", "HW VER", 80),
                ("man", "MANUFACTURER", 110), ("id", "NODE ID", 100), ("rev", "NODE REV", 100), ("name", "NAME DATA", 230))
        self.tree_slaves = ttk.Treeview(f, columns=[c[0] for c in cols], show="headings", height=8)
        for key, head, w in cols:
            left = key == "name"
            self.tree_slaves.heading(key, text=head, anchor="w" if left else "center")
            self.tree_slaves.column(key, width=w, anchor="w" if left else "center")
        self.tree_slaves.pack(fill="x")
        ttk.Label(f, text="When the buses are open the Robots page opens by itself: it identifies the robot from the motors found, loads its system "
                          "configuration and selects the motors. The motor names and the system configuration controls are on that page.",
                  foreground=MUTED, wraplength=900, justify="left").pack(anchor="w", pady=(8, 0))
        self._refresh_adapters()
        return outer

    @staticmethod
    def _native_ethernet(adapters):
        """Pick the laptop's wired port: skip loopback, Wi-Fi, bridges, docker and virtual links;
        prefer kernel names that mean wired (en*, eth*). AXONDRIVE_IF in the environment overrides."""
        import os
        forced = os.environ.get("AXONDRIVE_IF")
        if forced:
            return forced
        skip = ("lo", "wl", "docker", "veth", "br-", "virbr", "tun", "tap", "vmnet", "vbox")
        wired = [n for n, _ in adapters if not n.startswith(skip)]
        for n in wired:
            if n.startswith(("en", "eth")):
                return n
        return wired[0] if wired else None

    # in this order: the motors are numbered in bus order, and the arm configurations (systems/arm.json, arm_rcm.json) are linear, linear, rotary
    SIM_BUSES = (("sim-linear", "simulated linear actuator (3.0 interface)"), ("sim-linear17", "simulated linear actuator (1.7 interface, SDO mode)"),
                 ("sim-rotary", "simulated rotary actuator (3.0 interface)"))

    def _refresh_adapters(self):
        """Rebuild the interface checklist: real NICs, or the three simulated motors in simulator mode.
        Wired ports are ticked by default; Wi-Fi, loopback and virtual links are listed unticked."""
        for w in self.if_frame.winfo_children():
            w.destroy()
        self.if_vars = {}
        if self.var_sim.get():
            entries = [(n, d, True) for n, d in self.SIM_BUSES]
        else:
            self.adapters = PysoemBackend.adapters()
            # wired Ethernet only: kernel names en* / eth*, never loopback, Wi-Fi, bridges, docker or virtual links
            skip = ("lo", "wl", "docker", "veth", "br-", "virbr", "tun", "tap", "vmnet", "vbox")
            entries = [(n, d, True) for n, d in self.adapters if n.startswith(("en", "eth")) and not n.startswith(skip)]
            if not entries:
                ttk.Label(self.if_frame, text="(no wired Ethernet adapter found - pysoem installed?)", foreground=BAD).pack(anchor="w")
        for n, d, on in entries:
            v = tk.BooleanVar(value=on); self.if_vars[n] = v
            ttk.Checkbutton(self.if_frame, text="%-14s %s" % (n, d or ""), variable=v).pack(anchor="w")
        self.ifname = next((n for n, v in self.if_vars.items() if v.get()), None)   # first ticked: the single-bus paths still use it

    def _p_select(self):
        """2  Select: the node table and the motor tabs now live at the foot of the Robots page; this page just points there."""
        f = self._panel("2  Select the EtherCAT Device Nodes")
        ttk.Label(f, text="The EtherCAT node table (tick, name and couple the motors; Select and Read Node Information; the motor tabs) is at the foot of the Robots page.",
                  wraplength=700, justify="left").pack(anchor="w", pady=6)
        ttk.Button(f, text="Open the Robots page", command=lambda: self.goto(CP.PAGE["robots"])).pack(anchor="w")
        return f

    def _build_select_content(self, f):
        """The node table, Select and Read, Save System Config and the per-motor PDO tabs, built into the Robots page's foot."""
        ttk.Label(f, text="Select the EtherCAT Device Nodes", style="Big.TLabel").pack(anchor="w", pady=(0, 6))
        ttk.Label(f, text="Tick the motors to use, double-click a name to rename, click COUPLED to group mechanically coupled motors (A, B, ...), then press Select and Read Node Information.",
                  foreground=MUTED).pack(anchor="w")
        cols = (("on", "SELECT", 70), ("mid", "MOTOR #", 80), ("motor", "MOTOR NAME", 150), ("grp", "COUPLED (click)", 110), ("bus", "BUS (NIC)", 120), ("node", "ECAT NODE #", 100), ("dev", "ETHERCAT DEVICE", 440))
        self.tree_nodes = ttk.Treeview(f, columns=[c[0] for c in cols], show="headings", height=5, selectmode="browse")
        for key, head, w in cols:
            self.tree_nodes.heading(key, text=head, anchor="center")
            self.tree_nodes.column(key, width=w, anchor="center")
        self.tree_nodes.pack(anchor="w", pady=6)
        self.tree_nodes.bind("<Button-1>", self._toggle_select_row)
        self.tree_nodes.bind("<Double-1>", self._edit_motor_name_cell)
        self.select_rows = []
        srow = ttk.Frame(f); srow.pack(anchor="w", fill="x", pady=(2, 8))
        ttk.Button(srow, text="Select and Read Node Information", style="BigSel.TButton", command=self._select).pack(side="left")
        self.btn_save_cfg_select = ttk.Button(srow, text="Save System Config", style="Green.TButton", width=18, command=self._save_syscfg, state="disabled")
        self.row_cfg_select = srow
        self.btn_save_cfg_select.pack(side="left", padx=(16, 3))
        self.lbl_cfg_saved_select = ttk.Label(srow, text="", foreground=OK); self.lbl_cfg_saved_select.pack(side="left", padx=4)
        # progress of Select and Read, in the style of the Connection page's "connected:" text
        self.lbl_select_status = ttk.Label(srow, text="", foreground=OK); self.lbl_select_status.pack(side="left", padx=(12, 0))
        self.cmb_slave = None
        self.node_tabs = ttk.Notebook(f); self.node_tabs.pack(fill="both", expand=True, pady=4)
        self.node_tabs.bind("<<NotebookTabChanged>>", self._on_node_tab)
        self.tree_layout = None            # the active tab's layout table (kept for the single-motor code paths)

    # ---------------- system configuration: names, file, motor tab strips ----------------
    def _build_names_box(self, parent):
        """The motor names and the system configuration controls (Apply names, the System config box with Load and Browse, Save system config,
        Save as ...): the robot's profile, built at the foot of the Robots page."""
        self.names_box = ttk.LabelFrame(parent, text="Motor names (taken when the configuration is saved)", padding=6)
        self.names_box.pack(anchor="w", fill="x", pady=(4, 0))
        self.name_rows = ttk.Frame(self.names_box); self.name_rows.pack(anchor="w")
        self.name_vars = {}
        self.v_syscfg_file = tk.StringVar()                      # kept for the pages that show the file name; the drop-down itself is gone (0.8.51)
        self.cmb_syscfg = None
        self.row_cfg_connect = None
        self.lbl_syscfg = ttk.Label(self.names_box, text="no motors discovered yet", foreground=MUTED); self.lbl_syscfg.pack(anchor="w", pady=(4, 0))
        self._refresh_syscfg_files()
        self._rebuild_name_rows()
        self._syscfg_status()

    def _rebuild_name_rows(self):
        for w in self.name_rows.winfo_children():
            w.destroy()
        self.name_vars = {}
        for i, mc in enumerate(self.syscfg.motors):
            ttk.Label(self.name_rows, text="%s  (%s %s)" % (mc.id, mc.type, mc.part or "?"), width=26).grid(row=i, column=0, sticky="w", pady=1)
            v = tk.StringVar(value=mc.name or mc.id); self.name_vars[i] = v
            ttk.Entry(self.name_rows, textvariable=v, width=24).grid(row=i, column=1, padx=6)
        self._syscfg_status()

    def _syscfg_status(self):
        if not hasattr(self, "lbl_syscfg"):
            return
        if not self.syscfg.motors:
            self.lbl_syscfg.configure(text="no motors discovered yet", foreground=MUTED); return
        src = os.path.relpath(self.syscfg.path) if self.syscfg.path and os.path.exists(self.syscfg.path) else "discovery defaults (not saved)"
        try:
            from .robots import robot_name
            rob = ("   robot: %s" % robot_name(self.syscfg.robot)) if getattr(self.syscfg, "robot", "") else ""
        except Exception:
            rob = ""
        self.lbl_syscfg.configure(text="%d motor(s): %s   source: %s%s%s" % (len(self.syscfg.motors), ", ".join(self.syscfg.labels()), src, rob, "   [unsaved changes]" if self.syscfg.dirty else ""),
                                  foreground=WARN if self.syscfg.dirty else OK)

    def _apply_motor_names(self):
        for i, v in self.name_vars.items():
            mc = self.syscfg.motor(i)
            if mc is not None:
                mc.name = v.get().strip() or mc.id
        self._refresh_motor_labels()
        self._set_cfg_dirty()

    def _refresh_motor_labels(self):
        """Every place a motor is named follows the configuration: slave table, select list, tabs, enable table."""
        k = 0
        for iid in self.tree_slaves.get_children():
            vals = list(self.tree_slaves.item(iid, "values"))
            if len(vals) > 3 and vals[2]:                 # a motor row carries an id
                mc = self.syscfg.motor(k); k += 1
                if mc:
                    vals[3] = mc.label(); self.tree_slaves.item(iid, values=vals)
        for iid in self.tree_nodes.get_children():
            r = self.select_rows[int(iid)]
            if r.get("cfg"):
                vals = list(self.tree_nodes.item(iid, "values")); vals[1] = r["cfg"].id; vals[2] = r["cfg"].label(); vals[3] = self._group_cell(r["cfg"].group); self.tree_nodes.item(iid, values=vals)
        for mo in self.motors:
            mc = mo.get("cfg")
            if mc:
                self.node_tabs.tab(mo["frame"], text=mc.label())
        for strip in getattr(self, "motor_strips", []):
            for i, mo in enumerate(self.motors):
                if i < len(strip.tabs()):
                    strip.tab(i, text=(mo["cfg"].label() if mo.get("cfg") else "node %d" % mo["node"]))
        if hasattr(self, "tree_motors"):
            self._refresh_enable_table(force=True)
        if hasattr(self, "_refresh_node_choices"):
            self._refresh_node_choices()
        if self.master_ and self.motors:
            mo = next((x for x in self.motors if x["master"] is self.master_), None)
            if mo:
                mc = mo.get("cfg")
                self.lbl_state.configure(text="%s: node %d on %s in OP, cyclic running (%s)   [%d motor(s) on %d bus(es)]" % (
                    mc.label() if mc else "node %d" % mo["node"], mo["node"], mo["bus"]["ifname"], self.master_.motor_type, len(self.motors), len(self.buses)), foreground=OK)

    def _try_load_syscfg(self, path, quiet=False):
        """Load a configuration file and adopt it when it matches the discovery; otherwise keep the
        discovery ids and names and say what differs."""
        if not os.path.exists(path):
            if not quiet:
                self._error("System configuration", "%s not found" % path)
            return False
        try:
            other = SystemConfig.load(path)
        except Exception as e:
            self._error("System configuration", "%s could not be read: %s" % (path, e)); return False
        why = other.mismatch([(m.type, m.part) for m in self.syscfg.motors])
        if why:
            if not quiet:
                self._error("System configuration", "%s does not match the system discovery:\n\n%s\n\nThe motor numbers and names from the discovery are kept." % (path, why))
            self.log("system config %s rejected: %s" % (path, why))
            return False
        self.syscfg.adopt(other)
        self._group_armed = {}
        for mo in self.motors:
            self._apply_travel_override(mo)
        if self.motors:
            self._load_travel_fields(self._active_cfg())
        self.log("system config loaded from %s: %s" % (path, ", ".join(self.syscfg.labels())))
        try:
            from . import config_pages as _CP
            sp = self.page_widgets.get(_CP.PAGE["sensors"]) if hasattr(self, "page_widgets") else None
            if sp is not None:
                sp.apply_syscfg()                                   # the IMU orientation the configuration carries (0.8.75)
            for name in ("imu_livox", "lidars"):                    # and the Livox pages: the lidar's IMU orientation, the lidar's connection settings (0.8.101)
                lp = self.page_widgets.get(_CP.PAGE[name]) if hasattr(self, "page_widgets") else None
                if lp is not None:
                    lp.apply_syscfg()
        except Exception as e2:
            self.log("sensors after load: %s" % e2)
        if getattr(self.syscfg, "monitor", None):
            self.apply_monitor_selection(self.syscfg.monitor, "system configuration")   # the Monitor's source and signals (0.8.79)
        # the Move page shows the active motor's gains, home set and group strip: refresh them for the new file
        try:
            if hasattr(self, "tv"):
                self._load_mode_gains(self._current_mode_no())
            if hasattr(self, "_load_home_fields"):
                self._load_home_fields()
            self._load_manual_fields()
            if hasattr(self, "grp_box"):
                self._load_group_strip()
            if hasattr(self, "lim_vars") and self._active_cfg() is not None:
                self._load_motor_limits(self._active_cfg())
        except Exception as e2:
            self.log("refresh after load: %s" % e2)
        self._refresh_syscfg_files()
        self._group_armed = {}
        if hasattr(self, "chk_coupled"):
            self._update_coupling_indicator()
        if hasattr(self, "grp_box"):
            self._load_group_strip()
        if hasattr(self, "name_rows"):
            self._rebuild_name_rows()
        self._refresh_motor_labels()
        return True

    def _syscfg_files(self):
        os.makedirs(SYSCFG_DIR, exist_ok=True)
        return sorted(os.path.join(SYSCFG_DIR, f) for f in os.listdir(SYSCFG_DIR) if f.lower().endswith(".json"))

    def _refresh_syscfg_files(self):
        if getattr(self, "cmb_syscfg", None) is not None:
            files = [os.path.basename(p) for p in self._syscfg_files()]
            self.cmb_syscfg["values"] = files
            cur = os.path.basename(getattr(self.syscfg, "path", "") or "")
            self.v_syscfg_file.set(cur if cur in files else "")

    def _load_syscfg_selected(self):
        if not self.syscfg.motors:
            self._error("System configuration", "Connect first; the configuration is matched against the discovered motors"); return
        name = self.v_syscfg_file.get()
        if not name:
            self._load_syscfg_dialog(); return          # nothing picked yet: browse systems/
        self._try_load_syscfg(os.path.join(SYSCFG_DIR, name))

    def _save_syscfg_as(self):
        from tkinter import filedialog
        if not self.syscfg.motors:
            self._error("System configuration", "Nothing to save: no motors discovered"); return
        os.makedirs(SYSCFG_DIR, exist_ok=True)
        p = filedialog.asksaveasfilename(title="Save system configuration as", initialdir=os.path.abspath(SYSCFG_DIR), initialfile=os.path.basename(self.syscfg.path or "my_bench.json"),
                                         defaultextension=".json", filetypes=[("JSON", "*.json")])
        if not p:
            return
        if os.path.basename(p) == os.path.basename(SYSCFG_TEMPLATE) and not os.path.abspath(p).startswith(os.path.abspath(SYSCFG_DIR)):
            self._error("System configuration", "%s is the read-only template; choose another name" % SYSCFG_TEMPLATE); return
        self.syscfg.path = os.path.join(SYSCFG_DIR, os.path.basename(p))   # every configuration lives in systems/
        self._save_syscfg()

    def _load_syscfg_dialog(self):
        from tkinter import filedialog
        if not self.syscfg.motors:
            self._error("System configuration", "Connect first; the configuration is matched against the discovered motors"); return
        os.makedirs(SYSCFG_DIR, exist_ok=True)
        p = filedialog.askopenfilename(title="Load system configuration", initialdir=os.path.abspath(SYSCFG_DIR), filetypes=[("JSON", "*.json")])
        if p:
            if self._try_load_syscfg(p):
                self._refresh_syscfg_files(); self.v_syscfg_file.set(os.path.basename(p))

    def _save_syscfg(self, check_moves=True):
        """Store names, every motor's limits and its move settings. The Move page values are checked
        first; a failure lists what is wrong and nothing is written."""
        if not self.syscfg.motors:
            self._error("System configuration", "Nothing to save: no motors discovered"); return False
        if getattr(self, "name_vars", None):
            self._apply_motor_names()                        # the name boxes are taken at save time (no Apply names button since 0.8.51)
        self._stash_active_limits()
        if hasattr(self, "mv_vars") and self.motors:
            errs = self._stash_active_move(check=check_moves)
            if errs:
                self._error("System configuration not saved", "The Move page values for %s do not pass:\n\n%s\n\nCorrect them and save again." % (
                    self._active_label(), "\n".join("- " + e for e in errs)))
                return False
        if not self.syscfg.path or not os.path.abspath(self.syscfg.path).startswith(os.path.abspath(SYSCFG_DIR)):
            self._save_syscfg_as(); return False           # a new configuration gets a name first
        if getattr(self, "mon_panel", None) is not None and hasattr(self.syscfg, "monitor"):
            self.syscfg.monitor = self.mon_panel.selection()         # the Monitor's selection travels with the configuration (0.8.79)
        try:
            self.syscfg.save()
        except Exception as e:
            self._error("System configuration", "could not write %s: %s" % (self.syscfg.path, e)); return False
        self.log("system config saved to %s" % self.syscfg.path)
        for r in ("row_cfg_connect", "row_cfg_select", "row_cfg_limits", "row_cfg_move", "row_cfg_params", "row_cfg_sensors", "row_cfg_livox"):
            self._saved_note(getattr(self, r, None), self.syscfg.path)
        if self.mon_panel is not None:
            self._saved_note(self.mon_panel.row_save, self.syscfg.path)
        self._set_cfg_dirty(False); self._refresh_syscfg_files()
        msg = "saved %s at %s" % (os.path.relpath(self.syscfg.path), time.strftime("%H:%M:%S"))
        for name in ("lbl_cfg_saved_select", "lbl_cfg_saved_limits", "lbl_cfg_saved_move", "lbl_cfg_saved_params", "lbl_cfg_saved_sensors", "lbl_cfg_saved_livox"):
            lab = getattr(self, name, None)
            if lab is not None:
                lab.configure(text=msg)
        return True

    def refresh_change_badges(self):
        """Show how many parameters are unsaved on the sidebar's Parameters item (like QGroundControl's modified marker, but visible from every page)."""
        try:
            n = self.param_frame.mgr.summary()["unsaved"] if getattr(self, "param_frame", None) is not None else 0
            self.sidebar.set_badge("parameters", str(n) if n else "")
        except Exception:
            pass

    def _set_cfg_dirty(self, dirty=True):
        self.syscfg.dirty = dirty
        self._syscfg_status()
        self.refresh_change_badges()
        for name in ("btn_save_cfg_select", "btn_save_cfg_limits", "btn_save_cfg_move", "btn_save_cfg_params", "btn_save_cfg_sensors", "btn_save_cfg_livox"):
            b = getattr(self, name, None)
            if b is not None:
                b.state(["!disabled"] if dirty and self.motors else ["disabled"])
        if dirty:
            for name in ("lbl_cfg_saved_select", "lbl_cfg_saved_limits", "lbl_cfg_saved_move", "lbl_cfg_saved_params", "lbl_cfg_saved_sensors", "lbl_cfg_saved_livox"):
                lab = getattr(self, name, None)
                if lab is not None:
                    lab.configure(text="")

    def _active_cfg(self):
        for mo in self.motors:
            if mo["master"] is self.master_:
                return mo.get("cfg")
        return None

    def _active_label(self):
        mc = self._active_cfg()
        return mc.label() if mc else "node %d" % getattr(self, "active_node", 1)

    def _motor_strip(self, parent):
        """A row of tabs, one per selected motor, that switches the active motor everywhere."""
        nb = ttk.Notebook(parent, height=1)
        nb.bind("<<NotebookTabChanged>>", lambda e, s=nb: self._on_strip_tab(s))
        if not hasattr(self, "motor_strips"):
            self.motor_strips = []
        self.motor_strips.append(nb)
        return nb

    def _fill_motor_strips(self):
        try:
            self.sidebar.sync_motors()                                  # the motors under the sidebar's Motors (0.8.107)
        except Exception:
            pass
        self._syncing_tabs = True
        try:
            for strip in getattr(self, "motor_strips", []):
                for t in strip.tabs():
                    strip.forget(t)
                for mo in self.motors:
                    strip.add(ttk.Frame(strip), text=(mo["cfg"].label() if mo.get("cfg") else "node %d" % mo["node"]))
        finally:
            self._syncing_tabs = False
        if getattr(self, "mon_panel", None) is not None:
            self.mon_panel.refresh_sources()                        # the Monitor's tabs: the motors, All motors, the IMUs

    def _on_strip_tab(self, strip):
        if getattr(self, "_syncing_tabs", False) or not self.motors:
            return
        self._motor_chosen = True
        try:
            idx = strip.index(strip.select())
        except Exception:
            return
        if 0 <= idx < len(self.motors) and self.motors[idx]["master"] is not self.master_:
            self.node_tabs.select(idx)

    def _sync_strips(self, idx):
        self._syncing_tabs = True
        try:
            for strip in getattr(self, "motor_strips", []):
                if idx < len(strip.tabs()):
                    strip.select(idx)
        finally:
            self._syncing_tabs = False
        if getattr(self, "mon_panel", None) is not None:
            self.mon_panel.active_motor_changed(idx)                # the Monitor follows a motor; All motors and an IMU stay put

    # per-unit travel override: the specification stroke replaced for this motor's master
    def _apply_travel_override(self, mo):
        from dataclasses import replace
        m, mc = mo["master"], mo.get("cfg")
        base = getattr(m, "spec_base", None) or getattr(m, "spec", None)
        if base is None:
            return
        m.spec_base = base
        tv = (mc.travel if mc else {}) or {}
        k = 1000.0 if m.motor_type == "linear" else 180.0 / math.pi          # file units: mm or deg
        kw = {}
        if tv.get("working"):
            kw["travel"] = float(tv["working"]) / k
        if tv.get("absolute"):
            kw["travel_abs"] = float(tv["absolute"]) / k
        m.spec = replace(base, **kw) if kw else base
        if kw:
            self.log("%s: travel override %s" % (mc.label() if mc else "node %d" % mo["node"], ", ".join("%s %g %s" % (a, float(tv[a]), "mm" if m.motor_type == "linear" else "deg") for a in ("working", "absolute") if tv.get(a))))

    def _group_letters(self):
        """Coupled-group letters on offer: at least A-C, and up to one group per pair of motors
        (a group is two or more motors), so a bigger system gets more letters automatically."""
        n = max(3, len(self.syscfg.motors) // 2)
        return [chr(ord("A") + i) for i in range(min(n, 26))]

    @staticmethod
    def _group_cell(group):
        """What the COUPLED cell shows: a toggle-like [ A ] so it reads as something to click."""
        return "[ %s ]" % (group or "-")

    def _load_skew_fields(self):
        mc = self._active_cfg()
        self._loading_skew = True
        try:
            if mc and mc.group:
                members = [self.syscfg.motors[i].label() for i in self.syscfg.group_members(mc.group)]
                self.lbl_skew.configure(text="Coupled group %s (%s): skew limit" % (mc.group, ", ".join(members)))
                self.var_skew.set("%g" % self.syscfg.group_skew(mc.group))
                self.lbl_skew_unit.configure(text="mm" if mc.type == "linear" else "deg")
                self.ent_skew.state(["!disabled"])
            else:
                self.lbl_skew.configure(text="Not in a coupled group"); self.var_skew.set(""); self.lbl_skew_unit.configure(text="")
                self.ent_skew.state(["disabled"])
        finally:
            self._loading_skew = False

    def _skew_changed(self):
        if getattr(self, "_loading_skew", False):
            return
        mc = self._active_cfg()
        if not mc or not mc.group:
            return
        try:
            v = float(self.var_skew.get())
        except ValueError:
            return
        if v > 0 and self.syscfg.couplings.get(mc.group, {}).get("skew") != v:
            self.syscfg.couplings.setdefault(mc.group, {})["skew"] = v; self._set_cfg_dirty()
            if hasattr(self, "grp_box") and not getattr(self, "_loading_grp", False):
                self._load_group_strip()

    def _load_travel_fields(self, mc):
        if not hasattr(self, "var_travel_work"):
            return
        self._loading_travel = True
        try:
            tv = (mc.travel if mc else {}) or {}
            self.var_travel_work.set("%g" % tv["working"] if tv.get("working") else "")
            self.var_travel_abs.set("%g" % tv["absolute"] if tv.get("absolute") else "")
            self.lbl_travel_unit.configure(text="mm" if (self.master_ and self.master_.motor_type == "linear") else "deg")
        finally:
            self._loading_travel = False

    def _travel_fields_changed(self):
        if getattr(self, "_loading_travel", False):
            return
        mc = self._active_cfg()
        if mc is None:
            return
        tv = {}
        for key, var in (("working", self.var_travel_work), ("absolute", self.var_travel_abs)):
            s = var.get().strip()
            if s:
                try:
                    tv[key] = float(s)
                except ValueError:
                    return
        if tv != mc.travel:
            mc.travel = tv; self._set_cfg_dirty()
            mo = next((x for x in self.motors if x["master"] is self.master_), None)
            if mo:
                self._apply_travel_override(mo); self._relabel_limits()

    # per-motor limits: the form shows the active motor's values; switching stashes and reloads
    def _stash_active_limits(self):
        mc = self._active_cfg()
        if mc is None or not hasattr(self, "lim_vars"):
            return
        try:
            vals = self._limits_si()
        except (ValueError, tk.TclError):
            return
        if vals != mc.limits:
            mc.limits = vals; self._set_cfg_dirty()

    def _load_motor_limits(self, mc):
        """Form <- this motor's stored limits, or the specification defaults for its type."""
        if mc is None or not hasattr(self, "lim_vars"):
            return
        self._relabel_limits()                      # labels, and type defaults when the type changed
        if mc.limits:
            for key, lab_r, lab_l, d_r, d_l, conv in self.LIMIT_ROWS:
                if key in mc.limits:
                    v = mc.limits.get(key, d_l if self._linear() else d_r)
                    self.lim_vars[key].set(round(float(v) * self._k(), 4) if conv else float(v))
        else:
            try:
                mc.limits = self._limits_si()
            except (ValueError, tk.TclError):
                pass


    def _toggle_select_row(self, e):
        if self.tree_nodes.identify_region(e.x, e.y) != "cell":
            return
        iid = self.tree_nodes.identify_row(e.y)
        if not iid:
            return
        r = self.select_rows[int(iid)]
        col = self.tree_nodes.identify_column(e.x)
        if col == "#4":                                              # COUPLED: cycle - A B C -
            mc = r.get("cfg")
            if mc is None:
                return
            order = [""] + self._group_letters()
            nxt = order[(order.index(mc.group) + 1) % len(order)] if mc.group in order else ""
            why = self.syscfg.set_group(self.syscfg.motors.index(mc), nxt)
            if why:
                self._error("Coupled group", why); return
            vals = list(self.tree_nodes.item(iid, "values")); vals[3] = self._group_cell(mc.group); self.tree_nodes.item(iid, values=vals)
            self._set_cfg_dirty(); self._group_armed = {}
            if hasattr(self, "lbl_skew"):
                self._load_skew_fields()
            if hasattr(self, "grp_box"):
                self._load_group_strip()
            self._update_coupling_indicator()
            return
        if col != "#1":
            return
        r["on"] = not r["on"]
        vals = list(self.tree_nodes.item(iid, "values")); vals[0] = "\u2611" if r["on"] else "\u2610"
        self.tree_nodes.item(iid, values=vals)

    def _edit_motor_name_cell(self, e):
        """Double-click on a MOTOR NAME cell: an entry over the cell; Return applies, Escape cancels."""
        if self.tree_nodes.identify_region(e.x, e.y) != "cell" or self.tree_nodes.identify_column(e.x) != "#3":
            return
        iid = self.tree_nodes.identify_row(e.y)
        if not iid:
            return
        r = self.select_rows[int(iid)]
        mc = r.get("cfg")
        if mc is None:
            return
        x, yy, w, h = self.tree_nodes.bbox(iid, "#3")
        var = tk.StringVar(value=mc.label())
        ent = ttk.Entry(self.tree_nodes, textvariable=var); ent.place(x=x, y=yy, width=w, height=h)
        ent.focus_set(); ent.select_range(0, "end")

        def done(apply):
            if apply:
                mc.name = var.get().strip() or mc.id
                i = self.syscfg.motors.index(mc)
                if i in self.name_vars:
                    self.name_vars[i].set(mc.name)
                self._refresh_motor_labels(); self._set_cfg_dirty()
            ent.destroy()
        ent.bind("<Return>", lambda ev: done(True)); ent.bind("<Escape>", lambda ev: done(False)); ent.bind("<FocusOut>", lambda ev: done(True))

    def _on_node_tab(self, e=None):
        """The showing tab's motor becomes the active one for every single-motor page."""
        if not self.motors:
            return
        if not getattr(self, "_syncing_tabs", False) and not getattr(self, "_selecting", False):
            self._motor_chosen = True
        try:
            idx = self.node_tabs.index(self.node_tabs.select())
        except Exception:
            return
        if 0 <= idx < len(self.motors):
            self._activate_motor(self.motors[idx])

    def _activate_motor(self, mo):
        if self.master_ is not mo["master"]:
            self._stash_active_limits()
            if hasattr(self, "mv_vars"):
                self._stash_active_move(check=False)
        self.master_ = mo["master"]
        self.active_node = mo["node"]
        self.tree_layout = mo["layout"]
        try:
            self.sidebar.select_page(self.step)                        # the sidebar's motor row follows the active motor (0.8.107)
        except Exception:
            pass
        m = self.master_
        mc = mo.get("cfg")
        self.lbl_state.configure(text="%s: node %d on %s in OP, cyclic running (%s)   [%d motor(s) on %d bus(es)]" % (
            mc.label() if mc else "node %d" % mo["node"], mo["node"], mo["bus"]["ifname"], m.motor_type, len(self.motors), len(self.buses)), foreground=OK)
        self._sync_strips(self.motors.index(mo))
        if hasattr(self, "tree_motors"):                               # the Enable page's row follows the active motor
            iid = str(self.motors.index(mo))
            if iid in self.tree_motors.get_children() and self.tree_motors.selection() != (iid,):
                self._syncing_tabs = True
                try:
                    self.tree_motors.selection_set(iid); self.tree_motors.focus(iid)
                finally:
                    self._syncing_tabs = False
        if getattr(m.b, "simulated", False):
            if not self.btn_simwin.winfo_ismapped():
                self.btn_simwin.pack(side="left", padx=2, after=self.btn_units)
            # the simulator window is NOT created here. A select can run from a test's system step with the engine's threads busy, and
            # mapping a new toplevel then hung Tk for good (MapFrame's idle loop, seen with gdb). If the window is already open its drawings
            # are rebuilt; otherwise the header's Simulator button opens it, before or after a test.
            if self.sim_win is not None and self.sim_win.winfo_exists():
                self._sim_sync_views()
        else:
            self.btn_simwin.pack_forget(); self._close_sim_window()
        self._apply_units()
        if hasattr(self, "lim_vars"):
            self._load_travel_fields(mc)
            self._load_skew_fields()
            self._load_motor_limits(mc)
            if mc and mc.limits:
                err = self._limits_scale_error(mc.limits, m.motor_type)
                if err:
                    self.log("limits (%s): the saved limits were NOT applied - %s The specification defaults are in force." % (mc.label(), err))
                else:
                    try:
                        self.master_.limits = Limits(**mc.limits)
                    except Exception:
                        pass
        if hasattr(self, "grp_box"):
            self._load_group_strip()
        self._update_coupling_indicator()
        if hasattr(self, "var_hold_on_enable") and mc is not None:
            self.var_hold_on_enable.set(bool(getattr(mc, "hold_on_enable", False)))
        self._load_manual_fields()
        if hasattr(self, "tv"):
            lin = m.motor_type == "linear"
            self._load_mode_gains(getattr(self, "impedance_mode_override", None) or D.MODES["ACTUATOR_IMPEDANCE"])
            self.var_jog.set(5.0 if lin else 10.0); self.var_amp.set(5.0); self.var_goto_v.set(10.0 if lin else 15.0)
            self.var_sweep_v.set(10.0 if lin else 4.5); self.var_margin.set(3.0 if lin else 5.0)
        if hasattr(self, "mv_vars"):
            self._lock_move_type()
            self._load_motor_move_settings()
        if hasattr(self, "_refresh_moves"):
            self._refresh_moves(); self._update_home_buttons()

    def get_master(self, node=None):
        """The master that owns a node (node numbers run across the buses); None -> the active one."""
        if node is None:
            return self.master_
        for mo in self.motors:
            if mo["node"] == int(node):
                return mo["master"]
        if not self.motors and self.master_ is not None and int(node) == 1:
            return self.master_
        return None

    def _p_limits(self):
        f = self._panel("Failsafes - the software limits (enforced in the master every cycle)")
        ttk.Label(f, text="One set of limits per motor: the tab that is showing is the motor these values belong to. These are ceilings, not speeds: every move, jog and Find Home runs at its own speed and is clamped here. Apply sends them to that motor's master and keeps them for the system configuration.", wraplength=900).pack(anchor="w")
        self.lim_strip = self._motor_strip(f); self.lim_strip.pack(anchor="w", fill="x", pady=(6, 4))
        self.lim_vars = {}
        self.lim_labels = {}
        grid = ttk.Frame(f); grid.pack(anchor="w")
        # (key, rotary label, linear label, rotary default (SI), linear default (SI), display-converted?)
        self.LIMIT_ROWS = [("max_velocity_radps", "Max |velocity| (%(v)s)", "Max |velocity| (%(v)s)", math.radians(60.0), 0.060, True),
                           ("max_effort_nm", "Max |effort| feed-forward (N m)", "Max |effort| feed-forward (N)", 5.0, 100.0, False),
                           ("max_kp", "Max Kp (N m/rad)", "Max Kp (N/m)", 200.0, 50000.0, False),
                           ("max_kd", "Max Kd (N m s/rad)", "Max Kd (N s/m)", 5.0, 1000.0, False),
                           ("position_window_rad", "Position window from enable point (%(u)s)", "Position window from enable point (%(u)s)", 6.5, 0.20, True),
                           ("max_motor_current_a", "Max |motor current| (A)", "Max |motor current| (A)", 3.0, 3.0, False),
                           ("max_spring_nm", "Max spring torque Kp x error (N m)", "Max spring force Kp x error (N)", 8.0, 200.0, False),
                           ("min_bus_voltage_v", "Min bus voltage (V)", "Min bus voltage (V)", 0.0, 0.0, False)]
        ttk.Label(grid, text="Limit", font=("TkDefaultFont", 9, "bold")).grid(row=0, column=0, sticky="w")
        ttk.Label(grid, text="Value", font=("TkDefaultFont", 9, "bold")).grid(row=0, column=1)
        ttk.Label(grid, text="Actuator specification (the ceiling)", font=("TkDefaultFont", 9, "bold")).grid(row=0, column=2, sticky="w", padx=(16, 0))
        self.lim_spec_labels = {}
        for r, (key, lab_r, lab_l, d_r, d_l, conv) in enumerate(self.LIMIT_ROWS, start=1):
            lbl = ttk.Label(grid, text=lab_r % {"u": "deg", "v": "deg/s"}); lbl.grid(row=r, column=0, sticky="w", pady=3)
            self.lim_labels[key] = lbl
            v = tk.DoubleVar(value=(d_r * (180.0 / math.pi) if conv else d_r)); self.lim_vars[key] = v
            ttk.Entry(grid, textvariable=v, width=10).grid(row=r, column=1, padx=8)
            sl = ttk.Label(grid, text="-", foreground=MUTED); sl.grid(row=r, column=2, sticky="w", padx=(16, 0))
            self.lim_spec_labels[key] = sl
        self.lim_type_applied = "rotary"
        trow = ttk.Frame(f); trow.pack(anchor="w", pady=(10, 0))
        self.lbl_travel_ovr = ttk.Label(trow, text="Travel override for this unit (blank = specification):"); self.lbl_travel_ovr.pack(side="left")
        self.var_travel_work = tk.StringVar(); self.var_travel_abs = tk.StringVar()
        ttk.Label(trow, text="working").pack(side="left", padx=(10, 2)); ttk.Entry(trow, textvariable=self.var_travel_work, width=8).pack(side="left")
        ttk.Label(trow, text="absolute").pack(side="left", padx=(10, 2)); ttk.Entry(trow, textvariable=self.var_travel_abs, width=8).pack(side="left")
        self.lbl_travel_unit = ttk.Label(trow, text="deg", foreground=MUTED); self.lbl_travel_unit.pack(side="left", padx=4)
        ttk.Label(trow, text="- used by Find Home's travel guard and the Limits ceiling when a unit's real stroke differs from the part the firmware reports", foreground=MUTED, wraplength=700).pack(side="left", padx=8)
        self._loading_travel = False
        for v in (self.var_travel_work, self.var_travel_abs):
            v.trace_add("write", lambda *a: self._travel_fields_changed())
        srow = ttk.Frame(f); srow.pack(anchor="w", pady=(6, 0))
        self.lbl_skew = ttk.Label(srow, text="Not in a coupled group"); self.lbl_skew.pack(side="left")
        self.var_skew = tk.StringVar(); self.ent_skew = ttk.Entry(srow, textvariable=self.var_skew, width=8); self.ent_skew.pack(side="left", padx=6)
        self.lbl_skew_unit = ttk.Label(srow, text="", foreground=MUTED); self.lbl_skew_unit.pack(side="left")
        ttk.Label(srow, text="- the most two coupled motors may drift apart from their starting difference; beyond it every member is disabled", foreground=MUTED, wraplength=700).pack(side="left", padx=8)
        self._loading_skew = False
        self.var_skew.trace_add("write", lambda *a: self._skew_changed())
        brow = ttk.Frame(f); brow.pack(anchor="w", pady=8)
        ttk.Button(brow, text="Apply limits", command=self._apply_limits).pack(side="left")
        self.btn_save_cfg_limits = ttk.Button(brow, text="Save System Config", style="Green.TButton", width=18, command=self._save_syscfg, state="disabled")
        self.row_cfg_limits = brow
        self.btn_save_cfg_limits.pack(side="left", padx=12)
        self._load_skew_fields()
        self.lbl_cfg_saved_limits = ttk.Label(brow, text="", foreground=OK); self.lbl_cfg_saved_limits.pack(side="left", padx=4)
        ttk.Label(f, text="The limits are applied by A2 RCM Shaker at the EtherCAT interface.\nThe firmware has its own limits. These are intended to keep the A2 RCM Shaker testing safe.", wraplength=700, justify="left").pack(anchor="w")
        from .master import DEADMAN_S, WKC_MISS_LIMIT, ENABLE_STEP_TIMEOUT_S
        ff = ttk.LabelFrame(f, text="Failsafe timing (fixed in the code; also listed under Parameters, group Safety)", padding=8)
        ff.pack(anchor="w", fill="x", pady=(10, 0))
        ttk.Label(ff, text="Deadman: the motor is brought to a quick stop if the application does not refresh it within %.1f s.\n"
                           "Link lost: after %d bad cycles in a row (%.0f ms at 400 Hz) the master stops the motor and reports the link lost.\n"
                           "Enable: each step of the enable sequence must be confirmed within %.1f s."
                           % (DEADMAN_S, WKC_MISS_LIMIT, WKC_MISS_LIMIT * 2.5, ENABLE_STEP_TIMEOUT_S), justify="left", wraplength=900).pack(anchor="w")
        return f

    def _p_enable(self):
        f = self._panel("4  Enable the drives (CiA 402)")
        ttk.Label(f, text="Every selected motor is listed. Click a row to make it the active motor, then Enable / Disable act on it; the 'all' buttons act on every motor.", wraplength=900).pack(anchor="w")
        cols = (("motor", "MOTOR", 130), ("node", "NODE", 60), ("bus", "BUS (NIC)", 120), ("type", "TYPE", 80), ("part", "PART", 90), ("state", "STATE", 190), ("pos", "POSITION", 130), ("faults", "FAULTS", 320))
        self.tree_motors = ttk.Treeview(f, columns=[c[0] for c in cols], show="headings", height=4, selectmode="browse")
        for key, head, w in cols:
            self.tree_motors.heading(key, text=head, anchor="center"); self.tree_motors.column(key, width=w, anchor="w" if key == "faults" else "center")
        self.tree_motors.pack(anchor="w", fill="x", pady=6)
        self.tree_motors.bind("<<TreeviewSelect>>", self._on_motor_row)
        hrow = ttk.Frame(f); hrow.pack(anchor="w", pady=(0, 4))
        self.var_hold_on_enable = tk.BooleanVar(value=True)
        ttk.Checkbutton(hrow, text="Hold position on enable for the active motor (gravity-loaded axis: holds with the mode-5 gains and the Move page gravity feed-forward instead of floating)",
                        variable=self.var_hold_on_enable, command=self._hold_on_enable_changed).pack(side="left")
        row = ttk.Frame(f); row.pack(anchor="w")
        ttk.Button(row, text="Enable", style="BigGreen.TButton", width=12, command=self._enable).pack(side="left")
        ttk.Button(row, text="Disable", style="Red.TButton", width=12, command=self._disable).pack(side="left", padx=6)
        self.btn_fault = ttk.Button(row, text="Fault reset", style="Orange.TButton", width=12, command=self._fault_reset, state="disabled"); self.btn_fault.pack(side="left", padx=6)
        ttk.Separator(row, orient="vertical").pack(side="left", fill="y", padx=14)
        ttk.Button(row, text="Enable all", style="BigGreen.TButton", width=12, command=lambda: self._for_all("enable")).pack(side="left")
        ttk.Button(row, text="Disable all", style="Red.TButton", width=12, command=lambda: self._for_all("disable")).pack(side="left", padx=6)
        ttk.Button(row, text="Fault reset all", style="Orange.TButton", width=14, command=lambda: self._for_all("fault_reset")).pack(side="left", padx=6)
        self.btn_probe = ttk.Button(row, text="Probe (SDO mode)", width=16, command=self._probe_legacy); self.btn_probe.pack(side="left", padx=(24, 0))
        ttk.Label(f, text="Active motor", style="Big.TLabel").pack(anchor="w", pady=(10, 0))
        self.lbl_cia = ttk.Label(f, text="state: -", font=("TkDefaultFont", 12, "bold")); self.lbl_cia.pack(anchor="w", pady=8)
        self.lbl_flags = ttk.Label(f, text="", wraplength=760); self.lbl_flags.pack(anchor="w")
        self.lbl_faults = ttk.Label(f, text="", foreground=BAD, wraplength=760); self.lbl_faults.pack(anchor="w")
        ef = ttk.LabelFrame(f, text="E-stop input", padding=10); ef.pack(anchor="w", fill="both", expand=True, pady=10)
        self.lbl_estop_diag = ttk.Label(ef, text="-", font=("TkDefaultFont", 13, "bold")); self.lbl_estop_diag.pack(anchor="w", pady=(0, 8))
        ttk.Label(ef, text="The E-stop switch must be released before the drive can be enabled.\n"
                           "ASSERTED means the motor sees the E-stop pressed; release it and this line turns green.\n"
                           "If the switch is released and the line still says ASSERTED, check the E-stop wiring to the motor connector.",
                  wraplength=900, justify="left").pack(anchor="w")
        return f

    def _scroll_panel(self, title):
        """A page whose content can be taller than the pane: canvas + inner frame + scrollbar."""
        outer = ttk.Frame(self.panels)
        ttk.Label(outer, text=title.lstrip("0123456789 "), style="Big.TLabel").pack(anchor="w", pady=(0, 6))
        canvas = tk.Canvas(outer, highlightthickness=0)
        sb = ttk.Scrollbar(outer, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y"); canvas.pack(side="left", fill="both", expand=True)
        inner = ttk.Frame(canvas)
        win = canvas.create_window((0, 0), window=inner, anchor="nw")
        inner.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(win, width=e.width))
        def wheel(e):
            if str(e.widget).startswith(str(outer)):
                canvas.yview_scroll(-1 if (getattr(e, "delta", 0) > 0 or getattr(e, "num", 0) == 4) else 1, "units")
        for ev in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.bind_all(ev, wheel, add="+")
        return outer, inner

    def _p_move(self):
        outer, f = self._scroll_panel("5  Move")
        # the coupling control: one filled checkbox under the page heading - grey = no coupled motors,
        # green = coupled groups active, yellow = decoupled (caution)
        self.var_coupled = tk.BooleanVar(value=True)
        self._coupling_on = True                                 # the plain copy the engine threads read (see coupling_on)
        # drawn as a filled toggle (no Tk indicator box: on Linux that box does not show a tick) with the
        # state in the text: checked = coupled (green), unchecked = decoupled (yellow)
        self.chk_coupled = tk.Label(f, text="\u2610  No coupled motors in this system", anchor="w", padx=8, pady=5, bd=0, highlightthickness=0,
                                    font=("TkDefaultFont", 10, "bold"), bg=T.CHIP_OFF_BG, fg=T.CHIP_OFF_FG, cursor="arrow")
        self.chk_coupled.pack(anchor="w", fill="x", pady=(0, 6))
        self.chk_coupled.bind("<Button-1>", self._coupling_clicked)
        # the group's settings (skew limit, each follower's delta and phase) sit right under the bar;
        # shown only while the active motor is in a group (gui_test._load_group_strip)
        self.grp_box = ttk.LabelFrame(f, text="Coupled group settings", padding=4)
        self.grp_rows = ttk.Frame(self.grp_box); self.grp_rows.pack(anchor="w", fill="x")
        self._build_move_library(f)
        self._build_move_params(f)
        top = ttk.Frame(f); top.pack(anchor="w", fill="x")
        self.var_mode = tk.StringVar(value="ACTUATOR_IMPEDANCE")     # set by the buttons, never by hand
        ttk.Label(top, text="Motion mode:").pack(side="left")
        self.var_mode_show = tk.StringVar(value="-")
        ttk.Entry(top, textvariable=self.var_mode_show, width=58, state="readonly", font=("TkFixedFont", 10)).pack(side="left", padx=6)
        ttk.Label(top, text="each button selects its own mode: Hold/Step/Sine/ramps/Jog use impedance, Spin uses motor velocity", foreground=MUTED).pack(side="left", padx=8)
        ttk.Label(f, text="Manual controls (developer)", style="Big.TLabel").pack(anchor="w", pady=(4, 0))
        g = ttk.LabelFrame(f, text="Targets", padding=6); g.pack(anchor="w", fill="x", pady=6)
        self.tv = {}
        for c, (key, label, dflt) in enumerate([("position_rad", "position (%(u)s from ctr)", 0.0), ("velocity_radps", "velocity (%(v)s)", 0.0),
                                                 ("effort_nm", "effort / tau_ff (N m)", 0.0), ("kp", "Kp", 150.0), ("kd", "Kd", 1.25),
                                                 ("motor_current_a", "motor current (A)", 0.0)]):
            (self._ulabel(g, label) if "%(" in label else ttk.Label(g, text=label)).grid(row=0, column=c, padx=4)
            v = tk.DoubleVar(value=dflt); self.tv[key] = v
            if "%(" in label:
                self.unit_vars.append(v)
            ttk.Entry(g, textvariable=v, width=10).grid(row=1, column=c, padx=4)
        ttk.Button(g, text="Apply targets", command=self._apply_targets).grid(row=1, column=6, padx=10)
        ttk.Button(g, text="Hold here", command=self._hold_here).grid(row=1, column=7)
        ttk.Button(g, text="Save gains for this mode", command=self._save_mode_gains).grid(row=1, column=8, padx=(14, 4))
        self.lbl_mode_gains = ttk.Label(g, text="", foreground=MUTED); self.lbl_mode_gains.grid(row=1, column=9, sticky="w")
        arow = ttk.Frame(f); arow.pack(anchor="w", fill="x", pady=(6, 0))
        self.var_coupled_move = tk.BooleanVar(value=True)
        ttk.Checkbutton(arow, text="Coupled motors move together: a manual move (jog, sine, step, ramp, sweep) on a group member runs on the whole group, the followers mirroring the leader",
                        variable=self.var_coupled_move).pack(side="left")
        arow2 = ttk.Frame(f); arow2.pack(anchor="w", fill="x", pady=(0, 2))
        self.var_all_motors = tk.BooleanVar(value=False)
        ttk.Checkbutton(arow2, text="Couple and move all motors: every other enabled motor runs the same manual move too, scaled to its own travel (rotary and linear alike)",
                        variable=self.var_all_motors).pack(side="left")

        j = ttk.LabelFrame(f, text="Jog (hold the button)", padding=6); j.pack(anchor="w", fill="x", pady=6)
        self._ulabel(j, "jog speed (%(v)s)").pack(side="left")
        self.var_jog = tk.DoubleVar(value=10.0); self.unit_vars.append(self.var_jog); ttk.Entry(j, textvariable=self.var_jog, width=8).pack(side="left", padx=4)
        for txt, sgn in (("<  -", -1), ("+  >", +1)):
            b = ttk.Button(j, text=txt, width=6); b.pack(side="left", padx=6)
            b.bind("<ButtonPress-1>", lambda e, s=sgn: self._jog(s))
            b.bind("<ButtonRelease-1>", lambda e: self._jog(0))
        s = ttk.LabelFrame(f, text="Generated moves", padding=6); s.pack(anchor="w", fill="x", pady=6)
        self._ulabel(s, "amplitude (%(u)s)").grid(row=0, column=0); self.var_amp = tk.DoubleVar(value=5.0); self.unit_vars.append(self.var_amp); ttk.Entry(s, textvariable=self.var_amp, width=8).grid(row=0, column=1)
        ttk.Label(s, text="period (s)").grid(row=0, column=2); self.var_per = tk.DoubleVar(value=4.0); ttk.Entry(s, textvariable=self.var_per, width=8).grid(row=0, column=3)
        ttk.Button(s, text="Sine about current position", command=lambda: self._start_gen("sine")).grid(row=0, column=4, padx=6)
        ttk.Button(s, text="Step +amplitude", command=lambda: self._start_gen("step")).grid(row=0, column=5, padx=6)
        ttk.Button(s, text="Stop generator", command=lambda: self._start_gen(None)).grid(row=0, column=6, padx=6)
        self._ulabel(s, "move to (%(u)s from ctr)").grid(row=1, column=0, pady=(6, 0)); self.var_goto = tk.DoubleVar(value=0.0); self.unit_vars.append(self.var_goto); ttk.Entry(s, textvariable=self.var_goto, width=8).grid(row=1, column=1, pady=(6, 0))
        self._ulabel(s, "at speed (%(v)s)").grid(row=1, column=2, pady=(6, 0)); self.var_goto_v = tk.DoubleVar(value=15.0); self.unit_vars.append(self.var_goto_v); ttk.Entry(s, textvariable=self.var_goto_v, width=8).grid(row=1, column=3, pady=(6, 0))
        ttk.Button(s, text="Move to (ramp)", command=lambda: self._start_gen("ramp")).grid(row=1, column=4, padx=6, pady=(6, 0))
        ttk.Button(s, text="Move by +amplitude (ramp)", command=lambda: self._start_gen("ramp_rel")).grid(row=1, column=5, padx=6, pady=(6, 0))
        sw = ttk.LabelFrame(f, text="Sweep between the end stops (impedance ramp: speed-independent torque, reverses at the stops)", padding=6); sw.pack(anchor="w", fill="x", pady=6)
        self._ulabel(sw, "speed (%(v)s)").grid(row=0, column=0); self.var_sweep_v = tk.DoubleVar(value=4.5); self.unit_vars.append(self.var_sweep_v); ttk.Entry(sw, textvariable=self.var_sweep_v, width=8).grid(row=0, column=1, padx=4)
        self.lbl_sweep_rate = ttk.Label(sw, text=""); self.lbl_sweep_rate.grid(row=0, column=2, padx=4)
        ttk.Button(sw, text="Start sweep +", command=lambda: self._sweep(+1)).grid(row=0, column=3, padx=6)
        ttk.Button(sw, text="Start sweep -", command=lambda: self._sweep(-1)).grid(row=0, column=4, padx=6)
        ttk.Button(sw, text="Stop sweep", command=lambda: self._sweep(0)).grid(row=0, column=5, padx=6)
        self._ulabel(sw, "margin (%(u)s)").grid(row=0, column=6, padx=(12, 2)); self.var_margin = tk.DoubleVar(value=5.0); self.unit_vars.append(self.var_margin); ttk.Entry(sw, textvariable=self.var_margin, width=6).grid(row=0, column=7, padx=2)
        for key, var in self.MANUAL_VARS:
            getattr(self, var).trace_add("write", self._manual_fields_changed)
        ttk.Button(sw, text="Forget limits", command=self._forget_limits).grid(row=0, column=8, padx=6)
        self.lbl_limits = ttk.Label(sw, text="end stops: not found yet", foreground=MUTED); self.lbl_limits.grid(row=1, column=0, columnspan=9, sticky="w", pady=(4, 0))
        ttk.Label(sw, text="first pass finds each stop by stall (1 A, no motion for 0.25 s); later passes turn round a margin before the stop", foreground=MUTED).grid(row=2, column=0, columnspan=9, sticky="w", pady=(2, 0))
        self.lbl_move = ttk.Label(f, text="", foreground=MUTED); self.lbl_move.pack(anchor="w", pady=4)
        cm = ttk.LabelFrame(f, text="Command on the wire  ->  firmware response", padding=6); cm.pack(anchor="w", fill="x", pady=6)
        self.lbl_wire = ttk.Label(cm, text="-", font=("TkFixedFont", 9), justify="left"); self.lbl_wire.pack(anchor="w")
        return outer

    DEFAULT_PLOTS = ["position_rad", "actuator__velocity__fxp_radps", "motor__effort__a__fxp"]

    @property
    def mon_panel(self):
        """The Monitor's panel while its window is open (the Monitor is always its own window, beside this one: 0.8.80), else None."""
        w = self.__dict__.get("monitor_window")
        try:
            return w.panel if w is not None and w.winfo_exists() else None
        except Exception:
            return None

    def _p_monitor(self):
        f = self._panel("7  Monitor")
        # the Monitor itself is its own window beside this one (gui_monitor.MonitorWindow, 0.8.80): one display for every source - the
        # motors, every motor together and the IMUs the Sensors page knows (gui_monitor_panel). This page opens it and keeps the SDO tool.
        top = ttk.Frame(f); top.pack(anchor="w", fill="x", pady=(0, 4))
        ttk.Label(top, text="Motion mode:").pack(side="left")
        ttk.Entry(top, textvariable=self.var_mode_show, width=58, state="readonly", font=("TkFixedFont", 10)).pack(side="left", padx=6)
        ob = ttk.Frame(f); ob.pack(anchor="w", fill="x", pady=(8, 10))
        ttk.Button(ob, text="Open the Monitor window", style="Green.TButton", width=24, command=self.open_monitor_window).pack(side="left")
        ttk.Label(ob, text="The Monitor opens in its own window beside this one (the launch menu's Monitor, this button and the Sensors page's Monitor this IMU all open it): "
                           "the motors, All motors and every IMU as tabs; its Save Config writes the selection into the system configuration.", foreground=T.MUTED, wraplength=900, justify="left").pack(side="left", padx=10)
        pr = ttk.LabelFrame(f, text="Read or write a parameter or service by name (SDO)", padding=6); pr.pack(fill="x", pady=6)
        r1 = ttk.Frame(pr); r1.pack(anchor="w", fill="x")
        self.var_pname = tk.StringVar(value="Sensing__Joint__Pos__value_ro")
        ttk.Entry(r1, textvariable=self.var_pname, width=46).pack(side="left")
        ttk.Button(r1, text="Read", command=self._read_param).pack(side="left", padx=6)
        self.lbl_pval = ttk.Label(r1, text=""); self.lbl_pval.pack(side="left")
        r2 = ttk.Frame(pr); r2.pack(anchor="w", fill="x", pady=(4, 0))
        ttk.Label(r2, text="value").pack(side="left")
        self.var_pwrite = tk.StringVar(value="")
        ttk.Entry(r2, textvariable=self.var_pwrite, width=14).pack(side="left", padx=(4, 6))
        self.btn_pwrite = ttk.Button(r2, text="Write + parameters_updated", command=self._write_param); self.btn_pwrite.pack(side="left")
        self.btn_psave = ttk.Button(r2, text="save_parameters (to flash)", command=self._save_params); self.btn_psave.pack(side="left", padx=6)
        ttk.Label(r2, text="writes need the drive disabled; the value takes effect at parameters_updated and is lost at power-off unless saved", foreground=MUTED).pack(side="left", padx=6)
        self.dev_only_monitor_row = r2                 # hidden in user mode (see gui_test._apply_mode)
        return f

    # ------------------------------------------------------------- actions
    def _backend_for(self, name):
        if name.startswith("sim-"):
            return _master.sim_backend(linear=name != "sim-rotary", legacy=(name == "sim-linear17"), board_imu=getattr(self, "sim_board_imu", True))
        return PysoemBackend(name)

    def _open(self, auto=True):
        """Open one master per ticked interface and scan each bus. auto: when the scan ends go on to the Robots page (Rescan does not)."""
        from .trace import trace, ON as _tr
        if _tr:
            import traceback
            trace("_open(auto=%s) called from: %s" % (auto, " <- ".join("%s:%d %s" % (f.filename.split("/")[-1], f.lineno, f.name) for f in traceback.extract_stack()[-4:-1])))
        self.log("connect: opening the buses%s" % ("" if not self.buses else " again (the open ones are closed first)"))
        self._auto_after_connect = auto
        self.deenergize("reconnect") if self.master_ else None
        for b in self.buses:
            try:
                b["master"].stop()
            except Exception:
                pass
        self.buses, self.motors, self.master_ = [], [], None
        if self.var_sim.get():                                  # the unit tests' simulated buses: the ticked ones, as in AxonDrive
            chosen = [n for n, v in self.if_vars.items() if v.get()]
            why = "" if chosen else "no simulated motor is ticked"
            self._ports_plan = {}
        else:                                                   # A2_RCM_Shaker: the ports come from the configuration's "ports" section
            chosen, why = self._shaker_ports()
        if not chosen:
            self._connect_failed(why); return
        for n in chosen:
            try:
                m = AxonMaster(self._backend_for(n), log=self.log)
            except Exception as e:
                self._error("pysoem", "%s: %s" % (n, e)); return
            m.bus_name = n
            self.buses.append({"ifname": n, "master": m, "slaves": []})
        self.master_ = self.buses[0]["master"]
        self.ifname = chosen[0]
        self._connect_async()

    def _shaker_ports(self):
        """(the ports to open in order, "") or ([], why not), from the "ports" section of systems/a2_rcm_shaker_test_config.json (ports.py).
        Manual mode: the motors' ports in motor order. Detect mode: every wired port with no IP address; _arrange_buses orders them after the scan."""
        from . import ports as PT, shaker as SH
        from .syscfg import SYSCFG_DIR
        path = os.path.join(SYSCFG_DIR, SH.CONFIG_FILE)
        try:
            section, motors = PT.read(path)
        except Exception as e:
            self._ports_plan = {}
            return [], "the system configuration %s could not be read (%s)" % (path, e)
        self._ports_plan = {"mode": section["mode"], "motors": motors, "skipped": []}
        try:
            names = [n for n, _ in PysoemBackend.adapters()]
        except Exception as e:
            return [], "the Ethernet ports could not be listed (%s) - is pysoem installed?" % e
        lidar_ip = PT.lidar_ip_of(path)
        if section["mode"] == "auto":
            self._ports_plan["skipped"] = PT.skipped(names, lidar_ip=lidar_ip)
            for n, reason in self._ports_plan["skipped"]:
                self.log("ports: %s is not opened - %s" % (n, reason))
        ports, why = PT.chosen(section, [i for i, _ in motors], names, lidar_ip=lidar_ip)
        if ports:
            self.log("ports (%s): %s" % ("chosen in Settings" if section["mode"] == "manual" else "detecting", ", ".join(ports)))
        return ports, why

    def _arrange_buses(self):
        """Detect mode, after the scan: put the buses in the configuration's motor order by the actuator found on each, and close the
        ports with no motor. Returns "" or why it could not be done."""
        from . import ports as PT
        plan = getattr(self, "_ports_plan", None) or {}
        if plan.get("mode") != "auto":
            return ""
        found = [(b["ifname"], ["linear" if str(getattr(s, "motor_type", "")).lower() == "linear" else "rotary" for s in b["slaves"] if s.is_axon])
                 for b in self.buses]
        order, why = PT.arrange(found, [t for _, t in plan["motors"]])
        if why:
            return why + PT.skipped_text(plan.get("skipped") or [])     # with the ports that were left alone: a motor may be on one of them
        by = {b["ifname"]: b for b in self.buses}
        for b in self.buses:
            if b["ifname"] not in order:
                try:
                    b["master"].stop()
                except Exception:
                    pass
        self.buses = [by[p] for p in order]
        self.master_ = self.buses[0]["master"]; self.ifname = order[0]
        self.ports_found = PT.assignment(order, found, [i for i, _ in plan["motors"]])
        self.log("ports detected: %s" % ", ".join("%s on %s" % (m, p) for m, p in self.ports_found.items()))
        return ""

    def _connect_failed(self, why):
        """A connect that did not happen: the reason in the status line and the log, for a running test's system step, and - only when
        no test is running - in a dialog."""
        hint = raw_socket_hint(why)
        self._connect_error = why + ((" - " + hint) if hint else "")           # 0.8.120: the reason, for a test's system step
        self.lbl_connect.configure(text="failed", foreground=BAD)
        self.log("connect failed: %s" % why)
        if hint:
            self.log("connect failed: " + hint)
        eng = getattr(self, "engine", None)
        if eng is not None and getattr(eng, "running", False):                 # a test is running: its step reports this - no dialog to wait on
            return
        self._error("Connect failed", why + (("\n\n" + hint) if hint else ""))

    def _connect_async(self):
        """Open every bus and scan it, in a worker so the window stays responsive; spinner cursor
        until it finishes or CONNECT_TIMEOUT_S passes."""
        self.log("connecting on %s ..." % ", ".join(b["ifname"] for b in self.buses))
        self._connecting = True
        self.btn_connect.state(["disabled"]); self.btn_rescan.state(["disabled"])
        self.lbl_connect.configure(text="connecting ...", foreground=WARN)
        self.configure(cursor="watch")                        # no update_idletasks here: draining Tk's idle queue mid-connect spun forever (0.8.45)
        result = {}

        def work():
            errs = []
            for b in self.buses:
                try:
                    b["slaves"] = b["master"].open_and_scan()
                except Exception as e:
                    b["slaves"] = []; errs.append("%s: %s" % (b["ifname"], e))
            if errs and not any(b["slaves"] for b in self.buses):
                result["error"] = "; ".join(errs)
            else:
                for e in errs:
                    self.log("bus error: " + e)
                result["slaves"] = [(b["ifname"], s) for b in self.buses for s in b["slaves"]]
        th = threading.Thread(target=work, daemon=True); th.start()
        self._poll_connect(th, result, time.monotonic())

    def _poll_connect(self, th, result, t0):
        if self.closing:
            return
        if th.is_alive() and time.monotonic() - t0 < CONNECT_TIMEOUT_S:
            self.after(100, self._poll_connect, th, result, t0); return
        self.configure(cursor="")
        self._connecting = False
        self.btn_connect.state(["!disabled"])
        if th.is_alive():
            self.lbl_connect.configure(text="timed out after %.0f s" % CONNECT_TIMEOUT_S, foreground=BAD)
            self.log("connect timed out after %.0f s: no answer from the adapter or the bus" % CONNECT_TIMEOUT_S)
            self.master_ = None
            return
        if "error" in result:
            self._connect_failed(result["error"])
            return
        why = self._arrange_buses()                                                # detect mode: the buses in the configuration's motor order
        if why:
            for b in self.buses:
                try:
                    b["master"].stop()
                except Exception:
                    pass
            self.buses, self.motors, self.master_ = [], [], None
            self._connect_failed(why)
            return
        result["slaves"] = [(b["ifname"], s) for b in self.buses for s in b["slaves"]]
        self._connect_error = ""
        self.btn_rescan.state(["!disabled"])
        self._show_slaves(result["slaves"])
        if getattr(self, "_auto_after_connect", False):
            self._after_connect()

    def _after_connect(self):
        """A bus is open and scanned: in developer mode go to the Robots page; there the robot is identified from the motors found, its system
        configuration loaded and the motors selected (robots page: auto_setup). In user mode the same happens without leaving the Test page."""
        try:
            if getattr(getattr(self, "engine", None), "running", False):
                return                                                   # a test is running: its own steps connect, load and select
            if self.app_mode == "developer":
                self.open_app("developer", CP.PAGE["robots"])
            rf = getattr(self, "robots_frame", None)
            if rf is not None:
                rf.auto_setup()
        except Exception as e:                                           # the automatic step must never break a connect
            self.log("after connect: %s: %s" % (type(e).__name__, e))

    def _show_slaves(self, slaves):
        """slaves: list of (bus ifname, SlaveInfo) across every bus."""
        self.tree_slaves.delete(*self.tree_slaves.get_children())
        objs = [s for _, s in slaves]
        have_hw = any(getattr(s, "hw_version", "") for s in objs)
        have_mt = any(getattr(s, "motor_type", "") in ("Rotary", "Linear") for s in objs)
        shown = [c for c in ("bus", "pos", "node", "motor", "hw", "man", "id", "rev", "name") if (c != "hw" or have_hw) and (c != "motor" or have_mt)]
        self.tree_slaves["displaycolumns"] = shown
        # motor ids: ML_### / MR_### counting across every Axon found, in bus order
        from .motion import spec_for
        found = []
        for b in self.buses:
            for s in b["slaves"]:
                if s.is_axon:
                    mt = "linear" if str(getattr(s, "motor_type", "")).lower() == "linear" else "rotary"
                    sp = spec_for(getattr(s, "actuator_type", "") or "", mt)
                    found.append((mt, getattr(sp, "part", "") or ""))
        prev_path = getattr(self.syscfg, "path", "") or ""      # a file loaded before this (re)scan: kept when the same motors are found again
        self.syscfg = SystemConfig.from_discovery(found)        # always blank at start: no file is loaded by itself
        self._refresh_syscfg_files()
        k = 0
        for b in self.buses:
            self.tree_slaves.insert("", "end", values=(b["ifname"], 0, "", "", "Master", "", "", "", "", "", "A2 RCM Shaker master on %s" % b["ifname"]))
            for s in b["slaves"]:
                man = "Apptronik" if s.man == D.APPTRONIK_VENDOR_ID else "0x%08X" % s.man
                mc = self.syscfg.motor(k) if s.is_axon else None
                if s.is_axon:
                    k += 1
                self.tree_slaves.insert("", "end", values=("", s.pos + 1, mc.id if mc else "", mc.label() if mc else "", getattr(s, "node_type", "Axon" if s.is_axon else "Other"),
                                                           getattr(s, "motor_type", ""), getattr(s, "hw_version", ""), man,
                                                           "0x%08X" % s.id, "0x%08X" % s.rev, s.name))
        # the Select page: every Axon on every bus, ticked by default
        self.tree_nodes.delete(*self.tree_nodes.get_children())
        self.select_rows = []
        k = 0
        for b in self.buses:
            for s in b["slaves"]:
                if s.is_axon:
                    desc = "Apptronik Axon %s actuator, HW %s%s" % (getattr(s, "motor_type", "") or "", getattr(s, "hw_version", "") or "?",
                                                                   (", " + s.actuator_type) if getattr(s, "actuator_type", "") else "")
                    mc = self.syscfg.motor(k); k += 1
                else:
                    desc = "%s  (manufacturer 0x%08X, id 0x%08X)" % (s.name or "unknown device", s.man, s.id); mc = None
                iid = str(len(self.select_rows))
                self.select_rows.append({"bus": b, "slave": s, "on": bool(s.is_axon), "cfg": mc})
                self.tree_nodes.insert("", "end", iid=iid, values=("\u2611" if s.is_axon else "\u2610", mc.id if mc else "-", mc.label() if mc else "-", self._group_cell(mc.group) if mc else "", b["ifname"], s.pos + 1, desc))
        self._rebuild_name_rows()
        if objs and not any(s.is_axon for s in objs) and all(s.man == 0 for s in objs):
            self.log("no Apptronik identity read; a halted target reads as zeros. Resume the CPU and rescan, or select node 1 anyway")
        n_bus = len(self.buses); n_ax = sum(1 for s in objs if s.is_axon)
        self.lbl_state.configure(text="%d bus%s, %d slave(s), %d Axon" % (n_bus, "es" if n_bus != 1 else "", len(objs), n_ax), foreground=OK if n_ax else WARN)
        empty = [b["ifname"] for b in self.buses if not b["slaves"]]
        self.lbl_connect.configure(text="connected: %d Axon on %d bus%s%s" % (n_ax, n_bus, "es" if n_bus != 1 else "", (" - nothing found on " + ", ".join(empty)) if empty else ""),
                                   foreground=OK if n_ax and not empty else WARN)
        if prev_path and os.path.exists(prev_path) and n_ax:
            # a rescan used to drop the loaded configuration to discovery defaults without a word (names, groups, limits gone while the Robots
            # page still called the file Current). The file is loaded again when it fits what was found; if it no longer fits, the log says so.
            if self._try_load_syscfg(prev_path, quiet=True):
                self.log("rescan: %s kept" % os.path.basename(prev_path))
            else:
                self.log("rescan: %s no longer fits the motors found; discovery defaults are in force" % os.path.basename(prev_path))
        for name in empty:
            self.log("%s: no slave answered - check the cable, the motor's power and the link LED on that port, then Rescan" % name)

    def _select(self):
        self._selecting = True                   # tab events raised while the tabs are rebuilt are not a user's choice
        self._select_status("reading ...")
        try:
            self._select_inner()
        except Exception as e:
            self._select_status("stopped: %s" % e); raise
        finally:
            self._selecting = False

    def auto_select_motors(self):
        """Tick every Axon found and press Select and Read Node Information. The Robots page does this after it has loaded a robot's configuration.
        Returns (ok, a sentence for the status line)."""
        if not self.buses:
            return False, "No interface is connected (Connection in the sidebar)."
        n_ax = sum(1 for r in self.select_rows if r["slave"].is_axon)
        if not n_ax:
            return False, "No Axon was found on the buses."
        for iid, r in enumerate(self.select_rows):
            r["on"] = bool(r["slave"].is_axon)
            vals = list(self.tree_nodes.item(str(iid), "values")); vals[0] = "\u2611" if r["on"] else "\u2610"
            self.tree_nodes.item(str(iid), values=vals)
        self._select()
        n = len(self.motors)
        return n == n_ax, ("%d of %d motors selected." % (n, n_ax)) if n == n_ax else ("%d of %d motors selected - see the message or the Status Log." % (n, n_ax))

    def _select_status(self, text):
        """Progress line under the Select button, drawn immediately (the reads run in the GUI thread)."""
        if hasattr(self, "lbl_select_status"):
            self.lbl_select_status.configure(text=text, foreground=BAD if text.startswith("stopped") else OK)
            # no update_idletasks: it only repainted this line early, and on the rig it never returned (Tk's idle queue kept refilling)

    def _select_inner(self):
        """Read and start every ticked motor; one tab per motor, numbered across the buses. Synchronous (the Select button and the
        Robots page's Apply): the reads block the window for a few seconds per motor on real drives."""
        rows = self._select_prepare()
        if rows is None:
            return
        results = self._select_read(rows)
        self._select_finish(rows, results)

    def _select_async(self, on_done):
        """The same select with the slow part (object dictionary, PDO layout, reaching OP: seconds per drive) on a worker thread, so the
        window keeps painting; the tabs and tables are built on the Tk thread when the reads are done. on_done(ok) runs on the Tk thread."""
        rows = self._select_prepare()
        if rows is None:
            on_done(False); return
        self._selecting = True
        box = {}
        def work():
            try:
                box["results"] = self._select_read(rows)
            except Exception as e:
                box["results"] = ("error", "select failed: %s" % e, None)
        th = threading.Thread(target=work, daemon=True); th.start()
        def poll():
            if th.is_alive():
                self._select_status("reading %s ..." % getattr(self, "_select_progress", ""))
                self.after(100, poll); return
            try:
                self._select_finish(rows, box.get("results"))
                ok = bool(self.motors) and all(mo["master"].running for mo in self.motors)
            except Exception as e:
                self._select_status("stopped: %s" % e); ok = False
            finally:
                self._selecting = False
            on_done(ok)
        self.after(100, poll)

    def _select_prepare(self):
        """Tk thread: the ticked rows, the questions, the old tabs cleared. None when nothing is to be done."""
        if not self.buses:
            return None
        rows = [r for r in self.select_rows if r["on"]]
        if not rows:
            self._error("Select a node", "Tick at least one motor in the list first"); return None
        for r in rows:
            s = r["slave"]
            if not s.is_axon and not messagebox.askyesno("Unidentified slave", "Node %d on %s did not report an Apptronik identity.\nContinue and treat it as an Axon?" % (s.pos + 1, r["bus"]["ifname"]), parent=self):
                return None
        for tab in self.node_tabs.tabs():
            self.node_tabs.forget(tab)
        self.motors = []
        return rows

    def _select_read(self, rows):
        """No Tk here (it runs on a worker thread for a test's system step): give each ticked slave a master, read it and reach OP.
        Returns ("ok", None, [(row, master), ...]) or ("error", message, None)."""
        used, out = set(), []
        for k, r in enumerate(rows, 1):
            b, s = r["bus"], r["slave"]
            m = b["master"]
            mc0 = r.get("cfg")
            self._select_progress = "%d of %d: %s on %s" % (k, len(rows), mc0.label() if mc0 else "slave", b["ifname"])
            if id(m) in used:                                 # a bus carries one selected motor per master; a second ticked slave gets its own
                try:
                    m2 = AxonMaster(self._backend_for(b["ifname"]), log=self.log); m2.bus_name = b["ifname"]; m2.open_and_scan(); m = m2
                except Exception as e:
                    return ("error", "%s node %d: %s" % (b["ifname"], s.pos + 1, e), None)
            used.add(id(m))
            m.multi_bus = len(self.buses) > 1 or len(rows) > 1
            try:
                if not m.running:
                    m.select(s.pos)
                    if not m.start():
                        return ("error", "%s node %d did not reach OP: %s" % (b["ifname"], s.pos + 1, m.last_error), None)
            except Exception as e:
                self.log("select failed: %s" % e)
                return ("error", "%s node %d: %s" % (b["ifname"], s.pos + 1, e), None)
            out.append((r, m))
        return ("ok", None, out)

    def _select_finish(self, rows, results):
        """Tk thread: the tabs, the tables, the names, the limits, the active motor."""
        if not results or results[0] != "ok":
            msg = results[1] if results else "no result"
            self._select_status("stopped: %s" % msg)
            self._error("Select failed", msg); return
        for r, m in results[2]:
            b, s = r["bus"], r["slave"]
            node = len(self.motors) + 1
            fr = ttk.Frame(self.node_tabs)
            lay = ttk.Treeview(fr, columns=("dir", "off", "name", "bits", "kind", "group"), show="headings", height=12)
            for c, w in zip(("dir", "off", "name", "bits", "kind", "group"), (60, 60, 340, 60, 60, 260)):
                lay.heading(c, text=c.upper(), anchor="center"); lay.column(c, width=w, anchor="center")
            sb = ttk.Scrollbar(fr, orient="vertical", command=lay.yview); lay.configure(yscrollcommand=sb.set)
            sb.pack(side="right", fill="y"); lay.pack(fill="both", expand=True)
            for d, l in (("IN", m.layout_in), ("OUT", m.layout_out)):
                for fld in l.fields:
                    lay.insert("", "end", values=(d, "0x%02X" % fld.offset, fld.name, fld.bits, fld.kind, fld.fxp_group or ""))
            mc = r.get("cfg")
            self.node_tabs.add(fr, text=(mc.label() if mc else "node %d" % node))
            self.motors.append({"node": node, "bus": b, "pos": s.pos, "master": m, "layout": lay, "frame": fr, "cfg": mc})
            self._apply_travel_override(self.motors[-1])
            self.log("node %d = %s slave %d (%s, %s)" % (node, b["ifname"], s.pos + 1, m.motor_type, getattr(m.spec, "part", "?")))
        self._select_status("done: %d motor(s) read, in OP and running - %s" % (len(self.motors), ", ".join(
            (mo["cfg"].label() if mo.get("cfg") else "node %d" % mo["node"]) for mo in self.motors)))
        self._fill_motor_strips()
        self._motor_chosen = False; self._pages_seen = set()
        # every motor gets its saved limits now (the Limits tab applies them again when it is shown);
        # a motor without saved limits keeps the specification defaults its master derived at select
        for mo in self.motors:
            mc = mo.get("cfg"); m = mo["master"]
            # hold-on-enable gains: the motor's mode-5 starting gains, so an enabled axis holds where it is
            # instead of floating (a vertical linear fell to its lower stop under gravity on Nov 3)
            try:
                g = mc.gains_for_mode(D.MODES["ACTUATOR_IMPEDANCE"]) if mc else MODE_GAIN_DEFAULTS.get(m.motor_type, {}).get(5, {"kp": 0.0, "kd": 0.0})
                m.hold_gains = (float(g["kp"]), float(g["kd"]))
            except Exception:
                m.hold_gains = None
            m.gravity_model = self._gravity_model(mc)          # Move parameters: constant ff / hanging-load model
            if mc and mc.limits:
                err = self._limits_scale_error(mc.limits, m.motor_type)
                if err:
                    self.log("limits (%s): the saved limits were NOT applied - %s The specification defaults are in force." % (mc.label(), err))
                else:
                    try:
                        m.limits = Limits(**mc.limits)
                        self.log("limits (%s) from the system configuration: %s" % (mc.label(), m.limits))
                    except Exception as e:
                        self.log("limits (%s): saved limits not applied (%s); the specification defaults are in force" % (mc.label(), e))
            else:
                self.log("limits (%s): specification defaults for a %s motor: %s" % (mc.label() if mc else "node %d" % mo["node"], m.motor_type, m.limits))
        self.node_tabs.select(0)
        self._activate_motor(self.motors[0])
        self._apply_limits()
        self._refresh_enable_table(force=True)
        if hasattr(self, "_refresh_node_choices"):
            self._refresh_node_choices()
        # stay on this page so the interface tables can be read

    def _limits_si(self) -> dict:
        """Limits page entries -> SI: velocity and window are typed in the display unit."""
        out = {}
        for key, lab_r, lab_l, d_r, d_l, conv in self.LIMIT_ROWS:
            try:
                v = float(str(self.lim_vars[key].get()).strip())
            except (ValueError, tk.TclError):
                raise ValueError("'%s' is not a number in the %s field - fix it and press Apply limits again" % (self._raw_var(key), lab_l if self._linear() else lab_r))
            out[key] = v / self._k() if conv else v
        return out

    def _raw_var(self, key) -> str:
        try:
            return str(self.tk.globalgetvar(self.lim_vars[key]._name))
        except Exception:
            return "?"

    def _relabel_limits(self):
        """Labels and defaults follow the actuator type and the display unit."""
        lin = self._linear()
        u, vu = self.unit_name, self.unit_name + "/s"
        for key, lab_r, lab_l, d_r, d_l, conv in self.LIMIT_ROWS:
            self.lim_labels[key].configure(text=(lab_l if lin else lab_r) % {"u": u, "v": vu})
        if hasattr(self, "lim_spec_labels"):
            sp = getattr(self.master_, "spec", None) if self.master_ else None
            bounds = self._spec_bounds()
            for key, lab_r, lab_l, d_r, d_l, conv in self.LIMIT_ROWS:
                if key in bounds and sp is not None:
                    bound, what = bounds[key]
                    kconv = self._k() if conv else 1.0
                    unit = (vu if key == "max_velocity_radps" else u if key == "position_window_rad" else "A" if key == "max_motor_current_a" else ("N" if lin else "N m"))
                    self.lim_spec_labels[key].configure(text="%s %s: %g %s" % (sp.part, what, round(bound * kconv, 3), unit))
                elif key == "min_bus_voltage_v":
                    self.lim_spec_labels[key].configure(text="(0 = not checked; a move fails when the bus sags below this: supply droop or current limit. 32 V bench supply: 28)")
                else:
                    self.lim_spec_labels[key].configure(text="(no specification ceiling; firmware limits apply)" if sp is not None else "-")
        want = "linear" if lin else "rotary"
        if want != self.lim_type_applied or getattr(self, "_lim_spec_applied", None) is not getattr(self.master_, "spec", None):
            sd = self._spec_defaults_si()
            for key, lab_r, lab_l, d_r, d_l, conv in self.LIMIT_ROWS:
                d = sd.get(key, d_l if lin else d_r) if sd else (d_l if lin else d_r)
                self.lim_vars[key].set(round(d * self._k(), 4) if conv else d)
            self.lim_type_applied = want
            self._lim_spec_applied = getattr(self.master_, "spec", None)
            self.log("limits page loaded the %s defaults%s" % (want, (" from the %s specification" % self.master_.spec.part) if sd else ""))
        else:
            prev = getattr(self, "_lim_unit_applied", self.unit_name)
            if prev != self.unit_name and prev in self.UNIT_K:
                for key, lab_r, lab_l, d_r, d_l, conv in self.LIMIT_ROWS:
                    if conv:
                        self.lim_vars[key].set(round(float(self.lim_vars[key].get()) * self.UNIT_K[self.unit_name] / self.UNIT_K[prev], 4))
        self._lim_unit_applied = self.unit_name

    def _spec_bounds(self):
        """Upper bounds the Limits page may not exceed, from the connected actuator's specification (SI)."""
        sp = getattr(self.master_, "spec", None) if self.master_ else None
        if sp is None:
            return {}
        return {"max_velocity_radps": (sp.no_load_speed, "no-load speed"), "max_effort_nm": (sp.peak_effort, "peak effort"),
                "max_spring_nm": (sp.peak_effort, "peak effort"), "max_motor_current_a": (sp.peak_current_a, "peak current"),
                "position_window_rad": (sp.travel_abs or sp.travel, "absolute travel")}

    def _spec_defaults_si(self):
        """Limits page defaults: a slow bench start under the specification ceilings shown beside each row."""
        sp = getattr(self.master_, "spec", None) if self.master_ else None
        if sp is None:
            return None
        lin = sp.kind == "linear"
        # ceilings for the bench, not speeds: 60 mm/s or 60 deg/s (a move runs at its own speed, under this), the working travel as the window, 3 A
        return {"max_velocity_radps": min(0.060, sp.no_load_speed) if lin else min(math.radians(60.0), sp.no_load_speed),
                "max_effort_nm": 100.0 if lin else 5.0, "max_kp": 50000.0 if lin else 200.0, "max_kd": 1000.0 if lin else 5.0,
                "position_window_rad": sp.travel, "max_motor_current_a": 3.0, "max_spring_nm": 200.0 if lin else 8.0,
                "min_bus_voltage_v": 0.0}

    def _apply_limits(self):
        if not self.master_:
            return
        try:
            vals = self._limits_si()
        except ValueError as e:
            self._error("Limits", str(e)); return
        bad = []
        for key, (bound, what) in self._spec_bounds().items():
            if vals.get(key, 0.0) > bound * 1.0001:
                conv = self._k() if key in ("max_velocity_radps", "position_window_rad") else 1.0
                bad.append("%s = %g exceeds the %s specification %s (%g)" % (key, vals[key] * conv, self.master_.spec.part, what, bound * conv))
        if bad:
            self._error("Limits", "Not applied - above the actuator specification:\n\n" + "\n".join(bad) + "\n\nLower the value(s) and apply again.")
            return
        scale_err = self._limits_scale_error(vals, self.master_.motor_type)
        if scale_err:
            self._error("Limits", "Not applied - " + scale_err); return
        self.master_.limits = Limits(**vals)
        mc = self._active_cfg()
        if mc is not None and mc.limits != vals:
            mc.limits = dict(vals); self._set_cfg_dirty()
        self.log("limits (%s): %s" % (self._active_label(), self.master_.limits))

    @staticmethod
    def _limits_scale_error(vals, motor_type):
        """Rotary limits are N m/rad and N m; linear limits are N/m and N, a hundred times larger.
        A set from the other type on a motor leaves it unable to move (Kp clamped to 200 N/m) or
        unsafe, so it is refused with a reason."""
        kp = float(vals.get("max_kp", 0) or 0); spring = float(vals.get("max_spring_nm", 0) or 0)
        if motor_type == "linear" and (kp < 1000.0 or spring < 2.0):
            return "Max Kp %g and Max spring %g look like rotary values (N m/rad, N m); a linear motor needs N/m and N - typically Max Kp 50000, Max spring 200. Fix the Limits tab for this motor." % (kp, spring)
        if motor_type != "linear" and (kp > 5000.0 or spring > 100.0):
            return "Max Kp %g and Max spring %g look like linear values (N/m, N); a rotary motor needs N m/rad and N m - typically Max Kp 200, Max spring 8. Fix the Limits tab for this motor." % (kp, spring)
        return ""

    def _coupled_targets(self):
        """The active motor and, when it is in a coupled group, the rest of the group: a coupled
        group is enabled, disabled and fault-reset as one, because a member left behind would
        either be dragged by the others or trip the cross-disable guard. Returns [(master, label)]."""
        out = [(self.master_, self._active_label())]
        mc = self._active_cfg()
        if mc and mc.group and self.motors and self.coupling_on():
            for i in self.syscfg.group_members(mc.group):
                if i < len(self.motors) and self.motors[i]["master"] is not self.master_:
                    out.append((self.motors[i]["master"], self.motors[i]["cfg"].label()))
        return out

    def _group_note(self, targets):
        mc = self._active_cfg()
        if len(targets) > 1 and mc and mc.group:
            return " + coupled group %s: %s" % (mc.group, ", ".join(lab for _, lab in targets[1:]))
        return ""

    def _hold_on_enable_changed(self):
        mc = self._active_cfg()
        if mc is not None:
            mc.hold_on_enable = bool(self.var_hold_on_enable.get()); self._set_cfg_dirty()
            self.log("%s: hold on enable %s (Save System Config to keep)" % (mc.label(), "ON" if mc.hold_on_enable else "off"))

    def _hold_after_enable(self, m, mc, tries=0):
        """Once the drive is operation-enabled, hold where it is with the mode-5 gains and the home ff."""
        if m.enable_phase == "enabled" and (m.status_word & D.SW_OPERATION_ENABLED):
            g = mc.gains_for_mode(D.MODES["ACTUATOR_IMPEDANCE"]); ff = self._gravity_ff(m, mc)
            m.set_mode(D.MODES["ACTUATOR_IMPEDANCE"])
            m.set_targets(position_rad=m.position() or 0.0, velocity_radps=0.0, effort_nm=ff, kp=g["kp"], kd=g["kd"])
            self.log("%s: holding at enable position (Kp %g, Kd %g, gravity ff %g)" % (mc.label(), g["kp"], g["kd"], ff))
            return
        if tries < 100 and m.enable_requested:
            self.after(50, self._hold_after_enable, m, mc, tries + 1)

    def _enable(self):
        if not self.master_ or not self.master_.running:
            messagebox.showwarning("Not ready", "Open the bus and select an Axon first"); return
        targets = self._coupled_targets()
        for m, lab in targets:
            if not m.running:
                self.log("enable: %s skipped - its cyclic exchange is not running" % lab); continue
            m.enable()
            mc = next((mo["cfg"] for mo in self.motors if mo["master"] is m and mo.get("cfg")), None)
            if mc is not None and mc.hold_on_enable:
                self.after(50, self._hold_after_enable, m, mc)
        self.log("enable requested (%s%s)" % (targets[0][1], self._group_note(targets)))

    def _release_params(self, m):
        """Soft-release parameters for a master: its saved mode-5 gains and gravity ff, and a label."""
        from .syscfg import home_params
        mo = next((x for x in self.motors if x["master"] is m), None)
        mc = mo.get("cfg") if mo else None
        pr = {"tag": mc.label() if mc else ("node %d" % mo["node"] if mo else "motor")}
        if mc is not None:
            g = mc.gains_for_mode(D.MODES["ACTUATOR_IMPEDANCE"]); pr["kp"], pr["kd"] = g["kp"], g["kd"]
            pr["ff"] = float(home_params(m.motor_type, mc.home).get("ff", 0.0) or 0.0)
        return pr

    def _soft_disable(self, masters, why):
        """Disable the given masters gracefully (the runner's soft release, in parallel) and log it. The
        drive goes off only after the joint has come to rest and the gains have been ramped to zero."""
        masters = [m for m in masters if m is not None]
        live = [m for m in masters if m.running and (m.status_word & D.SW_OPERATION_ENABLED) and m.link_lost_at is None]
        for m in masters:
            if m not in live:
                try:
                    m.targets.mode = D.MODES["OFF"]; m.disable()
                except Exception:
                    pass
        if not live:
            self.log("%s: nothing enabled to release" % why)
            return
        self.move_gen = None; self._stop_others()
        self.log("%s: soft release of %d motor(s) - lowering to rest, then ramping the gains to zero" % (why, len(live)))
        def run():
            notes = self.runner.soft_release_many([(m, self._release_params(m)) for m in live])
            for n in notes:
                self.ui_call(self.log, n)
        threading.Thread(target=run, daemon=True).start()

    def _disable(self):
        if self.master_:
            targets = self._coupled_targets()
            self._soft_disable([m for m, lab in targets], "disable (%s%s)" % (targets[0][1], self._group_note(targets)))

    def _on_motor_row(self, e=None):
        if getattr(self, "_syncing_tabs", False):
            return
        sel = self.tree_motors.selection()
        if not sel or not self.motors:
            return
        self._motor_chosen = True
        idx = int(sel[0])
        if 0 <= idx < len(self.motors) and self.motors[idx]["master"] is not self.master_:
            self.node_tabs.select(idx)                       # the tab change activates the motor

    def _for_all(self, what):
        """Enable / disable / fault-reset every selected motor."""
        if not self.motors:
            if self.master_:
                getattr(self.master_, what)()
            return
        if what == "disable":
            self._soft_disable([mo["master"] for mo in self.motors if mo["master"].running], "disable all")
            return
        for mo in self.motors:
            m = mo["master"]
            if not m.running:
                self.log("%s: %s skipped - its cyclic exchange is not running" % (what.replace("_", " "), mo["cfg"].label() if mo.get("cfg") else "node %d" % mo["node"]))
                continue
            getattr(m, what)()
        self.log("%s: all %d motor(s)" % (what.replace("_", " "), len(self.motors)))
        if what == "enable":
            self.after(3000, self._report_enable_all)

    def _report_enable_all(self):
        """Three seconds after Enable all: which motors made it, and why not for the ones that did not."""
        for mo in self.motors:
            m = mo["master"]; lab = mo["cfg"].label() if mo.get("cfg") else "node %d" % mo["node"]
            sw = int(m.status_word)
            if sw & D.SW_OPERATION_ENABLED:
                self.log("enable all: %s operation enabled" % lab)
            else:
                t = m.telemetry
                self.log("enable all: %s NOT enabled - cia402 '%s', phase %s, fsm %s, faults [%s], warnings [%s]%s" % (
                    lab, D.cia402_state_name(sw), m.enable_phase or "-", t.get("fsm_state", "-"), t.get("fault_flags", "") or "none", t.get("warning_flags", "") or "none",
                    (" - last error: %s" % m.last_error) if getattr(m, "last_error", "") else ""))

    def _guard_groups(self):
        """Coupled groups: once every member is enabled the group is armed with its starting position
        differences; from then on, a member that leaves operation-enabled (fault, disable, E-stop, link
        lost) takes the others down with it, and a drift between members beyond the skew limit
        disables them all. Enabling again re-arms."""
        armed = getattr(self, "_group_armed", {})
        if not self.coupling_on():
            return
        homing = bool(getattr(self, "_homing", False)) or getattr(self.runner, "homing", 0) > 0   # a search from the buttons or from a test step
        groups = {}
        for mo in self.motors:
            mc = mo.get("cfg")
            if mc and mc.group:
                groups.setdefault(mc.group, []).append(mo)
        for gname, members in groups.items():
            if len(members) < 2:
                continue
            en = [bool(mo["master"].status_word & D.SW_OPERATION_ENABLED) and mo["master"].link_lost_at is None for mo in members]
            if gname not in armed:
                if all(en) and all(mo["master"].enable_phase != "sdo" for mo in members):
                    armed[gname] = {mo["node"]: (mo["master"].position() or 0.0) for mo in members}
                    self.log("coupled group %s armed: %s" % (gname, ", ".join(mo["cfg"].label() for mo in members)))
                continue
            base = armed[gname]
            if not all(en):
                down = [mo for mo, e in zip(members, en) if not e]
                up = [mo for mo, e in zip(members, en) if e]
                if not up and all(not mo["master"].enable_requested and mo["master"].link_lost_at is None for mo in down):
                    # A2 RCM Shaker itself disabled or de-energized the WHOLE group (a step, a button): the group simply disarms.
                    # A member going down on its own, for any reason, is still a trip: the others are disabled below.
                    armed.pop(gname, None); self._group_armed = armed
                    continue
                # the healthy members come down gracefully (lowered to rest, gains ramped out); the one that dropped is already off
                self._soft_disable([mo["master"] for mo in up], "coupled group %s guard" % gname)
                self.log("coupled group %s: %s left operation-enabled (%s) - %s disabled to protect the coupling" % (
                    gname, ", ".join(mo["cfg"].label() for mo in down),
                    "; ".join(mo["master"].stop_reason or ("link lost" if mo["master"].link_lost_at else "faults [%s]" % mo["master"].telemetry.get("fault_flags", "")) for mo in down),
                    ", ".join(mo["cfg"].label() for mo in up) or "no other member was enabled"))
                armed.pop(gname, None); self.move_gen = None; self.gens = {}
                continue
            if homing:                                   # a coupled home is guarded by the runner's mirror; re-base afterwards
                armed[gname] = {mo["node"]: (mo["master"].position() or 0.0) for mo in members}
                continue
            lead = members[0]
            lp = lead["master"].position()
            if lp is None:
                continue
            skew_si = self.syscfg.group_skew(gname) / (1000.0 if lead["cfg"].type == "linear" else 180.0 / math.pi)
            for mo in members[1:]:
                p = mo["master"].position()
                if p is None:
                    continue
                d = (p - base[mo["node"]]) - (lp - base[lead["node"]])
                if abs(d) > skew_si:
                    # a skew trip is a mechanism problem, not a drive fault: every member comes down gracefully
                    self._soft_disable([x["master"] for x in members], "coupled group %s skew" % gname)
                    k = 1000.0 if lead["cfg"].type == "linear" else 180.0 / math.pi
                    self.log("coupled group %s: skew %.2f %s between %s and %s exceeds the limit %.2f - every member disabled" % (
                        gname, abs(d) * k, "mm" if lead["cfg"].type == "linear" else "deg", lead["cfg"].label(), mo["cfg"].label(), skew_si * k))
                    self._error("Coupled group %s" % gname, "%s and %s drifted %.2f %s apart (limit %.2f). Every member of the group has been disabled.\n\nCheck the mechanism before enabling again." % (
                        lead["cfg"].label(), mo["cfg"].label(), abs(d) * k, "mm" if lead["cfg"].type == "linear" else "deg", skew_si * k))
                    armed.pop(gname, None); self.move_gen = None; self.gens = {}
                    break
        self._group_armed = armed

    def _refresh_enable_table(self, force=False):
        """Rows for every selected motor: state, position in its own units, faults."""
        if not hasattr(self, "tree_motors"):
            return
        want = len(self.motors)
        have = self.tree_motors.get_children()
        if len(have) != want or force:
            self.tree_motors.delete(*have)
            for i, mo in enumerate(self.motors):
                self.tree_motors.insert("", "end", iid=str(i), values=((mo["cfg"].label() + (" [%s]" % mo["cfg"].group if mo["cfg"].group else "")) if mo.get("cfg") else "", mo["node"], mo["bus"]["ifname"], mo["master"].motor_type, getattr(mo["master"].spec, "part", ""), "", "", ""))
        for i, mo in enumerate(self.motors):
            m = mo["master"]; t = m.telemetry
            sw = int(t.get("status_word", 0))
            state = D.cia402_state_name(sw)
            if m.link_lost_at is not None:
                state = "LINK LOST"
            p = m.position()
            if not (sw & D.SW_OPERATION_ENABLED) or m.link_lost_at is not None or p is None or p != p:
                ps = "N/A"                           # the position is reported only while the drive is enabled
            else:
                ps = ("%+.2f mm" % (p * 1000.0)) if m.motor_type == "linear" else ("%+.2f deg" % math.degrees(p))
            self.tree_motors.item(str(i), values=((mo["cfg"].label() + (" [%s]" % mo["cfg"].group if mo["cfg"].group else "")) if mo.get("cfg") else "", mo["node"], mo["bus"]["ifname"], m.motor_type, getattr(m.spec, "part", ""), state, ps, t.get("fault_flags", "") or ""))
            tag = "active" if m is self.master_ else ""
            self.tree_motors.item(str(i), tags=(tag,))
        self.tree_motors.tag_configure("active", background=T.ROW_ACTIVE)

    def _probe_legacy(self):
        """Developer diagnostic for the SDO-mode profile: see master.probe_legacy_enable."""
        m = self.master_
        if not m or not m.running:
            self._error("Probe", "Connect and select the node first"); return
        if m.ctrl_profile != "sdo_mode":
            self._error("Probe", "This node uses the PDO control word; the probe is for the SDO-mode (1.7) interface"); return
        self.log("probe: starting (keep clear of the actuator; it ends with mode OFF)")
        threading.Thread(target=m.probe_legacy_enable, daemon=True).start()

    def _fault_reset(self):
        if self.master_:
            targets = self._coupled_targets()
            for m, lab in targets:
                if m.running:
                    m.fault_reset()
                    m.enable()
            self.log("fault reset (%s%s)" % (targets[0][1], self._group_note(targets)))

    def _mode_names(self):
        return self.master_.mode_names if self.master_ else D.MODE_NAMES

    def _mode_desc(self):
        return self.master_.mode_desc if self.master_ else D.MODE_DESC

    def _current_mode_no(self) -> int:
        ov = getattr(self, "impedance_mode_override", None)
        return int(ov) if ov is not None else D.MODES["ACTUATOR_IMPEDANCE"]

    def _gravity_ff(self, m, mc=None):
        """The motor's gravity feed-forward (N / N m) from its Find Home set, 0 when none is stored."""
        if mc is None:
            mc = next((mo.get("cfg") for mo in self.motors if mo["master"] is m), None)
        if mc is None or m is None:
            return 0.0
        gm = self._gravity_model(mc)
        if m.motor_type != "rotary":
            return gm["ff"]
        # rotary: the hanging-load model at the current angle from the node center (0 until the node is homed)
        if not gm["gravity_nm"]:
            return gm["ff"]
        node = next((mo["node"] for mo in self.motors if mo["master"] is m), None)
        cal = self.runner.nodes.get(node) if (node is not None and hasattr(self, "runner")) else None
        if cal is None or cal.center_rad is None or not self.runner._cal_valid(node):
            return gm["ff"]
        ang = math.degrees((m.position() or cal.center_rad) - cal.center_rad)
        return gm["ff"] + gm["gravity_nm"] * math.sin(math.radians(ang - gm["gravity_zero_deg"]))

    def _load_mode_gains(self, mode_no: int):
        """Put the motor's saved starting gains for this mode into the manual Kp/Kd fields, and its
        gravity ff into the effort field: the manual jog / sine / step / hold then carry the load the
        way Find Home and hold-on-enable do (a jog with effort 0 on the arm bench asked the spring to
        lift the arm by itself - 2 mm x 20000 N/m is 40 N, nowhere near the load)."""
        if not hasattr(self, "tv"):
            return
        mc = self._active_cfg()
        from .syscfg import MODE_GAIN_DEFAULTS
        if mc is not None:
            g = mc.gains_for_mode(mode_no)
        else:
            t = self.master_.motor_type if self.master_ else "rotary"
            g = MODE_GAIN_DEFAULTS.get(t, {}).get(mode_no, MODE_GAIN_DEFAULTS.get(t, {}).get(5, {"kp": 0.0, "kd": 0.0}))
        self.tv["kp"].set(g["kp"]); self.tv["kd"].set(g["kd"])
        if "effort_nm" in self.tv:
            self.tv["effort_nm"].set(self._gravity_ff(self.master_, mc))
        if hasattr(self, "lbl_mode_gains"):
            self.lbl_mode_gains.configure(text="mode %d %s: Kp %g, Kd %g%s" % (mode_no, self._mode_names().get(mode_no, "unnamed"), g["kp"], g["kd"],
                                          "" if (mc and str(mode_no) in mc.mode_gains) else " (type default; not yet saved for this motor)"))

    def _save_mode_gains(self):
        """Keep the manual Kp/Kd as this motor's starting gains for the current mode (Save System Config persists it)."""
        mc = self._active_cfg()
        if mc is None:
            self._error("Mode gains", "No system configuration motor for the active tab"); return
        try:
            kp, kd = float(self.tv["kp"].get()), float(self.tv["kd"].get())
        except (tk.TclError, ValueError):
            self._error("Mode gains", "Kp and Kd must be numbers"); return
        n = self._current_mode_no()
        mc.set_gains_for_mode(n, kp, kd); self._set_cfg_dirty()
        if n == D.MODES["ACTUATOR_IMPEDANCE"] and self.master_:
            self.master_.hold_gains = (kp, kd)
        self._load_mode_gains(n)
        self.log("mode %d %s: starting gains for %s saved as Kp %g, Kd %g (Save System Config to keep)" % (n, self._mode_names().get(n, "unnamed"), mc.label(), kp, kd))

    def _mode_changed(self):
        if not self.master_:
            return
        want = D.MODES[self.var_mode.get()]
        ov = getattr(self, "impedance_mode_override", None)       # developer: use this mode wherever impedance is meant
        if ov is not None and want == D.MODES["ACTUATOR_IMPEDANCE"]:
            want = ov
        if self.master_.set_mode(want):
            self.log("mode %s" % self._mode_names().get(want, want))

    def _apply_targets(self):
        if not self.master_:
            return
        self._mode_changed()
        vals = {}
        for k, v in self.tv.items():
            try:
                vals[k] = float(v.get())
            except (tk.TclError, ValueError):            # blank or half-typed entry: keep the current target
                cur = getattr(self.master_.targets, k, 0.0)
                vals[k] = float(cur if cur is not None else 0.0)
                if k in ("position_rad", "velocity_radps"):
                    vals[k] = self.u_pos(cur) if k == "position_rad" else self.u_ang(cur)
                self.log("targets: '%s' is blank - keeping %.3f" % (k, vals[k]))
        vals["position_rad"] = self.u_pos_in(vals["position_rad"])          # entries are in the display units, from center
        vals["velocity_radps"] = self.u_ang_in(vals["velocity_radps"])
        self.master_.set_targets(**vals)
        self.log("targets: %s" % {k: round(v.get(), 3) for k, v in self.tv.items()} + " (%s)" % self.unit_name)

    def _hold_here(self):
        if not self.master_:
            return
        p = self.master_.position() or 0.0
        self.tv["position_rad"].set(round(self.u_pos(p), 3))
        self.var_mode.set("ACTUATOR_IMPEDANCE")
        self._apply_targets()

    def _amount_for(self, mm, value):
        """A Move-page amount for another motor, scaled by travel: the amount is taken as a fraction
        of the active motor's working travel and the same fraction of the other motor's travel is
        used, so a 5 mm sine on a 69 mm linear becomes a 14.5 deg sine on a 200 deg rotary and the
        two move the same percentage of their stroke. (Speeds scale the same way, per second.)"""
        act = self.master_
        a_si = self.u_ang_in(float(value))                       # the amount in the active motor's SI
        sp_a = getattr(act, "spec", None); sp_m = getattr(mm, "spec", None)
        if sp_a is not None and sp_m is not None and sp_a.travel > 0:
            return a_si / sp_a.travel * sp_m.travel
        # no specification to scale by: degrees / millimetres as typed
        if mm.motor_type == "linear":
            return float(value) * (0.0254 if self.units_linear == "in" else 0.001)
        return float(value) * (1.0 if self.units == "rad" else math.pi / 180.0)

    def coupling_on(self) -> bool:
        """The Move page's switch: when off, coupled groups are treated as independent motors everywhere.
        Read from a plain attribute, never from the Tk variable: the test engine's threads call this, and a Tk call from another thread
        deadlocks the application (seen in 0.8.30 at the enable step of a test run from cold)."""
        return bool(getattr(self, "_coupling_on", True))

    def _has_groups(self) -> bool:
        return any(mo.get("cfg") and mo["cfg"].group for mo in self.motors) and any(
            len([i for i in self.syscfg.group_members(g) if i < len(self.motors)]) >= 2 for g in {mo["cfg"].group for mo in self.motors if mo.get("cfg") and mo["cfg"].group})

    def _coupling_clicked(self, e=None):
        if not self._has_groups():
            return
        self.var_coupled.set(not self.var_coupled.get())
        self._coupling_on = bool(self.var_coupled.get())
        self._coupling_toggled()

    def _coupling_toggled(self):
        if not self.coupling_on():
            self._group_armed = {}
            self.log("coupled groups DECOUPLED by the Move page switch - members now move, home and enable independently; the skew guard is off")
        else:
            self.log("coupled groups active again")
        self._update_coupling_indicator()
        if hasattr(self, "_load_group_strip"):
            self._load_group_strip()

    def _update_coupling_indicator(self):
        if not hasattr(self, "chk_coupled"):
            return
        if not self._has_groups():
            self.var_coupled.set(True); self._coupling_on = True
            self.chk_coupled.configure(text="\u2610  No coupled motors in this system", bg=T.CHIP_OFF_BG, fg=T.CHIP_OFF_FG, cursor="arrow")
            return
        groups = {}
        for mo in self.motors:
            mc = mo.get("cfg")
            if mc and mc.group:
                groups.setdefault(mc.group, []).append(mc.label())
        desc = "; ".join("%s: %s" % (g, ", ".join(labs)) for g, labs in sorted(groups.items()) if len(labs) >= 2)
        if self.coupling_on():
            self.chk_coupled.configure(text="\u2611  COUPLED - %s - members move, home, enable, check and test together (click to decouple)" % desc,
                                       bg="#2a9d4b", fg="white", cursor="hand2")
        else:
            self.chk_coupled.configure(text="\u2610  DECOUPLED (caution) - %s are driven as independent motors; a linked mechanism can be driven apart (click to couple)" % desc,
                                       bg="#f0b429", fg="#3b2a00", cursor="hand2")

    def _group_masters(self):
        """The other members of the active motor's coupled group (they always move with it)."""
        mc = self._active_cfg()
        if not mc or not mc.group or not self.coupling_on():
            return []
        idxs = self.syscfg.group_members(mc.group)
        return [self.motors[i]["master"] for i in idxs if i < len(self.motors) and self.motors[i]["master"] is not self.master_]

    def _others(self):
        """The enabled motors other than the active one that get their OWN generator: every other motor
        when "Couple and move all motors" is ticked, minus the active motor's coupled group, which follows
        through the mirror (see _start_group_mirror) rather than a copy of the generator."""
        if not (getattr(self, "var_all_motors", None) and self.var_all_motors.get()):
            return []
        grp = set(id(mm) for mm in self._group_masters())
        want = [mo["master"] for mo in self.motors if mo["master"] is not self.master_ and id(mo["master"]) not in grp]
        return [mm for mm in want if mm.running and (mm.status_word & D.SW_OPERATION_ENABLED)]

    def _start_group_mirror(self, tag, speed_si=0.0):
        """Manual move on a coupled group member: the followers mirror the active motor through the runner's
        mirror (same 5 ms leader/follower loop and skew guard as a coupled move). No-op when the active motor
        is not in a group, coupling is off, or "Coupled motors move together" is unticked."""
        self._stop_group_mirror()
        if not (getattr(self, "var_coupled_move", None) and self.var_coupled_move.get()):
            return
        others = [mm for mm in self._group_masters() if mm.running and (mm.status_word & D.SW_OPERATION_ENABLED)]
        if not others:
            return
        node = self._an()
        members, skew, offsets = self._group_of_node(node)
        if len(members) < 2:
            return
        masters = [(node, self.master_)] + [(n, mm) for n, mm in ((next(mo["node"] for mo in self.motors if mo["master"] is mm), mm) for mm in others)]
        have_centers = all(self.runner.nodes.get(n) is not None and self.runner.nodes[n].center_rad is not None for n, _ in masters)
        self._mirror_abort = threading.Event()
        try:
            stop, th, breach = self.runner._start_mirror(masters, skew, offsets, self._mirror_abort, tag, speed_si=speed_si, use_centers=have_centers)
            self._mirror = (stop, th, breach)
            self.log("%s: %d coupled follower(s) mirror %s" % (tag, len(others), self._active_cfg().label() if self._active_cfg() else "the leader"))
        except Exception as e:
            self._mirror = None
            self.log("coupled mirror not started: %s" % e)

    def _stop_group_mirror(self):
        mr = getattr(self, "_mirror", None)
        if not mr:
            return
        stop, th, breach = mr
        try:
            stop.set(); th.join(1.0)
        except Exception:
            pass
        self._mirror = None
        if breach.get("why"):
            self.log("coupled mirror: %s" % breach["why"])

    def _prime_other(self, mm):
        """Impedance mode with the type's gains, target at the current position."""
        lin = mm.motor_type == "linear"
        mm.targets.mode = D.MODES["ACTUATOR_IMPEDANCE"]
        mc = next((mo.get("cfg") for mo in self.motors if mo["master"] is mm), None)
        from .syscfg import default_gains
        g = mc.gains_for_mode(D.MODES["ACTUATOR_IMPEDANCE"]) if mc is not None else default_gains("linear" if lin else "rotary")
        mm.set_targets(kp=float(g["kp"]), kd=float(g["kd"]), effort_nm=self._gravity_ff(mm, mc), position_rad=mm.position() or 0.0, velocity_radps=0.0)

    def _start_others(self, kind, amount_field):
        """Start the same generator on every other enabled motor; amounts converted per motor. The active
        motor's coupled group is driven by the mirror instead."""
        self.gens = {}
        sp = 0.0
        try:
            sp = self.u_ang_in(abs(float(self.var_goto_v.get()))) if kind in ("ramp", "ramp_rel") else (self.u_ang_in(abs(float(self.var_jog.get()))) if kind == "jog" else 0.0)
        except Exception:
            pass
        self._start_group_mirror("manual %s" % kind, speed_si=sp)
        for mm in self._others():
            self._prime_other(mm)
            p0 = mm.position() or 0.0
            if kind == "jog":
                a = amount_field[0] * self._amount_for(mm, float(self.var_jog.get()))
                self.gens[id(mm)] = (mm, ("jog", time.monotonic(), a, p0))
            elif kind == "sweep":
                sgn = amount_field[0]
                speed = self._amount_for(mm, abs(float(self.var_sweep_v.get()))) or 0.01
                mm.sweep_active = True
                self.gens[id(mm)] = (mm, ("sweep", time.monotonic(), (sgn, speed), p0))
            else:
                a = self._amount_for(mm, float(self.var_amp.get()))
                self.gens[id(mm)] = (mm, (kind, time.monotonic(), a, p0))
        if self.gens:
            self.log("%s on %d other motor(s) as well" % (kind, len(self.gens)))

    def _stop_others(self):
        for mm, g in list(self.gens.values()):
            mm.sweep_active = False
            mm.set_targets(position_rad=mm.position() or 0.0, velocity_radps=0.0)
        self.gens = {}
        self._stop_group_mirror()

    def _jog(self, sgn):
        """Press-and-hold jog. The target advances at the jog speed while the button is held and the
        spring clamp keeps it a few degrees ahead of the joint; release holds where the joint is.
        A tap shorter than 0.2 s advances the target by one jog-second (a 'nudge') so a click
        still produces a visible move instead of a sub-degree twitch lost in friction."""
        if not self.master_:
            return
        m = self.master_
        if sgn == 0:
            if not self.move_gen or self.move_gen[0] != "jog":
                return
            kind, t0, a, p0 = self.move_gen
            held = time.monotonic() - t0
            self.move_gen = None
            others = list(self.gens.values())
            if held < 0.2:
                goal = p0 + a * 1.0                                    # tap: one second's worth of jog
                self.tv["position_rad"].set(round(self.u_pos(goal), 3))
                self._apply_targets()
                if getattr(self, "_mirror", None):
                    time.sleep(0.05)                                   # the coupled followers mirror the leader's targets at 5 ms: let them take the nudge before the mirror stops (0.8.81)
                self._stop_others()
                for mm, g in others:                                   # a tap nudges the other motors by one jog-second too
                    mm.set_targets(position_rad=g[3] + g[2] * 1.0, velocity_radps=0.0)
                self.log("jog tap: nudged target by %.1f %s to %.2f %s from center" % (self.u_ang(a), self.unit_name, self.u_pos(goal), self.unit_name))
            else:
                self._stop_others()
                self._hold_here()
                p = m.position() or 0.0
                self.log("jog ended after %.1f s: joint at %.2f %s from center (moved %.2f %s)" % (held, self.u_pos(p), self.unit_name, self.u_ang(p - p0), self.unit_name))
            return
        if not (m.status_word & D.SW_OPERATION_ENABLED):
            self._error("Jog", "Enable the drive first"); return
        self.var_mode.set("ACTUATOR_IMPEDANCE")
        self._apply_targets()
        self.move_gen = ("jog", time.monotonic(), sgn * self.u_ang_in(float(self.var_jog.get())), m.position() or 0.0)
        self._start_others("jog", (sgn,))
        self.log("jog %s at %.1f %s/s - hold the button" % ("+" if sgn > 0 else "-", float(self.var_jog.get()), self.unit_name))

    def _start_gen(self, kind):
        if not self.master_:
            return
        if kind is None:
            if self.master_:
                self.master_.sweep_active = False
            self.move_gen = None; self._stop_others(); self._hold_here(); return
        p0 = self.master_.position() or 0.0
        self.var_mode.set("ACTUATOR_IMPEDANCE"); self._apply_targets()
        if kind in ("ramp", "ramp_rel"):
            goal = self.u_pos_in(float(self.var_goto.get())) if kind == "ramp" else p0 + self.u_ang_in(float(self.var_amp.get()))
            speed = self.u_ang_in(abs(float(self.var_goto_v.get()))) or 0.01
            self.move_gen = ("ramp", time.monotonic(), (goal, speed), p0)
            self.log("ramp from %.3f to %.3f rad at %.2f rad/s" % (p0, goal, speed))
            return
        self.move_gen = (kind, time.monotonic(), self.u_ang_in(float(self.var_amp.get())), p0)
        self._start_others(kind, ())

    def _sweep(self, sgn):
        """Slow impedance ramp between the end stops. Target advances at the set speed; the spring
        clamp bounds the torque; a stall records a stop and reverses, a known stop reverses early."""
        if not self.master_:
            return
        m = self.master_
        if sgn == 0:
            m.sweep_active = False
            self.move_gen = None
            self._hold_here()
            self.log("sweep stopped; holding")
            return
        try:
            speed = self.u_ang_in(abs(float(self.var_sweep_v.get())))
        except ValueError:
            speed = 0.0785
        self.lbl_sweep_rate.configure(text="")
        self.var_mode.set("ACTUATOR_IMPEDANCE")
        m.set_mode(D.MODES["ACTUATOR_IMPEDANCE"])
        self.tv["velocity_radps"].set(0.0)
        self._apply_targets()
        p0 = m.position() or 0.0
        m.sweep_active = True
        m._stall_since = None; m.stalled = False
        self.move_gen = ("sweep", time.monotonic(), (sgn, speed), p0)
        self._start_others("sweep", (sgn,))
        self.log("sweep: %.1f deg/min (%.4f rad/s) going %s from %.3f rad" % (dpm, speed, "+" if sgn > 0 else "-", p0))

    def _advance_gen(self, m, gen):
        """One GUI tick of a jog / sine / step / sweep / ramp generator on master m; returns the
        generator to keep, or None when it has finished."""
        kind, t0, a, p0 = gen
        el = time.monotonic() - t0
        if kind == "jog":
            m.set_targets(position_rad=p0 + a * el, velocity_radps=a)
        elif kind == "sine":
            per = max(0.2, float(self.var_per.get()))
            m.set_targets(position_rad=p0 + a * math.sin(2 * math.pi * el / per), velocity_radps=a * 2 * math.pi / per * math.cos(2 * math.pi * el / per))
        elif kind == "step":
            m.set_targets(position_rad=p0 + a)
        elif kind == "sweep":
            sgn, speed = a
            pos = m.position()
            margin = self._amount_for(m, float(self.var_margin.get())) if m is not self.master_ else self.u_ang_in(float(self.var_margin.get()))
            if pos is not None:
                if m.stalled:
                    return self._reverse_sweep(m, "stall", pos, gen)
                if sgn > 0 and m.limit_pos is not None and pos >= m.limit_pos - margin:
                    return self._reverse_sweep(m, "limit", pos, gen)
                if sgn < 0 and m.limit_neg is not None and pos <= m.limit_neg + margin:
                    return self._reverse_sweep(m, "limit", pos, gen)
            m.set_targets(position_rad=p0 + sgn * speed * el, velocity_radps=sgn * speed)
        elif kind == "ramp":
            goal, speed = a
            dist = goal - p0
            travelled = min(abs(dist), speed * el)
            target = p0 + math.copysign(travelled, dist)
            m.set_targets(position_rad=target, velocity_radps=math.copysign(speed, dist) if travelled < abs(dist) else 0.0)
            if travelled >= abs(dist):
                if m is self.master_:
                    self.tv["position_rad"].set(round(self.u_pos(goal), 3))
                    self.log("ramp done: target %.3f %s from center" % (self.u_pos(goal), self.unit_name))
                return None
        return gen

    def _reverse_sweep(self, m, why, pos, gen=None):
        """Reverse a sweep at a stop; returns the new generator (and stores it for the active motor)."""
        gen = gen or self.move_gen
        sgn, speed = gen[2]
        if why == "stall":
            if sgn > 0:
                m.limit_pos = pos
            else:
                m.limit_neg = pos
        self.log("sweep%s: %s at %.3f rad going %s - reversing" % ("" if m is self.master_ else " (%s)" % getattr(m, "bus_name", "?"), "end stop (stall)" if why == "stall" else "known limit", pos, "+" if sgn > 0 else "-"))
        if m is self.master_:
            self.lbl_limits.configure(text=self._limits_text(m))
        m._stall_since = None; m.stalled = False
        new = ("sweep", time.monotonic(), (-sgn, speed), pos)
        if m is self.master_:
            self.move_gen = new
        return new

    def _forget_limits(self):
        if self.master_:
            self.master_.limit_pos = self.master_.limit_neg = None
            self.lbl_limits.configure(text="end stops: not found yet")
            self.log("end-stop positions forgotten")

    def _limits_text(self, m):
        lo = "%.2f %s" % (self.u_pos(m.limit_neg), self.unit_name) if m.limit_neg is not None else "?"
        hi = "%.2f %s" % (self.u_pos(m.limit_pos), self.unit_name) if m.limit_pos is not None else "?"
        span = ("%.2f %s" % (self.u_ang(m.limit_pos - m.limit_neg), self.unit_name)) if (m.limit_pos is not None and m.limit_neg is not None) else "?"
        return "end stops: - %s   + %s   travel %s   (reversing %.2f %s before a known stop)" % (lo, hi, span, float(self.var_margin.get()), self.unit_name)

    def _read_param(self):
        if not self.master_:
            return
        try:
            v = self.master_.read_param(self.var_pname.get())
            if self.var_pname.get().strip() == "mode" and v is not None:
                self.lbl_pval.configure(text="= %d  %s" % (int(v), self._mode_desc().get(int(v), "unnamed mode"))); return
            self.lbl_pval.configure(text="= %s" % ("not found" if v is None else repr(v)))
        except Exception as e:
            self.lbl_pval.configure(text="error: %s" % e)

    def _write_param(self):
        """Developer: write one parameter (0x8001) or service (0x8002) by name, then parameters_updated."""
        if not self.master_:
            return
        name, txt = self.var_pname.get().strip(), self.var_pwrite.get().strip()
        try:
            value = float(txt)
        except ValueError:
            self.lbl_pval.configure(text="value must be a number"); return
        m = self.master_
        try:
            if name in m.params_by_name:
                if m.status_word & D.SW_OPERATION_ENABLED:
                    self._error("Write parameter", "Disable the drive first: parameters are written with the motor off, then parameters_updated applies them."); return
                m.write_param(name, value, commit=True)
                rb = m.read_param(name)
                self.lbl_pval.configure(text="= %r (written, parameters_updated sent)" % rb)
                self.log("parameter %s <- %r, parameters_updated; reads back %r" % (name, value, rb))
            elif name in m.services_by_name:
                if name == "mode":
                    # a mode written here replaces ACTUATOR_IMPEDANCE everywhere the GUI would re-send it (Hold here,
                    # Apply targets, jog, generated moves) until the drive is disabled or the override is cleared with 5
                    iv = int(value)
                    nm = self._mode_names().get(iv, "")
                    if iv not in self._mode_names():
                        self.lbl_pval.configure(text="mode %d is not in this firmware's mode table - refused" % iv); return
                    if nm in ("STEPPER_POSITION", "STEPPER_VELOCITY", "SYS_ID", "ACTUATOR_VELOCITY", "OFF"):
                        self.lbl_pval.configure(text="mode %d %s: not a closed-loop control mode on this firmware - refused (%s)" % (iv, nm, self._mode_desc().get(iv, "")))
                        self.log("mode %d %s refused as an override" % (iv, nm)); return
                    self.impedance_mode_override = None if iv == D.MODES["ACTUATOR_IMPEDANCE"] else iv
                    m.targets.mode = iv
                    m.set_mode(iv)
                    rb = m.read_param("mode")
                    desc = self._mode_desc().get(iv, "unnamed mode")
                    self.lbl_pval.configure(text="mode <- %d, reads back %s: %s%s" % (iv, rb, desc, "" if self.impedance_mode_override is None else "  [override on]"))
                    self.log("mode override: %d (%s); reads back %s - %s" % (iv, self._mode_names().get(iv, "unnamed"), rb, desc))
                    self._load_mode_gains(iv)
                    return
                m.write_service(name, value)
                self.lbl_pval.configure(text="service %s <- %r" % (name, value))
                self.log("service %s <- %r" % (name, value))
            else:
                self.lbl_pval.configure(text="= not found")
        except Exception as e:
            self.lbl_pval.configure(text="error: %s" % e); self.log("write %s failed: %s" % (name, e))

    def _save_params(self):
        """Developer: ask the drive to save its parameters to flash (service save_parameters)."""
        if not self.master_:
            return
        if not messagebox.askyesno("Save parameters", "Write the drive's current parameters to its flash? They then survive a power cycle."):
            return
        try:
            self.master_.write_service("save_parameters", 1)
            self.log("service save_parameters <- 1 (parameters written to the drive's flash)")
            self.lbl_pval.configure(text="save_parameters sent")
        except Exception as e:
            self.lbl_pval.configure(text="error: %s" % e); self.log("save_parameters failed: %s" % e)

    def estop(self):
        try:
            self._series_estop()                                        # an E-stop ends a series of runs, whatever its failed-run setting (0.8.105)
        except Exception:
            pass
        for mo in self.motors:
            try:
                mo["master"].sweep_active = False; mo["master"].estop()
            except Exception:
                pass
        if self.master_ and not self.motors:
            self.master_.sweep_active = False
            self.master_.estop()
        self.move_gen = None; self.gens = {}
        self.log("E-STOP pressed")

    # ------------------------------------------------------------- periodic
    def _error(self, title, msg):
        """Error dialog that is safe to call after the window has started closing."""
        if self.closing:
            return
        try:
            messagebox.showerror(title, msg, parent=self)
        except tk.TclError:
            pass

    STALL_S = 0.3                                                    # a tick later than this is a stall
    GUI_ALIVE_S = 1.5                                                # the drives are kicked from the watcher thread while the GUI's last tick is younger than this (0.8.99)

    def _kick_all(self):
        """Feed every running master's deadman."""
        for b in self.buses:
            bm = b["master"]
            if bm.running:
                bm.kick()
        for mo in self.motors:
            if mo["master"].running and mo["master"] is not mo["bus"]["master"]:
                mo["master"].kick()
        m = self.master_
        if m and m.running and not self.buses:
            m.kick()

    def _start_stall_reporter(self):
        """A thread that watches the GUI's tick (0.8.95): when the next tick is more than STALL_S late it takes the GUI thread's stack
        and, once the GUI runs again, logs how long it stood and where - the line the drives' deadman ("GUI stopped kicking") cannot
        say. One line per stall, at most one every 5 s. Since 0.8.99 the same thread also kicks the drives' deadman every 100 ms
        as long as the GUI's last tick is younger than GUI_ALIVE_S: a GUI that is drawing a track or writing a file for 0.6 s no longer
        E-stops the drives (it did, at the end of every run), while a GUI that is truly gone still stops them within GUI_ALIVE_S plus
        the deadman's 0.5 s."""
        import sys
        import threading
        import traceback
        main = threading.get_ident()
        self._tick_at = time.monotonic()
        def run():
            last_report = 0.0
            while not self.closing:
                time.sleep(0.1)
                try:
                    since = time.monotonic() - self._tick_at
                    if since < self.GUI_ALIVE_S:
                        try:
                            self._kick_all()
                        except Exception:
                            pass
                    if since < self.STALL_S:
                        continue
                    frames = sys._current_frames().get(main)
                    where = traceback.extract_stack(frames)[-6:] if frames is not None else []
                    t_seen = self._tick_at
                    while not self.closing and self._tick_at == t_seen:          # wait for the GUI to come back, feeding the deadman meanwhile
                        if time.monotonic() - t_seen < self.GUI_ALIVE_S:
                            try:
                                self._kick_all()
                            except Exception:
                                pass
                        time.sleep(0.05)
                    stood = self._tick_at - t_seen
                    if time.monotonic() - last_report >= 5.0:
                        last_report = time.monotonic()
                        chain = " <- ".join("%s:%d %s" % (os.path.basename(f.filename), f.lineno, f.name) for f in reversed(where))
                        self.log("GUI stalled %.1f s at %s" % (stood, chain or "?"))
                except Exception:
                    pass
        threading.Thread(target=run, name="stall-reporter", daemon=True).start()

    def _watchdog(self):
        """A second, independent timer: when the _tick chain stops (seen in 0.8.34 after a test's system step ran on the Tk thread) it is
        restarted, the deadman is fed, and the trace says so. Never blocks."""
        if self.closing:
            return
        try:
            n = getattr(self, "_tick_n", 0)
            if n == self._tick_seen:
                from .trace import trace
                trace("watchdog: the tick chain stopped at tick %d - restarting it" % n)
                self.log("display refresh had stopped; restarted")
                self.after(50, self._tick)
            self._tick_seen = n
        except Exception:
            pass
        finally:
            if not self.closing:
                self.after(1000, self._watchdog)

    def _tick(self):
        if self.closing:
            return
        self._tick_n = getattr(self, "_tick_n", 0) + 1
        self._tick_at = time.monotonic()                                 # the stall reporter watches this
        if self._tick_n % 40 == 0:
            from .trace import trace, configure_report
            trace("configure events: " + configure_report())
            mm = self.master_
            trace("tick %d: %d motor(s), master %s, cycles %s, test %s" % (self._tick_n, len(self.motors), "-" if mm is None else getattr(mm, "label", "?"),
                                                                            getattr(mm, "cycles", "-"), "running" if getattr(getattr(self, "engine", None), "running", False) else "-"))
        try:
            self._sync_banner_info()
        except Exception:
            pass
        try:
            self._kick_all()                  # every bus's deadman is fed before anything that can fail (the watcher thread feeds it too, 0.8.99)
            m = self.master_
            self._drain_log()
            self._drain_ui_calls()
            self._refresh_test_progress()
            if m and m.running:
                self._refresh(m)
            if self.motors:
                self._guard_groups()
            if self.motors and self._tick_n % 5 == 0:
                self._refresh_enable_table()
        except Exception as e:
            self.log("display error: %s" % e)
            from .trace import ON as _trace_on, trace
            if _trace_on:
                import traceback
                key = "%s: %s" % (type(e).__name__, e)
                seen = getattr(self, "_tick_errors_seen", set())
                if key not in seen:
                    seen.add(key); self._tick_errors_seen = seen
                    trace("tick raised (first time): " + traceback.format_exc().replace("\n", "\n    "))
        finally:
            if not self.closing:
                self.after(50, self._tick)

    def _drain_log(self):
        while True:
            try:
                line = self.logq.get_nowait()
            except queue.Empty:
                break
            self.txt_log.insert("end", line + "\n"); self.txt_log.see("end")

    def _refresh(self, m):
        t = m.telemetry
        sw = int(t.get("status_word", 0))
        st0 = int(t.get("diag__status_0__x", 0))
        estop = bool(st0 & D.STATUS0_HARDWARE_STO_BIT) if getattr(m, "ctrl_profile", "cia402_pdo") != "sdo_mode" else False
        self.lbl_estop.configure(text="ESTOP ON" if estop else "ESTOP OFF", foreground=BAD if estop else OK)
        self.lbl_estop_diag.configure(
            text="E-stop input: %s" % ("ASSERTED - the drive cannot be enabled" if estop else "CLEAR - the drive can be enabled"),
            foreground=BAD if estop else OK)
        self.btn_fault.state(["!disabled"] if (sw & D.SW_FAULT) else ["disabled"])
        self.lbl_cia.configure(text="state: %s   (phase: %s)" % (D.cia402_state_name(sw), m.enable_phase or "-"),
                               foreground=OK if sw & D.SW_OPERATION_ENABLED else (BAD if sw & D.SW_FAULT else TEXT))
        self.lbl_flags.configure(text="status: %s   mode reported: %s" % (t.get("status_flags", ""), self._mode_names().get(int(t.get("slow:diag__mode", -1)), "-")))
        txt = ("faults: " + t["fault_flags"]) if t.get("fault_flags") else ""
        if t.get("info_flags"):
            txt += ("   " if txt else "") + "info: " + t["info_flags"]
        self.lbl_faults.configure(text=txt, foreground=BAD if t.get("fault_flags") else WARN)
        # absolute sensor, center-relative, and the delta (= the center): '---' until find-center has run
        p = m.position()
        n = int(getattr(self, "active_node", 1) or 1)
        c = self.runner.nodes.get(n) if (hasattr(self, "runner") and self.runner._cal_valid(n)) else None
        un = self.unit_name
        cv = lambda v: v * self._k()
        if p is None or p != p:
            self.lbl_pos.configure(text="abs ---   rel ---   delta ---")
        elif c is None or c.center_rad is None:
            self.lbl_pos.configure(text="abs %+8.2f %s   rel ---   delta ---" % (cv(p), un))
        else:
            self.lbl_pos.configure(text="abs %+8.2f %s   rel %+8.2f %s   delta %+8.2f %s" % (cv(p), un, cv(p - c.center_rad), un, cv(c.center_rad), un))
        if m.link_lost_at is not None:
            self.lbl_cycle.configure(text="LINK LOST %.0f s  (wkc miss %d) - telemetry stale, reconnect from step 1" % (time.monotonic() - m.link_lost_at, m.wkc_misses), foreground=BAD)
            self.lbl_state.configure(text="link lost", foreground=BAD)
        else:
            self.lbl_cycle.configure(text="cycles %d  wkc miss %d  cycle %.0f us" % (m.cycles, m.wkc_misses, m.cycle_jitter_us), foreground=TEXT)
        if m.cycles % 10 == 0:
            w = m.last_wire
            mode_no = int(w.get("control_mode", -1))
            cmd_mode = "%s (%d)" % (self._mode_names().get(mode_no, "unnamed"), mode_no) if mode_no >= 0 else "?"
            if not (sw & D.SW_OPERATION_ENABLED):
                st = "drive not enabled"
            elif self.move_gen:
                st = {"sine": "sine", "step": "step", "ramp": "ramp move", "jog": "jogging", "sweep": "sweeping between end stops"}.get(self.move_gen[0], self.move_gen[0])
            elif mode_no in (5, 7) and w.get("gain__actuator_impedance_kp__fxp_nmprad", 0) == 0:
                st = "floating (Kp = Kd = 0)"
            else:
                st = "holding"
            self.var_mode_show.set("%s  -  %s" % (cmd_mode, st))
        # simulator window: drawn actuator following the live position, in its own window so it stays
        # visible while the Move or Test page is in use (simulator only)
        if self.sim_win is not None and self.sim_win.winfo_exists() and m.cycles % 4 == 0:
            self._sim_sync_views()                       # (the selected motors may have changed)
            self._draw_sim_views()
        # motion generator at the GUI rate (jog / sine / step / ramp / sweep from the Move page)
        if self.move_gen and sw & D.SW_OPERATION_ENABLED:
            kind = self.move_gen[0]
            self.move_gen = self._advance_gen(m, self.move_gen)
            if self.move_gen:
                self.lbl_move.configure(text="%s running: target %.3f %s from center" % (kind, self.u_pos(m.targets.position_rad), self.unit_name))
        # the same generator on the other motors ("All motors")
        for key, (mm, g) in list(self.gens.items()):
            if mm.running and (mm.status_word & D.SW_OPERATION_ENABLED):
                ng = self._advance_gen(mm, g)
                if ng is None:
                    self.gens.pop(key, None)
                else:
                    self.gens[key] = (mm, ng)
            else:
                self.gens.pop(key, None)
                self.log("%s on %s stopped: %s" % (g[0], getattr(mm, "bus_name", "?"), mm.stop_reason or ("link lost" if mm.link_lost_at else "drive left operation-enabled: faults [%s]" % mm.telemetry.get("fault_flags", ""))))
        if self.move_gen and not (sw & D.SW_OPERATION_ENABLED):
            self.log("%s stopped: %s" % (self.move_gen[0], m.stop_reason or ("link lost" if m.link_lost_at else "drive left operation-enabled: faults [%s]" % m.telemetry.get("fault_flags", ""))))
            self.move_gen = None
        if self.step == 4 and m.cycles % 10 == 0:
            w = m.last_wire
            g = lambda k, f="%.3f": (f % w[k]) if k in w else "-"
            r = lambda k, f="%.3f": (f % t[k]) if k in t and isinstance(t[k], float) else str(t.get(k, "-"))
            deg = lambda k, src: ("%.3f" % (self.u_pos(src[k]) if "position" in k else self.u_ang(src[k]))) if k in src and isinstance(src[k], (int, float)) else "-"
            U = self.unit_name
            EU = m.effort_unit
            fmt = ("SENT   mode %-3s cw 0x%04X  pos %s " + U + " from ctr  vel %s " + U + "/s  tau_ff %s " + EU + "  Kp %s  Kd %s\n"
                   "SEEN   mode %s  position %s " + U + " from ctr%s  velocity %s " + U + "/s  effort_des %s " + EU + "  i_des %s A  i_act %s A  vbus %s V\n"
                   "        error = cmd - pos = %s " + U + "  ->  Kp * error = %s " + EU + " expected")
            self.lbl_wire.configure(text=fmt % (
                    (g("control_mode", "%d") if m.ctrl_profile != "sdo_mode" else self._mode_names().get(m.targets.mode, "-")), int(w.get("control_word", 0)), deg("cmd__actuator__position__rad", w), deg("cmd__actuator__velocity__fxp_radps", w),
                    g("cmd__actuator__effort__fxp_nm"), g("gain__actuator_impedance_kp__fxp_nmprad", "%.1f"), g("gain__actuator_impedance_kd__fxp_nmsprad", "%.2f"),
                    (self._mode_names().get(int(t.get("slow:diag__mode", -1)), "-") if m.ctrl_profile != "sdo_mode" else "%s/%s" % (self._mode_names().get(m.sdo_mode_rb, "-"), m.FSM17.get(int(t.get("fsm_state", -1)), "?"))),
                    deg("position_rad", t), (" (PDO saturated, motor-derived)" if t.get("position_saturated") else ""), deg("actuator__velocity__fxp_radps", t),
                    r("actuator__effortDes__fxp"), r("motor__effortDes__a__fxp"), r("motor__effort__a__fxp"),
                    (r("slow:bus_voltage__fxp_v", "%.1f") if m.ctrl_profile != "sdo_mode" else "?"),
                    ("%.3f" % self.u_ang(w.get("cmd__actuator__position__rad", 0) - t.get("position_rad", 0))) if "position_rad" in t else "-",
                    ("%.2f" % (w.get("gain__actuator_impedance_kp__fxp_nmprad", 0) * (w.get("cmd__actuator__position__rad", 0) - t.get("position_rad", 0)))) if "position_rad" in t else "-"))

    # ---------------------------------------------------------------- launch screen hooks
    def start_fleet_link(self):
        """Announce this A2 RCM Shaker on the LAN and answer the fleet (fleetlink.py). Never stops the application from starting."""
        if os.environ.get("AXONDRIVE_NO_FLEET"):
            return
        try:
            from .fleetlink import FleetLink
            from .motion import settings_path
            self.fleet = FleetLink(self, settings_path(), simulate=bool(getattr(self, "simulate", False)))
            self.fleet.start()
        except Exception as e:
            self.fleet = None
            self.log("fleet link not started (%s: %s)" % (type(e).__name__, e))

    def fleet_activity(self):
        """What this A2 RCM Shaker is doing now, for the fleet's live dashboard and alerts (small, plain values only)."""
        from . import axon_defs as D
        masters = [mo["master"] for mo in getattr(self, "motors", [])]
        m = self.master_ if self.master_ is not None else (masters[0] if masters else None)
        act = {"connected": bool(getattr(self, "motors", [])), "motors": len(masters), "mode": getattr(self, "app_mode", ""), "simulator": bool(getattr(self, "simulate", False)),
               "config": os.path.basename(getattr(self.syscfg, "path", "") or ""), "unsaved": bool(getattr(self.syscfg, "dirty", False))}
        if m is not None and getattr(m, "running", False):
            sw = int(getattr(m, "status_word", 0))
            t = getattr(m, "telemetry", {}) or {}
            act.update({"cycles": int(getattr(m, "cycles", 0)), "wkc_miss": int(getattr(m, "wkc_misses", 0)), "enabled": sum(1 for x in masters if x.running and (x.status_word & D.SW_OPERATION_ENABLED)),
                        "estop": bool(int(t.get("diag__status_0__x", 0)) & D.STATUS0_HARDWARE_STO_BIT), "link_lost": getattr(m, "link_lost_at", None) is not None,
                        "faults": str(t.get("fault_flags", "") or "")})
        eng = getattr(self, "engine", None)
        if eng is not None:
            act["test_running"] = bool(getattr(eng, "running", False))
        act["last_test"] = str(getattr(self, "_fleet_last_test", "") or "")
        act["last_result"] = str(getattr(self, "_fleet_last_result", "") or "")
        return act

    def fleet_config_arrived(self, name, path):
        """The fleet sent a configuration: tell the operator; nothing is loaded by itself while motors may be running."""
        self.log("AxonFleet delivered %s - open Robots, Load file ... to use it" % name)
        rf = getattr(self, "robots_frame", None)
        if rf is not None:
            try:
                rf._status("AxonFleet delivered %s. Load file ... to use it." % name, "warn")
            except Exception:
                pass

    def open_settings(self):
        """The Settings window (the launch menu's Settings item): default mode, units, color theme. Not parameters: see appsettings.py."""
        try:
            if self.launch is not None:
                self.launch.show_settings()
                return
            top = getattr(self, "_settings_top", None)
            if top is None or not top.winfo_exists():
                from .gui_settings import SettingsFrame
                top = self._settings_top = tk.Toplevel(self)
                top.title("A2 RCM Shaker Settings"); top.geometry("860x560")
                self._settings_frame = SettingsFrame(top, self); self._settings_frame.pack(fill="both", expand=True)
            top.deiconify(); top.lift(); self._settings_frame.refresh()
        except Exception as e:
            self.log("the Settings window could not be opened (%s: %s)" % (type(e).__name__, e))

    def apply_setting(self, key, value):
        """A setting changed in the Settings window: the units take effect at once; the default mode and the theme at the next start."""
        if key == "units":
            self.units = value
        elif key == "units_linear":
            self.units_linear = value
        if key in ("units", "units_linear"):
            try:
                self._apply_units()
            except Exception as e:
                self.log("the units could not be applied at once (%s: %s); they apply at the next start" % (type(e).__name__, e))

    def restart_app(self):
        """Start A2 RCM Shaker again with the same arguments (for the theme). Not while a test runs or a drive is enabled."""
        busy = bool(getattr(getattr(self, "engine", None), "running", False)) or any(
            m["master"].running and (m["master"].status_word & D.SW_OPERATION_ENABLED) for m in getattr(self, "motors", []))
        if busy:
            messagebox.showwarning("Restart", "A test is running or a drive is enabled. Stop and disable first, then restart.")
            return False
        if not messagebox.askyesno("Restart", "Restart A2 RCM Shaker now? The connection is closed and the motors are de-energized."):
            return False
        self.restart_requested = True
        self._on_close()
        return True

    def open_help(self, topic=None, query=None):
        """The Help window (the launch menu's Help item, and F1). Inside the launch frame it is a window like the application's;
        without a launch screen (--direct) it is a window of its own. topic: a topic id to open at; query: words to search for."""
        try:
            if self.launch is not None:
                self.launch.show_help(topic, query)
                return
            top = getattr(self, "_help_top", None)
            if top is None or not top.winfo_exists():
                from .gui_help import HelpFrame
                top = self._help_top = tk.Toplevel(self)
                top.title("A2 RCM Shaker Help")
                top.geometry("1100x760")
                self._help_frame = HelpFrame(top, self)
                self._help_frame.pack(fill="both", expand=True, padx=8, pady=8)
            if topic:
                self._help_frame.show_topic(topic)
            if query:
                self._help_frame.var_q.set(query)
            top.deiconify()
            top.lift()
            top.focus_force()
        except Exception as e:
            self.log("help could not open (%s)" % e)

    def _on_f1(self, _e=None):
        """F1: the help topic for the page being worked on (Connect ... Parameters)."""
        try:
            from . import helpsys
            tid = helpsys.load().context_topic(self.step)
        except Exception:
            tid = None
        self.open_help(tid)
        return "break"

    def open_app(self, mode, page=None):
        """Launch screen: Configure (developer) and Test (user) show the application in that mode. page: the page to show (the menu's
        Configure passes the Robots page, where the work of a session starts)."""
        if not self.simulate:
            mode = "user"                         # A2_RCM_Shaker: the program always shows the Test, Monitor and sensor pages (see gui_test.py)
        self.app_mode = mode
        self.btn_mode.configure(text="Mode: %s" % mode.capitalize())
        self._apply_mode()
        if page is not None:
            self.goto(page)                       # the page first, while the window is still behind the backdrop: it comes up finished (0.8.109)
        if self.launch is not None:
            self.launch.show_window("configure" if mode == "developer" else "test")

    def status_snapshot(self):
        """What the launch screen's status panel shows: the same texts and colours as the top row."""
        def lab(w):
            try:
                return (str(w.cget("text")), str(w.cget("foreground")))
            except tk.TclError:
                return ("", "")
        connected, conn_text = self._connection_summary()
        cstate = self._connection_state()[0]
        try:
            return {"state": lab(self.lbl_state), "cycle": lab(self.lbl_cycle),
                    "pos": str(self.lbl_pos.cget("text")), "estop": lab(self.lbl_estop),
                    "connected": connected, "conn_text": conn_text, "conn_state": cstate}
        except AttributeError:                    # the window is still being built
            return {"state": ("no bus", ""), "cycle": ("", ""), "pos": "", "estop": ("ESTOP ?", ""),
                    "connected": False, "conn_text": conn_text, "conn_state": cstate}

    def _connection_state(self):
        """(state, text) for the launch frame's top bar. state: 'connected' (a bus is open: the text says how many motors are running), 'connecting'
        (a connect is under way), 'lost' (the master reports the link lost) or 'disconnected'."""
        try:
            if self._connecting:
                return "connecting", "Connecting ..."
            masters = [mo["master"] for mo in self.motors] or [b["master"] for b in self.buses]
            if any(getattr(m, "link_lost_at", None) is not None for m in masters):
                return "lost", "Link lost"
            if self.motors:
                n = len(self.motors)
                return "connected", "Connected - %d motor%s" % (n, "" if n == 1 else "s")
            if self.buses:
                n = len(self.buses)
                return "connected", "Connected - %d bus%s" % (n, "" if n == 1 else "es")
        except Exception:
            pass
        return "disconnected", "Disconnected"

    def _connection_summary(self):
        """(connected, text) for the launch frame's top bar: Connected when a bus is open (with how many motors are running),
        Disconnected otherwise, Connecting ... while a connect runs, and Link lost when the master reports it."""
        state, text = self._connection_state()
        return state == "connected", text

    def show_connect(self):
        """Open Configure on the Connection page."""
        self.open_app("developer")
        self.goto(0)

    def toggle_connection(self):
        """The top bar's button: Disconnect when a bus is open, Connect when nothing is (or the link was lost)."""
        state = self._connection_state()[0]
        if state == "connecting":
            return
        if state == "connected":
            self.disconnect()
        else:
            self.connect_from_bar()

    def connect_from_bar(self):
        """Connect on the interfaces ticked on the Connection page (wired ports are ticked by default; the simulator's buses with --sim).
        With none ticked the Connection page opens so they can be chosen."""
        if self.var_sim.get() and not any(v.get() for v in self.if_vars.values()):
            self.show_connect()
            self.lbl_connect.configure(text="tick the interfaces, then press Connect", foreground=WARN)
            self.log("connect: no interface is ticked; tick them on the Connection page")
            return False
        self._open()                               # reconnects too: it brings any open motor to rest first
        return True

    def disconnect(self):
        """Bring every motor to rest (soft release, drive disabled), stop the cyclic exchanges, close every bus and clear what the
        Connection, Select and Enable pages showed. Asks first when a drive is enabled. Returns True when it disconnected."""
        masters = [mo["master"] for mo in self.motors] + [b["master"] for b in self.buses]
        if not masters and self.master_ is None:
            return False
        live = [m for m in {id(m): m for m in masters}.values()
                if getattr(m, "running", False) and (getattr(m, "status_word", 0) & D.SW_OPERATION_ENABLED) and getattr(m, "link_lost_at", None) is None]
        test_running = bool(getattr(getattr(self, "engine", None), "running", False))
        if (live or test_running) and not messagebox.askyesno(
                "Disconnect", ("A test is running: disconnecting stops it (the result is saved as ABORTED).\n\n" if test_running else "") +
                ("%d drive%s enabled.\n\nDisconnecting brings %s to rest (a soft release) and turns %s off, then closes the bus%s.\n\n" % (
                    len(live), " is" if len(live) == 1 else "s are", "it" if len(live) == 1 else "them", "it" if len(live) == 1 else "them",
                    "" if len(self.buses) == 1 else "es") if live else "") + "Disconnect?", parent=self):
            return False
        self.deenergize("disconnect")
        self._connection_cleared()
        self.log("disconnected")
        return True

    def _connection_cleared(self):
        """The pages after a disconnect: no motors, no tabs, no tables, the system line back to empty (unsaved configuration changes are kept)."""
        self._close_sim_window()
        self.select_rows = []
        for tab in self.node_tabs.tabs():
            self.node_tabs.forget(tab)
        self.tree_slaves.delete(*self.tree_slaves.get_children())
        self.tree_nodes.delete(*self.tree_nodes.get_children())
        self._fill_motor_strips()
        if hasattr(self, "tree_motors"):
            self._refresh_enable_table(force=True)
        self.lbl_state.configure(text="no bus", foreground=WARN)
        self.lbl_connect.configure(text="disconnected", foreground=MUTED)
        self.btn_rescan.state(["disabled"])
        if hasattr(self, "lbl_select_status"):
            self.lbl_select_status.configure(text="")
        if not self.syscfg.dirty:
            self.syscfg = SystemConfig()          # nothing is found any more; a configuration with unsaved changes stays so it can be saved
        self._group_armed = {}
        try:
            self._rebuild_name_rows()
            self._syscfg_status()
            self._refresh_node_choices()
        except Exception:
            pass
        self.goto(self.step)                      # the page that is showing redraws itself (Robots, Overview, ...)

    def _on_close(self):
        self.closing = True
        try:
            from . import trace as _trace
            _trace.QUIET = True                              # the orderly close takes seconds on purpose; the stall watcher stays quiet
        except Exception:
            pass
        if getattr(self, "fleet", None) is not None:
            try:
                self.fleet.stop()
            except Exception:
                pass
        self._close_sim_window(destroy=True)
        try:
            lx = getattr(self, "livox", None)                         # the lidar's sockets and, with --sim, the simulated lidar (0.8.101)
            if lx is not None:
                lx.shutdown()
        except Exception:
            pass
        try:
            from .gui_monitor_panel import stop_recorders
            stop_recorders(self)                                     # the IMU recordings (0.8.79)
        except Exception:
            pass
        self.deenergize("application closing")
        try:
            self.destroy()
        except tk.TclError:
            pass

    def deenergize(self, why="exit"):
        """Bring every motor to a de-energized state before the masters go away: abort any test,
        cancel motion, send the CiA 402 disable (voltage off, mode OFF) on each bus, wait for the
        firmware to confirm, then stop the cyclic exchanges and close the buses. Safe to call twice."""
        masters = []
        for mo in getattr(self, "motors", []):
            if mo["master"] not in masters:
                masters.append(mo["master"])
        for b in getattr(self, "buses", []):
            if b["master"] not in masters:
                masters.append(b["master"])
        if self.master_ is not None and self.master_ not in masters:
            masters.append(self.master_)
        live = [m for m in masters if m.running and (m.status_word & D.SW_OPERATION_ENABLED) and m.link_lost_at is None]
        if live and hasattr(self, "runner"):
            try:
                if hasattr(self, "engine") and self.engine.running:
                    self.engine.stop()
                params = [(m, self._release_params(m)) for m in live]
                self.log("%s: soft release of %d motor(s) before closing" % (why, len(live)))
                for n in self.runner.soft_release_many(params):    # synchronous: the window waits for the joints to rest
                    print("axondrive: %s" % n)
            except Exception as e:
                print("axondrive: soft release failed (%s); disabling" % e)
        self.master_ = None; self.motors = []; self.buses = []
        self.move_gen = None; self.gens = {}
        for m in masters:
            self._deenergize_one(m, why)

    def _deenergize_one(self, m, why):
        if m is None:
            return
        try:
            if hasattr(self, "engine") and self.engine.running:
                self.engine.stop()
            self.move_gen = None
            m.sweep_active = False
            m.targets = type(m.targets)()           # zero every target
            m.disable()                             # CW 0x0000 + mode OFF
            t0 = time.monotonic()
            while time.monotonic() - t0 < 1.5 and m.running:
                m.kick()
                if m.motor_confirmed_off():
                    break
                time.sleep(0.02)
            disabled = m.motor_confirmed_off()
            axons = [sl for sl in (getattr(m, "slaves", None) or []) if getattr(sl, "is_axon", False)]
            if not axons or not m.running:
                print("axondrive: %s - %s: no motor on this bus" % (why, getattr(m, "bus_name", "") or ""))
            else:
                print("axondrive: %s - %s motor %s" % (why, getattr(m, "bus_name", "") or "", "de-energized (confirmed)" if disabled else "disable sent, not confirmed"))
            time.sleep(0.1)                          # a few more cycles carrying the disable
        except Exception as e:
            print("axondrive: de-energize on %s failed: %s" % (why, e))
        finally:
            try:
                m.stop()
            except Exception:
                pass


def main(argv=None):
    """Run the GUI behind the launch screen; whatever ends the process, the motor is de-energized on the way out.
    --direct leaves the launch screen out. There is no --sim: the simulated motors, IMU and lidar are unit-test code (simulation/)."""
    argv = sys.argv[1:] if argv is None else argv
    app = AxonGui(simulate=False, launcher="--direct" not in argv)           # A2_RCM_Shaker runs on hardware only: no simulation mode
    if "--direct" in argv:
        app.open_app("user")                                                 # no launch screen: straight to the Test page, in the one mode there is
    from .trace import ON as _trace_on, count_configure
    if _trace_on:
        app.bind_all("<Configure>", count_configure, add="+")      # TRACE: which widgets keep re-laying out (a layout that never settles)
    app.after(500, app.start_fleet_link)
    import signal
    signal.signal(signal.SIGINT, lambda *a: app.after(0, app._on_close))      # Ctrl-C in the terminal
    signal.signal(signal.SIGTERM, lambda *a: app.after(0, app._on_close))
    try:
        app.mainloop()
    finally:
        app.deenergize("process exit")
    if getattr(app, "restart_requested", False):                       # Settings: Restart now (the theme)
        os.execv(sys.executable, [sys.executable] + sys.argv)
