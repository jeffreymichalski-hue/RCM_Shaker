"""Test page, saved-move library, move editor, move calculator and test builder for A2 RCM Shaker.
Built as mix-in methods on the AxonGui class so gui.py stays readable."""
import math
import os
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

from . import axon_defs as D
from .motion import Move, KINDS, MOTOR_TYPES, ActuatorModel, estimate, load_nodes, load_settings, save_settings
from .syscfg import default_gains
from .testplan import Test, Step, Dut, TestEngine, OPS, TEST_TYPES
from .runner import MotionRunner
from .gui_monitor_panel import imu_key as IMK

from .theme import OK, BAD, WARN, ACCENT, MUTED, FIELD
from . import theme as T
from . import appsettings as _AS


SETUP_HINTS = (                                                                    # 0.8.119: a failed setup step, in the operator's words
    ("imu_connect", "Check the VN-100: its USB cable plugged in at both ends. Then press Test Next DUT or Run."),
    ("lidar_connect", "Check the lidar: powered on and its Ethernet cable in. Then press Test Next DUT or Run."),
    ("system", "Check the motors: power on and the EtherCAT cables in. Then press Test Next DUT or Run."),
    ("imu_zero", "Check that the IMU is connected and the robot is still. Then press Test Next DUT or Run."),
)


def setup_hint(label, detail=""):
    """What to check when this failed result row is a setup step (connecting an IMU, the lidar or the motors), or ""."""
    lab = str(label or "").strip().lower()
    if "ESTOP" in str(detail or "") or "E-stop" in str(detail or ""):                    # 0.8.121
        return "The E-stop is engaged. Release it (or power its circuit), then press Test Next DUT or Run."
    if "link to this motor is lost" in str(detail or ""):
        return "Check the motors: power on and the EtherCAT cables in. Then press Test Next DUT or Run."
    if lab.startswith("system") and "could not open interface" in str(detail or ""):     # 0.8.120: a permission, not a cable
        return "A2 RCM Shaker is not allowed to open the network ports. See the status log (Show Report) for the one command that grants it, then restart A2 RCM Shaker."
    for op, hint in SETUP_HINTS:
        if lab.startswith(op):
            return hint
    return ""


class TestPagesMixin:
    # ------------------------------------------------------------------ setup
    def _init_test_support(self):
        self.moves = Move.load_all()
        self.tests = Test.load_all()
        self.runner = MotionRunner(self.get_master, self._make_master_for_runner, self.log)
        self.engine = TestEngine(lambda: self.master_, self.runner, self.log, group_of=self._group_of_node, system_setup=self._system_setup_from_test, imu_zero=self._imu_zero_from_test, monitor=self._monitor_from_test, lidar_connect=self._lidar_connect_from_test, imu_connect=self._imu_connect_from_test,
                                 imu_track_clear=self._imu_track_clear_from_test, metrics=self._metrics_from_test,
                                 imu_track_save=self._imu_track_save_from_test)
        self.engine.node_params = self._node_params      # steps inherit each motor's saved home set, gravity ff and mode-5 gains
        # A2_RCM_Shaker: the program is always in user mode (Test, Monitor, the sensor pages). The developer pages still exist in the code for
        # the unit tests, which build the window with simulate=True; run_a2_rcm_shaker.py never does (there is no --sim).
        self.app_mode = "developer" if getattr(self, "simulate", False) else "user"
        self._results_shown_for = None
        self._rec_for = None

    def _make_master_for_runner(self):
        """connect primitive: build a master with the backend chosen on the Connection page."""
        from .master import AxonMaster, PysoemBackend, sim_backend
        if self.buses:                     # the GUI already opened the buses: the first one is node 1
            return self.buses[0]["master"]
        if self.master_:
            try:
                self.master_.stop()
            except Exception:
                pass
        name = self.ifname or next((n for n, v in self.if_vars.items() if v.get()), None) or self._native_ethernet(self.adapters)
        backend = self._backend_for(name) if name else sim_backend()
        self.master_ = AxonMaster(backend, log=self.log); self.master_.bus_name = name or "sim"
        return self.master_

    # ------------------------------------------------------------------ mode toggle
    def _toggle_mode(self):
        self.app_mode = ("user" if self.app_mode == "developer" else "developer") if getattr(self, "simulate", False) else "user"   # the program: nothing to toggle to
        self.btn_mode.configure(text="Mode: %s" % self.app_mode.capitalize())
        self._apply_mode()

    def _apply_mode(self):
        """User mode shows only Test and Monitor; developer mode shows every page and the editing buttons."""
        dev = self.app_mode == "developer"
        self.sidebar.set_mode(dev)          # user mode lists Test and Monitor only
        for w in getattr(self, "dev_only_widgets", []):
            if dev:
                w.pack(side="left", padx=4, before=self.lbl_test_outcome)
            else:
                w.pack_forget()
        for w in getattr(self, "dev_only_move_widgets", []):
            if dev:
                w.pack(anchor="w", fill="x", pady=6)
            else:
                w.pack_forget()
        row = getattr(self, "dev_only_monitor_row", None)      # the parameter Write row on the Monitor page
        if row is not None:
            if dev:
                row.pack(anchor="w", fill="x", pady=(4, 0))
            else:
                row.pack_forget()
        if not dev and self.step not in (5, 6):
            self.goto(5)
        if getattr(self, "launch", None) is None:                # no launch frame (--direct): the banner follows the Mode button itself
            self.set_banner_title("Configure" if dev else "Test")
        if getattr(self, "launch", None) is not None:           # the launch frame's title and top bar follow the mode
            self.launch.mode_changed(self.app_mode)

    # ------------------------------------------------------------------ Test page
    def _p_test(self):
        f = self._panel("6  Test")
        bar = ttk.Frame(f); bar.pack(anchor="w", fill="x")
        ttk.Button(bar, text="Run", style="BigGreen.TButton", width=10, command=self._run_test).pack(side="left")
        self.btn_test_stop = ttk.Button(bar, text="Stop", style="Red.TButton", width=10, command=self._stop_test, state="disabled")
        self.btn_test_stop.pack(side="left", padx=6)
        ttk.Button(bar, text="Refresh", command=self._refresh_tests).pack(side="left", padx=4)
        self.dev_only_widgets = []
        for txt, cmd in (("New", self._new_test), ("Edit", self._edit_test), ("Delete", self._delete_test)):
            b = ttk.Button(bar, text=txt, command=cmd); b.pack(side="left", padx=4); self.dev_only_widgets.append(b)
        for txt, cmd, pad in (("Import ...", self._import_test, (12, 4)), ("Export ...", self._export_test, 4)):
            b = ttk.Button(bar, text=txt, command=cmd); b.pack(side="left", padx=pad)
            self.dev_only_widgets.append(b)       # A2_RCM_Shaker: the test comes from AxonDrive (tools/import_from_axondrive.py), not from this page
        self.row_test_bar = bar
        self.lbl_test_outcome = ttk.Label(bar, text="", font=("TkDefaultFont", 12, "bold")); self.lbl_test_outcome.pack(side="left", padx=16)
        srow = ttk.Frame(f); srow.pack(anchor="w", fill="x", pady=(6, 0))             # search the list of tests
        ttk.Label(srow, text="Search").pack(side="left")
        self.var_test_q = tk.StringVar()
        ent = ttk.Entry(srow, textvariable=self.var_test_q, width=34); ent.pack(side="left", padx=6)
        ent.bind("<Escape>", lambda e: self.var_test_q.set(""))
        ttk.Button(srow, text="Clear", width=6, command=lambda: self.var_test_q.set("")).pack(side="left")
        self.lbl_test_count = ttk.Label(srow, text="", foreground=MUTED); self.lbl_test_count.pack(side="left", padx=10)
        self.var_test_q.trace_add("write", lambda *a: self._fill_tests())
        cols = (("id", "TEST ID", 140), ("name", "NAME", 240), ("dut", "DUT / P/N", 170), ("type", "TYPE", 90), ("steps", "STEPS", 55), ("motors", "MOTORS", 150), ("notes", "DESCRIPTION", 400))
        # 0.8.111: the tests under headings - the FRU and joint each moves (Torso > Waist yaw), bench tests of one actuator after them.
        # The first column holds a heading's triangle (click it to fold the heading) and its name.
        tf = ttk.Frame(f); tf.pack(anchor="w", fill="x", pady=6)                        # 0.8.112: with a scrollbar
        self.tree_tests = ttk.Treeview(tf, columns=[c[0] for c in cols], show="tree headings", height=12, selectmode="browse")
        self.tree_tests.heading("#0", text="FRU  >  JOINT", anchor="w"); self.tree_tests.column("#0", width=340, anchor="w", stretch=False)
        for k, h, w in cols:
            self.tree_tests.heading(k, text=h, anchor="center"); self.tree_tests.column(k, width=w, anchor="center" if k not in ("name", "notes") else "w")
        self.tree_tests.tag_configure("group", font=("TkDefaultFont", 10, "bold"))
        sb_t = ttk.Scrollbar(tf, orient="vertical", command=self.tree_tests.yview); self.tree_tests.configure(yscrollcommand=sb_t.set)
        sb_t.pack(side="right", fill="y"); self.tree_tests.pack(side="left", fill="x", expand=True)
        self._testgroups_closed = set()
        ttk.Label(f, text="Progress", style="Big.TLabel").pack(anchor="w")
        pc = (("n", "#", 40), ("step", "STEP", 360), ("status", "STATUS", 90), ("detail", "DETAIL", 620))
        pf = ttk.Frame(f); pf.pack(anchor="w", fill="both", expand=True)                  # 0.8.112: with a scrollbar
        self.tree_prog = ttk.Treeview(pf, columns=[c[0] for c in pc], show="headings", height=10)
        for k, h, w in pc:
            self.tree_prog.heading(k, text=h, anchor="center"); self.tree_prog.column(k, width=w, anchor="center" if k in ("n", "status") else "w")
        self.tree_prog.tag_configure("pass", foreground=OK); self.tree_prog.tag_configure("fail", foreground=BAD)
        self.tree_prog.tag_configure("running", foreground=ACCENT); self.tree_prog.tag_configure("skipped", foreground=MUTED); self.tree_prog.tag_configure("aborted", foreground=WARN)
        sb_p = ttk.Scrollbar(pf, orient="vertical", command=self.tree_prog.yview); self.tree_prog.configure(yscrollcommand=sb_p.set)
        sb_p.pack(side="right", fill="y"); self.tree_prog.pack(side="left", fill="both", expand=True)
        self._refresh_tests()
        return f

    def _refresh_tests(self):
        if self.result_up():
            return
        self.tests = Test.load_all(); self.moves = Move.load_all()
        self._fill_tests()

    def _fill_tests(self):
        """The test table: every test whose id, name, DUT, type or description contains all the words in the Search box, under the
        heading of the FRU and joint it moves (testgroups.grouped; 0.8.111). A heading's row is "grp:<key>": it is not a test."""
        from .search import matches
        from . import testgroups as TG
        q = self.var_test_q.get() if hasattr(self, "var_test_q") else ""
        keep = self.tree_tests.selection()
        closed = getattr(self, "_testgroups_closed", None)
        if closed is None:
            closed = self._testgroups_closed = set()
        for g in self.tree_tests.get_children():                    # which headings the user folded
            if str(g).startswith("grp:"):
                try:
                    (closed.discard if self.tree_tests.item(g, "open") else closed.add)(g)
                except Exception:
                    pass
        self.tree_tests.delete(*self.tree_tests.get_children())
        shown = 0
        want = []
        for t in self.tests.values():
            dut = ("%s %s%s" % (t.dut.name, t.dut.part_number, " (S/N)" if t.dut.require_serial else "")).strip()
            if matches(q, t.test_id, t.name, dut, t.type, t.description):
                want.append(t)
        try:
            groups = TG.grouped(want, getattr(self, "moves", None))
        except Exception as e:
            self.log("tests are listed without headings: %s" % e)
            groups = [("all", "Tests", want)]
        for key, label, tests in groups:
            gid = "grp:" + key
            self.tree_tests.insert("", "end", iid=gid, text="%s   (%d)" % (label, len(tests)), values=("", "", "", "", "", "", ""), open=(gid not in closed) or bool(q), tags=("group",))
            for t in tests:
                dut = ("%s %s%s" % (t.dut.name, t.dut.part_number, " (S/N)" if t.dut.require_serial else "")).strip()
                self.tree_tests.insert(gid, "end", iid=t.test_id, values=(t.test_id, t.name, dut, t.type, len(t.steps), self._test_motors(t), t.description[:120]))
                shown += 1
        if keep and not str(keep[0]).startswith("grp:") and self.tree_tests.exists(keep[0]):
            self.tree_tests.selection_set(keep[0])                  # the chosen test stays chosen while it is still listed
        if hasattr(self, "lbl_test_count"):
            self.lbl_test_count.configure(text=("%d of %d tests" % (shown, len(self.tests))) if (q or shown != len(self.tests)) else "%d tests" % len(self.tests))

    def _test_motors(self, t):
        """The MOTORS column (0.8.112): the motors the test runs, from its system configuration - "MR_003", "ML_001, ML_002" - and for a
        bench test, which has none, the node it addresses and the type its moves are for: "node 1 (rotary)"."""
        try:
            from . import testgroups as TG
            inf = TG.info(t, getattr(self, "moves", None))
            if inf["motors"]:
                return ", ".join(inf["motors"])
            nodes = sorted({s.node for s in t.steps if s.op not in TG.NO_MOTOR_OPS and isinstance(s.node, int)})
            kind = " (%s)" % " + ".join(inf["types"]) if inf["types"] else ""
            return ("node %s%s" % (", ".join(str(n) for n in nodes), kind)) if nodes else "-"
        except Exception:
            return "-"

    def edit_test(self, test_id):
        """Choose a test in the Test page's list and open its editor, as Edit does (the sidebar's Motors > motor > test and
        FRU-Joints > FRU > joint > test, 0.8.111). False when there is no such test."""
        if test_id not in getattr(self, "tests", {}):
            self._refresh_tests()
        t = self.tests.get(test_id)
        if t is None:
            return False
        if hasattr(self, "var_test_q") and self.var_test_q.get():
            self.var_test_q.set("")                                  # the whole list, so the test is in it
        if self.tree_tests.exists(test_id):
            try:
                self.tree_tests.item(self.tree_tests.parent(test_id), open=True)
            except Exception:
                pass
            self.tree_tests.selection_set(test_id)
            try:
                self.tree_tests.see(test_id)
            except Exception:
                pass
        self._test_editor(t)
        return True

    def _selected_test(self):
        sel = self.tree_tests.selection()
        return self.tests.get(sel[0]) if sel else None

    def _run_test(self):
        if self.result_up():
            return
        self._hide_result_screen()
        t = self._selected_test()
        if not t:
            self._error("Run test", "Select a test in the list"); return
        if t.dut.require_serial:
            self._dut_dialog(t)          # continues in _start_series when RUN Test is pressed
            return
        self._start_series(t, "")

    def _dut_dialog(self, t):
        """AESCANS-style DUT entry: DUT name and part number shown, serial number typed or scanned,
        Cancel / RUN Test. A barcode scanner types the serial and sends Enter, which also runs. The last serial is filled in and
        selected (0.8.97): Enter runs the same unit again, a scan or a typed serial replaces it."""
        w = tk.Toplevel(self); w.title("DUT serial number"); w.transient(self); w.resizable(False, False)
        w.geometry("+%d+%d" % (self.winfo_rootx() + 300, self.winfo_rooty() + 220))
        f = ttk.Frame(w, padding=16); f.pack(fill="both", expand=True)
        try:
            self._barcode_img = tk.PhotoImage(file=self._asset("barcode_2d.png"))
            tk.Label(f, image=self._barcode_img).grid(row=0, column=0, rowspan=5, padx=(0, 20), sticky="n")
        except Exception:
            pass
        ttk.Label(f, text="Scan or type the DUT serial number", font=("TkDefaultFont", 13, "bold")).grid(row=0, column=1, columnspan=2, sticky="w", pady=(0, 10))
        ttk.Label(f, text="Test").grid(row=1, column=1, sticky="w"); ttk.Label(f, text="%s  %s" % (t.test_id, t.name)).grid(row=1, column=2, sticky="w", padx=8)
        ttk.Label(f, text="DUT").grid(row=2, column=1, sticky="w"); ttk.Label(f, text=t.dut.name or "-", font=("TkDefaultFont", 10, "bold")).grid(row=2, column=2, sticky="w", padx=8)
        ttk.Label(f, text="Part number").grid(row=3, column=1, sticky="w"); ttk.Label(f, text=t.dut.part_number or "-", font=("TkFixedFont", 11, "bold")).grid(row=3, column=2, sticky="w", padx=8)
        ttk.Label(f, text="Serial number").grid(row=4, column=1, sticky="w", pady=(8, 0))
        v_sn = tk.StringVar(value=getattr(self, "dut_serial", "") or "")                     # 0.8.97: the last serial, ready for another run of the same unit
        e = ttk.Entry(f, textvariable=v_sn, width=32, font=("TkFixedFont", 13)); e.grid(row=4, column=2, sticky="w", padx=8, pady=(8, 0))
        if v_sn.get():
            try:
                e.selection_range(0, "end"); e.icursor("end")                                    # selected: a scan or a new serial typed replaces it, Enter keeps it
            except Exception:
                pass
        # 0.8.105: Run # - how many times to run the test on this DUT, one after the other, with nobody at the screen. 1 unless changed.
        ttk.Label(f, text="Run #").grid(row=5, column=1, sticky="w", pady=(8, 0))
        rf = ttk.Frame(f); rf.grid(row=5, column=2, sticky="w", padx=8, pady=(8, 0))
        v_runs = tk.StringVar(value="1")
        sp = ttk.Spinbox(rf, from_=1, to=self.SERIES_MAX, textvariable=v_runs, width=6, font=("TkFixedFont", 13)); sp.pack(side="left")
        ttk.Label(rf, text="times in a row on this DUT", foreground=MUTED).pack(side="left", padx=8)
        v_stop = tk.BooleanVar(value=True)
        ttk.Checkbutton(f, text="stop the series at the first run that does not pass", variable=v_stop).grid(row=6, column=2, sticky="w", padx=8)
        lbl_err = ttk.Label(f, text="", foreground=BAD); lbl_err.grid(row=7, column=1, columnspan=2, sticky="w", pady=(4, 0))
        def go(*a):
            sn = v_sn.get().strip()
            if not sn:
                lbl_err.configure(text="a serial number is required for this test"); e.focus_set(); return
            try:
                runs = int(str(v_runs.get()).strip() or "1")
            except ValueError:
                runs = 0
            if not 1 <= runs <= self.SERIES_MAX:
                lbl_err.configure(text="Run # is a whole number from 1 to %d" % self.SERIES_MAX); sp.focus_set(); return
            w.grab_release(); w.destroy()
            self._start_series(t, sn, runs, bool(v_stop.get()))
        btns = ttk.Frame(f); btns.grid(row=8, column=0, columnspan=3, pady=(16, 0), sticky="ew")
        ttk.Button(btns, text="Cancel", width=12, command=lambda: (w.grab_release(), w.destroy())).pack(side="left")
        ttk.Button(btns, text="RUN Test", style="BigGreen.TButton", width=14, command=go).pack(side="right")
        e.bind("<Return>", go); sp.bind("<Return>", go)
        w.protocol("WM_DELETE_WINDOW", lambda: (w.grab_release(), w.destroy()))
        w.grab_set(); e.focus_set()

    # ---- a series (0.8.105): the same test Run # times in a row on one DUT, for reliability runs with nobody at the screen. Every run
    # is a run like any other - its own folder, report, logs, fleet result. Between runs no result screen is shown: the next run starts
    # SERIES_GAP_S after the last one ended. The series ends after its last run, at Stop / E-stop (ABORTED), when a run cannot start,
    # and - unless the box in the dialog is cleared - at the first run that does not pass; then the result screen shows that run and
    # the series' count.
    SERIES_MAX = 100000
    SERIES_GAP_S = 3.0

    def _start_series(self, t, serial, runs=1, stop_on_fail=True):
        self._series = {"test": t, "serial": serial, "total": int(runs), "done": 0, "pass": 0, "fail": 0, "stop_on_fail": bool(stop_on_fail), "t0": time.time(),
                        "after": None, "failed_runs": []} if int(runs) > 1 else None
        if self._series:
            self.log("series: %s on %s, %d runs in a row%s" % (t.test_id, serial or "the DUT", int(runs), "; stops at the first run that does not pass" if stop_on_fail else "; runs on after a failed run"))
        self._start_test(t, serial)
        if self._series and not self.engine.running:                              # the first run could not start: no series
            self._series = None

    def _series_text(self):
        """One line on where the series stands, "" when no series is on."""
        sr = getattr(self, "_series", None)
        if not sr:
            return ""
        return "run %d of %d   %d PASS, %d not passed%s" % (min(sr["done"] + (1 if self.engine.running else 0), sr["total"]), sr["total"], sr["pass"], sr["fail"],
                                                          ("   (runs %s)" % ", ".join(str(n) for n in sr["failed_runs"][:12])) if sr["failed_runs"] else "")

    def _series_after_run(self):
        """A run of the series has ended and its files are written (Tk thread). True when another run follows - the result screen
        is then not shown - False when the series is over (or none is on)."""
        sr = getattr(self, "_series", None)
        if not sr:
            return False
        out = str(self.engine.outcome or "")
        sr["done"] += 1
        if out == "PASS":
            sr["pass"] += 1
        else:
            sr["fail"] += 1; sr["failed_runs"].append(sr["done"])
        self.log("series: run %d of %d %s (%.1f s)   so far %d PASS, %d not passed" % (sr["done"], sr["total"], out, self.engine.duration_s, sr["pass"], sr["fail"]))
        more = sr["done"] < sr["total"] and out != "ABORTED" and not sr.get("estop") and not (out != "PASS" and sr["stop_on_fail"])
        if not more:
            why = "all runs done" if sr["done"] >= sr["total"] else "E-stop" if sr.get("estop") else ("stopped" if out == "ABORTED" else "run %d did not pass" % sr["done"])
            self.log("series over (%s): %d of %d runs, %d PASS, %d not passed, %.0f min" % (why, sr["done"], sr["total"], sr["pass"], sr["fail"], (time.time() - sr["t0"]) / 60.0))
            sr["over"] = why
            return False
        self.lbl_test_outcome.configure(text="%s - next run in %.0f s (%d of %d done)" % (out, self.SERIES_GAP_S, sr["done"], sr["total"]), foreground=OK if out == "PASS" else BAD)
        sr["after"] = self.after(int(self.SERIES_GAP_S * 1000), self._series_next)
        return True

    def _series_next(self):
        sr = getattr(self, "_series", None)
        if not sr or self.engine.running:
            return
        sr["after"] = None
        fl = getattr(self, "fleet", None)
        if fl is not None and getattr(fl, "recorder", None) is not None:        # the last run's recording is still being closed: wait for it
            sr["after"] = self.after(500, self._series_next); return
        self._start_test(sr["test"], sr["serial"])
        if not self.engine.running:                                              # it could not start: the series ends here
            self.log("series over: run %d could not start" % (sr["done"] + 1)); self._series = None

    def _series_estop(self):
        """E-stop: no run follows - the one running ends as it ends, a pending one is not started."""
        sr = getattr(self, "_series", None)
        if sr:
            sr["estop"] = True
            self._series_cancel()

    def _series_cancel(self):
        sr = getattr(self, "_series", None)
        if sr and sr.get("after") is not None:                                   # Stop between two runs
            try:
                self.after_cancel(sr["after"])
            except Exception:
                pass
            self.log("series stopped between runs: %d of %d done, %d PASS, %d not passed" % (sr["done"], sr["total"], sr["pass"], sr["fail"]))
            self._series = None
            self.lbl_test_outcome.configure(text="series stopped", foreground=WARN)

    def _start_test(self, t, serial):
        self.dut_serial = serial
        self.tree_prog.delete(*self.tree_prog.get_children())
        for i, s in enumerate(t.steps):
            self.tree_prog.insert("", "end", iid=str(i), values=(i + 1, s.label(), "pending", ""))
        sr = getattr(self, "_series", None)
        self.lbl_test_outcome.configure(text=("running %d of %d" % (sr["done"] + 1, sr["total"])) if sr else "running", foreground=ACCENT)
        if serial:
            self.log("DUT %s  part %s  serial %s" % (t.dut.name, t.dut.part_number, serial))
        missing = self._resolve_test_nodes(t)
        if missing:
            messagebox.showerror("Run", "This test names motors that are not in the system configuration it runs with: %s" % ", ".join(missing), parent=self); return
        if getattr(t, "monitor", None):
            self.apply_monitor_selection(t.monitor, "test %s" % t.test_id)   # the test's Monitor selection overrides the system's while it runs (0.8.79)
            self.log("monitor: the test's selection applied - %s" % (self.mon_panel.describe_selection(t.monitor) if self.mon_panel is not None else t.monitor.get("source", "")))
        if not self.engine.start(t, self.moves, serial):
            self.lbl_test_outcome.configure(text="not started", foreground=BAD); return
        self._imu_capture_start()
        for mo in self.motors:                                                 # the simulated rotary's IMU follows the motor while the test runs
            b = getattr(mo["master"], "b", None)
            if getattr(b, "imu", False) and hasattr(b, "imu_follow_motor"):
                b.imu_follow_base = float(getattr(b, "pos", 0.0)); b.imu_follow_motor = True

    def _stop_test(self):
        self._series_cancel()
        self.engine.stop()

    # ---- the IMU log of a test run (0.8.77): every sample the open IMU view records while the test runs, written when it ends as
    # test_results/<run>/<start stamp>_<serial>_imu_monitor_<NNN>.ulg (ULog: QGroundControl / Flight Review / PlotJuggler / pyulog) and .csv (0.8.97; imu_data/ before)
    def _imu_capture_start(self):
        """0.8.104: every IMU recorded during the run is logged, each to its own file - the test's IMU (the one its Monitor selection
        names) as imu_monitor, as before, any other as imu_<kind>_<serial>_monitor. An IMU joins when its recording is running at the
        start, when a lidar_connect step connects it, or when an imu_zero step zeroes it."""
        self._imu_caps = {}                                                    # recorder key -> {"rec", "samples", "tap"}
        self._imu_first = []                                                   # the first IMU's samples: _imu_tap's list
        self._imu_capture = self._imu_first; self._imu_capture_t0 = time.monotonic(); self._imu_capture_wall = time.time(); self._imu_capture_tracks = []; self._imu_capture_imu = ""
        for rec in self._imu_recorders(running_only=True):
            self._imu_capture_add(rec)
        self._imu_capture_primary()
        if not self._imu_caps and not any(s.op == "lidar_connect" for s in getattr(getattr(self.engine, "test", None), "steps", []) or []):
            self.log("test: no IMU is being recorded - no IMU log for this run (pick the IMU on the Monitor, or give the test a Monitor selection)")

    def _imu_capture_add(self, rec):
        """This recording's samples go to the run's log from now on (once per IMU)."""
        caps = self.__dict__.setdefault("_imu_caps", {})
        if rec is None or rec.key in caps:
            return
        if not caps and getattr(self, "_imu_first", None) is not None and not self._imu_first:
            samples = self._imu_first; tap = self._imu_tap                     # the first IMU: the tap a single-IMU run has always had
        else:
            samples = []
            tap = lambda v, _s=samples: _s.append(dict(v))
        rec.track.taps.append(tap)
        caps[rec.key] = {"rec": rec, "samples": samples, "tap": tap}
        self._imu_capture_tracks = [c["rec"].track for c in caps.values()]

    def _imu_capture_primary(self):
        """The test's own IMU among those logged: its samples are the run's imu_monitor file and feed the criteria."""
        caps = getattr(self, "_imu_caps", {}) or {}
        rec = self._test_recorder()
        cap = caps.get(rec.key) if rec is not None else None
        if cap is None and caps:
            cap = next(iter(caps.values()))
        if cap is not None:
            self._imu_capture = cap["samples"]; self._imu_capture_imu = cap["rec"].label; self._imu_capture_mode = cap["rec"].track.mode
            # an IMU no Monitor shows is tracked the way the test's IMU is (the arm mode, on its own mount's lever), so their tracks compare
            shown = [getattr(p, "rec", None) for p in self.monitor_panels()] if hasattr(self, "monitor_panels") else []
            for other in caps.values():
                tr = other["rec"].track
                if other is cap or other["rec"] in shown or tr.mode == cap["rec"].track.mode:
                    continue
                try:
                    from .kinematics import model_for, robot_to_track
                    tr.set_mode(cap["rec"].track.mode)
                    tr.set_lever([v / 1000.0 for v in robot_to_track(model_for(self, other["rec"].imu)["imu"]["mount_mm"])])
                except Exception as e:
                    self.log("test: track mode of %s not set: %s" % (other["rec"].label, e))
        return cap

    def _imu_tap(self, v):                                                     # the first IMU's tap
        self.__dict__.setdefault("_imu_first", []).append(dict(v))

    def _imu_capture_stop(self):
        for mo in self.motors:
            b = getattr(mo["master"], "b", None)
            if hasattr(b, "imu_follow_motor"):
                b.imu_follow_motor = False
        for cap in (getattr(self, "_imu_caps", {}) or {}).values():
            try:
                cap["rec"].track.taps.remove(cap["tap"])
            except ValueError:
                pass
        for tr in getattr(self, "_imu_capture_tracks", []):
            try:
                tr.taps.remove(self._imu_tap)
            except ValueError:
                pass
        self._imu_capture_tracks = []

    def _status_log_of_run(self, eng):
        """The status log as it stands when the run ends, to the run's folder as <run>_status_log_<NNN>.txt (0.8.97)."""
        try:
            path = eng.run_file("status_log", "txt")
            self._drain_log()
            lines = list(getattr(self, "log_lines", []))
            with open(path, "w") as fh:
                fh.write("\n".join(lines) + "\n")
            self.log("status log of the run -> %s" % path)
        except Exception as e:
            self.log("status log of the run not written: %s" % e)

    def _imu_log_write(self, eng):
        """Write the run's IMU logs beside the results, off the Tk thread; nothing when no IMU was recorded. 0.8.104: one log per IMU
        recorded - the test's IMU as <run>_imu_monitor_<NNN>, any other as <run>_imu_<kind>_<serial>_monitor_<NNN> - and the report
        gets "imus": which IMU each file is (key, label, short name), its mount and its track mode, so the Analyze page labels them."""
        if not eng.csv_path:
            return
        from . import ulog as UL
        from .gui_monitor_panel import imu_short, imu_slug
        from .kinematics import model_for
        primary = self._imu_capture_primary()
        caps = [c for c in (getattr(self, "_imu_caps", {}) or {}).values() if c["samples"]]
        if not caps:
            samples = list(getattr(self, "_imu_capture", []) or [])           # a log captured the old way
            if not samples:
                return
            caps = [{"rec": None, "samples": samples}]; primary = caps[0]
        if primary not in caps:
            primary = caps[0]
        t0 = self._imu_capture_t0; wall = self._imu_capture_wall
        steps = [(r.label, r.status, r.t_start, r.t_end) for r in eng.results]
        jobs = []; imus = []
        for cap in caps:
            rec = cap["rec"]; first = cap is primary
            slug = imu_slug(rec.imu) if rec is not None else ""
            what = "imu_monitor" if first or not slug else "imu_%s_monitor" % slug
            label = rec.label if rec is not None else getattr(self, "_imu_capture_imu", "")
            mode = rec.track.mode if rec is not None else getattr(self, "_imu_capture_mode", "")
            info = {"test_id": eng.test.test_id if eng.test else "", "test_name": eng.test.name if eng.test else "", "outcome": eng.outcome, "imu": label,
                    "track_mode": mode, "ver_sw": __import__("src").__version__}
            jobs.append((eng.run_file(what, "ulg"), eng.run_file(what, "csv"), list(cap["samples"]), info, label))
            ent = {"key": rec.key if rec is not None else "", "label": label, "short": imu_short(rec.imu) if rec is not None else label, "slug": slug,
                   "primary": bool(first), "monitor": what[:-len("_monitor")], "track_mode": mode, "samples": len(cap["samples"])}
            if rec is not None:
                try:
                    m = model_for(self, rec.imu)["imu"]
                    ent["mount_mm"] = [float(v) for v in m.get("mount_mm", [])]; ent["mount_rpy_deg"] = [float(v) for v in m.get("mount_rpy_deg", [])]
                except Exception:
                    pass
            imus.append(ent)
        imus.sort(key=lambda e: not e["primary"])
        try:                                                                    # the report names the IMUs of its files
            import json
            with open(eng.result_path) as fh:
                rep = json.load(fh)
            rep["imus"] = imus
            with open(eng.result_path, "w") as fh:
                json.dump(rep, fh, indent=2)
        except Exception as e:
            self.log("the report was not given its IMU list: %s" % e)
        def work():
            for path, csv_path, samples, info, label in jobs:
                try:
                    n = UL.write_imu_log(path, samples, t0, wall, info=info, steps=steps); UL.write_imu_csv(csv_path, samples, t0)
                    self.ui_call(lambda n=n, samples=samples, path=path, label=label: self.log("IMU log of the run (%s): %d samples, %.1f s -> %s (and .csv)" % (
                        label, n, samples[-1]["t"] - samples[0]["t"], path)))
                except Exception as e:
                    self.ui_call(lambda e=e, label=label: self.log("IMU log not written (%s): %s" % (label, e)))
        threading.Thread(target=work, daemon=True).start()

    def _stop_recordings_after_test(self):
        """The test is over: the Monitor's IMU recording (and with it the 3-D track) and the motors' recording stop (0.8.100). The track
        keeps what it drew, the plots keep what they hold, and nothing is drained or redrawn for a test that has ended; a motor recording
        is closed here whether or not a fleet is configured (before, only a station with a fleet key closed it)."""
        from .gui_monitor_panel import recorders
        n = 0
        for r in recorders(self, running_only=True):
            try:
                r.stop(); n += 1
            except Exception as e:
                self.log("monitor: the IMU recording was not stopped: %s" % e)
        for p in self.monitor_panels():
            try:
                if getattr(p, "is_imu", False) and hasattr(p, "_rec_button"):
                    p._rec_button()
            except Exception:
                pass
        if n:
            self.log("test over: the IMU recording and track stopped")
        fl = getattr(self, "fleet", None)
        eng = self.engine
        masters = []
        for mo in self.motors:
            if mo["master"] not in masters:
                try:
                    mo["master"].label = mo["cfg"].label() if mo.get("cfg") else "node %d" % mo["node"]
                    mo["master"].drive_kind = (mo["cfg"].type if mo.get("cfg") and mo["cfg"].type else None) or mo["master"].motor_type
                except Exception:
                    pass
                masters.append(mo["master"])
        if fl is None:
            return
        def work():                                                      # the last second's drain and the analysis take seconds: never on the Tk thread
            if getattr(fl, "recorder", None) is not None:                # (0.8.100's first cut did, and the deadman stopped the drives after every run)
                files, _ = fl.end_session_recording(eng)
                if files:
                    self.ui_call(lambda: self.log("test over: the recording of %d motor(s) stopped" % len(files)))
            fl.send_test_result(eng, masters)                            # the result and the recording go to the fleet, after the recording is closed
        threading.Thread(target=work, name="test-end", daemon=True).start()

    def _refresh_test_progress(self):
        if hasattr(self, "btn_test_stop"):
            waiting = bool((getattr(self, "_series", None) or {}).get("after"))     # between two runs of a series Stop ends the series (0.8.105)
            self.btn_test_stop.state(["!disabled"] if (self.engine.running or waiting) else ["disabled"])
        fl = getattr(self, "fleet", None)
        if fl is not None and self.engine.running and getattr(fl, "recorder", None) is None and getattr(self.engine, "csv_path", "") and self._rec_for != self.engine.csv_path \
                and self.motors and all(mo["master"].running for mo in self.motors):
            self._rec_for = self.engine.csv_path                                   # a test has started and its motors are running: record them until it ends
            masters = []
            for mo in self.motors:
                if mo["master"] not in masters:
                    mo["master"].label = mo["cfg"].label() if mo.get("cfg") else "node %d" % mo["node"]; masters.append(mo["master"])
                    mo["master"].drive_kind = (mo["cfg"].type if mo.get("cfg") and mo["cfg"].type else None) or mo["master"].motor_type   # the configuration knows a PB320 is linear; the field names do not
            fl.start_session_recording(self.engine, masters)
        if not self.engine.test:
            return
        shown = getattr(self, "_prog_shown", None)
        if shown is None or getattr(self, "_prog_shown_for", None) is not self.engine.results:
            shown = {}; self._prog_shown = shown; self._prog_shown_for = self.engine.results
        for r in self.engine.results:
            key = (r.status, r.detail[:120])
            if shown.get(r.index) == key:
                continue                                                        # unchanged: no redraw (every 50 ms it kept Tk and X busy for the whole test)
            if self.tree_prog.exists(str(r.index)):
                self.tree_prog.item(str(r.index), values=(r.index + 1, r.label, r.status, r.detail[:120]), tags=(r.status,))
                shown[r.index] = key
        if not self.engine.running and self.engine.outcome and self.engine.outcome != "running":
            sr_ = getattr(self, "_series", None)
            self.lbl_test_outcome.configure(text=("%s - next run starts in a moment (%d of %d done; Stop ends the series)" % (self.engine.outcome, sr_["done"], sr_["total"]))
                                            if sr_ and sr_.get("after") else self.engine.outcome, foreground=OK if self.engine.outcome == "PASS" else BAD)
            if self._results_shown_for != self.engine.result_path and self.engine.result_path:
                self._results_shown_for = self.engine.result_path
                self._imu_capture_stop(); self._imu_log_write(self.engine)
                self._stop_recordings_after_test()
                self._status_log_of_run(self.engine)
                if not self._series_after_run():                                   # a series' runs follow one another without the result screen (0.8.105)
                    self._show_result_screen()
                    self._series = None

    RESULT_COLORS = {"PASS": "#6FC58B", "FAIL": "#E85555", "ABORTED": "#F2A03D"}

    def _show_result_screen(self):
        """AESCANS-style result: a modal dialog with a colored background, logo, big PASS/FAIL, DUT line,
        test time, failure detail panel, and Test Next DUT / Show Report / Close."""
        eng, t = self.engine, self.engine.test
        if not t:
            return
        self._hide_result_screen()
        self._fleet_last_test, self._fleet_last_result = t.test_id, str(eng.outcome or "")        # for the fleet's live activity and alerts
        bg = self.RESULT_COLORS.get(eng.outcome, "#F2A03D")
        # drawn INSIDE the application window, not as a new toplevel: mapping a toplevel while the engine's threads wind down hung Tk
        # on the /usr/local build (gdb: MapFrame), exactly as the simulator window did on the connect (0.8.44)
        # modal without covering the page and without a Tk grab (0.8.62): the page stays visible behind the panel, the sidebar and the
        # Test page's actions refuse until the panel is acknowledged (see result_up), the Monitor window and E-STOP keep working
        w = tk.Frame(self, bg=bg, bd=2, relief="ridge")
        try:                                                                       # 0.8.119: never larger than the window it is drawn in
            pw = min(1100, max(640, int(self.winfo_width()) - 16)); ph = min(640, max(420, int(self.winfo_height()) - 16))
        except Exception:
            pw, ph = 1100, 640
        w.place(relx=0.5, rely=0.5, anchor="center", width=pw, height=ph)
        w.lift()
        self.result_screen = w
        f = tk.Frame(w, bg=bg); f.pack(fill="both", expand=True)
        logo = self._load_logo(128)
        if logo:
            self._result_logo = logo
            tk.Label(f, image=logo, bg=bg).grid(row=0, column=0, padx=16, pady=8, sticky="w")
        tk.Label(f, text="%s  -  %s  -  Result" % (t.test_id, t.name), bg=bg, font=("Verdana", 15, "bold"), wraplength=760).grid(row=0, column=1, columnspan=2, pady=8)
        fails = [r for r in eng.results if r.status in ("fail", "aborted")]
        big = 64 if len(fails) <= 2 else 44                                        # 0.8.119: a long failure list leaves the outcome less room, the buttons none less
        hint = setup_hint(fails[0].label, fails[0].detail) if fails else ""
        if hint:
            big = 44
        oc = tk.Frame(f, bg=bg); oc.grid(row=1, column=0, columnspan=3, pady=(10 if big == 64 else 2), sticky="nsew")
        tk.Label(oc, text=eng.outcome, bg=bg, fg="white", font=("Verdana", big, "bold")).pack()
        if hint:                                                                   # the run stopped while setting up: say what to check, in plain words
            tk.Label(oc, text="The test did not run.  " + hint, bg=bg, fg="white", font=("Verdana", 12, "bold"), wraplength=pw - 80).pack(pady=(0, 2))
        m = self.master_
        dut = "node 1: %s" % (m.slaves[0].name if (m and m.slaves) else "no device")
        if m and m.slaves and m.slaves[0].is_axon:
            s = m.slaves[0]
            dut = "node 1: Apptronik Axon %s, HW %s, firmware %s, %s" % (s.motor_type, s.hw_version, getattr(s, "fw_version", "?"), s.actuator_type)
        if t.dut.name or eng.dut_serial:
            dut = "DUT: %s   P/N %s   S/N %s   -   %s" % (t.dut.name or "-", t.dut.part_number or "-", eng.dut_serial or "-", dut)
        tk.Label(f, text=dut, bg=bg, font=("Verdana", 12, "bold"), wraplength=1000).grid(row=2, column=0, columnspan=3, pady=2)
        sr = getattr(self, "_series", None)
        series = ("      Series: %d of %d runs, %d PASS, %d not passed%s (%s)" % (sr["done"], sr["total"], sr["pass"], sr["fail"],
                  (" - runs %s" % ", ".join(str(n) for n in sr["failed_runs"][:10])) if sr["failed_runs"] else "", sr.get("over", ""))) if sr else ""
        tk.Label(f, text="Test time: %.1f s      Result: %s      %s%s" % (eng.duration_s, eng.outcome, eng.started_str, series), bg=bg, font=("Verdana", 11),
                 wraplength=1040).grid(row=3, column=0, columnspan=3, pady=2)
        MAX_ROWS = 4                                                               # what fits above the buttons; the rest is in the report
        if fails:
            fd = tk.Frame(f, bg="white", relief="ridge", bd=2)
            fd.grid(row=4, column=0, columnspan=3, padx=60, pady=8, sticky="ew")
            tk.Label(fd, text="FAILURE DETAIL : %d failed step(s)" % len(fails), bg="white", fg="#C22020", font=("Verdana", 11, "bold")).grid(row=0, column=0, columnspan=3, pady=4)
            for c, h in enumerate(("Failed Step", "Measured", "Pass Criteria")):
                tk.Label(fd, text=h, bg="white", anchor="w", font=("Verdana", 10, "bold")).grid(row=1, column=c, sticky="w", padx=14, pady=2)
            for i, r in enumerate(fails[:MAX_ROWS], start=2):
                criteria = ""
                if r.label.startswith("move "):
                    mv = self.moves.get(r.label.split()[1])
                    if mv:
                        criteria = ("find both stops within %.0f s" % mv.timeout_s) if mv.kind == "find_center" else ("within %.2f %s of the goal in %.0f s" % (mv.tolerance, mv.units, mv.timeout_s))
                elif r.label.startswith("enable"):
                    criteria = "operation enabled within 4 s"
                elif r.label.startswith("home"):
                    criteria = "within 1 deg of center in 20 s"
                elif r.label.startswith("deenergize"):
                    criteria = "MOTOR_DISABLED reported within 3 s"
                detail = r.detail
                if r.label.startswith("criterion") and detail.endswith(")") and " (" in detail:   # 0.8.117: the bound in its own column
                    detail, _, criteria = detail[:-1].rpartition(" (")
                tk.Label(fd, text="%d  %s" % (r.index + 1, r.label[:60]), bg="white", anchor="w", font=("Verdana", 10)).grid(row=i, column=0, sticky="w", padx=14, pady=1)
                tk.Label(fd, text=detail[:80], bg="white", anchor="w", fg="#C22020", font=("Verdana", 10)).grid(row=i, column=1, sticky="w", padx=14, pady=1)
                tk.Label(fd, text=criteria, bg="white", anchor="w", fg="#1E8A3C", font=("Verdana", 10)).grid(row=i, column=2, sticky="w", padx=14, pady=1)
            if len(fails) > MAX_ROWS:
                tk.Label(fd, text="... and %d more - Show Report lists them all" % (len(fails) - MAX_ROWS), bg="white", anchor="w", font=("Verdana", 10)).grid(row=10, column=0, columnspan=3, sticky="w", padx=14)
            fd.columnconfigure(2, weight=1)
        br = tk.Frame(f, bg=bg); br.grid(row=5, column=0, columnspan=3, pady=18, sticky="ew")
        ttk.Button(br, text="Test Next DUT", style="BigGreen.TButton", width=16, command=self._next_dut).pack(side="left", padx=50)
        ttk.Button(br, text="Show Report", style="BigSel.TButton", width=14, command=self._show_results).pack(side="left", padx=20)
        ttk.Button(br, text="Close", style="BigSel.TButton", width=10, command=self._hide_result_screen).pack(side="right", padx=50)
        from . import __version__
        tk.Label(f, text="A2 RCM Shaker %s      report: %s" % (__version__, eng.csv_path), bg=bg, font=("Verdana", 8)).grid(row=6, column=0, columnspan=3, pady=4, sticky="s")
        # 0.8.119: the spare height - and any shortage - goes to the failure list, never to the button row (six failed rows pushed
        # Test Next DUT, Show Report and Close out of the panel, and nothing else could dismiss it)
        f.columnconfigure(1, weight=1); f.rowconfigure(4, weight=1); f.rowconfigure(5, minsize=64)
        for key in ("<Escape>", "<Return>", "<KP_Enter>"):
            try:
                w.bind(key, lambda e: self._hide_result_screen())
            except Exception:
                pass
        w.focus_set()

    def _next_dut(self):
        """Close the result and return to the Test page ready to Run. The motors stay exactly as the test
        left them (holding, energized): on the RCM arm the fixture is swapped with the arm parked at the top.
        The old behaviour (E-stop and drop the bus so the next bare actuator can be plugged in) applies only
        when no motor is enabled; the test's own system step reconnects in either case."""
        self._hide_result_screen()
        live = [mo for mo in self.motors if mo["master"].running and (mo["master"].status_word & D.SW_OPERATION_ENABLED)]
        if live:
            self.log("test next DUT: %d motor(s) left holding; swap the DUT and press Run" % len(live))
            self.lbl_state.configure(text="holding - swap the DUT and press Run", foreground=OK)
        else:
            if self.master_:
                try:
                    self.master_.stop()
                except Exception:
                    pass
                self.master_ = None
            self.lbl_state.configure(text="no bus - plug in the next DUT and press Run", foreground=WARN)
        self.tree_prog.delete(*self.tree_prog.get_children())
        self.lbl_test_outcome.configure(text="")
        self.goto(5)
        # 0.8.105: straight on to Run - the same test again, as if Run had been pressed: its DUT serial number dialog opens (scan the
        # next unit, set Run #), or the test starts at once when it asks for no serial number
        t = self.engine.test
        if t is not None and self.tree_tests.exists(t.test_id):
            self.tree_tests.selection_set(t.test_id)
        self.after(100, self._run_test)

    def _hide_result_screen(self):
        rs = getattr(self, "result_screen", None)
        if rs is not None and rs.winfo_exists():
            rs.destroy()
        self.result_screen = None

    def result_up(self, nudge=True):
        """True while the result panel waits to be acknowledged; the panel is raised and the bell rings so the refusal is visible."""
        rs = getattr(self, "result_screen", None)
        if rs is not None and rs.winfo_exists():
            if nudge:
                try:
                    rs.lift(); self.bell()
                except Exception:
                    pass
            return True
        return False

    def _show_results(self):
        """AESCANS-style results viewer: title bar, monospace body, button row. The same text
        is saved beside the JSON result as .txt."""
        import os
        eng = self.engine; t = eng.test
        if not t:
            return
        lines = []
        lines.append("Test ID      : %s" % t.test_id)
        lines.append("Name         : %s" % t.name)
        lines.append("Description  : %s" % t.description)
        lines.append("DUT          : %s   P/N %s   S/N %s" % (t.dut.name or "-", t.dut.part_number or "-", eng.dut_serial or "-"))
        lines.append("Type         : %s" % t.type)
        lines.append("Started      : %s" % eng.started_str)
        lines.append("Duration     : %.1f s" % eng.duration_s)
        lines.append("Outcome      : %s" % eng.outcome)
        lines.append("")
        lines.append("%-3s %-44s %-8s %9s %9s  %s" % ("#", "STEP", "STATUS", "START s", "END s", "DETAIL"))
        lines.append("-" * 110)
        t0 = min((r.t_start for r in eng.results if r.t_start), default=0.0)
        for r in eng.results:
            ts = ("%9.2f" % (r.t_start - t0)) if r.t_start else "%9s" % "-"
            te = ("%9.2f" % (r.t_end - t0)) if r.t_end else "%9s" % "-"
            lines.append("%-3d %-44s %-8s %s %s  %s" % (r.index + 1, r.label[:44], r.status.upper(), ts, te, r.detail))
        if getattr(eng, "metrics", None):
            from . import imu_analysis as IA
            lines.append("")
            lines.append("IMU analysis (over %.1f s, %d samples)" % (eng.metrics.get("imu.span_s", 0.0), int(eng.metrics.get("imu.samples", 0))))
            imus_ = [e for e in (eng.metrics.get("imus") or []) if isinstance(e, dict)]
            if len(imus_) > 1:
                lines.append("  of %s (the test's IMU)" % next((e.get("label", "") for e in imus_ if e.get("primary")), "the test's IMU"))
            lines.extend(IA.g_table_lines(eng.metrics))
            for e in imus_:                                                        # 0.8.117: the run's other IMUs, each with its own table
                if e.get("primary"):
                    continue
                m_ = e.get("metrics") or {}
                lines.append("")
                lines.append("IMU analysis - %s (over %.1f s, %d samples)" % (e.get("label", ""), m_.get("imu.span_s", 0.0), int(m_.get("imu.samples", 0))))
                lines.extend(IA.g_table_lines(m_))
            resp = eng.metrics.get("step.responses") or []
            if resp:
                lines.append("Step response of the IMU's attitude, per step move")
                lines.append("  %-5s %-9s %8s %8s %10s %9s %9s %9s" % ("step", "channel", "rise s", "peak s", "overshoot %", "settle s", "peak deg", "final deg"))
                for r in resp:
                    lines.append("  %-5s %-9s %8.3f %8.3f %10.1f %9.3f %9.2f %9.2f" % (r.get("step", "-"), r.get("channel", "-").replace("att_", ""), r.get("rise_s", float("nan")),
                                                                                r.get("peak_s", float("nan")), r.get("overshoot_pct", float("nan")), r.get("settle_s", float("nan")),
                                                                                r.get("peak_deg", float("nan")), r.get("final_deg", float("nan"))))
                lines.append("  over the %d step moves: %s" % (len(resp), "; ".join("%s max %.3g min %.3g mean %.3g" % (k, eng.metrics.get("step.%s.max" % k, float("nan")), eng.metrics.get("step.%s.min" % k, float("nan")),
                                                                                       eng.metrics.get("step.%s.mean" % k, float("nan"))) for k, _, _ in IA.STEP_METRICS[:4])))
        lines.append("")
        lines.append("Report files : %s (.csv/.json/.txt)" % os.path.splitext(eng.csv_path)[0])
        text = "\n".join(lines)
        txt_path = os.path.splitext(eng.result_path)[0] + ".txt"
        try:
            with open(txt_path, "w") as fh:
                fh.write(text + "\n")
        except Exception:
            pass
        w = tk.Toplevel(self); w.title("Test Results - %s" % os.path.basename(eng.result_path)); w.transient(self)
        w.geometry("1000x640+60+40")
        tk.Label(w, text="%s   %s   -   %s" % (t.test_id, t.name, eng.outcome), font=("Verdana", 12, "bold"), bg="#e0e0e0", relief="ridge", bd=1, pady=6,
                 fg=OK if eng.outcome == "PASS" else BAD).pack(fill="x", padx=8, pady=6)
        body = ttk.Frame(w); body.pack(fill="both", expand=True, padx=8)
        tb = tk.Text(body, font=("Courier", 11), wrap="none")
        sy = ttk.Scrollbar(body, orient="vertical", command=tb.yview); sx = ttk.Scrollbar(body, orient="horizontal", command=tb.xview)
        tb.configure(yscrollcommand=sy.set, xscrollcommand=sx.set)
        sy.pack(side="right", fill="y"); sx.pack(side="bottom", fill="x"); tb.pack(side="left", fill="both", expand=True)
        tb.insert("1.0", text)
        tb.tag_configure("pass", foreground=OK); tb.tag_configure("fail", foreground=BAD)
        for i, line in enumerate(lines, start=1):
            if " PASS " in line or line.endswith("PASS"):
                tb.tag_add("pass", "%d.0" % i, "%d.end" % i)
            elif " FAIL" in line or " ABORTED" in line:
                tb.tag_add("fail", "%d.0" % i, "%d.end" % i)
        tb.configure(state="disabled")
        btns = ttk.Frame(w); btns.pack(fill="x", pady=8, padx=8)
        ttk.Button(btns, text="Save copy ...", width=14, command=lambda: self._save_results_copy(text, btns)).pack(side="left", padx=12)
        rs = getattr(self, "result_screen", None)
        def close():
            try:
                w.grab_release()
            except Exception:
                pass
            w.destroy()
            if rs is not None and rs.winfo_exists():
                rs.lift()                             # the result panel comes back on top (its blocker keeps it modal; no grab)
        ttk.Button(btns, text="Close", width=10, command=close).pack(side="left", padx=12)
        w.protocol("WM_DELETE_WINDOW", close)
        # the Result window holds a modal grab; while the report is open the report must own it, or its buttons are dead
        try:
            if rs is not None and rs.winfo_exists():
                rs.grab_release()
            w.grab_set(); w.focus_set()
        except Exception:
            pass

    def _save_results_copy(self, text, row=None):
        from tkinter import filedialog
        from .testplan import results_dir
        path = filedialog.asksaveasfilename(defaultextension=".txt", initialdir=results_dir(), initialfile="results_%s.txt" % time.strftime("%Y%m%d_%H%M%S"))
        if path:
            with open(path, "w") as fh:
                fh.write(text + "\n")
            self.log("results copy saved to %s" % path)
            self._saved_note(row, path)

    def _import_test(self):
        if self.result_up():
            return
        """Copy a test JSON (and, if it sits beside it, any move JSON it references) into the library.
        A clashing test_id gets the next free id; move ids are kept."""
        from tkinter import filedialog
        import os, shutil, json
        from .motion import moves_dir
        from .testplan import tests_dir
        path = filedialog.askopenfilename(title="Import test", initialdir=tests_dir(), filetypes=[("Test JSON", "*.json")])
        if not path:
            return
        try:
            t = Test.load(path)
        except Exception as e:
            self._error("Import test", "Not a valid test file:\n%s" % e); return
        self.tests = Test.load_all()
        note = ""
        if t.test_id in self.tests:
            new_id = Test.next_id(self.tests, "tR_%s" % self._context())
            note = " (id %s was taken, saved as %s)" % (t.test_id, new_id)
            t.test_id = new_id
        # moves referenced but missing: look beside the imported file
        src_dir = os.path.dirname(path)
        moves = Move.load_all()
        brought = []
        for s in t.steps:
            if s.op == "move" and s.move_id and s.move_id not in moves:
                cand = os.path.join(src_dir, "%s.json" % s.move_id)
                if os.path.exists(cand):
                    shutil.copy(cand, os.path.join(moves_dir(), "%s.json" % s.move_id)); brought.append(s.move_id)
        t.save()
        self._refresh_tests()
        self.log("imported test %s '%s'%s%s" % (t.test_id, t.name, note, (" with moves " + ", ".join(brought)) if brought else ""))
        missing = [s.move_id for s in t.steps if s.op == "move" and s.move_id not in Move.load_all()]
        if missing:
            self._error("Import test", "Imported, but these moves are missing from moves/: %s" % ", ".join(missing))

    def _export_test(self):
        if self.result_up():
            return
        """Write the selected test and every move it references into a folder of the user's choice."""
        from tkinter import filedialog
        import os, shutil
        t = self._selected_test()
        if not t:
            self._error("Export test", "Select a test in the list"); return
        from .testplan import tests_dir
        folder = filedialog.askdirectory(title="Export %s into folder" % t.test_id, initialdir=tests_dir())
        if not folder:
            return
        shutil.copy(t.path(), os.path.join(folder, os.path.basename(t.path())))
        n = 0
        for s in t.steps:
            if s.op == "move" and s.move_id in self.moves:
                shutil.copy(self.moves[s.move_id].path(), os.path.join(folder, "%s.json" % s.move_id)); n += 1
        self.log("exported test %s and %d move(s) to %s" % (t.test_id, n, folder))
        self._saved_note(getattr(self, "row_test_bar", None), folder, what="exported to")

    def _new_test(self):
        tid = Test.next_id(self.tests, "tR_%s" % self._context())
        self._test_editor(Test(tid, "new test"))

    def _edit_test(self):
        t = self._selected_test()
        if t:
            self._test_editor(t)

    def _delete_test(self):
        t = self._selected_test()
        if t and messagebox.askyesno("Delete test", "Delete %s '%s'?" % (t.test_id, t.name), parent=self):
            import os
            os.remove(t.path()); self._refresh_tests()

    # ------------------------------------------------------------------ test builder
    ACTIONS = ("system", "connect", "select", "limits", "enable", "find_center", "home", "hold", "halt", "disable", "deenergize", "sync", "coupled_move", "imu_zero", "imu_track_clear", "imu_track_save", "monitor", "lidar_connect", "imu_connect")   # no duration of their own
    PALETTE_ORDER = ("system", "imu_zero", "imu_track_clear", "imu_track_save", "monitor", "lidar_connect", "imu_connect", "connect", "select", "limits", "enable", "find_center", "home", "hold", "halt", "dwell", "disable", "deenergize", "sync", "coupled_move")

    def _test_editor(self, t: Test):
        """Two scrollable lists: the palette (actions, dwell, saved moves) on the left and the test's
        steps on the right, with arrow buttons between them and drag-and-drop both ways. Timed tests
        show start times; dwells always have a duration; actions have neither. A parallel test has one
        step list per actuator (node), as tabs."""
        w = tk.Toplevel(self); w.title("Test editor - %s" % t.test_id); w.transient(self); w.geometry("1380x760")
        steps = [Step(**{k: getattr(s, k) for k in ("op", "node", "move_id", "duration_s", "start_s", "params")}) for s in t.steps]
        # ---- header: id, name, DUT, description, type
        top = ttk.Frame(w, padding=8); top.pack(fill="x")
        ttk.Label(top, text="ID").grid(row=0, column=0, sticky="w"); ttk.Label(top, text=t.test_id, font=("TkFixedFont", 10)).grid(row=0, column=1, sticky="w")
        ttk.Label(top, text="Name").grid(row=0, column=2, padx=(12, 2)); v_name = tk.StringVar(value=t.name); ttk.Entry(top, textvariable=v_name, width=40).grid(row=0, column=3, columnspan=2, sticky="w")
        ttk.Label(top, text="DUT name").grid(row=1, column=0, pady=(6, 0), sticky="w"); v_dut = tk.StringVar(value=t.dut.name); ttk.Entry(top, textvariable=v_dut, width=28).grid(row=1, column=1, sticky="w", pady=(6, 0))
        ttk.Label(top, text="Part number").grid(row=1, column=2, padx=(12, 2), pady=(6, 0)); v_pn = tk.StringVar(value=t.dut.part_number); ttk.Entry(top, textvariable=v_pn, width=18).grid(row=1, column=3, sticky="w", pady=(6, 0))
        v_sn = tk.BooleanVar(value=t.dut.require_serial); ttk.Checkbutton(top, text="ask for serial number on Run", variable=v_sn).grid(row=1, column=4, sticky="w", pady=(6, 0), padx=8)
        ttk.Label(top, text="Description").grid(row=2, column=0, pady=(6, 0), sticky="nw")
        txt_desc = tk.Text(top, width=90, height=2, font=("TkDefaultFont", 9)); txt_desc.grid(row=2, column=1, columnspan=4, sticky="w", pady=(6, 0)); txt_desc.insert("1.0", t.description)
        tr = ttk.Frame(top); tr.grid(row=3, column=0, columnspan=5, sticky="w", pady=(8, 0))
        ttk.Label(tr, text="Test type:", font=("TkDefaultFont", 10, "bold")).pack(side="left")
        v_type = tk.StringVar(value=t.type)
        for tt_, txt in (("sequential", "Sequential - steps run one after another"), ("timed", "Timed - each step starts at its start time"), ("parallel", "Parallel - one step list per actuator, lists run at the same time")):
            ttk.Radiobutton(tr, text=txt, value=tt_, variable=v_type).pack(side="left", padx=10)
        # ---- pass / fail criteria on the analysis at the end (0.8.76): metric, min, max
        from . import imu_analysis as IA
        criteria = [dict(c) for c in t.criteria]
        cf = ttk.LabelFrame(w, text="Pass / fail criteria - judged on the IMU analysis when the test ends (the g-force table, the attitude, the step response over the step moves)", padding=6)
        cf.pack(fill="x", padx=8)
        tv_crit = ttk.Treeview(cf, columns=("metric", "imu", "min", "max"), show="headings", height=3, selectmode="browse")
        for c_, head, wid in (("metric", "METRIC", 470), ("imu", "IMU", 90), ("min", "MIN", 80), ("max", "MAX", 80)):
            tv_crit.heading(c_, text=head); tv_crit.column(c_, width=wid, anchor="w" if c_ == "metric" else "e", stretch=(c_ == "metric"))
        tv_crit.pack(side="left", fill="x", expand=True)
        def redraw_crit():
            for i in tv_crit.get_children():
                tv_crit.delete(i)
            for k, c in enumerate(criteria):
                tv_crit.insert("", "end", iid=str(k), values=("%s   [%s]   %s" % (c["metric"], IA.UNITS.get(c["metric"], ""), IA.LABELS.get(c["metric"], "")), c.get("imu") or "test's",
                                                              "" if c.get("min") is None else "%g" % c["min"], "" if c.get("max") is None else "%g" % c["max"]))
        cr = ttk.Frame(cf); cr.pack(side="left", fill="y", padx=(8, 0))
        ttk.Label(cr, text="Metric").grid(row=0, column=0, sticky="w")
        v_cmetric = tk.StringVar(value=IA.CATALOG[0][0])
        cmb_metric = ttk.Combobox(cr, textvariable=v_cmetric, state="readonly", width=34, values=[k for k, _, _ in IA.CATALOG]); cmb_metric.grid(row=0, column=1, columnspan=4, sticky="w")
        lbl_cunit = ttk.Label(cr, text="", foreground=MUTED); lbl_cunit.grid(row=1, column=1, columnspan=4, sticky="w")
        def crit_info(*a):
            lbl_cunit.configure(text="%s   [%s]" % (IA.LABELS.get(v_cmetric.get(), ""), IA.UNITS.get(v_cmetric.get(), "")))
        cmb_metric.bind("<<ComboboxSelected>>", crit_info); crit_info()
        ttk.Label(cr, text="min").grid(row=2, column=0, sticky="w", pady=(4, 0)); v_cmin = tk.StringVar(); ttk.Entry(cr, textvariable=v_cmin, width=8).grid(row=2, column=1, sticky="w", pady=(4, 0))
        ttk.Label(cr, text="max").grid(row=2, column=2, sticky="w", padx=(8, 2), pady=(4, 0)); v_cmax = tk.StringVar(); ttk.Entry(cr, textvariable=v_cmax, width=8).grid(row=2, column=3, sticky="w", pady=(4, 0))
        def num(v):
            s_ = v.get().strip()
            return float(s_) if s_ else None
        def add_crit():
            try:
                lo, hi = num(v_cmin), num(v_cmax)
            except ValueError:
                self._error("Criterion", "min and max must be numbers (or empty)"); return
            if lo is None and hi is None:
                self._error("Criterion", "give a min, a max or both"); return
            crit = {"metric": v_cmetric.get(), "min": lo, "max": hi}
            who = v_cimu.get().strip().lower()
            if who and who not in ("test's", "test"):                                  # 0.8.117: judged on that IMU of the run (usb, livox, sim or part of a serial number)
                crit["imu"] = who
            criteria.append(crit); redraw_crit()
        def remove_crit():
            sel = tv_crit.selection()
            if sel:
                del criteria[int(sel[0])]; redraw_crit()
        ttk.Label(cr, text="IMU").grid(row=3, column=0, sticky="w", pady=(4, 0)); v_cimu = tk.StringVar(value="test's")
        ttk.Combobox(cr, textvariable=v_cimu, width=8, values=["test's", "usb", "livox", "sim"]).grid(row=3, column=1, sticky="w", pady=(4, 0))
        ttk.Label(cr, text="the test's own IMU, or one of the run's: usb (VN-100), livox, sim, or part of a serial number", foreground=MUTED).grid(row=3, column=2, columnspan=4, sticky="w", padx=(8, 0), pady=(4, 0))
        ttk.Button(cr, text="Add criterion", width=14, command=add_crit).grid(row=2, column=4, padx=(10, 2), pady=(4, 0))
        ttk.Button(cr, text="Remove criterion", width=16, command=remove_crit).grid(row=2, column=5, pady=(4, 0))
        redraw_crit()
        # ---- the Monitor selection the test applies when it runs (0.8.79): the source, the signals, the window, the IMU's track mode
        monitor = dict(getattr(t, "monitor", None) or {})
        mf = ttk.LabelFrame(w, text="Monitor while the test runs - the source and signals the Monitor shows when the test starts (overrides the system configuration's selection)", padding=6)
        mf.pack(fill="x", padx=8, pady=(4, 0))
        lbl_mon = ttk.Label(mf, text="", foreground=MUTED); lbl_mon.pack(side="left", fill="x", expand=True)
        def show_mon():
            p = (self.monitor_panels() or [None])[0]
            lbl_mon.configure(text=(p.describe_selection(monitor) if p is not None else "%s: %s" % (monitor.get("source", ""), ", ".join(monitor.get("signals") or []))) if monitor
                              else "none: the Monitor keeps its selection (the system configuration's)")
        def take_mon():
            p = (self.monitor_panels() or [None])[0]
            if p is None:
                self._error("Monitor", "open the Monitor first: its selection is what the test takes"); return
            monitor.clear(); monitor.update(p.selection()); show_mon()
        def clear_mon():
            monitor.clear(); show_mon()
        ttk.Button(mf, text="Take the Monitor's selection", width=26, command=take_mon).pack(side="left", padx=(8, 2))
        ttk.Button(mf, text="None", width=7, command=clear_mon).pack(side="left", padx=2)
        show_mon()
        # ---- body: palette | arrows | step lists
        body = ttk.Frame(w, padding=8); body.pack(fill="both", expand=True)
        pal = ttk.LabelFrame(body, text="Available: actions, dwell, saved moves", padding=6); pal.pack(side="left", fill="y")
        lb_pal = tk.Listbox(pal, width=46, height=26, font=("TkFixedFont", 10), activestyle="none", exportselection=False)
        sb_pal = ttk.Scrollbar(pal, orient="vertical", command=lb_pal.yview); lb_pal.configure(yscrollcommand=sb_pal.set)
        sb_pal.pack(side="right", fill="y"); lb_pal.pack(side="left", fill="both", expand=True)
        pal_items = [("action", op, op) for op in self.PALETTE_ORDER if op != "coupled_move"]
        for mid, mv in self.moves.items():
            pal_items.append(("move", mid, "move  %s  %s  [%s]" % (mid, mv.name, mv.kind)))
        for mid, mv in self.moves.items():
            pal_items.append(("cmove", mid, "coupled move  %s  %s  [%s]" % (mid, mv.name, mv.kind)))
        for kind_, key, label in pal_items:
            lb_pal.insert("end", ("  " if kind_ == "action" else "") + label)
        mid_ = ttk.Frame(body); mid_.pack(side="left", fill="y", padx=6)
        lists = ttk.LabelFrame(body, text="Test steps", padding=6); lists.pack(side="left", fill="both", expand=True)
        nb = ttk.Notebook(lists); nb.pack(fill="both", expand=True)
        cols = (("n", "#", 36), ("step", "STEP", 300), ("node", "NODE", 50), ("start", "START s", 70), ("dur", "DURATION s", 90))
        trees = {}            # node -> Treeview (parallel: one per node; otherwise a single tree under node 0)

        def make_tree(node_key, title):
            fr = ttk.Frame(nb); nb.add(fr, text=title)
            tv = ttk.Treeview(fr, columns=[c[0] for c in cols], show="headings", height=22, selectmode="browse")
            for k, h, wd in cols:
                tv.heading(k, text=h, anchor="center"); tv.column(k, width=wd, anchor="w" if k == "step" else "center")
            sb = ttk.Scrollbar(fr, orient="vertical", command=tv.yview); tv.configure(yscrollcommand=sb.set)
            sb.pack(side="right", fill="y"); tv.pack(side="left", fill="both", expand=True)
            tv.node_key = node_key
            trees[node_key] = tv
            tv.bind("<<TreeviewSelect>>", lambda e, tv=tv: show_fields(tv))
            tv.bind("<ButtonPress-1>", lambda e, tv=tv: drag_start(e, tv))
            tv.bind("<B1-Motion>", drag_motion)
            tv.bind("<ButtonRelease-1>", lambda e, tv=tv: drag_drop(e, tv))
            return tv

        def steps_of(tv):
            return [s for s in steps if (v_type.get() != "parallel" or s.node == tv.node_key)]

        def label_of(s):
            if s.op == "move":
                mv = self.moves.get(s.move_id)
                return "move %s  %s" % (s.move_id, mv.name if mv else "(missing)")
            return s.op

        def dur_of(s):
            if s.op == "dwell":
                return "%.1f" % s.duration_s
            if s.op in ("move", "coupled_move"):
                if s.duration_s and s.duration_s > 0:
                    return "%.1f" % s.duration_s
                mv = self.moves.get(s.move_id)
                return ("%.0f" % mv.timeout_s) if mv else "?"
            return "-"

        def redraw(tv=None, sel=None):
            for tvx in trees.values():
                tvx.delete(*tvx.get_children())
                for i, s in enumerate(steps):
                    if v_type.get() == "parallel" and s.node != tvx.node_key:
                        continue
                    start = ("%.1f" % s.start_s) if (v_type.get() == "timed" and s.op not in self.ACTIONS) else "-"
                    tvx.insert("", "end", iid=str(i), values=(i + 1, label_of(s), s.node, start, dur_of(s)))
            if tv is not None and sel is not None and tv.exists(str(sel)):
                tv.selection_set(str(sel)); tv.see(str(sel))

        def current_tree():
            try:
                fr = nb.nametowidget(nb.select())
                for tv in trees.values():
                    if tv.master is fr:
                        return tv
            except Exception:
                pass
            return next(iter(trees.values()))

        def selected_index(tv):
            s = tv.selection()
            return int(s[0]) if s else None

        def add_from_palette(at=None):
            sel = lb_pal.curselection()
            if not sel:
                return
            kind_, key, _ = pal_items[sel[0]]
            tv = current_tree()
            try:
                node = tv.node_key if v_type.get() == "parallel" else int(v_node.get() or 1)
            except ValueError:
                node = 1
            def num(var, default):
                try:
                    return float(var.get())
                except (ValueError, TypeError):
                    return default
            s = Step({"move": "move", "cmove": "coupled_move"}.get(kind_, key), node=node, move_id=key if kind_ in ("move", "cmove") else "")
            if s.op == "sync":
                s.params = {"label": v_sync.get().strip() or "A", "timeout_s": 30.0}
            if s.op == "imu_track_save":
                s.params = {"label": v_sync.get().strip() or "track"}                       # the label entry names the track file (0.8.97)
            if s.op == "dwell":
                s.duration_s = num(v_dur, 2.0) if v_dur.get() not in ("", "-") else 2.0
            if s.op == "limits":
                s.params = {"position_window_rad": 6.5}
            if s.op == "find_center":
                s.params = {"fast": 45.0, "slow": 12.0, "slow_zone": 10.0}
            if s.op == "monitor":                                                   # the step takes what the Monitor shows now (0.8.81)
                p_ = (self.monitor_panels() or [None])[0]
                s.params = {"selection": p_.selection()} if p_ is not None and p_.selection() else {}
                if not s.params:
                    self._error("Monitor step", "open the Monitor and pick the source and signals first: the step records what it shows")
                    return
            if v_type.get() == "timed" and (s.op not in self.ACTIONS or s.op == "sync"):
                s.start_s = num(v_start, 0.0)
            idx = len(steps) if at is None else at
            steps.insert(idx, s); redraw(tv, idx)

        def remove_selected():
            tv = current_tree(); i = selected_index(tv)
            if i is not None:
                steps.pop(i); redraw(tv, min(i, len(steps) - 1))

        def move_selected(d):
            tv = current_tree(); i = selected_index(tv)
            if i is None:
                return
            order = [int(k) for k in tv.get_children()]       # visible order in this list
            pos = order.index(i)
            if not (0 <= pos + d < len(order)):
                return
            j = order[pos + d]
            steps[i], steps[j] = steps[j], steps[i]; redraw(tv, j)

        for txt, cmd in (("\u2192  Add", lambda: add_from_palette()), ("\u2190  Remove", remove_selected), ("\u25b2  Up", lambda: move_selected(-1)), ("\u25bc  Down", lambda: move_selected(1))):
            ttk.Button(mid_, text=txt, width=12, command=cmd).pack(pady=4)
        ttk.Label(mid_, text="or drag items\nbetween the lists", foreground=MUTED, justify="center").pack(pady=10)

        # ---- step fields (node / start / duration) below the lists
        fld = ttk.LabelFrame(lists, text="Selected step", padding=6); fld.pack(fill="x", pady=(6, 0))
        ttk.Label(fld, text="node").grid(row=0, column=0); v_node = tk.StringVar(value="1"); e_node = ttk.Entry(fld, textvariable=v_node, width=5); e_node.grid(row=0, column=1, padx=4)
        ttk.Label(fld, text="start (s)").grid(row=0, column=2, padx=(10, 0)); v_start = tk.StringVar(value="0.0"); e_start = ttk.Entry(fld, textvariable=v_start, width=8); e_start.grid(row=0, column=3, padx=4)
        ttk.Label(fld, text="duration (s)").grid(row=0, column=4, padx=(10, 0)); v_dur = tk.StringVar(value="2.0"); e_dur = ttk.Entry(fld, textvariable=v_dur, width=8); e_dur.grid(row=0, column=5, padx=4)
        ttk.Label(fld, text="label").grid(row=0, column=6, padx=(10, 0)); v_sync = tk.StringVar(value="A"); e_sync = ttk.Entry(fld, textvariable=v_sync, width=6); e_sync.grid(row=0, column=7, padx=4)
        lbl_hint = ttk.Label(fld, text="", foreground=MUTED); lbl_hint.grid(row=0, column=9, padx=12)
        self.lbl_node_map = ttk.Label(fld, text="", foreground=MUTED); self.lbl_node_map.grid(row=1, column=0, columnspan=8, sticky="w", pady=(4, 0))
        self._refresh_node_choices()
        def apply_fields():
            tv = current_tree(); i = selected_index(tv)
            if i is None:
                return
            s = steps[i]
            try:
                if v_type.get() != "parallel":
                    txt = (v_node.get() or "").strip()
                    if txt and not txt.lstrip("-").isdigit():
                        s.motor = txt                              # a motor id: the node is resolved when the test runs
                    else:
                        s.motor = ""; s.node = int(txt or s.node)
                if s.op == "dwell":
                    s.duration_s = float(v_dur.get() or s.duration_s)
                if s.op in ("move", "coupled_move"):
                    mv_ = self.moves.get(s.move_id)
                    d = float(v_dur.get() or 0.0)
                    s.duration_s = 0.0 if (mv_ is not None and abs(d - mv_.timeout_s) < 1e-9) else d
                if s.op == "sync":
                    s.params = {"label": v_sync.get().strip() or "A", "timeout_s": float(s.params.get("timeout_s", 30.0))}
                if s.op == "imu_track_save":
                    s.params = {"label": v_sync.get().strip() or "track"}
                if v_type.get() == "timed":
                    s.start_s = float(v_start.get() or 0.0)      # every step, actions included: the engine starts each at its start_s
            except ValueError as e:
                self._error("Step", "bad number: %s" % e); return
            redraw(tv, i)
        ttk.Button(fld, text="Apply to step", command=apply_fields).grid(row=0, column=8, padx=10)
        def show_fields(tv):
            i = selected_index(tv)
            if i is None:
                return
            s = steps[i]
            v_node.set(s.motor or str(s.node)); v_start.set("%.1f" % s.start_s); v_dur.set("%.1f" % s.duration_s if s.op == "dwell" else dur_of(s))
            is_action = s.op in self.ACTIONS
            e_start.state(["!disabled"] if v_type.get() == "timed" else ["disabled"])
            e_dur.state(["!disabled"] if s.op in ("dwell", "move", "coupled_move") else ["disabled"])
            e_node.state(["disabled"] if v_type.get() == "parallel" else ["!disabled"])
            v_sync.set(s.params.get("label", "A" if s.op == "sync" else "track") if s.op in ("sync", "imu_track_save") else v_sync.get())
            e_sync.state(["!disabled"] if s.op in ("sync", "imu_track_save") else ["disabled"])   # the label entry: a sync's checkpoint, a track's file name
            e_start.state(["!disabled"] if v_type.get() == "timed" else ["disabled"])
            lbl_hint.configure(text={"system": "connect every ticked interface, load the system configuration (the one selected on the Connection page unless the step names one), select every motor",
                                     "dwell": "a dwell always has a duration", "move": "duration: how long a sine or sweep runs, or the timeout of a ramp/step; it overrides the move's own timeout for this step",
                                     "sync": "parallel: a barrier every node with this label waits at; timed: a timestamped checkpoint",
                                     "coupled_move": "runs the move on the node's coupled group with the skew guard; duration as for a move"}.get(s.op, "actions have no duration; in a timed test every step starts at its start time, so give actions their own"))

        # ---- parallel: one tab per actuator
        pr = ttk.Frame(lists); pr.pack(fill="x", pady=(6, 0))
        v_newnode = tk.StringVar(value="2")
        btn_addnode = ttk.Button(pr, text="Add actuator list (node)", command=lambda: add_node_tab(int(v_newnode.get() or 2)))
        btn_addnode.pack(side="left"); ttk.Entry(pr, textvariable=v_newnode, width=5).pack(side="left", padx=4)
        ttk.Label(pr, text="parallel tests: one list per actuator; the tabs scroll left/right with the mouse wheel over them", foreground=MUTED).pack(side="left", padx=10)

        def add_node_tab(node):
            if node in trees:
                nb.select([k for k, tv in trees.items() if tv.node_key == node][0] and trees[node].master); return
            make_tree(node, "node %d" % node); redraw()

        def rebuild_tabs(*a):
            for tab in nb.tabs():
                nb.forget(tab)
            trees.clear()
            if v_type.get() == "parallel":
                nodes = sorted({s.node for s in steps}) or [1]
                for n in nodes:
                    make_tree(n, "node %d" % n)
                btn_addnode.state(["!disabled"])
            else:
                make_tree(0, "steps")
                btn_addnode.state(["disabled"])
            redraw()
        nb.bind("<MouseWheel>", lambda e: nb.select((nb.index(nb.select()) + (1 if e.delta < 0 else -1)) % max(1, len(nb.tabs()))))
        nb.bind("<Button-4>", lambda e: nb.select((nb.index(nb.select()) - 1) % max(1, len(nb.tabs()))))
        nb.bind("<Button-5>", lambda e: nb.select((nb.index(nb.select()) + 1) % max(1, len(nb.tabs()))))
        v_type.trace_add("write", rebuild_tabs)

        # ---- drag and drop
        drag = {"src": None, "idx": None}
        def pal_press(e):
            i = lb_pal.nearest(e.y); lb_pal.selection_clear(0, "end"); lb_pal.selection_set(i); drag.update(src="pal", idx=i)
        def drag_start(e, tv):
            row = tv.identify_row(e.y)
            drag.update(src=tv, idx=int(row) if row else None)
        def drag_motion(e):
            if drag["src"] is not None and drag["idx"] is not None:
                w.configure(cursor="hand2")
        def drag_drop(e, tv_release=None):
            w.configure(cursor="")
            src, idx = drag["src"], drag["idx"]
            drag.update(src=None, idx=None)
            if src is None or idx is None:
                return
            target = w.winfo_containing(e.x_root, e.y_root)
            tv_target = next((tv for tv in trees.values() if target is tv), None)
            if tv_target is None:
                if target is lb_pal and isinstance(src, ttk.Treeview):      # dropped a step back on the palette: remove
                    steps.pop(idx); redraw(src, min(idx, len(steps) - 1))
                return
            row = tv_target.identify_row(e.y_root - tv_target.winfo_rooty())
            at = int(row) if row else None
            if src == "pal":
                lb_pal.selection_clear(0, "end"); lb_pal.selection_set(idx)
                nb.select(tv_target.master)
                add_from_palette(at)
            elif isinstance(src, ttk.Treeview) and at is not None and at != idx:
                s = steps.pop(idx); steps.insert(at, s); redraw(tv_target, at)
        lb_pal.bind("<ButtonPress-1>", pal_press)
        lb_pal.bind("<B1-Motion>", drag_motion)
        lb_pal.bind("<ButtonRelease-1>", drag_drop)
        lb_pal.bind("<Double-Button-1>", lambda e: add_from_palette())

        # ---- save / cancel
        def save():
            t.name, t.type, t.description, t.steps = v_name.get(), v_type.get(), txt_desc.get("1.0", "end").strip(), steps
            t.dut = Dut(name=v_dut.get().strip(), part_number=v_pn.get().strip(), require_serial=bool(v_sn.get()))
            t.criteria = [dict(c) for c in criteria]
            t.monitor = dict(monitor)
            if not t.description:                                               # a default description, editable later: what the test does in one line
                kinds = [st.op for st in steps]
                t.description = "%s: %d step%s (%s)%s." % (t.name or t.test_id, len(steps), "" if len(steps) == 1 else "s", ", ".join(dict.fromkeys(kinds)),
                                                           (" on %s" % t.dut.name) if t.dut.name else "")
                txt_desc.insert("1.0", t.description)
            errs = t.validate(self.moves)
            if errs:
                self._error("Test", "\n".join(errs)); return
            if t.test_id not in self.tests:                       # a new test: its id says what it is for
                t.test_id = Test.next_id(self.tests, Test.id_prefix(steps, self.moves, self._context()))
            t.save(); self._refresh_tests(); self.log("test %s saved (%d steps, %s)" % (t.test_id, len(steps), t.type)); w.destroy()
        bot = ttk.Frame(w, padding=8); bot.pack(fill="x")
        ttk.Button(bot, text="Save test", style="BigGreen.TButton", command=save).pack(side="right")
        ttk.Button(bot, text="Cancel", command=w.destroy).pack(side="right", padx=6)
        rebuild_tabs()

    # ------------------------------------------------------------------ move definition (Move page)
    MOVE_FIELDS = [("name", "Name", "str", 28), ("kind", "Type", KINDS, 12), ("motor_type", "Motor", MOTOR_TYPES, 8),
                   ("plus_limit", "+limit", "f", 7), ("minus_limit", "-limit", "f", 7), ("target", "Target", "f", 7), ("amplitude", "Amplitude", "f", 7),
                   ("phase_s", "Phase s", "f", 7),
                   ("speed", "Speed", "f", 7), ("accel", "Accel", "f", 7), ("period_s", "Period s", "f", 7), ("kp", "Kp", "f", 7), ("kd", "Kd", "f", 7),
                   ("completion", "Completion", ("timed", "continuous"), 11), ("timeout_s", "Timeout s", "f", 7), ("tolerance", "Tolerance", "f", 7),
                   ("max_tracking", "Max tracking", "f", 7),
                   ("ff_torque_nm", "FF torque N m", "f", 7), ("gravity_nm", "Gravity N m", "f", 7), ("gravity_zero_deg", "Gravity zero deg", "f", 7)]
    FIELDS_PER_ROW = 15                     # Name .. Tolerance on the first row; FF torque, Gravity and Gravity zero on the second

    def _icon(self, name, dim=False):
        """Button icon; the dim variant is shown while the button is disabled (a plain ttk button
        with an image does not grey its image by itself, so a disabled Test looked enabled)."""
        if not hasattr(self, "_icons"):
            self._icons = {}
        key = name + ("~dim" if dim else "")
        if key not in self._icons:
            try:
                img = tk.PhotoImage(file=self._asset("icon_%s.png" % name))
                if dim:
                    w, h = img.width(), img.height()
                    out = tk.PhotoImage(width=w, height=h)
                    for yy in range(h):
                        row = []
                        for xx in range(w):
                            r, g, b = img.get(xx, yy)
                            grey = int(0.3 * r + 0.59 * g + 0.11 * b)
                            v = 190 + grey // 4                     # washed-out grey
                            row.append("#%02x%02x%02x" % (v, v, v))
                        out.put("{" + " ".join(row) + "}", to=(0, yy))
                    try:
                        for yy in range(h):
                            for xx in range(w):
                                if img.transparency_get(xx, yy):
                                    out.transparency_set(xx, yy, True)
                    except Exception:
                        pass
                    img = out
                self._icons[key] = img
            except Exception:
                self._icons[key] = None
        return self._icons[key]

    def _set_move_button(self, name, enabled: bool):
        b = self.move_buttons.get(name)
        if b is None:
            return
        b.state(["!disabled"] if enabled else ["disabled"])
        img = self._icon(name, dim=not enabled)
        if img is not None:
            b.configure(image=img)

    def _home_button(self, b, enabled: bool):
        """Enable or disable a home button, its icon dimmed with it (a ttk button does not grey its image by itself)."""
        b.state(["!disabled"] if enabled else ["disabled"])
        name = getattr(self, "home_icons", {}).get(b)
        img = self._icon(name, dim=not enabled) if name else None
        if img is not None:
            b.configure(image=img)

    def _ibutton(self, parent, icon, text, cmd, style="TButton"):
        """Icon button with the text as a tooltip-ish label underneath (keeps the row short)."""
        f = ttk.Frame(parent)
        img = self._icon(icon)
        b = ttk.Button(f, image=img, text=("" if img else text), command=cmd, style=style, width=3 if img else 8)
        b.pack()
        ttk.Label(f, text=text, font=("TkDefaultFont", 7)).pack()
        return f

    def _build_move_library(self, parent):
        self.mv_strip = self._motor_strip(parent); self.mv_strip.pack(anchor="w", fill="x", pady=(0, 4))
        box = ttk.LabelFrame(parent, text="Move definition (saved as JSON in moves/; limits are +/- from the node center, degrees for rotary)", padding=6)
        box.pack(anchor="w", fill="x", pady=(0, 6))
        self.move_library_box = box
        row0 = ttk.Frame(box); row0.pack(anchor="w", fill="x")
        ttk.Label(row0, text="Saved:").pack(side="left")
        self.v_move_sel = tk.StringVar()
        self.cmb_moves = ttk.Combobox(row0, textvariable=self.v_move_sel, state="readonly", width=46); self.cmb_moves.pack(side="left", padx=4)
        self.cmb_moves.bind("<<ComboboxSelected>>", lambda e: self._load_move_fields())
        self.lbl_move_id = ttk.Label(row0, text="id: -", font=("TkFixedFont", 9)); self.lbl_move_id.pack(side="left", padx=8)
        self.move_buttons = {}
        for icon, text, cmd, st in (("clear", "Clear", self._clear_move_fields, "TButton"),
                                    ("calc", "Calc", lambda: self._calculator(mv_from=self._move_from_fields), "TButton"),
                                    ("check", "Check", self._check_move_fields, "TButton"), ("play", "Test", self._run_move_fields, "Green.TButton"),
                                    ("stop", "Stop", self._stop_move_fields, "Red.TButton"),
                                    ("save", "Save", self._save_move_fields, "Green.TButton"), ("cancel", "Cancel", self._load_move_fields, "TButton")):  # noqa
            fr = self._ibutton(row0, icon, text, cmd, st); fr.pack(side="left", padx=3)
            self.move_buttons[icon] = fr.winfo_children()[0]
        # the home buttons are icon buttons like Cancel - the glyph on the button, the name in small text under it - in the colors they
        # had (Find: the page's button green, Go: the brighter green); the icon dims with the button (0.8.79)
        fr = self._ibutton(row0, "find_home", "Find Home", self._find_center_now); fr.pack(side="left", padx=(16, 3)); self.btn_find_home = fr.winfo_children()[0]
        fr = self._ibutton(row0, "go_home", "Go Home", self._go_home_now, "Green.TButton"); fr.pack(side="left", padx=3); self.btn_go_home = fr.winfo_children()[0]
        fr = self._ibutton(row0, "find_home_all", "Find Home All", lambda: self._home_all("find")); fr.pack(side="left", padx=(12, 3)); self.btn_find_home_all = fr.winfo_children()[0]
        fr = self._ibutton(row0, "go_home_all", "Go Home All", lambda: self._home_all("go"), "Green.TButton"); fr.pack(side="left", padx=3); self.btn_go_home_all = fr.winfo_children()[0]
        self.home_icons = {self.btn_find_home: "find_home", self.btn_go_home: "go_home", self.btn_find_home_all: "find_home_all", self.btn_go_home_all: "go_home_all"}
        self._home_button(self.btn_go_home, False); self._home_button(self.btn_go_home_all, False)
        self.btn_move_delete = ttk.Button(row0, text="Delete", style="Red.TButton", width=7, command=self._delete_move, state="disabled")
        self.btn_move_delete.pack(side="left", padx=8)
        self.btn_save_cfg_move = ttk.Button(row0, text="Save System Config", style="Green.TButton", width=18, command=self._save_syscfg, state="disabled")
        self.row_cfg_move = row0
        self.btn_save_cfg_move.pack(side="left", padx=(16, 3))
        self.lbl_cfg_saved_move = ttk.Label(row0, text="", foreground=OK); self.lbl_cfg_saved_move.pack(side="left", padx=4)
        # Find Home speeds for the active motor (stored per motor in the system configuration)
        hrow = ttk.Frame(box); hrow.pack(anchor="w", fill="x", pady=(6, 0))
        ttk.Label(hrow, text="Find Home speeds:").pack(side="left")
        self.home_vars = {}
        self.home_unit_labels = []
        for key, label in (("fast", "fast"), ("slow", "slow approach"), ("slow_zone", "slow zone"), ("center", "return to center"), ("ff", "gravity ff"), ("search_force", "search force")):
            ttk.Label(hrow, text=label).pack(side="left", padx=(10, 2))
            v = tk.StringVar(); self.home_vars[key] = v
            ttk.Entry(hrow, textvariable=v, width=7).pack(side="left")
            ul = ttk.Label(hrow, text="", foreground=MUTED); ul.pack(side="left", padx=(2, 0)); self.home_unit_labels.append((key, ul))
            v.trace_add("write", lambda *a: self._home_fields_changed())
        # the gravity feed-forward is part of the same per-motor set (key "ff") but lives in its own
        # "Move parameters" section under the move definition (_build_move_params), because it is not a
        # Find Home speed: it is applied on top of every command the motor gets
        for key in ("ff", "gravity_nm", "gravity_zero_deg"):
            v = tk.StringVar(value="0"); self.home_vars[key] = v
            v.trace_add("write", lambda *a: self._home_fields_changed())
        self._loading_home = False
        self._move_checked_ok = False
        self._loading_grp = False                   # the group strip itself is built under the coupling bar (gui.py)
        grid = ttk.Frame(box); grid.pack(anchor="w", fill="x", pady=(6, 0))
        self.mv_vars = {}
        self.mv_unit_labels = {}
        self.mv_widgets = {}
        shown = 0
        for key, label, typ, width in self.MOVE_FIELDS:
            v = tk.StringVar()
            if key == "motor_type":                      # follows the motor tab; no widget
                v.trace_add("write", lambda *a: self._move_fields_changed())
                self.mv_vars[key] = v; self.mv_unit_labels[key] = ttk.Label(grid, text="")
                continue
            i = shown; shown += 1
            r, col = (i // self.FIELDS_PER_ROW) * 3, i % self.FIELDS_PER_ROW
            ttk.Label(grid, text=label).grid(row=r, column=col, sticky="w", padx=(0 if col == 0 else 6, 0), pady=(8 if r else 0, 0))
            if isinstance(typ, tuple):
                w = ttk.Combobox(grid, textvariable=v, values=typ, state="readonly", width=width)
            else:
                w = ttk.Entry(grid, textvariable=v, width=width)
            w.grid(row=r + 1, column=col, sticky="w", padx=(0 if col == 0 else 6, 0))
            self.mv_widgets[key] = w
            ul = ttk.Label(grid, text="", foreground=MUTED, font=("TkDefaultFont", 8))
            ul.grid(row=r + 2, column=col, sticky="w", padx=(0 if col == 0 else 6, 0))
            self.mv_unit_labels[key] = ul
            v.trace_add("write", lambda *a: self._move_fields_changed())
            self.mv_vars[key] = v
        self.mv_vars["motor_type"].trace_add("write", lambda *a: self._update_move_units())
        self.mv_vars["kind"].trace_add("write", lambda *a: self._on_move_kind_changed())
        self.mv_vars["kind"].trace_add("write", lambda *a: self._update_phase_state())
        self.mv_type_widget = None
        self._update_move_units()
        rb = ttk.LabelFrame(box, text="Check result", padding=4); rb.pack(anchor="w", fill="x", pady=(6, 2))
        self.txt_move_check = tk.Text(rb, height=3, font=("TkFixedFont", 9), wrap="word", relief="solid", bd=1, bg=FIELD)
        self.txt_move_check.pack(fill="x")
        self.txt_move_check.tag_configure("pass", foreground=OK); self.txt_move_check.tag_configure("fail", foreground=BAD); self.txt_move_check.tag_configure("info", foreground=MUTED)
        self.txt_move_check.bind("<Key>", lambda e: "break")
        self._set_check_text([("press Check before Test or Save", "info")])
        cols = (("cid", "CHECK", 60), ("name", "NAME", 170), ("desc", "DESCRIPTION", 620), ("value", "VALUE", 80), ("limit", "LIMIT", 80), ("res", "RESULT", 70))
        self.tree_checks = ttk.Treeview(box, columns=[c[0] for c in cols], show="headings", height=8)
        for k, h, w in cols:
            self.tree_checks.heading(k, text=h, anchor="center"); self.tree_checks.column(k, width=w, anchor="w" if k == "desc" else "center")
        self.tree_checks.tag_configure("pass", foreground=OK); self.tree_checks.tag_configure("fail", foreground=BAD)
        self.tree_checks.pack(anchor="w", fill="x", pady=(2, 0))
        self.lbl_center = ttk.Label(box, text="", foreground=MUTED); self.lbl_center.pack(anchor="w")
        self._refresh_moves()
        self._clear_move_fields()
        self._update_home_buttons()

    def _update_move_units(self):
        """Unit captions under the fields follow the motor type: degrees for rotary, mm for linear."""
        u = self.units_linear if self.mv_vars["motor_type"].get() == "linear" else self.units
        units = {"name": "", "kind": "", "motor_type": "", "plus_limit": u + " from ctr", "minus_limit": u + " from ctr", "target": u + " from ctr",
                 "amplitude": u, "speed": u + "/s", "accel": u + "/s\u00b2", "period_s": "s", "phase_s": "s (followers lag)", "max_tracking": u + " (sine lag; 0 = report only)", "kp": "N m/rad", "kd": "N m s/rad",
                 "completion": "", "timeout_s": "s", "tolerance": u, "ff_torque_nm": "N m" if u in ("deg", "rad") else "N", "gravity_nm": "N m (m g r)" if u in ("deg", "rad") else "N", "gravity_zero_deg": u + " from ctr" if u in ("deg", "rad") else "-"}
        for key, lbl in self.mv_unit_labels.items():
            lbl.configure(text=units.get(key, ""))

    def _alive(self) -> bool:
        """False once the window is gone; callbacks scheduled from worker threads check this."""
        try:
            return bool(self.winfo_exists())
        except tk.TclError:
            return False

    def _refresh_moves(self):
        self.moves = Move.load_all()
        if not self._alive():
            return
        vals = ["%s  %s  [%s]" % (m.move_id, m.name, m.kind) for m in self.moves.values()]
        self.cmb_moves["values"] = vals
        try:
            self.sidebar.sync_motors()                                  # the moves under the sidebar's Moves > motor (0.8.108)
        except Exception:
            pass
        n = self._an()
        c = self.runner.nodes.get(n) if hasattr(self, "runner") else None
        if c and c.center_rad is not None and self.runner._cal_valid(n):
            k, u = (1000.0, "mm") if self._linear() else (180.0 / math.pi, "deg")
            self.lbl_center.configure(text="%s center %.2f %s (abs), stops %.2f / %.2f %s, travel %.2f %s" % (self._active_label(), c.center_rad * k, u, c.stop_neg_rad * k, c.stop_pos_rad * k, u, c.travel_rad * k, u))
        elif c and c.center_rad is not None:
            self.lbl_center.configure(text="stored center is for a %s actuator - press Find Home on this %s node" % (c.motor_type, getattr(self.master_, "motor_type", "?")))
        else:
            self.lbl_center.configure(text="%s center not found yet - press Find Home before ramps, sweeps or Go Home" % self._active_label())

    def _selected_move(self):
        s = self.v_move_sel.get()
        return self.moves.get(s.split("  ")[0]) if s else None

    DIST_FIELDS = ("plus_limit", "minus_limit", "target", "amplitude", "speed", "accel", "tolerance")   # in the file's unit (deg | mm)

    def _file_k(self, motor_type):
        """display unit -> file unit factor: rotary files are degrees, linear files are mm."""
        if motor_type == "linear":
            return 1.0 if self.units_linear == "mm" else 25.4            # in -> mm
        return 1.0 if self.units == "deg" else 180.0 / math.pi           # rad -> deg

    def _move_from_fields(self) -> Move:
        mv = Move(getattr(self, "_edit_move_id", None) or Move.next_id(self.moves, "linear" if self._linear() else "rotary", self._context()), "")
        for key, label, typ, width in self.MOVE_FIELDS:
            val = self.mv_vars[key].get()
            setattr(mv, key, float(val) if typ == "f" else val)
        mv.units = "deg" if mv.motor_type == "rotary" else "mm"
        mv.node = int(getattr(self, "active_node", 1) or 1)
        k = self._file_k(mv.motor_type)
        for key in self.DIST_FIELDS:
            setattr(mv, key, getattr(mv, key) * k)
        if mv.motor_type == "rotary":
            mv.gravity_zero_deg *= k
        # Gravity / Gravity zero come from the Move parameters (the motor's model), never typed per move
        gm = self._gravity_model(self._active_cfg() if hasattr(self, "_active_cfg") else None)
        if mv.motor_type == "rotary":
            mv.gravity_nm, mv.gravity_zero_deg = gm["gravity_nm"], gm["gravity_zero_deg"] * k
        else:
            mv.gravity_nm, mv.gravity_zero_deg = 0.0, 0.0
        return mv

    def _fields_from_move(self, mv: Move):
        self._edit_move_id = mv.move_id
        self._loading_fields = True
        try:
            k = self._file_k(mv.motor_type)
            for key, label, typ, width in self.MOVE_FIELDS:
                v = getattr(mv, key)
                if key in self.DIST_FIELDS or (key == "gravity_zero_deg" and mv.motor_type == "rotary"):
                    v = v / k
                self.mv_vars[key].set(("%g" % v) if isinstance(v, float) else str(v))
        finally:
            self._loading_fields = False
        self.lbl_move_id.configure(text="id: %s" % mv.move_id)
        self._apply_type_fields()
        if self.master_ and getattr(self.master_, "motor_type", None) and mv.motor_type != self.master_.motor_type:
            self.log("move %s is a %s move; this node is %s" % (mv.move_id, mv.motor_type, self.master_.motor_type))
        self._lock_move_type()
        self._move_fields_changed()
        if hasattr(self, "tree_checks"):
            self.tree_checks.delete(*self.tree_checks.get_children())
        self._update_delete_state()

    def _lock_move_type(self):
        """The move definition's motor type is the active motor's (there is no control for it); a
        saved move of the other type is shown, with a note, but will not check or run on this motor."""
        if not hasattr(self, "mv_vars"):
            return
        if self.master_ and getattr(self.master_, "motor_type", None):
            if self.mv_vars["motor_type"].get() != self.master_.motor_type and not self._editing_saved():
                self._fields_from_move(self._new_move_defaults())       # an unsaved move takes the motor's defaults
                return
            if not self._editing_saved():
                self.mv_vars["motor_type"].set(self.master_.motor_type)

    def _update_delete_state(self):
        import os
        saved = bool(self._edit_move_id) and self._edit_move_id in self.moves and os.path.exists(self.moves[self._edit_move_id].path())
        if hasattr(self, "btn_move_delete"):
            self.btn_move_delete.state(["!disabled"] if saved else ["disabled"])

    def pick_move(self, move_id):
        """Pick a move on the Moves page by its id, as choosing it in the page's list does (the sidebar's Moves > motor > move,
        0.8.108). False when the page has no such move."""
        want = next((v for v in (self.cmb_moves["values"] or ()) if str(v).split("  ", 1)[0] == move_id), None)
        if want is None:
            self._refresh_moves()
            want = next((v for v in (self.cmb_moves["values"] or ()) if str(v).split("  ", 1)[0] == move_id), None)
        if want is None:
            return False
        self.v_move_sel.set(want)
        self._load_move_fields()
        return True

    def picked_move_id(self):
        """The id of the move showing in the Moves page's list, "" when none."""
        try:
            return str(self.v_move_sel.get()).split("  ", 1)[0].strip()
        except Exception:
            return ""

    def _load_move_fields(self):
        try:
            self.sidebar.select_page(self.step)                        # the sidebar's move row follows the page's list (0.8.108)
        except Exception:
            pass
        mv = self._selected_move()
        if mv:
            self._fields_from_move(mv)

    def _new_move_defaults(self, use_cfg=True) -> Move:
        """A fresh move for the connected actuator: limits at half the specified travel minus a margin
        (10 deg rotary, 3 mm linear), gains and speeds suited to the type; with use_cfg the motor's
        stored settings for the kind (from the system configuration) replace those defaults."""
        mt = getattr(self.master_, "motor_type", "rotary") if self.master_ else "rotary"
        sp = getattr(self.master_, "spec", None) if self.master_ else None
        if sp is None:
            from .motion import spec_for
            sp = spec_for("", mt)
        lin = mt == "linear"
        half = (sp.half_travel * 1000.0 - 3.0) if lin else (math.degrees(sp.half_travel) - 10.0)
        half = max(1.0, round(half, 1))
        mv = Move(Move.next_id(self.moves, mt, self._context()), "new move", motor_type=mt, units="mm" if lin else "deg",
                  plus_limit=half, minus_limit=half, speed=20.0 if lin else 4.5, accel=100.0 if lin else 10.0,
                  kp=(self._motor_gains(self._active_cfg()) or default_gains("linear" if lin else "rotary"))["kp"],
                  kd=(self._motor_gains(self._active_cfg()) or default_gains("linear" if lin else "rotary"))["kd"], node=int(getattr(self, "active_node", 1) or 1))
        mc = self._active_cfg() if (use_cfg and hasattr(self, "_active_cfg")) else None
        st = mc.moves.get(mv.kind) if (mc and mc.type == mt) else None
        if st:
            for key, val in st.items():
                if hasattr(mv, key) and key not in ("kp", "kd"):      # the motion fields; the gains are the motor's saved pair
                    setattr(mv, key, val)
        g = self._motor_gains(mc) if mc is not None else {}
        if g:
            mv.kp, mv.kd = g["kp"], g["kd"]
        return mv

    def _resolve_test_nodes(self, t):
        """Steps that name a motor get their node number from the configuration the test runs with: the file its system step names,
        else the configuration loaded now. Returns the motor ids that could not be found ([] when all resolved or none named)."""
        if not any(s.motor for s in t.steps):
            return []
        from .syscfg import SYSCFG_DIR, SystemConfig
        cfg = None
        for s in t.steps:
            if s.op == "system" and (s.params or {}).get("config"):
                try:
                    cfg = SystemConfig.load(os.path.join(SYSCFG_DIR, s.params["config"]))
                except Exception as e:
                    self.log("cannot read %s to resolve motor names: %s" % (s.params["config"], e))
                break
        if cfg is None:
            cfg = self.syscfg
        ids = [m.id for m in cfg.motors]
        missing = t.resolve_nodes(ids)
        self.log("test %s: motors resolved against %s: %s" % (t.test_id, os.path.basename(getattr(cfg, "path", "") or "the loaded configuration") or "the loaded configuration",
                                                              ", ".join("%s=node %d" % (s.motor, s.node) for s in t.steps if s.motor)))
        return missing

    def _imu_zero_from_test(self, node, params, abort):
        """The `imu_zero` test step, run from the engine thread: pick the IMU (params["imu"]: any / node / usb / sim), zero its attitude
        where it is now (sensors.zero_imu, the same store as the Sensors page's Set zero) and reset the Monitor's IMU track and
        g-force statistics, so the test's recording starts from the origin. Returns (ok, detail)."""
        from . import sensors as S, config_pages as CP
        page = self.page_widgets.get(CP.PAGE["sensors"]) if hasattr(self, "page_widgets") else None
        want = str(params.get("imu", "any") or "any").lower(); hold_s = float(params.get("hold_s", 1.5) or 1.5)
        imus = list(getattr(page, "imus", []) or []) if page is not None else []
        lx = getattr(self, "livox", None)
        livox = list(lx.imus()) if lx is not None else []                          # the lidar's own IMU: "livox" (0.8.103), "livox_sim" / "livox_real" to say which
        if want.startswith("livox"):
            pick = [i for i in livox if want == "livox" or (i.sim is not None) == (want == "livox_sim")]
            if want == "livox" and len(pick) > 1:                                  # both open: the one the test's Monitor selection names, else the real one
                src = str((getattr(getattr(self.engine, "test", None), "monitor", None) or {}).get("source", ""))
                pick = [i for i in pick if "imu:" + IMK(i) == src] or [i for i in pick if i.sim is None] or pick
            if not pick:
                return False, "imu_zero: no Livox IMU is connected (put a lidar_connect step before this one, or connect it on the Lidars page)"
            imu = pick[0]
            ok, detail, _info = S.zero_imu(imu, hold_s=hold_s, abort=abort, log=self.log)
            if ok:
                def put_lx():
                    self._record_for_test(imu)
                    for rec in self._imu_recorders():
                        if rec.imu is imu or rec.key == IMK(imu):
                            rec.reset()
                self.ui_call(put_lx)
            return ok, ("%s: %s" % (imu.host, detail)) if detail else imu.host
        if not imus:
            imus = S.find_imus(getattr(self, "motors", []) or [])
            if not imus and getattr(self, "simulate", False) and page is not None:
                try:
                    self.ui_call(page.refresh); time.sleep(0.5); imus = list(page.imus)
                except Exception:
                    pass
        boards = [i for i in imus if getattr(i, "kind", "") in ("vn100", "spi_imu")]
        on_node = [i for i in boards if getattr(i, "host", "") == "node %d" % node]
        usb = [i for i in imus if getattr(i, "kind", "") == "vn100_serial"]; sims = [i for i in imus if getattr(i, "kind", "") == "vn100_sim"]
        pick = {"node": on_node, "usb": usb or (sims if getattr(self, "simulate", False) else []),     # under --sim the simulated VN-100 stands in for the one on USB (0.8.113)
                "sim": sims, "any": on_node or boards or usb or sims}.get(want, [])
        if not pick:
            return False, "imu_zero: no IMU for '%s' (step node %d; IMUs known: %s)" % (want, node, ", ".join(getattr(i, "host", "?") for i in imus) or "none")
        imu = pick[0]
        t_busy = time.monotonic()                                          # the page may still be reading the IMU just connected (imu_connect, 0.8.113): wait for it
        while page is not None and getattr(page, "_busy", False) and time.monotonic() - t_busy < 15.0:
            if abort is not None and abort.is_set():
                return False, "aborted"
            time.sleep(0.1)
        if page is not None and getattr(page, "_busy", False):
            return False, "imu_zero: the Sensors page is busy (%s)" % page._busy
        ok, detail, info = S.zero_imu(imu, hold_s=hold_s, abort=abort, log=self.log)
        if ok and page is not None:
            def put():
                try:
                    if page.cur is imu:
                        page._show_stored_mount(info["frame"])
                    if getattr(imu, "serial_no", None) or getattr(imu, "serial", None):
                        page.cur, keep = imu, page.cur
                        try:
                            page._mark("zero", {"before": info["before"], "after": info["after"], "by": "test step"})
                        finally:
                            page.cur = keep
                    self._record_for_test(imu)                             # 0.8.104: an IMU a test zeroes is recorded and logged for the run
                    for rec in self._imu_recorders():                      # the Monitor's recording of this IMU (every Monitor shows it)
                        if rec.imu is imu or rec.key == IMK(imu):
                            rec.reset()                                    # the track so far kept or dropped as Keep previous tracks says; velocity, position and the g-force statistics from the origin
                except Exception as e:
                    self.log("imu_zero: bookkeeping: %s" % e)
            self.ui_call(put)
        return ok, detail

    def _record_for_test(self, imu):
        """An IMU the running test uses (zeroed by imu_zero, connected by lidar_connect) is recorded and joins the run's IMU logs
        (0.8.104), so a run with the VN-100 and the lidar's IMU leaves a log of each. Tk thread."""
        if not getattr(self.engine, "running", False):
            return None
        try:
            from .gui_monitor_panel import recorder_for
            rec = recorder_for(self, imu)
            self._imu_capture_add(rec); self._imu_capture_primary()
            return rec
        except Exception as e:
            self.log("test: the IMU is not recorded: %s" % e)
            return None

    def _test_recorder(self, running_only=False):
        """The IMU recording a test's log, criteria and track steps use (0.8.103): the one the running test's Monitor selection names
        (its "monitor" source, "imu:<key>"), else the first the application holds - as before, when there was one IMU."""
        recs = self._imu_recorders(running_only)
        if not recs:
            return None
        src = str((getattr(getattr(self.engine, "test", None), "monitor", None) or {}).get("source", ""))
        return next((r for r in recs if "imu:" + r.key == src), recs[0])

    def _imu_connect_from_test(self, node, params, abort):
        """The `imu_connect` test step (0.8.113), run from the engine thread: connect the VectorNav VN-100 on USB - found on the USB
        serial ports by itself, as the Sensors page's Auto does - so the test does not depend on someone having connected it, check its
        serial number when the step names one, and, asked to (params["monitor"]), open the Monitor on it: the IMU is then recorded and
        logged for the run. Under --sim the simulated VN-100 stands in for the sensor. Returns (ok, detail)."""
        from . import config_pages as CP
        want = str(params.get("imu", "usb") or "usb").lower()
        if want != "usb":
            return False, "imu_connect: imu must be usb (not '%s'); the lidar's IMU is connected by lidar_connect" % want
        page = self.page_widgets.get(CP.PAGE["sensors"]) if hasattr(self, "page_widgets") else None
        if page is None:
            return False, "imu_connect: the Sensors page is not there"
        sim = bool(getattr(self, "simulate", False))
        try:
            if sim:
                if getattr(page, "sim_imu", None) is None:
                    self.ui_call(page.refresh)
                    t0 = time.monotonic()
                    while getattr(page, "sim_imu", None) is None and time.monotonic() - t0 < 3.0:
                        time.sleep(0.05)
                imu = page.sim_imu; how = "the simulated VN-100 stands in under --sim"
                if imu is None:
                    return False, "imu_connect: no simulated IMU"
            else:
                imu, how = page.connect_usb(port=str(params.get("port", "") or ""), baud=params.get("baud", "auto") or "auto",
                                            hz=int(params.get("rate_hz", 40) or 40), abort=abort)
        except Exception as e:
            return False, "imu_connect: %s" % e
        sn = str(getattr(imu, "serial_no", None) or getattr(imu, "serial", None) or "")
        need = str(params.get("serial", "") or "")
        if need and not sim and sn.lstrip("0") != need.lstrip("0"):
            return False, "imu_connect: the VN-100 on USB is serial %s, the test asks for %s" % (sn or "unknown", need)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0 and not imu.read().get("ok"):         # its data has to arrive
            if abort is not None and abort.is_set():
                return False, "aborted"
            time.sleep(0.05)
        if not imu.read().get("ok"):
            return False, "imu_connect: the VN-100 sends no data - is its USB cable in? (%s)" % how
        mon = params.get("monitor")
        shown = ""
        if mon:
            sel = dict(mon) if isinstance(mon, dict) else {"group": "Attitude", "signals": ["att_pitch", "att_roll", "att_yaw"], "window_s": 10.0}
            sel["source"] = "imu:" + IMK(imu)
            done = threading.Event(); opened = {}
            def put():
                try:
                    if not self.monitor_panels():
                        if not _AS.monitor_in_tests():                              # 0.1.4: Settings overrides the test file's step
                            opened["off"] = True
                            self.log("imu_connect: the Monitor is not opened (Settings: Monitor in tests is off); the IMU is recorded all the same")
                        else:
                            try:
                                self.open_monitor_window(); opened["yes"] = True
                            except Exception as e:
                                self.log("imu_connect: the Monitor window did not open (%s); the IMU is recorded all the same" % e)
                    self.apply_monitor_selection(sel, "imu_connect")
                    self._record_for_test(imu)
                except Exception as e:
                    self.log("imu_connect: Monitor: %s" % e)
                finally:
                    done.set()
            self.ui_call(put)
            done.wait(5.0)
            shown = "; recorded, Monitor not opened (Settings)" if opened.get("off") else "; Monitor%s on it" % (" opened" if opened else "")
        else:
            done = threading.Event()
            self.ui_call(lambda: (self._record_for_test(imu), done.set()))
            done.wait(3.0)
        return True, "VN-100 serial %s, %s; imu:%s%s" % (sn or "?", how, IMK(imu), shown)

    def _lidar_connect_from_test(self, node, params, abort):
        """The `lidar_connect` test step (0.8.103), run from the engine thread: connect the Livox Mid-360 - the simulated one, which
        rides the robot's chain at the Livox mount, or the one on the network - so its IMU can be zeroed, monitored and recorded.
        params: lidar ("sim" / "real" / "auto": simulated under --sim, else real), lidar_ip, host_ip (else the system configuration's
        lidars.livox, else the settings), mount ({"mount_mm", "mount_rpy_deg"}: the IMU's mount for this run, put into the robot
        model). A lidar already connected is kept. The test's Monitor selection is applied again, now that its IMU is there, and the
        test's IMU log follows it."""
        from . import livox as LX, kinematics as K
        lx = LX.manager(self)
        want = str(params.get("lidar", "auto") or "auto").lower()
        if want not in ("sim", "real", "auto"):
            return False, "lidar_connect: lidar must be sim, real or auto (not '%s')" % want
        key = ("sim" if getattr(self, "simulate", False) else "real") if want == "auto" else want
        mount = params.get("mount")
        if isinstance(mount, dict):
            try:
                K.set_mount(self, "livox", mount_rpy_deg=mount.get("mount_rpy_deg"), mount_mm=mount.get("mount_mm"))
            except Exception as e:
                return False, "lidar_connect: the mount is not usable (%s)" % e
        notes = []
        if lx.is_open(key):                                                       # 0.8.119: connected earlier but silent now (powered down since): connect again
            t1 = time.monotonic()
            while time.monotonic() - t1 < 1.5 and not lx.links[key]["imu"].read().get("ok"):
                time.sleep(0.05)
            if not lx.links[key]["imu"].read().get("ok"):
                self.log("lidar_connect: the lidar connected earlier sends no data - connecting again")
                try:
                    lx.disconnect(key)
                except Exception as e:
                    self.log("lidar_connect: closing the old connection: %s" % e)
        if not lx.is_open(key):
            st = lx.settings()
            try:
                notes = lx.connect(host_ip=str(params.get("host_ip") or st.get("host_ip", "") or ""), lidar_ip=str(params.get("lidar_ip") or st.get("lidar_ip", "") or ""),
                                   claim=bool(st.get("claim", True)), simulated=(key == "sim"), activate=False)
            except Exception as e:
                return False, "lidar_connect (%s): %s" % (key, e)
        imu = lx.links[key]["imu"]
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0 and not imu.read().get("ok"):          # the IMU stream has to arrive
            if abort is not None and abort.is_set():
                return False, "aborted"
            time.sleep(0.05)
        if not imu.read().get("ok"):
            return False, "lidar_connect (%s): the lidar sends no IMU data - is it powered? (or IMU data is switched off in the lidar, or its data goes to another host)" % key
        for n in notes:
            self.log("lidar_connect: " + n)
        done = threading.Event()
        def put():
            try:
                t = getattr(self.engine, "test", None)
                sel = dict(getattr(t, "monitor", None) or {})
                for p_ in (self.monitor_panels() if hasattr(self, "monitor_panels") else []):   # 0.8.118: a Monitor already up lists the lidar's IMU now
                    try:
                        p_.refresh_sources()
                    except Exception as e:
                        self.log("lidar_connect: the Monitor's tabs: %s" % e)
                if sel.get("source") == "imu:" + IMK(imu):
                    self.apply_monitor_selection(sel, "lidar_connect")              # its IMU is there now: recorded, and every Monitor shows it
                from .gui_monitor_panel import recorder_for
                self._imu_capture_add(recorder_for(self, imu)); self._imu_capture_primary()   # recorded and logged, beside any other IMU of the run (0.8.104)
            except Exception as e:
                self.log("lidar_connect: bookkeeping: %s" % e)
            finally:
                done.set()
        self.ui_call(put)
        done.wait(5.0)
        m = K.model_for(self, "livox")["imu"]
        return True, "%s; IMU %s; mount %s mm, roll, pitch, yaw %s deg" % (lx.links[key]["label"], "imu:" + IMK(imu), [round(float(v), 1) for v in m["mount_mm"]],
                                                                         [round(float(v), 1) for v in m.get("mount_rpy_deg", [0, 0, 0])])

    def _metrics_from_test(self, eng):
        """The analysis at the end of a test, for its pass / fail criteria (imu_analysis): the IMU recorded in an open IMU view, over
        the window from the last imu_track_clear / imu_zero step that passed (else the test's start) to the end; the step response of
        the IMU's attitude over every move step whose move is a step. {} when no IMU was recorded."""
        from . import imu_analysis as IA
        rec0 = self._test_recorder()
        if rec0 is None or not eng.results:
            return {}
        hist = rec0.track.hist
        self._imu_capture_primary()
        cap = list(getattr(self, "_imu_capture", []) or [])
        if cap:
            class _Cap:                                                            # the run's own samples, with the history's rows() interface
                def rows(self_, t_from=None, t_to=None, names=None):
                    sel = [s for s in cap if (t_from is None or s["t"] >= t_from) and (t_to is None or s["t"] <= t_to)]
                    keys = names or [k for k in (sel[0] if sel else cap[0]) if k not in ("t",)]
                    return [s["t"] for s in sel], {k: [s.get(k, float("nan")) for s in sel] for k in keys}
            hist = _Cap()
        starts = [r.t_start for r in eng.results if r.t_start]
        t_from = min(starts) if starts else None
        for r in eng.results:
            if r.status == "pass" and r.label.startswith(("imu_track_clear", "imu_zero")) and r.t_end:
                t_from = r.t_end                                                  # the statistics start over there, as the Monitor's do
        t, cols = hist.rows(t_from, None)
        metrics = IA.imu_metrics(t, cols)
        imus = []                                                                 # 0.8.117: each IMU of the run over the same window, for the criteria that name one
        try:
            from .gui_monitor_panel import imu_short
            for c_ in (getattr(self, "_imu_caps", {}) or {}).values():
                rec = c_["rec"]; own = rec is rec0
                if own:
                    m_ = {k: v for k, v in metrics.items()}
                else:
                    sel = [s for s in c_["samples"] if t_from is None or s["t"] >= t_from]
                    keys = [k for k in (sel[0] if sel else {}) if k != "t"]
                    m_ = IA.imu_metrics([s["t"] for s in sel], {k: [s.get(k, float("nan")) for s in sel] for k in keys})
                imus.append({"key": rec.key, "label": imu_short(rec.imu), "kind": str(getattr(rec.imu, "kind", "")), "primary": own,
                             "serial": str(getattr(rec.imu, "serial_no", None) or getattr(rec.imu, "serial", None) or ""), "metrics": m_})
        except Exception as e:
            self.log("test: the analysis of the run's other IMUs failed: %s" % e)
        responses = []
        for r in eng.results:
            if r.index >= len(eng.test.steps):
                continue
            s = eng.test.steps[r.index]
            mv = eng.moves.get(s.move_id) if s.op in ("move", "coupled_move") else None
            if mv is None or getattr(mv, "kind", "") != "step" or not r.t_start or not r.t_end:
                continue
            ts, cs = hist.rows(r.t_start - 0.3, r.t_end)
            idx = [i for i, ti in enumerate(ts) if ti >= r.t_start]
            if len(idx) < 6:
                continue
            ch = IA.pick_attitude_channel(cs, idx)
            resp = IA.step_response(ts, cs.get(ch, []), r.t_start)
            if resp:
                resp["channel"] = ch; resp["step"] = r.index + 1
                t0c = getattr(self, "_imu_capture_t0", None)
                if t0c:
                    resp["t_s"] = round(r.t_start - t0c, 3); resp["hold_s"] = round(r.t_end - r.t_start, 3)   # on the IMU log's clock (the Analyze window's plot)
                responses.append(resp)
        if responses:
            metrics.update(IA.step_metrics(responses))
            metrics["step.responses"] = responses                                  # kept for the report (not a criterion)
        if imus:
            metrics["imus"] = imus
        return metrics

    def _monitor_from_test(self, node, params):
        """The `monitor` test step, run from the engine thread: every Monitor shows the step's selection (and the IMU it names is
        recorded), as the test's own selection is applied at the start."""
        sel = params.get("selection") if isinstance(params.get("selection"), dict) else params
        if not isinstance(sel, dict) or not sel.get("source"):
            return False, "monitor: the step carries no selection (add it from the editor's palette with the Monitor open)"
        done = threading.Event(); opened = {}
        def put():
            try:
                if params.get("open", True) and not self.monitor_panels():            # 0.8.97: the step launches the Monitor window when none is up
                    if not _AS.monitor_in_tests():                                    # 0.1.4: Settings overrides the test file's step
                        opened["off"] = True
                        self.log("monitor step: the Monitor is not opened (Settings: Monitor in tests is off); the selection is recorded all the same")
                    else:
                        try:
                            self.open_monitor_window(); opened["yes"] = True
                        except Exception as e:
                            self.log("monitor step: the Monitor window did not open (%s); the IMU is recorded all the same" % e)
                self.apply_monitor_selection(sel, "test step")
            finally:
                done.set()
        self.ui_call(put)
        if not done.wait(5.0):
            return False, "the Monitor did not answer"
        p_ = (self.monitor_panels() or [None])[0]
        if opened.get("off"):
            return True, "Monitor not opened (Settings: Monitor in tests is off); recorded: %s" % sel.get("source", "")
        return True, "Monitor%s: %s" % (" opened" if opened else "", p_.describe_selection(sel) if p_ is not None else sel.get("source", ""))

    def _imu_recorders(self, running_only=False):
        """The IMU recordings the application holds (gui_monitor_panel.ImuRecorder): the Monitor's, shared by the page, the window and
        the test's IMU log, criteria and track steps."""
        from .gui_monitor_panel import recorders
        return recorders(self, running_only)

    def _imu_track_clear_from_test(self, node, params):
        """The `imu_track_clear` test step, run from the engine thread: every IMU recording's tracks are cleared (the kept ones too) and
        its velocity / position and g-force statistics start over. Nothing to do when no IMU is being recorded."""
        recs = self._imu_recorders()
        if not recs:
            return True, "no IMU is being recorded (pick the IMU on the Monitor, or give the test a Monitor selection): nothing to clear"
        done = threading.Event()
        def put():
            try:
                for rec in recs:
                    rec.clear_tracks(reset=True)
                for p in self.monitor_panels():
                    try:
                        if p.is_imu:
                            p.track3d.draw([], kept=())
                    except Exception:
                        pass
            finally:
                done.set()
        self.ui_call(put)
        if not done.wait(5.0):
            return False, "the Monitor did not answer"
        return True, "IMU tracks cleared; velocity, position and g-force statistics start over (%s)" % ", ".join(r.label for r in recs)

    def _imu_track_save_from_test(self, node, params, path_fn):
        """The `imu_track_save` test step (0.8.97), run from the engine thread: the IMU recording's track since the last imu_zero /
        imu_track_clear goes to the run's folder as <start stamp>_<serial>_<label>_track_<NNN>.<ext> in the Settings page's track
        format (params["label"]: find_home_all, sine_move, ...). The Monitor need not be open: the recording is."""
        from . import appsettings as A
        from . import trackfile as TF
        from .gui_monitor_panel import save_track_file
        recs = [r for r in (self._test_recorder(),) if r is not None]          # the test's IMU (0.8.103), as the log and the criteria
        if not recs:
            return False, "no IMU is being recorded (give the test a Monitor selection, or a monitor step, naming the IMU)"
        label = str(params.get("label") or "track").strip() or "track"
        fmt = A.get("track_format")
        path = path_fn(label, TF.FORMATS.get(fmt, TF.FORMATS[TF.DEFAULT])["ext"])
        out = {}
        done = threading.Event()
        def put():                                                                 # only the Monitor's settings are read on the GUI thread (0.8.99)
            try:
                panel = next((p for p in self.monitor_panels() if getattr(p, "is_imu", False) and getattr(p, "rec", None) is recs[0]), None)
                out["rezero"] = bool(panel.var_rezero.get()) if panel is not None else False
                out["lever"] = panel._lever_mm() if panel is not None else None
            except Exception as e:
                out["err"] = str(e)
            finally:
                done.set()
        self.ui_call(put)
        if not done.wait(10.0):
            return False, "the Monitor did not answer"
        if "err" in out:
            return False, "track not saved: %s" % out["err"]
        try:
            out["n"], out["truth"] = save_track_file(self, recs[0], path, fmt, rezero=out["rezero"], lever_mm=out["lever"])   # the file is written here, on the engine's thread
        except Exception as e:
            return False, "track not saved: %s" % e
        self.log("saved %d track points%s to %s (%s)" % (out["n"], " + the simulator's true path" if out["truth"] else "", path, TF.FORMATS[fmt]["label"]))
        extra = []
        from .gui_monitor_panel import imu_slug
        for cap in (getattr(self, "_imu_caps", {}) or {}).values():                # 0.8.104: every other IMU of the run, as <label>_<kind>_<serial>_track
            rec = cap["rec"]
            if rec is recs[0]:
                continue
            try:
                p2 = path_fn("%s_%s" % (label, imu_slug(rec.imu)), TF.FORMATS.get(fmt, TF.FORMATS[TF.DEFAULT])["ext"])
                n2, _ = save_track_file(self, rec, p2, fmt, rezero=out["rezero"], lever_mm=None)
                extra.append("%d points -> %s" % (n2, os.path.basename(p2)))
                self.log("saved %d track points of %s to %s" % (n2, rec.label, p2))
            except Exception as e:
                self.log("track of %s not saved: %s" % (rec.label, e))
        return True, "; ".join(["%d points -> %s" % (out["n"], os.path.basename(path))] + extra)

    def _system_setup_from_test(self, params):
        """The `system` test step, run from the engine thread: on the Tk thread connect every ticked
        interface (params["interfaces"] ticks those first), load params["config"] from systems/,
        and select every motor. Returns (ok, detail) once the motors are running, or on failure."""
        from .trace import trace
        done = threading.Event(); out = {"ok": False, "detail": ""}
        def finish(ok, detail):
            trace("system step finish: %s %s" % (ok, detail[:80])); out["ok"], out["detail"] = ok, detail; done.set()
        def stage_select():
            trace("system step: stage_select")
            try:
                cfg = params.get("config") or ""
                if cfg:
                    from .syscfg import SYSCFG_DIR
                    if not self._try_load_syscfg(os.path.join(SYSCFG_DIR, cfg), quiet=True):
                        finish(False, "system configuration %s was not accepted (see the log)" % cfg); return
                elif not (self.syscfg.path and os.path.exists(self.syscfg.path)):
                    # no configuration named and none loaded: identify the robot from the motors found, as the Robots page does; exactly one
                    # saved configuration that fits is loaded (several, or none: the discovery defaults stay, as before)
                    from . import robots as _R
                    hits = _R.matching_configs([(m.type, m.part) for m in self.syscfg.motors])
                    if len(hits) == 1 and self._try_load_syscfg(hits[0].path, quiet=True):
                        cfg = hits[0].file
                        self.log("system step: identified the robot, loaded %s" % cfg)
                for i, r in enumerate(self.select_rows):          # every Axon ticked
                    r["on"] = bool(r["slave"].is_axon)
                    try:
                        vals = list(self.tree_nodes.item(str(i), "values")); vals[0] = "\u2611" if r["on"] else "\u2610"; self.tree_nodes.item(str(i), values=vals)
                    except Exception:
                        pass
                def selected(ok):                           # the reads ran on a worker thread; the window kept painting meanwhile
                    if not ok or not self.motors or any(not mo["master"].running for mo in self.motors):
                        finish(False, "select did not start every motor (see the log)"); return
                    finish(True, "%d bus(es), %d motor(s) running%s: %s" % (len(self.buses), len(self.motors), (" with " + cfg) if cfg else "",
                           ", ".join(mo["cfg"].label() if mo.get("cfg") else "node %d" % mo["node"] for mo in self.motors)))
                self._select_async(selected)
            except Exception as e:
                finish(False, "system step failed: %s" % e)
        def poll_connect(t0):
            txt = self.lbl_connect.cget("text")
            if txt.startswith("connected"):
                stage_select(); return
            if txt.startswith(("failed", "timed out")) or time.monotonic() - t0 > 60:
                why = getattr(self, "_connect_error", "") if txt.startswith("failed") else ""
                finish(False, "connect %s%s" % (txt, (": " + why) if why else "")); return     # 0.8.120: with the reason
            self.after(100, poll_connect, t0)
        def start():
            trace("system step: start on the Tk thread")
            try:
                for n in params.get("interfaces") or []:
                    if n in self.if_vars:
                        self.if_vars[n].set(True)
                lost = [mo for mo in self.motors if getattr(mo["master"], "link_lost_at", None) is not None]
                if lost:                                        # 0.8.121: motors that were powered down since are connected again, not passed as running
                    self.log("system step: the link to %d motor(s) was lost - opening the buses again" % len(lost))
                if self.motors and not lost and all(mo["master"].running for mo in self.motors) and not params.get("reconnect"):
                    stage_select(); return                      # already connected and selected: just (re)load the configuration
                self._open(auto=False)                          # this step loads the configuration and selects the motors itself: no jump to the Robots page
                if not self.buses:
                    finish(False, "connect failed: %s" % (getattr(self, "_connect_error", "") or "no port to open")); return
                poll_connect(time.monotonic())
            except Exception as e:
                finish(False, "system step failed: %s" % e)
        trace("system step: scheduling start")
        self.ui_call(start)                                      # never after() from this thread: the Tk thread runs start from its tick
        done.wait(120.0)
        trace("system step: returned %s" % out["ok"])
        return out["ok"], out["detail"] or "system step timed out"

    def _context(self) -> str:
        """B / A / R from the loaded system configuration's name (bench*, arm, arm_rcm); B when none is loaded."""
        from .motion import context_of_config
        return context_of_config(getattr(self.syscfg, "path", "") or "")

    def _node_params(self, node):
        """A test step's base params for a node: the motor's saved home set (speeds, gravity ff) and its
        saved mode-5 gains, so enable / find_center / home / hold steps run exactly as the Move page buttons do."""
        from .syscfg import home_params
        mo = next((x for x in self.motors if x["node"] == int(node)), None)
        if mo is None:
            return {}
        p = home_params(mo["master"].motor_type, mo["cfg"].home if mo.get("cfg") else None)
        p.update(self._motor_gains(mo.get("cfg")))
        return p

    def _group_of_node(self, node):
        """(member nodes with the leader first, skew SI, {node: (delta SI, phase s)}) of the coupled
        group that holds this node; ([], 0, {}) when none."""
        mo = next((x for x in self.motors if x["node"] == int(node)), None)
        mc = mo.get("cfg") if mo else None
        if not mc or not mc.group or not self.coupling_on():
            return [], 0.0, {}
        idxs = [i for i in self.syscfg.group_members(mc.group) if i < len(self.motors)]
        members = [self.motors[i]["node"] for i in idxs]
        k = 1000.0 if mc.type == "linear" else 180.0 / math.pi
        skew = self.syscfg.group_skew(mc.group) / k
        offsets = {}
        for i in idxs[1:]:
            off = self.syscfg.member_offset(mc.group, self.motors[i]["cfg"].id)
            offsets[self.motors[i]["node"]] = (off["delta"] / k, off["phase_s"])
        return members, skew, offsets

    def _editing_saved(self) -> bool:
        """True while a move that exists on disk is loaded in the fields (a new, unsaved move is not)."""
        mid = getattr(self, "_edit_move_id", None)
        return mid is not None and mid in getattr(self, "moves", {})

    # ---- coupled group settings on the Move page ----
    def _group_info(self):
        """(group, leader index, member indexes) for the active motor, or (None, None, []) when
        it is not in a coupled group."""
        mc = self._active_cfg() if hasattr(self, "_active_cfg") else None
        if not mc or not mc.group or not self.motors or not self.coupling_on():
            return None, None, []
        idx = [i for i in self.syscfg.group_members(mc.group) if i < len(self.motors)]
        if len(idx) < 2:
            return None, None, []
        return mc.group, idx[0], idx

    def _group_offsets_si(self, mv=None):
        """{node: (delta_si, phase_s)} for the followers of the active motor's group. A move's own
        Phase (sine, sweep) replaces the group's configured phase when it is non-zero."""
        g, lead, idx = self._group_info()
        out = {}
        if g is None:
            return out
        mv_phase = float(getattr(mv, "phase_s", 0.0) or 0.0) if mv is not None and getattr(mv, "kind", "") in ("sine", "sweep") else 0.0
        for i in idx[1:]:
            mc = self.motors[i]["cfg"]; off = self.syscfg.member_offset(g, mc.id)
            k = 1000.0 if mc.type == "linear" else 180.0 / math.pi
            out[self.motors[i]["node"]] = (off["delta"] / k, mv_phase if mv_phase > 0 else off["phase_s"])
        return out

    def _update_phase_state(self):
        """The Phase field is live only for a sine or sweep on a coupled motor; greyed otherwise."""
        w = getattr(self, "mv_widgets", {}).get("phase_s")
        if w is None:
            return
        g, lead, idx = self._group_info()
        live = g is not None and self.mv_vars["kind"].get() in ("sine", "sweep")
        w.state(["!disabled"] if live else ["disabled"])
        ul = self.mv_unit_labels.get("phase_s")
        if ul is not None:
            ul.configure(text="s (followers lag)" if live else ("s (sine/sweep only)" if g is not None else "s (coupled only)"))

    def _load_group_strip(self):
        """Show the group's skew limit and each follower's delta and phase; hide when not coupled."""
        self._update_phase_state()
        if not hasattr(self, "grp_box"):
            return
        for w in self.grp_rows.winfo_children():
            w.destroy()
        g, lead, idx = self._group_info()
        if g is None:
            self.grp_box.pack_forget(); return
        self._loading_grp = True
        try:
            lead_cfg = self.motors[lead]["cfg"]; unit = "mm" if lead_cfg.type == "linear" else "deg"
            self.grp_box.configure(text="Coupled group %s settings - leader %s; the followers hold their delta and lag the leader by their phase" % (g, lead_cfg.label()))
            r0 = ttk.Frame(self.grp_rows); r0.pack(anchor="w", fill="x")
            ttk.Label(r0, text="Skew limit (unintended difference that disables the group)").pack(side="left")
            self.var_grp_skew = tk.StringVar(value="%g" % self.syscfg.group_skew(g))
            ttk.Entry(r0, textvariable=self.var_grp_skew, width=7).pack(side="left", padx=(6, 2))
            ttk.Label(r0, text=unit, foreground=MUTED).pack(side="left")
            self.var_grp_skew.trace_add("write", lambda *a: self._group_strip_changed())
            self.grp_vars = {}
            for i in idx[1:]:
                mc = self.motors[i]["cfg"]; off = self.syscfg.member_offset(g, mc.id)
                r = ttk.Frame(self.grp_rows); r.pack(anchor="w", fill="x", pady=(3, 0))
                ttk.Label(r, text="%s:" % mc.label(), width=14).pack(side="left")
                ttk.Label(r, text="position delta").pack(side="left")
                vd = tk.StringVar(value="%g" % off["delta"]); ttk.Entry(r, textvariable=vd, width=8).pack(side="left", padx=(4, 2))
                ttk.Label(r, text="%s ahead of the leader (from each center)" % unit, foreground=MUTED).pack(side="left")
                ttk.Label(r, text="time delta / phase").pack(side="left", padx=(14, 0))
                vp = tk.StringVar(value="%g" % off["phase_s"]); ttk.Entry(r, textvariable=vp, width=7).pack(side="left", padx=(4, 2))
                ttk.Label(r, text="s behind the leader (sine, sweep, ramps)", foreground=MUTED).pack(side="left")
                self.grp_vars[mc.id] = (vd, vp)
                vd.trace_add("write", lambda *a: self._group_strip_changed()); vp.trace_add("write", lambda *a: self._group_strip_changed())
            ttk.Label(self.grp_rows, text="Kept by Save System Config", foreground=MUTED, font=("TkDefaultFont", 8)).pack(anchor="w", pady=(3, 0))
        finally:
            self._loading_grp = False
        if not self.grp_box.winfo_ismapped():
            self.grp_box.pack(anchor="w", fill="x", pady=(0, 6), after=self.chk_coupled)

    def _group_strip_changed(self):
        if getattr(self, "_loading_grp", False):
            return
        g, lead, idx = self._group_info()
        if g is None:
            return
        try:
            sk = float(self.var_grp_skew.get())
            if sk > 0 and self.syscfg.couplings.get(g, {}).get("skew") != sk:
                self.syscfg.couplings.setdefault(g, {})["skew"] = sk; self._set_cfg_dirty()
                if hasattr(self, "var_skew") and not getattr(self, "_loading_skew", False):
                    self._load_skew_fields()
        except ValueError:
            pass
        for mid, (vd, vp) in getattr(self, "grp_vars", {}).items():
            try:
                d, ph = float(vd.get() or 0.0), float(vp.get() or 0.0)
            except ValueError:
                continue
            cur = self.syscfg.member_offset(g, mid)
            if cur["delta"] != d or cur["phase_s"] != ph:
                self.syscfg.set_member_offset(g, mid, d, ph); self._set_cfg_dirty()

    def _an(self) -> int:
        """The active motor's node number (1 when a single motor is selected the old way)."""
        return int(getattr(self, "active_node", 1) or 1)

    def _refresh_node_choices(self):
        """The editor's node numbers, named: 1 = MR_001 shoulder, 2 = ML_002 ..."""
        if not hasattr(self, "lbl_node_map"):
            return
        if self.motors:
            txt = "nodes: " + "   ".join("%d = %s (%s)" % (mo["node"], mo["cfg"].label() if mo.get("cfg") else "?", mo["master"].motor_type) for mo in self.motors)
        else:
            txt = "nodes: 1 = the selected motor (select motors on page 2 to name them)"
        self.lbl_node_map.configure(text=txt)

    def _stash_active_move(self, check=False):
        """Keep the Move page fields as the active motor's settings for the current kind (file units).
        With check=True the values are validated first and the failures are returned (nothing stored)."""
        mc = self._active_cfg() if hasattr(self, "_active_cfg") else None
        if mc is None or not hasattr(self, "mv_vars"):
            return []
        if not check and self._editing_saved():
            return []                    # a saved move being edited is not the motor's default setting
        try:
            mv = self._move_from_fields()
        except ValueError as e:
            return ["bad number: %s" % e] if check else []
        if mv.motor_type != mc.type:
            # the form still shows another type's numbers (build-time defaults, or a move of the other type):
            # never store them under this motor
            return ["the move is for a %s actuator; %s is %s" % (mv.motor_type, mc.label(), mc.type)] if check else []
        if check:
            errs = list(mv.validate())
            est = estimate(mv, self._actuator_model())
            errs += ["%s %s: %s vs limit %s" % (c.cid, c.name, c.value, c.limit) for c in est.checks if not c.passed]
            if errs:
                return errs
        from .syscfg import MOVE_SETTING_KEYS
        st = {k: getattr(mv, k) for k in MOVE_SETTING_KEYS}
        if mc.moves.get(mv.kind) != st:
            mc.moves[mv.kind] = st; self._set_cfg_dirty()
        return []

    def _load_motor_move_settings(self):
        """Move page fields <- the active motor's stored settings for the current kind (or its defaults),
        unless a saved move is being edited."""
        if not hasattr(self, "mv_vars"):
            return
        if self._editing_saved():
            self._load_home_fields(); return
        self._fields_from_move(self._new_move_defaults())
        self.lbl_move_id.configure(text="id: %s (new)" % Move.next_id(self.moves))
        self._load_home_fields()
        self._set_cfg_dirty(self.syscfg.dirty)

    def _on_move_kind_changed(self):
        if getattr(self, "_loading_fields", False) or self._editing_saved():
            return
        mc = self._active_cfg() if hasattr(self, "_active_cfg") else None
        if mc is None:
            return
        kind = self.mv_vars["kind"].get()
        st = mc.moves.get(kind)
        if not st:
            return
        self._loading_fields = True
        try:
            k = self._file_k(mc.type)
            for key, val in st.items():
                if key in self.mv_vars and key not in ("kp", "kd"):
                    v = val / k if (key in self.DIST_FIELDS or (key == "gravity_zero_deg" and mc.type == "rotary")) and isinstance(val, (int, float)) else val
                    self.mv_vars[key].set(("%g" % v) if isinstance(v, float) else str(v))
            g = self._motor_gains(mc)                                 # Kp/Kd for a move default come from the motor's saved mode-5 pair
            if g:
                for key in ("kp", "kd"):
                    if key in self.mv_vars:
                        self.mv_vars[key].set("%g" % g[key])
        finally:
            self._loading_fields = False

    def _clear_move_fields(self):
        """Clear: the type's own defaults, not the stored settings (so a stored setting can be reset;
        Save System Config then keeps the reset)."""
        self.v_move_sel.set("")
        self._edit_move_id = None
        self._fields_from_move(self._new_move_defaults(use_cfg=False))
        self.lbl_move_id.configure(text="id: %s (new)" % Move.next_id(self.moves))

    def _set_check_text(self, lines):
        """lines: list of (text, tag). Rendered one per line in the outlined result box."""
        if not hasattr(self, "txt_move_check"):
            return
        self.txt_move_check.configure(state="normal")
        self.txt_move_check.delete("1.0", "end")
        for i, (txt, tag) in enumerate(lines):
            self.txt_move_check.insert("end", txt + ("\n" if i < len(lines) - 1 else ""), tag)
        self.txt_move_check.configure(height=max(3, len(lines)))

    def _move_fields_changed(self):
        """Any edit invalidates the last Check: Save greys out until Check passes again."""
        if getattr(self, "_loading_fields", False):
            return
        self._move_checked_ok = False
        if hasattr(self, "move_buttons"):
            self._set_move_button("save", False); self._set_move_button("play", False)
            self._set_check_text([("fields changed - press Check before Test or Save", "info")])
        if hasattr(self, "_set_cfg_dirty") and self.motors:
            self._set_cfg_dirty()

    def _check_move_fields(self, quiet=False):
        try:
            mv = self._move_from_fields()
        except ValueError as e:
            self._set_check_text([("LIMITS: not checked", "info"), ("CALCULATION: FAIL - bad number: %s" % e, "fail")]); return None
        errs = mv.validate()
        est = estimate(mv, self._actuator_model())
        self.tree_checks.delete(*self.tree_checks.get_children())
        g, lead, gidx = self._group_info()
        who = (" [%s]" % self._active_label()) if g else ""
        for c in est.checks:
            self.tree_checks.insert("", "end", values=(c.cid, c.name + who, c.description, c.value, c.limit, "PASS" if c.passed else "FAIL"), tags=("pass" if c.passed else "fail",))
        for i, e in enumerate(errs):
            self.tree_checks.insert("", "end", values=("E-%d" % (i + 1), "Definition", e, "", "", "FAIL"), tags=("fail",))
        # line 1: parameter limits (C-8 .. C-13 and definition errors); line 2: calculated quantities (C-1 .. C-7)
        limit_ids = ("C-8", "C-9", "C-10", "C-11", "C-12", "C-13")
        lim_fail = [c for c in est.checks if c.cid in limit_ids and not c.passed]
        calc_fail = [c for c in est.checks if c.cid not in limit_ids and not c.passed]
        all_ok = not errs and not lim_fail and not calc_fail
        lines = []
        # a coupled group: the same move is checked against every other member's limits and spec
        if g:
            for i in gidx:
                mo = self.motors[i]
                if mo["master"] is self.master_:
                    continue
                est_m = estimate(mv, self._actuator_model(mo["master"]))
                fails = [c for c in est_m.checks if not c.passed]
                lab = mo["cfg"].label()
                for c in est_m.checks:
                    self.tree_checks.insert("", "end", values=(c.cid, "%s [%s]" % (c.name, lab), c.description, c.value, c.limit, "PASS" if c.passed else "FAIL"), tags=("pass" if c.passed else "fail",))
                if fails:
                    all_ok = False
                    lines.append(("GROUP %s (%s): FAIL - " % (g, lab) + "; ".join("%s %s (%s vs %s)" % (c.cid, c.name, c.value, c.limit) for c in fails), "fail"))
                else:
                    lines.append(("GROUP %s (%s): PASS - the move is within this member's limits and travel" % (g, lab), "pass"))
        if errs:
            lines.append(("DEFINITION: FAIL - " + "; ".join(errs), "fail"))
        if lim_fail:
            lines.append(("LIMITS: FAIL - " + "; ".join("%s %s (%s > limit %s)" % (c.cid, c.name, c.value, c.limit) for c in lim_fail), "fail"))
        else:
            lines.append(("LIMITS: PASS - every move parameter is within the A2 RCM Shaker limits", "pass"))
        if calc_fail:
            lines.append(("CALCULATION: FAIL - " + "; ".join("%s %s (%s vs %s)" % (c.cid, c.name, c.value, c.limit) for c in calc_fail), "fail"))
        else:
            lines.append(("CALCULATION: PASS - time %.1f s, peak vel %.2f %s/s, peak torque %.1f N m (ff %.1f), peak current %.2f A" % (
                est.total_time_s, est.peak_velocity, mv.units, est.peak_torque_nm, est.ff_peak_nm, est.peak_current_a), "pass"))
        lines.append(("MOVE: %s" % ("READY - Test and Save enabled" if all_ok else "NOT READY - fix the failures above, then Check again"), "pass" if all_ok else "fail"))
        self._set_check_text(lines)
        if self.master_ and mv.motor_type != self.master_.motor_type:
            all_ok = False
            lines.append(("MOVE: for a %s actuator; the connected node is %s - change 'motor type' or select the other node" % (mv.motor_type, self.master_.motor_type), "fail"))
            self._set_check_text(lines)
        self._move_checked_ok = all_ok
        self._set_move_button("save", all_ok); self._set_move_button("play", all_ok)
        return mv if all_ok else None

    def _actuator_model(self, master=None) -> ActuatorModel:
        master = master or self.master_
        mt = getattr(master, "motor_type", None) or self.mv_vars["motor_type"].get() if hasattr(self, "mv_vars") else "rotary"
        sp = getattr(master, "spec", None) if master else None
        if sp is None:
            from .motion import spec_for
            sp = spec_for("", mt)
        model = ActuatorModel.from_spec(sp)
        try:   # Limits page entries (SI), even before a connection
            lv = self._limits_si()
            model.max_current_a, model.max_spring_nm, model.max_velocity_radps = lv["max_motor_current_a"], lv["max_spring_nm"], lv["max_velocity_radps"]
            model.max_effort_nm, model.max_kp, model.max_kd, model.position_window_rad = lv["max_effort_nm"], lv["max_kp"], lv["max_kd"], lv["position_window_rad"]
        except Exception:
            pass
        if master:
            if master.motor_type != "linear":
                model.gear_ratio = master.gear_ratio
            L = master.limits
            model.max_current_a, model.max_spring_nm, model.max_velocity_radps, model.max_effort_nm = L.max_motor_current_a, L.max_spring_nm, L.max_velocity_radps, L.max_effort_nm
            model.max_kp, model.max_kd, model.position_window_rad = L.max_kp, L.max_kd, L.position_window_rad
            vb = master.telemetry.get("slow:bus_voltage__fxp_v")
            if vb and 10.0 < float(vb) < 100.0:
                model.bus_voltage_v = float(vb)
        return model

    def _save_move_fields(self):
        if not self._move_checked_ok:
            self._error("Save move", "Press Check first; Save is enabled only when every check passes"); return
        mv = self._check_move_fields()
        if mv is None:
            return
        if not mv.name.strip():
            self._error("Save move", "Give the move a name"); return
        mv.save(); self._refresh_moves()
        self.v_move_sel.set("%s  %s  [%s]" % (mv.move_id, mv.name, mv.kind)); self._edit_move_id = mv.move_id
        self.lbl_move_id.configure(text="id: %s" % mv.move_id)
        self._update_delete_state()
        self.log("move %s '%s' saved" % (mv.move_id, mv.name))

    def _run_move_fields(self):
        if not self._move_checked_ok:
            self._error("Test move", "Press Check first; Test is enabled only when every check passes"); return
        mv = self._check_move_fields()
        if mv is None:
            return
        if not self.master_ or not self.master_.running:
            self._error("Test move", "Connect, select and enable the drive first"); return
        self.move_gen = None
        ab = threading.Event(); self._move_abort = ab
        g, lead, gidx = self._group_info()
        if g:
            from dataclasses import replace
            members = [self.motors[i]["node"] for i in gidx]
            lead_cfg = self.motors[lead]["cfg"]
            skew_si = self.syscfg.group_skew(g) / (1000.0 if lead_cfg.type == "linear" else 180.0 / math.pi)
            offsets = self._group_offsets_si(mv)
            mv = replace(mv, node=members[0])
            self.log("testing move %s '%s' on coupled group %s (leader %s, %d member(s))" % (mv.move_id, mv.name, g, lead_cfg.label(), len(members)))
        else:
            self.log("testing move %s '%s'" % (mv.move_id, mv.name))
        def work():
            try:
                if g:
                    ok, detail = self.runner.run_coupled_move(mv, members, skew_si, ab, offsets)
                else:
                    ok, detail = self.runner.run_move(mv, ab)
            except Exception as e:                     # a runner fault is a failed move, never a dead thread
                ok, detail = False, "move raised %s: %s" % (type(e).__name__, e)
            self.ui_call(lambda: self.log("move %s %s: %s" % (mv.move_id, "PASS" if ok else "FAIL", detail)))
        threading.Thread(target=work, daemon=True).start()

    def _stop_move_fields(self):
        """Stop: abort whatever the Move page started on the active motor (a Test of the move
        fields, Find Home, Go Home, a generated move or a sweep) and hold the motor where it is.
        The drive stays enabled; this is a motion stop, not a disable (that is E-STOP / Disable)."""
        ab = getattr(self, "_move_abort", None)
        was_running = bool(ab is not None and not ab.is_set())
        if ab is not None:
            ab.set()
        self.move_gen = None
        if self.master_ and self.master_.running:
            self.master_.sweep_active = False
            self._stop_others()
            self._hold_here()
            self.log("Stop (%s): %s; holding at %.2f %s" % (self._active_label(),
                     "move aborted" if was_running else "no move was running",
                     self.u_pos(self.master_.position() or 0.0), self.master_.pos_unit))
        else:
            self.log("Stop: no enabled drive on the active tab")

    def _find_center_now(self):
        g, lead, gidx = self._group_info()
        if g:
            self._home_all("find", only=[self.motors[i] for i in gidx], why="coupled group %s" % g); return
        if not self.master_ or not self.master_.running:
            self._error("Find Home", "Connect and enable the drive first"); return
        if not (self.master_.status_word & D.SW_OPERATION_ENABLED):
            self._error("Find Home", "Enable the drive first"); return
        ab = threading.Event(); self._move_abort = ab
        self.move_gen = None
        self._homing = True
        self._home_button(self.btn_find_home, False); self._home_button(self.btn_go_home, False)
        self.log("Find Home (%s): searching for both end stops ..." % self._active_label())
        self._set_check_text([("Find Home (%s): starting" % self._active_label(), "info")])
        self._poll_runner_progress("Find Home")
        def work():
            if not self._wait_enabled(self.master_):
                ok, detail = False, "drive is not enabled (enable sequence did not finish)"
            else:
                ok, detail = self.runner.find_center(self._an(), self._home_params(), ab)
            def done():
                self._homing = False; self.runner.progress_map.clear()
                self.log("Find Home %s: %s" % ("PASS" if ok else "FAIL", detail))
                self._set_check_text([("Find Home (%s): %s - %s" % (self._active_label(), "PASS" if ok else "FAIL", detail), "pass" if ok else "fail")])
                if not ok:
                    self.log("Find Home failed: the drive has been disabled; enable it again before the next move")
                    self._error("Find Home", detail + "\n\nThe drive has been disabled.")
                self._refresh_moves(); self._update_home_buttons()
            self.ui_call(done)
        threading.Thread(target=work, daemon=True).start()

    def _build_move_params(self, parent):
        """Per-motor gravity model, kept by Save System Config and applied on top of every command the
        motor gets (hold on enable, Find Home, Go Home, jog, generated and runner moves, manual targets):
          linear  - Gravity feed-forward (N): the constant load on the screw at center
          rotary  - Gravity (N m) and Gravity zero (deg): a hanging load, torque = Gravity x sin(angle - zero)
        The move definition's Gravity fields mirror these (read-only) so Check sees the same model."""
        ttk.Label(parent, text="Move parameters (this motor)", style="Big.TLabel").pack(anchor="w", pady=(4, 0))
        box = ttk.LabelFrame(parent, text="Kept by Save System Config", padding=6)
        box.pack(anchor="w", fill="x", pady=(0, 6))
        self.move_params_box = box
        self.param_entries = {}
        row = ttk.Frame(box); row.pack(anchor="w", fill="x")
        ttk.Label(row, text="Linear Gravity Feed-forward:").pack(side="left")
        e = ttk.Entry(row, textvariable=self.home_vars["ff"], width=8); e.pack(side="left", padx=(6, 2)); self.param_entries["ff"] = e
        ul = ttk.Label(row, text="", foreground=MUTED); ul.pack(side="left"); self.home_unit_labels.append(("ff", ul))
        ttk.Label(row, text="Rotational Gravity Torque (horizontal position):").pack(side="left", padx=(24, 0))
        e = ttk.Entry(row, textvariable=self.home_vars["gravity_nm"], width=8); e.pack(side="left", padx=(6, 2)); self.param_entries["gravity_nm"] = e
        ttk.Label(row, text="N m", foreground=MUTED).pack(side="left")
        ttk.Label(row, text="Rotational Gravity Angle (horizontal):").pack(side="left", padx=(16, 0))
        e = ttk.Entry(row, textvariable=self.home_vars["gravity_zero_deg"], width=8); e.pack(side="left", padx=(6, 2)); self.param_entries["gravity_zero_deg"] = e
        ttk.Label(row, text="deg from ctr", foreground=MUTED).pack(side="left")
        self.btn_save_cfg_params = ttk.Button(row, text="Save System Config", style="Green.TButton", width=18, command=self._save_syscfg, state="disabled")
        self.row_cfg_params = row
        self.btn_save_cfg_params.pack(side="left", padx=(24, 3))
        self.lbl_cfg_saved_params = ttk.Label(row, text="", foreground=OK); self.lbl_cfg_saved_params.pack(side="left", padx=4)

    def _apply_type_fields(self):
        """Grey the fields that do not apply to the active motor's type, and mirror the gravity model into the
        move definition's (read-only) Gravity fields."""
        lin = self._linear() if hasattr(self, "_linear") else (getattr(self.master_, "motor_type", "rotary") == "linear")
        if hasattr(self, "param_entries"):
            self.param_entries["ff"].configure(state="normal" if lin else "disabled")
            for k in ("gravity_nm", "gravity_zero_deg"):
                self.param_entries[k].configure(state="disabled" if lin else "normal")
        if hasattr(self, "mv_widgets"):
            for k in ("gravity_nm", "gravity_zero_deg"):
                w = self.mv_widgets.get(k)
                if w is not None:
                    w.configure(state="disabled" if lin else "readonly")
            self._mirror_gravity_into_move()

    def _mirror_gravity_into_move(self):
        """The move definition's Gravity / Gravity zero show the motor's parameters (0 for a linear motor)."""
        if not hasattr(self, "mv_vars") or not hasattr(self, "home_vars") or "gravity_nm" not in self.home_vars:
            return
        lin = self._linear() if hasattr(self, "_linear") else False
        was = getattr(self, "_loading_fields", False)
        self._loading_fields = True
        try:
            for k in ("gravity_nm", "gravity_zero_deg"):
                val = "0" if lin else (self.home_vars[k].get() or "0")
                if self.mv_vars[k].get() != val:
                    self.mv_vars[k].set(val)
        finally:
            self._loading_fields = was

    def _gravity_model(self, mc):
        """{'ff', 'gravity_nm', 'gravity_zero_deg'} from a motor's stored home set."""
        h = (mc.home if mc is not None else None) or {}
        out = {}
        for k in ("ff", "gravity_nm", "gravity_zero_deg"):
            try:
                out[k] = float(h.get(k, 0.0) or 0.0)
            except (TypeError, ValueError):
                out[k] = 0.0
        return out

    # ---- Find Home speeds, per motor ----
    def _home_params(self):
        """The active motor's Find Home speeds (deg/s or mm/s) from the fields, else its stored/default set,
        plus its saved mode-5 gains (Kp/Kd) so the search, the return and the hold run at the stiffness saved
        for the motor rather than the runner's built-in defaults."""
        from .syscfg import home_params
        mc = self._active_cfg() if hasattr(self, "_active_cfg") else None
        mt = getattr(self.master_, "motor_type", "rotary") if self.master_ else "rotary"
        p = home_params(mt, mc.home if mc else None)
        if hasattr(self, "home_vars"):
            for k, v in self.home_vars.items():
                try:
                    p[k] = float(v.get())
                except ValueError:
                    pass
        p.update(self._motor_gains(mc))
        return p

    def _motor_gains(self, mc):
        """{"kp", "kd"} saved for mode 5 on this motor (Save gains for this mode); empty when none saved."""
        if mc is None or "5" not in getattr(mc, "mode_gains", {}):
            return {}
        g = mc.gains_for_mode(5)
        return {"kp": g["kp"], "kd": g["kd"]}

    def _load_home_fields(self):
        if not hasattr(self, "home_vars"):
            return
        from .syscfg import home_params
        mc = self._active_cfg() if hasattr(self, "_active_cfg") else None
        mt = getattr(self.master_, "motor_type", "rotary") if self.master_ else "rotary"
        p = home_params(mt, mc.home if mc else None)
        stored = (mc.home if mc else None) or {}
        self._loading_home = True
        try:
            for k, v in self.home_vars.items():
                val = p.get(k, stored.get(k, 0.0))
                try:
                    v.set("%g" % float(val))
                except (TypeError, ValueError):
                    v.set("0")
            u = "mm" if mt == "linear" else "deg"
            uff = "N" if mt == "linear" else "N m"
            for k, ul in self.home_unit_labels:
                ul.configure(text=(uff if k in ("ff", "search_force") else (u if k == "slow_zone" else u + "/s")))
        finally:
            self._loading_home = False
        self._apply_type_fields()

    def _home_fields_changed(self):
        if getattr(self, "_loading_home", False):
            return
        mc = self._active_cfg() if hasattr(self, "_active_cfg") else None
        if mc is None:
            return
        vals = {}
        for k, v in self.home_vars.items():
            try:
                vals[k] = float(v.get())
            except ValueError:
                return
        if vals != mc.home:
            mc.home = vals; self._set_cfg_dirty()
        if self.master_ is not None:
            self.master_.gravity_model = self._gravity_model(mc)
        self._mirror_gravity_into_move()

    def _poll_runner_progress(self, what):
        """While a Find Home or Go Home runs, the check box shows the runner's progress, one line per motor."""
        if not getattr(self, "_homing", False):
            return
        lines = []
        for mo in (self.motors or [{"node": self._an(), "cfg": None}]):
            p = self.runner.progress_map.get(mo["node"], "")
            if p:
                lab = mo["cfg"].label() if mo.get("cfg") else "node %d" % mo["node"]
                lines.append((p.replace(what, "%s (%s)" % (what, lab), 1), "info"))
        if lines:
            self._set_check_text(lines)
        self.after(200, lambda: self._poll_runner_progress(what))

    @staticmethod
    def _wait_enabled(m, timeout_s=6.0):
        """True once the drive is operation-enabled and its enable sequence has finished (a 1.7 unit
        takes a few seconds after Enable; a Find Home started inside that window was skipped or
        had its first targets overwritten by the end of the sequence)."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            if (m.status_word & D.SW_OPERATION_ENABLED) and m.enable_phase != "sdo" and m.enable_position is not None:
                return True
            if not m.enable_requested and not (m.status_word & D.SW_OPERATION_ENABLED):
                return False                                   # not enabled and nobody asked
            time.sleep(0.05)
        return bool(m.status_word & D.SW_OPERATION_ENABLED)

    def _home_all(self, what, only=None, why=""):
        """Find Home All / Go Home All: every selected motor at once, each on its own bus in its own thread.
        A motor still finishing its enable sequence is waited for (up to 6 s) rather than skipped.
        `only` restricts it to some motors: Find Home / Go Home on a coupled-group member homes the
        whole group together, since one member cannot be driven to its stops without the others."""
        if not self.motors:
            (self._find_center_now if what == "find" else self._go_home_now)(); return
        pool = only if only is not None else self.motors
        ready = [mo for mo in pool if mo["master"].running and ((mo["master"].status_word & D.SW_OPERATION_ENABLED) or mo["master"].enable_requested)]
        # coupled groups home as one unit (leader searches, followers mirror); a member whose
        # group-mates are not ready is not homed on its own
        units = []                                                   # [(group or None, [mo, ...])]
        if self.coupling_on():
            seen = set()
            for mo in ready:
                mc = mo.get("cfg"); g = mc.group if mc else None
                if g and g not in seen:
                    members = [self.motors[i] for i in self.syscfg.group_members(g) if i < len(self.motors)]
                    if len(members) >= 2:
                        seen.add(g)
                        if all(x in ready for x in members):
                            units.append((g, members))
                        else:
                            missing = [x["cfg"].label() for x in members if x not in ready]
                            self.log("%s: coupled group %s skipped - %s not enabled" % ("Find Home" if what == "find" else "Go Home", g, ", ".join(missing)))
                            ready = [x for x in ready if x not in members]
                        continue
                if not g or g not in seen:
                    units.append((None, [mo]))
            ready = [mo for g, ms in units for mo in ms]
        else:
            units = [(None, [mo]) for mo in ready]
        if not ready:
            self._error("Home All", "Enable the drives first (Enable page, Enable all)"); return
        if what == "go":
            ready = [mo for mo in ready if self.runner._cal_valid(mo["node"])]
            if not ready:
                self._error("Go Home All", "No motor has a center yet - run Find Home All first"); return
        skipped = [mo for mo in pool if mo not in ready]
        for mo in skipped:
            self.log("%s: %s skipped (not enabled%s)" % ("Find Home All" if what == "find" else "Go Home All", mo["cfg"].label() if mo.get("cfg") else "node %d" % mo["node"], " or no center" if what == "go" else ""))
        self._homing = True
        for b in (self.btn_find_home, self.btn_go_home, self.btn_find_home_all, self.btn_go_home_all):
            self._home_button(b, False)
        ab = threading.Event(); self._move_abort = ab; self.move_gen = None
        name = "Find Home" if what == "find" else "Go Home"
        scope = why or "All"
        self.log("%s %s: %d motor(s)%s" % (name, scope, len(ready), "".join("; group %s homes as one (leader %s)" % (g, ms[0]["cfg"].label()) for g, ms in units if g)))
        self._set_check_text([("%s %s: starting %d motor(s)" % (name, scope, len(ready)), "info")])
        self._poll_runner_progress(name)
        results = {}
        from .syscfg import home_params
        def work(unit):
            g, ms = unit
            for mo in ms:
                if not self._wait_enabled(mo["master"]):
                    for x in ms:
                        results[x["node"]] = (False, "drive is not enabled (enable sequence did not finish)" if x is mo else "coupled group %s not homed: %s is not enabled" % (g, mo["cfg"].label()))
                    return
            lead = ms[0]
            hp = home_params(lead["master"].motor_type, lead["cfg"].home if lead.get("cfg") else None)
            if g is None:
                mo = lead
                if what == "find":
                    results[mo["node"]] = self.runner.find_center(mo["node"], hp, ab)
                else:
                    hp1 = {"speed": hp["center"], "tolerance": 2.0 if mo["master"].motor_type == "linear" else 1.0, "ff": hp.get("ff", 0.0)}
                    hp1.update(self._motor_gains(mo.get("cfg")))
                    results[mo["node"]] = self.runner.home(mo["node"], hp1, ab)
                return
            nodes = [mo["node"] for mo in ms]
            k = 1000.0 if lead["cfg"].type == "linear" else 180.0 / math.pi
            skew_si = self.syscfg.group_skew(g) / k
            if what == "find":
                # every member searches on the leader's speeds but with its own gravity ff
                by_node = {}
                for mo in ms:
                    p = dict(hp)
                    own = home_params(mo["master"].motor_type, mo["cfg"].home if mo.get("cfg") else None)
                    p["ff"] = float(own.get("ff", 0.0) or 0.0)
                    p.update(self._motor_gains(mo.get("cfg")))          # each member at its own saved mode-5 gains
                    p.setdefault("center_tolerance", 3.0 if mo["master"].motor_type == "linear" else 1.5)   # coupled: 3 mm / 1.5 deg
                    by_node[mo["node"]] = p
                res = self.runner.find_center_coupled(nodes, hp, skew_si, ab, params_by_node=by_node)
            else:
                offsets = {}
                for mo in ms[1:]:
                    off = self.syscfg.member_offset(g, mo["cfg"].id); offsets[mo["node"]] = (off["delta"] / k, off["phase_s"])
                hp2 = {"speed": hp["center"], "tolerance": 3.0 if lead["master"].motor_type == "linear" else 1.5, "ff": hp.get("ff", 0.0)}   # a coupled pair shares its load: 3 mm
                hp2.update(self._motor_gains(lead.get("cfg")))
                res = self.runner.home_coupled(nodes, hp2, skew_si, ab, offsets)
            for mo in ms:
                results[mo["node"]] = res
        threads = [threading.Thread(target=work, args=(u,), daemon=True) for u in units]
        for th in threads:
            th.start()
        def wait():
            for th in threads:
                th.join()
            def done():
                self._homing = False; self.runner.progress_map.clear()
                try:
                    if not self.winfo_exists():
                        return                          # the window closed while the home was running
                except tk.TclError:
                    return
                lines = []
                for mo in ready:
                    ok, detail = results.get(mo["node"], (False, "no result"))
                    lab = mo["cfg"].label() if mo.get("cfg") else "node %d" % mo["node"]
                    self.log("%s %s: %s - %s" % (name, lab, "PASS" if ok else "FAIL", detail))
                    lines.append(("%s (%s): %s - %s" % (name, lab, "PASS" if ok else "FAIL", detail), "pass" if ok else "fail"))
                self._set_check_text(lines)
                if any(not results.get(mo["node"], (False, ""))[0] for mo in ready):
                    self._error(name + " All", "At least one motor failed; its drive has been disabled:\n\n" + "\n".join(
                        "%s: %s" % (mo["cfg"].label() if mo.get("cfg") else "node %d" % mo["node"], results.get(mo["node"], (False, "no result"))[1]) for mo in ready if not results.get(mo["node"], (False, ""))[0]))
                self._refresh_moves(); self._update_home_buttons()
            self.ui_call(done)
        threading.Thread(target=wait, daemon=True).start()

    def _go_home_now(self):
        g, lead, gidx = self._group_info()
        if g:
            self._home_all("go", only=[self.motors[i] for i in gidx], why="coupled group %s" % g); return
        if not self.master_ or not self.master_.running or not (self.master_.status_word & D.SW_OPERATION_ENABLED):
            self._error("Go Home", "Connect and enable the drive first"); return
        c = self.runner.nodes.get(self._an())
        if c is None or c.center_rad is None:
            self._error("Go Home", "Run Find Home first"); return
        ab = threading.Event(); self._move_abort = ab
        self.move_gen = None
        self._homing = True
        self._home_button(self.btn_go_home, False); self._home_button(self.btn_find_home, False)
        self.log("Go Home (%s): ramping to center" % self._active_label())
        self._set_check_text([("Go Home (%s): ramping to the center" % self._active_label(), "info")])
        self._poll_runner_progress("Go Home")
        def work():
            hp = self._home_params()
            hp0 = {"speed": hp["center"], "tolerance": 2.0 if self._linear() else 1.0, "ff": hp.get("ff", 0.0)}
            hp0.update({k: hp[k] for k in ("kp", "kd") if k in hp})
            ok, detail = self.runner.home(self._an(), hp0, ab)
            def done():
                self._homing = False; self.runner.progress_map.clear()
                self.log("Go Home %s: %s%s" % ("PASS" if ok else "FAIL", detail, "" if ok else " - the drive has been disabled"))
                self._set_check_text([("Go Home (%s): %s - %s" % (self._active_label(), "PASS" if ok else "FAIL", detail), "pass" if ok else "fail")])
                self._update_home_buttons()
            self.ui_call(done)
        threading.Thread(target=work, daemon=True).start()

    def _update_home_buttons(self):
        """Go Home is available only once a center has been found (this session or a stored one)."""
        have = self.runner._cal_valid(self._an())
        if hasattr(self, "btn_go_home"):
            if getattr(self, "_homing", False):          # a Find Home / Go Home in progress keeps every home button greyed
                for b in (self.btn_go_home, self.btn_find_home, self.btn_find_home_all, self.btn_go_home_all):
                    self._home_button(b, False)
                return
            self._home_button(self.btn_go_home, bool(have))
            self._home_button(self.btn_find_home, True)
            self._home_button(self.btn_find_home_all, True)
            any_cal = any(self.runner._cal_valid(mo["node"]) for mo in self.motors) if self.motors else have
            self._home_button(self.btn_go_home_all, bool(any_cal))

    def _delete_move(self):
        mv = self.moves.get(self._edit_move_id) if self._edit_move_id else None
        if mv and messagebox.askyesno("Delete move", "Delete %s '%s'?" % (mv.move_id, mv.name), parent=self):
            import os
            os.remove(mv.path()); self._refresh_moves(); self._clear_move_fields()
            self.log("move %s deleted" % mv.move_id)

    # ------------------------------------------------------------------ calculator
    def _calculator(self, mv_from=None):
        w = tk.Toplevel(self); w.title("Move calculator"); w.transient(self); w.geometry("1180x560")
        fr = ttk.Frame(w, padding=10); fr.pack(fill="both", expand=True)
        model = self._actuator_model()
        mfields = [("kt_nm_per_a", "Kt (N m / A, motor)"), ("gear_ratio", "Gear ratio"), ("efficiency", "Gear efficiency"), ("inertia_out_kgm2", "Inertia at output (kg m^2)"),
                   ("friction_nm", "Friction at output (N m)"), ("max_current_a", "Current clamp (A)"), ("max_spring_nm", "Spring clamp (N m)"), ("max_effort_nm", "Effort clamp (N m)"),
                   ("max_velocity_radps", "Velocity clamp (rad/s)"), ("max_kp", "Kp limit (N m/rad)"), ("max_kd", "Kd limit (N m s/rad)"), ("position_window_rad", "Position window (rad)"),
                   ("bus_voltage_v", "Bus voltage (V)"), ("ke_v_per_radps", "Ke (V per rad/s, motor)"), ("supply_current_a", "Supply current limit (A)")]
        try:
            mv = mv_from() if mv_from else self._move_from_fields()
        except ValueError:
            mv = Move("tmp", "from Move page")
        ttk.Label(fr, text="Move: %s '%s' [%s]   speed %.3g, accel %.3g, target %.3g, amplitude %.3g, limits +%.3g/-%.3g %s, feed-forward %.2g N m, gravity %.2g N m @ %.3g deg" % (
            mv.move_id, mv.name, mv.kind, mv.speed, mv.accel, mv.target, mv.amplitude, mv.plus_limit, mv.minus_limit, mv.units, mv.ff_torque_nm, mv.gravity_nm, mv.gravity_zero_deg),
            wraplength=1140).grid(row=0, column=0, columnspan=4, sticky="w", pady=(0, 8))
        vars_ = {}
        left = ttk.Frame(fr); left.grid(row=1, column=0, sticky="nw")
        for r, (key, label) in enumerate(mfields):
            ttk.Label(left, text=label).grid(row=r, column=0, sticky="w", pady=1)
            v = tk.StringVar(value="%g" % getattr(model, key)); ttk.Entry(left, textvariable=v, width=12).grid(row=r, column=1, sticky="w"); vars_[key] = v
        right = ttk.Frame(fr); right.grid(row=1, column=1, sticky="nsew", padx=(16, 0))
        fr.columnconfigure(1, weight=1); fr.rowconfigure(1, weight=1)
        lbl_sum = ttk.Label(right, text="", font=("TkFixedFont", 9), justify="left"); lbl_sum.pack(anchor="w")
        cols = (("cid", "CHECK", 60), ("name", "NAME", 170), ("desc", "DESCRIPTION", 460), ("value", "VALUE", 80), ("limit", "LIMIT", 80), ("res", "RESULT", 70))
        tree = ttk.Treeview(right, columns=[c[0] for c in cols], show="headings", height=10)
        for k, h, wd in cols:
            tree.heading(k, text=h, anchor="center"); tree.column(k, width=wd, anchor="w" if k == "desc" else "center")
        tree.tag_configure("pass", foreground=OK); tree.tag_configure("fail", foreground=BAD)
        tree.pack(fill="both", expand=True, pady=(6, 0))
        def calc():
            try:
                for key, _ in mfields:
                    setattr(model, key, float(vars_[key].get()))
            except ValueError as e:
                self._error("Calculator", "bad number: %s" % e); return
            e = estimate(mv, model)
            lbl_sum.configure(text=("distance %.3f %s   peak velocity %.3f %s/s   accel %.2f s   cruise %.2f s   TOTAL %.2f s\n"
                                    "peak torque %.2f N m (feed-forward %.2f)   cruise torque %.2f N m   PEAK CURRENT %.2f A   bus current %.2f A   back-EMF margin %.1f V") % (
                e.distance, mv.units, e.peak_velocity, mv.units, e.accel_time_s, e.cruise_time_s, e.total_time_s, e.peak_torque_nm, e.ff_peak_nm, e.cruise_torque_nm, e.peak_current_a, e.bus_current_peak_a, e.back_emf_margin_v))
            tree.delete(*tree.get_children())
            for c in e.checks:
                tree.insert("", "end", values=(c.cid, c.name, c.description, c.value, c.limit, "PASS" if c.passed else "FAIL"), tags=("pass" if c.passed else "fail",))
        ttk.Button(left, text="Calculate", style="BigGreen.TButton", command=calc).grid(row=len(mfields), column=0, columnspan=2, sticky="w", pady=8)
        calc()
