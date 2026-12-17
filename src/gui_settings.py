"""The Settings window: this computer's network ports for the motors and the lidar, the sensor setup pages, units and color theme.

The ports and addresses are saved in the system configuration (systems/a2_rcm_shaker_test_config.json, see ports.py); units, theme and
file names are settings of the program on this computer (appsettings.py). A setting that differs from its default is shown bold in the accent color,
the same way the Parameters page shows a changed parameter.
"""
import os
import threading
import tkinter as tk
from tkinter import ttk, messagebox

from . import config_pages as CP
from . import ports as PT
from . import shaker as SH

from . import appsettings as A
from . import theme as T
from .theme import ACCENT, MUTED, TEXT


class SettingsFrame(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent)
        self.app = app
        self.vars, self.rows = {}, {}
        ttk.Label(self, text="Settings", font=("TkDefaultFont", 13, "bold")).pack(anchor="w", padx=12, pady=(6, 0))
        ttk.Label(self, foreground=MUTED, justify="left",
                  text="The ports and the lidar addresses are saved in systems/%s; units, theme and file format in this computer's settings." % SH.CONFIG_FILE
                  ).pack(anchor="w", padx=12, pady=(0, 4))
        # the foot stays in view; everything between the heading and the foot scrolls (0.1.3: the page was cut off in a short window)
        foot = ttk.Frame(self); foot.pack(side="bottom", fill="x", padx=12, pady=(2, 6))
        self.btn_reset = ttk.Button(foot, text="Reset all to defaults", command=self.reset_all); self.btn_reset.pack(side="left")
        self.btn_restart = ttk.Button(foot, text="Restart now to apply the theme", command=self.restart)
        self.lbl_msg = ttk.Label(foot, text="", foreground=MUTED, justify="left"); self.lbl_msg.pack(side="left", padx=10)
        self.btn_restart.pack(side="left", padx=10); self.btn_restart.pack_forget()
        area = ttk.Frame(self); area.pack(side="top", fill="both", expand=True, padx=(12, 4))
        self.canvas = tk.Canvas(area, highlightthickness=0, bg=T.BG)
        self.scrollbar = ttk.Scrollbar(area, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=self.scrollbar.set)
        self.scrollbar.pack(side="right", fill="y"); self.canvas.pack(side="left", fill="both", expand=True)
        body = self.body = ttk.Frame(self.canvas)
        win = self.canvas.create_window((0, 0), window=body, anchor="nw")
        body.bind("<Configure>", lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(win, width=e.width))
        for ev in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            try:
                self.app.bind_all(ev, self._wheel, add="+")
            except Exception:
                pass
        self._build_ports(body)
        self._build_sensors(body)
        box = ttk.LabelFrame(body, text="Units, appearance and files"); box.pack(fill="x", pady=(0, 4))
        for s in A.SETTINGS:
            self._build_row(box, s)
        self.refresh()

    def _wheel(self, e):
        """The mouse wheel scrolls the page while the pointer is over it (and only when there is something to scroll)."""
        try:
            if not str(e.widget).startswith(str(self)) or self.canvas.yview() == (0.0, 1.0):
                return
            self.canvas.yview_scroll(-1 if (getattr(e, "delta", 0) > 0 or getattr(e, "num", 0) == 4) else 1, "units")
        except Exception:
            pass

    @staticmethod
    def _brief(text):
        """A setting's description cut to its first statement, for the one-line rows (the help has the rest)."""
        t = str(text)
        cut = min([k for k in (t.find(". "), t.find(": "), t.find("; ")) if k > 0] or [len(t)])
        return t[:cut].rstrip(".") + "."

    def _build_row(self, box, s):
        row = ttk.Frame(box); row.pack(fill="x", padx=8, pady=1)
        lab = ttk.Label(row, text=s.label, width=19); lab.pack(side="left")
        var = tk.StringVar(value=A.get(s.key)); self.vars[s.key] = var
        for c in s.choices:
            ttk.Radiobutton(row, text=c.capitalize() if len(c) > 3 else c, value=c, variable=var, command=lambda k=s.key: self._chose(k)).pack(side="left", padx=(0, 10))
        mark = ttk.Label(row, text="", width=26); mark.pack(side="left", padx=(4, 0))
        ttk.Label(row, text=self._brief(s.short), foreground=MUTED).pack(side="left", padx=(6, 0))
        self.rows[s.key] = (lab, mark)

    def _chose(self, key):
        ok, msg = A.set_value(key, self.vars[key].get())
        if ok:
            self.app.apply_setting(key, self.vars[key].get())
        self.lbl_msg.configure(text=msg, foreground=TEXT if ok else "red")
        self.refresh()

    def refresh(self):
        for s in A.SETTINGS:
            v = A.get(s.key)
            self.vars[s.key].set(v)
            lab, mark = self.rows[s.key]
            if A.is_default(s.key):
                lab.configure(font=("TkDefaultFont", 10)); mark.configure(text="default", foreground=MUTED)
            else:
                lab.configure(font=("TkDefaultFont", 10, "bold")); mark.configure(text="changed from default (%s)" % s.default, foreground=ACCENT)
        if A.get("theme") != T.NAME:
            self.btn_restart.pack(side="left", padx=10)
        else:
            self.btn_restart.pack_forget()

    def reset_all(self):
        n = A.reset_all()
        for s in A.SETTINGS:
            self.app.apply_setting(s.key, A.get(s.key))
        self.lbl_msg.configure(text="%d setting%s reset to the default." % (n, "" if n == 1 else "s") if n else "Every setting is already at its default.", foreground=TEXT)
        self.refresh()

    def restart(self):
        self.app.restart_app()

    # ------------------------------------------------------------------ network ports (ports.py)
    def _config_path(self):
        from .syscfg import SYSCFG_DIR
        return os.path.join(SYSCFG_DIR, SH.CONFIG_FILE)

    def _adapter_names(self):
        try:
            from .master import PysoemBackend
            return sorted(n for n, _ in PysoemBackend.adapters() if PT.is_wired(n))
        except Exception:
            return []

    def _build_ports(self, body):
        box = ttk.LabelFrame(body, text="Network ports"); box.pack(fill="x", pady=(0, 4))
        self.port_mode = tk.StringVar(value="auto")
        self.port_vars, self.port_boxes, self.port_motors = {}, {}, []
        self.var_lidar_ip, self.var_host_ip = tk.StringVar(), tk.StringVar()
        row = ttk.Frame(box); row.pack(fill="x", padx=8, pady=(3, 1))
        ttk.Label(row, text="Motor ports", width=17).pack(side="left")
        ttk.Radiobutton(row, text="Detect at connect", value="auto", variable=self.port_mode, command=self._ports_mode_changed).pack(side="left", padx=(0, 10))
        ttk.Radiobutton(row, text="Use the ports chosen below", value="manual", variable=self.port_mode, command=self._ports_mode_changed).pack(side="left", padx=(0, 16))
        self.btn_detect = ttk.Button(row, text="Detect now", command=self.detect_ports); self.btn_detect.pack(side="left")
        self.btn_save_ports = ttk.Button(row, text="Save ports", command=self.save_ports); self.btn_save_ports.pack(side="left", padx=8)
        self.ports_rows = ttk.Frame(box); self.ports_rows.pack(fill="x", padx=8, pady=1)       # the three motors side by side (load_ports)
        row = ttk.Frame(box); row.pack(fill="x", padx=8, pady=1)
        ttk.Label(row, text="Lidar", width=17).pack(side="left")
        ttk.Label(row, text="lidar address").pack(side="left")
        ttk.Entry(row, textvariable=self.var_lidar_ip, width=15).pack(side="left", padx=(4, 12))
        ttk.Label(row, text="this computer's address on the lidar port").pack(side="left")
        ttk.Entry(row, textvariable=self.var_host_ip, width=15).pack(side="left", padx=4)
        ttk.Label(row, text="(blank = found by itself)", foreground=MUTED).pack(side="left")
        self.lbl_ports = ttk.Label(box, text="", foreground=MUTED, wraplength=980, justify="left"); self.lbl_ports.pack(anchor="w", padx=8, pady=(1, 4))
        self.load_ports()

    def _ports_note(self, text, ok=True):
        self.lbl_ports.configure(text=text, foreground=TEXT if ok else "red")

    def load_ports(self):
        """Fill the rows from the configuration file: one row per motor of the configuration, with the wired ports of this computer."""
        try:
            section, motors = PT.read(self._config_path())
        except Exception as e:
            self._ports_note("systems/%s could not be read (%s). Run tools/import_from_axondrive.py to bring it over from AxonDrive." % (SH.CONFIG_FILE, e), ok=False)
            return
        names = self._adapter_names()
        for w in self.ports_rows.winfo_children():
            w.destroy()
        self.port_motors, self.port_vars, self.port_boxes = motors, {}, {}
        ttk.Label(self.ports_rows, text="", width=17).pack(side="left")
        for mid, mt in motors:
            ttk.Label(self.ports_rows, text="%s (%s)" % (mid, mt)).pack(side="left")
            v = tk.StringVar(value=section["motors"].get(mid, "")); self.port_vars[mid] = v
            cb = ttk.Combobox(self.ports_rows, textvariable=v, values=[""] + names, width=18); cb.pack(side="left", padx=(4, 14))
            self.port_boxes[mid] = cb
        self.port_mode.set(section["mode"])
        try:
            import json
            with open(self._config_path()) as f:
                lv = (json.load(f).get("lidars") or {}).get("livox") or {}
            self.var_lidar_ip.set(str(lv.get("lidar_ip", "") or "")); self.var_host_ip.set(str(lv.get("host_ip", "") or ""))
        except Exception:
            pass
        self._ports_mode_changed(note=False)
        left = dict(PT.skipped(names, lidar_ip=self.var_lidar_ip.get().strip()))
        self._ports_note("Wired ports on this computer: %s. Detection opens every wired port except the computer's network port and the lidar's port."
                         % (", ".join("%s%s" % (n, " (not opened: %s)" % left[n] if n in left else "") for n in names) or "none found"))

    def _ports_mode_changed(self, note=True):
        manual = self.port_mode.get() == "manual"
        for cb in self.port_boxes.values():
            cb.state(["!disabled"] if manual else ["disabled"])
        if note:
            self._ports_note("Not saved yet - press Save ports." + ("" if manual else " With detection the rotary motor's port and the two linear motors' ports are "
                             "found from the actuators that answer, each time the motors are connected."))

    def ports_section(self):
        return {"mode": self.port_mode.get(), "motors": {mid: self.port_vars[mid].get().strip() for mid, _ in self.port_motors}}

    def save_ports(self):
        """Save the mode, the motors' ports and the lidar addresses into the configuration file; says what was saved, or what stops it."""
        section = self.ports_section()
        ids = [i for i, _ in self.port_motors]
        if not ids:
            self._ports_note("Nothing to save: systems/%s is missing." % SH.CONFIG_FILE, ok=False); return False
        if section["mode"] == "manual":
            names = self._adapter_names()
            _, why = PT.chosen(section, ids, names or list(section["motors"].values()), ipv4=lambda n: "")
            if why:
                self._ports_note("Not saved: " + why, ok=False); return False
        lip, hip = self.var_lidar_ip.get().strip(), self.var_host_ip.get().strip()
        if not PT.valid_ip(lip, allow_blank=True) or not PT.valid_ip(hip, allow_blank=True):
            self._ports_note("Not saved: an address must look like 192.168.1.175 (four numbers).", ok=False); return False
        try:
            saved = PT.write(self._config_path(), section, lidar={"lidar_ip": lip, "host_ip": hip})
        except Exception as e:
            self._ports_note("Not saved: %s" % e, ok=False); return False
        cfg = getattr(self.app, "syscfg", None)
        if cfg is not None and os.path.basename(getattr(cfg, "path", "") or "") == SH.CONFIG_FILE:      # the loaded copy too, so a later save keeps it
            cfg.ports = dict(saved)
            lv = cfg.lidars.setdefault("livox", {}); lv["lidar_ip"], lv["host_ip"] = lip, hip
        self._ports_note("Saved to systems/%s: %s. It takes effect at the next connect." % (SH.CONFIG_FILE,
                         "the motors' ports are detected at connect" if saved["mode"] == "auto" else
                         ", ".join("%s on %s" % (m, p) for m, p in saved["motors"].items())))
        try:
            self.app.log("settings: ports saved (%s)" % saved["mode"])
        except Exception:
            pass
        return True

    def detect_ports(self, scan=None):
        """Open each wired port (not the computer's network port, not the lidar's), see which actuator answers, and fill the rows (not saved
        until Save ports).
        The scan runs on a worker thread; the rows are filled on the Tk thread. scan: (port) -> [types], for the tests."""
        if getattr(self.app, "buses", None):
            found = getattr(self.app, "ports_found", None) or {}
            self._ports_note("The motors are connected%s. Disconnect to detect again." % (
                             (": " + ", ".join("%s on %s" % kv for kv in found.items())) if found else ""), ok=bool(found))
            for m, p in found.items():
                if m in self.port_vars:
                    self.port_vars[m].set(p)
            return
        every = self._adapter_names(); lidar_ip = self.var_lidar_ip.get().strip()
        names = PT.candidates(every, lidar_ip=lidar_ip)
        self._skipped = PT.skipped(every, lidar_ip=lidar_ip)
        if not names:
            self._ports_note("No wired port to open was found - are the EtherCAT adapters plugged in?" + PT.skipped_text(self._skipped), ok=False); return
        self.btn_detect.state(["disabled"])
        self._ports_note("Detecting on %s ... (the motors must be powered)" % ", ".join(names))
        scan = scan or self._scan_port
        motors = list(self.port_motors)

        def work():
            found, errs = [], []
            for n in names:
                try:
                    found.append((n, scan(n)))
                except Exception as e:
                    found.append((n, [])); errs.append("%s: %s" % (n, e))
            self.app.ui_call(self._detected, found, errs, motors)
        threading.Thread(target=work, daemon=True).start()

    @staticmethod
    def _scan_port(name):
        from .master import AxonMaster, PysoemBackend
        m = AxonMaster(PysoemBackend(name), log=lambda *_: None)
        try:
            return ["linear" if str(getattr(s, "motor_type", "")).lower() == "linear" else "rotary" for s in m.open_and_scan() if s.is_axon]
        finally:
            m.stop()

    def _detected(self, found, errs, motors):
        try:
            self.btn_detect.state(["!disabled"])
        except tk.TclError:
            return                                              # Settings was closed meanwhile
        order, why = PT.arrange(found, [t for _, t in motors])
        if why:
            hint = ""
            if errs and not any(t for _, t in found):
                from .gui import raw_socket_hint
                hint = raw_socket_hint("; ".join(errs)) or "; ".join(errs)
            self._ports_note("Detection: %s%s%s" % (why, (" - " + hint) if hint else "", PT.skipped_text(getattr(self, "_skipped", []))), ok=False); return
        for m, p in PT.assignment(order, found, [i for i, _ in motors]).items():
            self.port_vars[m].set(p)
        self._ports_note("Found: %s. Not saved yet - press Save ports (choose \"Use the ports chosen below\" to fix them, or leave detection on)."
                         % ", ".join("%s on %s" % (m, self.port_vars[m].get()) for m, _ in motors))

    # ------------------------------------------------------------------ the sensor setup pages
    def _build_sensors(self, body):
        box = ttk.LabelFrame(body, text="Sensors"); box.pack(fill="x", pady=(0, 4))
        row = ttk.Frame(box); row.pack(fill="x", padx=8, pady=3)
        ttk.Label(row, text="Setup pages", width=17).pack(side="left")
        for text, page in (("VN-100 IMU", "sensors"), ("Livox IMU", "imu_livox"), ("Lidar", "lidars")):
            ttk.Button(row, text=text, command=lambda p=page: self.app.open_app("user", CP.PAGE[p])).pack(side="left", padx=(0, 8))
        ttk.Label(row, text="connect, check the live attitude or point cloud, set the mount orientation", foreground=MUTED).pack(side="left", padx=6)
