#!/usr/bin/env python3
"""A2 RCM Shaker 0.8 Station - interface prototype (no hardware, no motion).

A QGroundControl-style shell: a fixed toolbar with a view selector and expandable status indicators,
one sidebar tree per view with sections and sub-pages, a readiness checklist, and placeholder pages
that show what each one will hold. Run:  python3 axondrive_station.py
"""
import tkinter as tk
from tkinter import ttk

NAVY, TEAL, GREY, LIGHT, OK, WARN, BAD, WHITE = "#1b2a38", "#0b7285", "#5c6670", "#f1f3f5", "#2a9d4b", "#c77d00", "#c92a2a", "#ffffff"

# ----- the views, their sidebar trees and the checklist state each page reports -----
# state: "done" green, "todo" red (needed), "part" amber, "idle" grey (not needed yet)
VIEWS = {
    "Configure": [
        ("Summary", None, "every page's state at a glance; the loaded file; what Readiness is waiting for"),
        ("Network", [("Interfaces", "tick NICs or the simulator, Connect, Rescan, the slave table")], None),
        ("Configuration", [("System file", "pick, Load, Save, Save as; motor ids, names, firmware per motor")], None),
        ("Joints", [("Define", "name, member motors, leader, follower delta and phase"),
                    ("Guard", "skew limit, search force, home speeds, centre tolerance, hold on enable"),
                    ("Status", "armed / holding / released, last skew, calibration by serial")], None),
        ("Sensors", [("Discovery", "internal Axon IMUs, external VN100 / BMI270, links"),
                     ("Mounting", "sensor to joint, frame and orientation"),
                     ("Calibration", "at-rest bias, gravity vector, alignment, live readout")], None),
        ("Limits", [("Per motor", "velocity, effort, Kp/Kd ceilings, window, current, spring, bus floor")], None),
        ("Gravity and gains", [("Per joint", "gravity model, saved mode gains, the measure helper")], None),
        ("Parameters", [("Read / write", "drive parameters and services by name; mode with its description"),
                        ("Snapshot", "capture and compare a drive's parameter set")], None),
    ],
    "Motion": [
        ("Profiles", None, "define / check / try / save a profile on the selected joint; C-checks"),
        ("Home", None, "Find Home, Go Home, the calibration by serial"),
        ("Manual", None, "jog, generated sine / step / ramp, sweep, Apply / Hold; command on the wire"),
        ("Actions", None, "sequence motions across joints with timing; run one"),
    ],
    "Test": [
        ("Run", None, "test list, Run / Stop, Progress, result, Test Next DUT"),
        ("Editor", None, "steps, palette, start times, durations, sync labels"),
        ("Criteria", None, "named pass/fail checks: tracking, settling, skew, sensor-derived"),
        ("Reports", None, "browse, open, compare runs; export"),
    ],
    "Analyze": [
        ("Capture", None, "motors and sensors on one time base; record and save"),
        ("Logs", None, "status logs and reports; decoded fault and warning history"),
        ("Inspector", None, "raw PDO and SDO traffic for a motor"),
        ("Characterize", None, "tracking, settling, g at the fixture, spectra"),
        ("Learn", None, "joint-level optimisation from measured runs"),
        ("Optimize", None, "system-level actions across joints"),
        ("Agent", None, "the Claude hook: reads runs, proposes, applies through the same APIs, logged"),
    ],
    "Settings": [
        ("General", None, "units, developer / user mode, theme"),
        ("Links", None, "interface preferences, simulator, Atlas backend"),
        ("Data", None, "where reports, captures and logs go; retention"),
        ("Safety", None, "soft-release speeds and ramps; default tolerances"),
        ("Help", None, "version, documentation"),
    ],
}
CHECKLIST = {"Network": "done", "Configuration": "done", "Joints": "part", "Sensors": "todo", "Limits": "done", "Gravity and gains": "done", "Parameters": "idle"}
MARK = {"done": ("●", OK), "part": ("●", WARN), "todo": ("●", BAD), "idle": ("○", GREY)}


class Indicator(ttk.Frame):
    """A toolbar indicator: a short label that opens its detail panel when clicked."""
    def __init__(self, parent, title, value, color, detail_lines):
        super().__init__(parent, padding=(8, 2))
        self.detail_lines = detail_lines; self.title = title
        self.lbl = tk.Label(self, text="%s  %s" % (title, value), fg=color, bg=NAVY, font=("TkDefaultFont", 10, "bold"), cursor="hand2")
        self.lbl.pack()
        self.lbl.bind("<Button-1>", self.open)

    def open(self, _=None):
        w = tk.Toplevel(self); w.title(self.title); w.transient(self.winfo_toplevel())
        w.geometry("+%d+%d" % (self.winfo_rootx(), self.winfo_rooty() + 30))
        for line in self.detail_lines:
            ttk.Label(w, text=line, padding=(10, 2)).pack(anchor="w")
        ttk.Button(w, text="Close", command=w.destroy).pack(pady=8)


class Station(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("A2 RCM Shaker 0.8 Station - prototype")
        self.geometry("1360x860")
        self.current_view = "Configure"; self.current_page = None
        self._build_toolbar(); self._build_body()
        self.show_view("Configure")

    # ----- toolbar: view selector + indicators + E-STOP -----
    def _build_toolbar(self):
        bar = tk.Frame(self, bg=NAVY, height=44); bar.pack(fill="x"); bar.pack_propagate(False)
        tk.Label(bar, text="A2 RCM Shaker", fg=WHITE, bg=NAVY, font=("TkDefaultFont", 14, "bold")).pack(side="left", padx=(12, 4))
        tk.Label(bar, text="0.8.0", fg="#9aa5ab", bg=NAVY).pack(side="left", padx=(0, 16))
        self.view_btns = {}
        for v in VIEWS:
            b = tk.Label(bar, text=v, fg=WHITE, bg=NAVY, padx=10, pady=8, cursor="hand2", font=("TkDefaultFont", 11))
            b.pack(side="left"); b.bind("<Button-1>", lambda e, v=v: self.show_view(v)); self.view_btns[v] = b
        tk.Button(bar, text="E-STOP", bg=BAD, fg=WHITE, font=("TkDefaultFont", 12, "bold"), relief="flat", padx=16, command=lambda: self.status("E-STOP: quick stop and OFF on every motor (prototype)")).pack(side="right", padx=10, pady=4)
        ind = tk.Frame(bar, bg=NAVY); ind.pack(side="right")
        Indicator(ind, "Network", "3 buses  400 Hz  wkc 0", OK, ["enp129s0: 1 Axon, cycle 192 us, wkc miss 0", "enxd8d090363196: 1 Axon, cycle 210 us", "enx00e04cbc720a: 1 Axon, cycle 207 us"]).pack(side="left")
        Indicator(ind, "Readiness", "Not ready: sensors", BAD, ["Network: done", "Configuration: arm_rcm.json", "Joints: A (ML_001 + ML_002), MR_003", "Sensors: none discovered  <- blocking", "Limits: done", "Gravity and gains: done", "", "Enable all   Disable all (soft release)"]).pack(side="left")
        Indicator(ind, "Messages", "2", WARN, ["17:28 ML_001 warning FXP_OOB (gain field at its rail)", "17:21 MR_003 info: mode 5 ACTUATOR_IMPEDANCE"]).pack(side="left")
        Indicator(ind, "Config", "arm_rcm.json", OK, ["systems/arm_rcm.json  saved 17:35", "Load   Save   Save as"]).pack(side="left")
        Indicator(ind, "Power", "48.1 V", OK, ["MR_003 bus 48.1 V  (floor 40 V)", "ML_001 / ML_002: bus not reported by 1.7 firmware"]).pack(side="left")
        Indicator(ind, "Joint A", "+0.02 mm", OK, ["ML_001 +0.02 mm from center", "ML_002 +0.05 mm from center", "MR_003 -0.10 deg from center"]).pack(side="left")

    # ----- body: sidebar tree + page area + status line -----
    def _build_body(self):
        body = ttk.Panedwindow(self, orient="horizontal"); body.pack(fill="both", expand=True)
        left = ttk.Frame(body, width=260); body.add(left, weight=0)
        self.tree = ttk.Treeview(left, show="tree", selectmode="browse"); self.tree.pack(fill="both", expand=True, padx=4, pady=4)
        self.tree.tag_configure("done", foreground=OK); self.tree.tag_configure("part", foreground=WARN); self.tree.tag_configure("todo", foreground=BAD); self.tree.tag_configure("idle", foreground=GREY)
        self.tree.bind("<<TreeviewSelect>>", self._on_select)
        nav = ttk.Frame(left); nav.pack(fill="x", padx=4, pady=4)
        ttk.Button(nav, text="< Back", command=lambda: self._step(-1)).pack(side="left", expand=True, fill="x")
        ttk.Button(nav, text="Next >", command=lambda: self._step(+1)).pack(side="left", expand=True, fill="x")
        right = ttk.Frame(body); body.add(right, weight=1)
        self.page = ttk.Frame(right, padding=16); self.page.pack(fill="both", expand=True)
        self.lbl_status = tk.Label(self, text="", anchor="w", bg=LIGHT, fg=GREY, padx=8); self.lbl_status.pack(fill="x", side="bottom")

    def status(self, text): self.lbl_status.configure(text=text)

    def show_view(self, view):
        self.current_view = view
        for v, b in self.view_btns.items():
            b.configure(bg=TEAL if v == view else NAVY)
        self.tree.delete(*self.tree.get_children())
        self.order = []
        for name, subs, desc in VIEWS[view]:
            tag = CHECKLIST.get(name, "idle") if view == "Configure" else "idle"
            mark = MARK[tag][0] if view == "Configure" else ""
            node = self.tree.insert("", "end", text=("%s  %s" % (mark, name)) if mark else name, open=True, tags=(tag,), values=(name,))
            if subs:
                for sub, sdesc in subs:
                    child = self.tree.insert(node, "end", text=sub, values=(name + " › " + sub,), tags=("idle",))
                    self.order.append((child, name + " › " + sub, sdesc))
            else:
                self.order.append((node, name, desc))
        first = self.order[0][0]; self.tree.selection_set(first); self.tree.focus(first)

    def _on_select(self, _=None):
        sel = self.tree.selection()
        if not sel:
            return
        item = sel[0]
        for node, title, desc in self.order:
            if node == item:
                self._render(title, desc); return
        # a section header with children: open its first page
        kids = self.tree.get_children(item)
        if kids:
            self.tree.selection_set(kids[0])

    def _step(self, d):
        sel = self.tree.selection()
        idx = next((i for i, (n, _, _) in enumerate(self.order) if sel and n == sel[0]), 0)
        idx = max(0, min(len(self.order) - 1, idx + d))
        self.tree.selection_set(self.order[idx][0]); self.tree.see(self.order[idx][0])

    def _render(self, title, desc):
        for w in self.page.winfo_children():
            w.destroy()
        ttk.Label(self.page, text="%s  ›  %s" % (self.current_view, title), font=("TkDefaultFont", 16, "bold")).pack(anchor="w")
        ttk.Label(self.page, text=desc or "", foreground=GREY, wraplength=900).pack(anchor="w", pady=(2, 12))
        if title == "Summary":
            grid = ttk.Frame(self.page); grid.pack(anchor="w")
            for i, (name, state) in enumerate(CHECKLIST.items()):
                mark, color = MARK[state]
                f = tk.Frame(grid, bg=LIGHT, padx=14, pady=10, highlightbackground=color, highlightthickness=2)
                f.grid(row=i // 3, column=i % 3, padx=8, pady=8, sticky="nsew")
                tk.Label(f, text="%s %s" % (mark, name), fg=color, bg=LIGHT, font=("TkDefaultFont", 11, "bold")).pack(anchor="w")
                tk.Label(f, text={"done": "complete", "part": "in progress", "todo": "needed before Enable", "idle": "optional"}[state], fg=GREY, bg=LIGHT).pack(anchor="w")
            ttk.Label(self.page, text="Readiness follows these marks: Enable is offered when nothing is red.", foreground=GREY).pack(anchor="w", pady=12)
        elif self.current_view == "Motion":
            top = ttk.Frame(self.page); top.pack(anchor="w", pady=(0, 10))
            ttk.Label(top, text="Joint:").pack(side="left")
            ttk.Combobox(top, values=["A  (ML_001 + ML_002, leader ML_001)", "MR_003"], width=40, state="readonly").pack(side="left", padx=6)
            ttk.Label(self.page, text="[ the page's form or controls for the selected joint ]", foreground=GREY).pack(anchor="w")
            inst = tk.Frame(self.page, bg=LIGHT, padx=12, pady=12); inst.pack(side="right", fill="y", padx=(20, 0))
            tk.Label(inst, text="Instruments", bg=LIGHT, font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
            for line in ("position  +0.02 mm", "velocity   0.0 mm/s", "effort   135 N", "skew   0.3 mm", "IMU   0.01 g"):
                tk.Label(inst, text=line, bg=LIGHT, fg=NAVY).pack(anchor="w")
        else:
            ttk.Label(self.page, text="[ %s ]" % (desc or title), foreground=GREY).pack(anchor="w")
        self.status("%s › %s" % (self.current_view, title))


if __name__ == "__main__":
    Station().mainloop()
