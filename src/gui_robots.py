"""The Robots page: choose the robot type and the system configuration that goes with it, in the style of QGroundControl's Airframe setup.

Top, the robot the application is set up for now. Under it, a filter (All, Arm, Walking, Wheelbase) and the robot types as cards with their
photos. The page is one flow, in two steps: 1 click the robot's card, 2 pick one of its system configurations (the files in systems/ marked for
it) in the right panel and press Apply. Apply loads the configuration the way the Connection page's Load does (it must match the motors found)
and then selects the motors: every Axon found is ticked and read, so the robot is ready to use. The tick under the list ("Also select the
motors") turns that second part off. A robot with no configuration yet can be given one: save what is on the bench with Save as ..., then
Assign file ... marks it (or any file, copied into systems/ if needed) for the robot; Unassign selected takes the mark off.

The flow starts by itself: when a connect finishes the application opens this page and calls auto_setup(), which identifies the robot from the
motors found - the saved configurations whose motors fit them (robots.matching_configs). When exactly one fits it is loaded and the motors are
selected with no further action; when several fit (more than one version or make) or none does, the page says so and waits for you: pick a
configuration, or **Assign file ...** to bring any system configuration file in (a file from outside systems/ is copied in and marked for the
robot). **Save** and **Save as ...** store what is on the bench (names, limits, moves) as the robot's configuration; the motor name boxes under
them are taken at save time.

The robot types and the file handling live in robots.py and the pictures in robot_icons.py (both tested without Tk); this file is the screen.
"""
import os
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from PIL import ImageTk

from . import params as P
from . import robot_icons as RI
from . import robots as R
from . import syscfg as S
from . import theme as T
from .syscfg import SYSCFG_DIR

CARD_W, CARD_PIC = 176, (150, 210)           # the photos are portrait (300 x 420)
DETAIL_PIC = (190, 266)
HEAD_PIC = (76, 106)
FILTERS = ("All",) + R.CATEGORIES


def _ask_diff(parent, title, summary, diffs):
    """The list of values a load would change, with Load it / Cancel (a function so the tests can answer it)."""
    from .gui_params import DiffDialog
    return DiffDialog.ask(parent, title, summary, diffs)


class RobotsFrame(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent)
        self.app = app
        self._cat = 0                                    # index into FILTERS
        self._sel = None                                 # robot id whose card is selected
        self._pending = None                             # the ConfigInfo picked in the right panel, not applied yet
        self._configs = []
        self._pics = {}
        self._cards = {}
        self._cols = 0
        self._auto = True                                # Apply also selects the motors
        self._found = ""                                 # what the buses hold, as one sentence (set by auto_setup)
        self._build()
        self.refresh()

    # ---------------------------------------------------------------- pictures
    def _pic(self, rid, size):
        key = (rid, size)
        if key not in self._pics:
            self._pics[key] = ImageTk.PhotoImage(RI.render(rid, size[0], size[1]))
        return self._pics[key]

    # ---------------------------------------------------------------- layout
    def _panel(self, parent, **grid):
        f = tk.Frame(parent, bg=T.FIELD, highlightthickness=1, highlightbackground=T.EDGE, bd=0)
        return f

    def _build(self):
        fb, fs = ("TkDefaultFont", 11, "bold"), ("TkDefaultFont", 9)
        # the current robot
        self.head = self._panel(self)
        self.head.pack(fill="x", pady=(0, 6))
        self.head_pic = tk.Label(self.head, bg="white", bd=0)
        self.head_pic.pack(side="left", padx=10, pady=10)
        col = tk.Frame(self.head, bg=T.FIELD)
        col.pack(side="left", fill="both", expand=True, padx=(4, 10), pady=10)
        tk.Label(col, text="CURRENT ROBOT", bg=T.FIELD, fg=T.MUTED, font=("TkDefaultFont", 8, "bold"), anchor="w").pack(fill="x")
        self.lbl_head_name = tk.Label(col, text="", bg=T.FIELD, fg=T.TEXT, font=("TkDefaultFont", 17, "bold"), anchor="w")
        self.lbl_head_name.pack(fill="x")
        self.lbl_head_sub = tk.Label(col, text="", bg=T.FIELD, fg=T.MUTED, font=fs, anchor="w", justify="left", wraplength=900)
        self.lbl_head_sub.pack(fill="x", pady=(2, 0))
        self.lbl_ident = tk.Label(self, text="", bg=T.BG, fg=T.MUTED, font=("TkDefaultFont", 10), anchor="w", justify="left", wraplength=1000)
        self.lbl_ident.pack(fill="x", pady=(0, 4))                      # what was found on the buses and what it was identified as
        # the filter bar
        bar = self._panel(self)
        bar.pack(fill="x", pady=(0, 6))
        self.chips = []
        for i, name in enumerate(FILTERS):
            c = tk.Label(bar, text=name, bg=T.FIELD, fg=T.TEXT, font=("TkDefaultFont", 10, "bold"), padx=14, pady=5, cursor="hand2",
                         highlightthickness=1, highlightbackground=T.EDGE)
            c.pack(side="left", padx=(8 if i == 0 else 4, 0), pady=8)
            c.bind("<Button-1>", lambda e, i=i: self._set_filter(i))
            self.chips.append(c)
        self.lbl_summary = tk.Label(bar, text="", bg=T.FIELD, fg=T.MUTED, font=fs)
        self.lbl_summary.pack(side="right", padx=12)
        # cards on the left, the chosen robot's configurations on the right
        body = tk.Frame(self, bg=T.BG)
        body.pack(fill="both", expand=True)
        body.grid_columnconfigure(0, weight=1)
        body.grid_columnconfigure(1, minsize=440)
        body.grid_rowconfigure(0, weight=1)
        self.body = body
        self.cards_panel = self._panel(body)
        self.cards_panel.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        tk.Label(self.cards_panel, text="1   CHOOSE THE ROBOT", bg=T.FIELD, fg=T.MUTED, font=("TkDefaultFont", 9, "bold"), anchor="w").pack(fill="x", padx=12, pady=(10, 0))
        self.cards_area = tk.Frame(self.cards_panel, bg=T.FIELD)
        self.cards_area.pack(fill="both", expand=True, padx=8, pady=8)
        self.cards_area.bind("<Configure>", lambda e: self._layout_cards())
        self.detail = self._panel(body)
        self.detail.grid(row=0, column=1, sticky="nsew")
        self.d_pic = tk.Label(self.detail, bg="white", bd=0)
        self.d_pic.pack(padx=12, pady=(12, 6))
        tk.Label(self.detail, text="2   CHOOSE ITS SYSTEM CONFIGURATION", bg=T.FIELD, fg=T.MUTED, font=("TkDefaultFont", 9, "bold"), anchor="w").pack(fill="x", padx=12)
        self.lbl_d_name = tk.Label(self.detail, text="", bg=T.FIELD, fg=T.TEXT, font=fb, anchor="w")
        self.lbl_d_name.pack(fill="x", padx=12)
        self.lbl_d_sub = tk.Label(self.detail, text="", bg=T.FIELD, fg=T.MUTED, font=fs, anchor="w", justify="left", wraplength=360)
        self.lbl_d_sub.pack(fill="x", padx=12, pady=(0, 6))
        self.options = tk.Frame(self.detail, bg=T.FIELD)
        self.options.pack(fill="both", expand=True, padx=12)
        self.lbl_pending = tk.Label(self.detail, text="", bg=T.FIELD, fg=T.MUTED, font=fs, anchor="w", justify="left", wraplength=360)
        self.lbl_pending.pack(fill="x", padx=12, pady=(6, 2))
        self.chk_auto = tk.Label(self.detail, text="", bg=T.FIELD, fg=T.TEXT, font=("TkDefaultFont", 10), anchor="w", cursor="hand2")   # a drawn tick: the Tk box
        self.chk_auto.pack(fill="x", padx=12, pady=(2, 2))                                                                              # shows no tick on Linux
        self.chk_auto.bind("<Button-1>", lambda e: self._toggle_auto())
        self._draw_auto()
        # the actions on the chosen configuration (0.8.51): Assign file (any file, copied into systems/), Unassign, Apply / Discard; Save and
        # Save as store what is on the bench. The names box below holds only the motor name entries
        row = tk.Frame(self.detail, bg=T.FIELD)
        row.pack(fill="x", padx=12, pady=(2, 2))
        ttk.Button(row, text="Assign file ...", command=self._assign_dialog).pack(side="left")
        self.btn_unassign = ttk.Button(row, text="Unassign selected", command=self._unassign)
        self.btn_unassign.pack(side="left", padx=6)
        self.btn_apply = ttk.Button(row, text="Apply", command=self._apply)
        self.btn_discard = ttk.Button(row, text="Discard", command=self._discard)
        self.btn_apply.pack(side="right")
        self.btn_discard.pack(side="right", padx=(0, 6))
        row2 = tk.Frame(self.detail, bg=T.FIELD)
        row2.pack(fill="x", padx=12, pady=(0, 4))
        self.btn_save = ttk.Button(row2, text="Save", style="Green.TButton", command=lambda: self.app._save_syscfg())
        self.btn_save.pack(side="left")
        ttk.Button(row2, text="Save as ...", command=lambda: self.app._save_syscfg_as()).pack(side="left", padx=6)
        self.names_host = tk.Frame(self.detail, bg=T.FIELD)              # the application puts the motor names and system configuration controls here
        self.names_host.pack(fill="x", padx=12, pady=(6, 12))
        self.lbl_status = ttk.Label(self, text="", foreground=T.MUTED)
        self.lbl_status.pack(anchor="w", pady=(4, 0))
        self.select_host = ttk.Frame(self)                             # the application builds "Select the EtherCAT Device Nodes" here (the node table and the motor tabs)
        self.select_host.pack(fill="both", expand=True, pady=(8, 0))

    # ---------------------------------------------------------------- state
    def _current_robot(self):
        return getattr(self.app.syscfg, "robot", "") or ""

    def _current_path(self):
        p = getattr(self.app.syscfg, "path", "") or ""
        return os.path.abspath(p) if p else ""

    def _visible(self):
        cat = FILTERS[self._cat]
        return [r for r in R.ROBOTS if cat == "All" or r.category == cat]

    def _status(self, text, kind=None):
        color = {"ok": T.OK, "bad": T.BAD, "warn": T.WARN}.get(kind, T.MUTED)
        self.lbl_status.configure(text=text, foreground=color)

    def refresh(self):
        """Reread the systems folder and redraw everything (called when the page is shown and after every change)."""
        self._configs = R.list_configs()
        cur = self._current_robot()
        if self._sel is None and cur in R.BY_ID:
            self._sel = cur
        self._draw_header()
        self._draw_filter()
        self._draw_cards()
        self._draw_detail()
        self._fit_body()

    def _fit_body(self):
        """The two panels sit in a grid whose size used to follow their content, while their content was laid out from the width the grid
        gave them: once a select changed the detail panel, the two never agreed again and the page re-laid itself out some 400 times a
        second for the rest of the session (seen with the TRACE configure counter; the display thread then starved clicks). The grid now
        keeps a height of its own, taken from the panels' requested sizes after each redraw, so the panels cannot feed back into it (0.8.59)."""
        try:
            h = max(int(self.cards_panel.winfo_reqheight() or 0), int(self.detail.winfo_reqheight() or 0)) + 4
            if h > 40:
                self.body.configure(height=h)
                self.body.grid_propagate(False)
        except Exception:
            pass

    # ---------------------------------------------------------------- the current robot
    def _draw_header(self):
        rid = self._current_robot()
        r = R.robot(rid)
        self.head_pic.configure(image=self._pic(rid if r else "", HEAD_PIC))
        self.head_pic.image = self._pic(rid if r else "", HEAD_PIC)
        if r:
            path = self.app.syscfg.path
            where = os.path.relpath(path) if path and os.path.exists(path) else "not saved yet"
            n = len(self.app.syscfg.motors)
            sel = len(getattr(self.app, "motors", []) or [])
            self.lbl_head_name.configure(text=r.name)
            self.lbl_head_sub.configure(text="System configuration: %s  -  %d motor%s found, %d selected%s" % (
                where, n, "" if n == 1 else "s", sel, "   [unsaved changes]" if self.app.syscfg.dirty else ""))
        else:
            self.lbl_head_name.configure(text="Robot is not set" if not rid else "Unknown robot: %s" % rid)
            self.lbl_head_sub.configure(text="Select a robot type below, then choose its system configuration.")

    def _draw_filter(self):
        for i, c in enumerate(self.chips):
            on = i == self._cat
            c.configure(bg=T.ROW_ACTIVE if on else T.FIELD, highlightbackground=T.ACCENT if on else T.EDGE)
        self.lbl_summary.configure(text="Showing %d of %d robot types." % (len(self._visible()), len(R.ROBOTS)))

    def _set_filter(self, i):
        self._cat = i
        self._draw_filter()
        self._draw_cards()

    # ---------------------------------------------------------------- the cards
    def _n_configs(self, rid):
        return sum(1 for c in self._configs if c.valid and c.robot == rid)

    def _draw_cards(self):
        for w in self.cards_area.winfo_children():
            w.destroy()
        self._cards = {}
        cur = self._current_robot()
        vis = self._visible()
        if not vis:
            tk.Label(self.cards_area, text="No robot types match.", bg=T.FIELD, fg=T.MUTED).pack(anchor="w")
        for r in vis:
            on = r.id == self._sel
            bg = T.ROW_ACTIVE if on else T.FIELD
            card = tk.Frame(self.cards_area, bg=bg, highlightthickness=2, highlightbackground=T.ACCENT if on else T.EDGE, cursor="hand2", bd=0)
            pic = tk.Label(card, image=self._pic(r.id, CARD_PIC), bg="white", bd=0)
            pic.image = self._pic(r.id, CARD_PIC)
            pic.pack(padx=8, pady=(8, 4))
            if r.id == cur:
                tk.Label(pic, text=" Current ", bg="white", fg="#1e8a3c", font=("TkDefaultFont", 9, "bold")).place(x=4, y=4)
            name = tk.Label(card, text=r.name, bg=bg, fg=T.TEXT, font=("TkDefaultFont", 11, "bold"), anchor="w")
            name.pack(fill="x", padx=10)
            n = self._n_configs(r.id)
            sub = tk.Label(card, text="%s  -  %d configuration%s" % (r.category, n, "" if n == 1 else "s"), bg=bg, fg=T.MUTED, font=("TkDefaultFont", 9), anchor="w")
            sub.pack(fill="x", padx=10, pady=(0, 8))
            for w in (card, pic, name, sub):
                w.bind("<Button-1>", lambda e, rid=r.id: self._select(rid))
            self._cards[r.id] = card
        self._cols = 0
        self._layout_cards()

    def _layout_cards(self):
        width = self.cards_area.winfo_width()
        cols = max(1, (width if width > 100 else 700) // (CARD_W + 12))
        if cols == self._cols and self._cards:
            return
        self._cols = cols
        for i, rid in enumerate([r.id for r in self._visible() if r.id in self._cards]):
            self._cards[rid].grid(row=i // cols, column=i % cols, padx=6, pady=6, sticky="n")
        self.after_idle(self._fit_body)                            # the cards wrapped differently: the grid's height follows, once

    def _select(self, rid):
        if rid != self._sel:
            self._sel = rid
            self._pending = None
            self._draw_cards()
            self._draw_detail()

    # ---------------------------------------------------------------- the right panel
    def _draw_detail(self):
        self._draw_detail_inner()
        self.after_idle(self._fit_body)

    def _draw_detail_inner(self):
        for w in self.options.winfo_children():
            w.destroy()
        r = R.robot(self._sel)
        if r is None:
            self.d_pic.configure(image=self._pic("", DETAIL_PIC))
            self.d_pic.image = self._pic("", DETAIL_PIC)
            self.lbl_d_name.configure(text="CONFIGURATIONS")
            self.lbl_d_sub.configure(text="Select a robot type to choose its system configuration.")
            self.lbl_pending.configure(text="", fg=T.MUTED)
            self.btn_apply.pack_forget()
            self.btn_discard.pack_forget()
            return
        self.d_pic.configure(image=self._pic(r.id, DETAIL_PIC))
        self.d_pic.image = self._pic(r.id, DETAIL_PIC)
        mine = [c for c in self._configs if c.valid and c.robot == r.id]
        self.lbl_d_name.configure(text=r.name.upper())
        self.lbl_d_sub.configure(text="%s  -  %d configuration%s.  %s" % (r.category, len(mine), "" if len(mine) == 1 else "s", r.summary))
        cur_path = self._current_path()
        if not mine:
            tk.Label(self.options, text="No system configuration is saved for this robot yet. Connect and select its motors, set them up, "
                     "then save it with 'Save as ...' and 'Assign file ...' it; or 'Assign file ...' one that is already in systems/.", bg=T.FIELD, fg=T.MUTED,
                     font=("TkDefaultFont", 9), anchor="w", justify="left", wraplength=360).pack(fill="x", pady=4)
        for c in mine:
            is_cur = bool(cur_path) and os.path.abspath(c.path) == cur_path and self._current_robot() == r.id
            picked = self._pending is not None and self._pending.path == c.path
            bg = T.ROW_ACTIVE if (picked or (is_cur and self._pending is None)) else T.FIELD
            row = tk.Frame(self.options, bg=bg, highlightthickness=1, highlightbackground=T.ACCENT if picked else T.EDGE, cursor="hand2")
            row.pack(fill="x", pady=2)
            name = tk.Label(row, text=c.name, bg=bg, fg=T.TEXT, anchor="w", font=("TkDefaultFont", 10))
            name.pack(side="left", padx=8, pady=5)
            kids = [row, name]
            if is_cur:
                kids.append(tk.Label(row, text="Current", bg=bg, fg=T.OK, font=("TkDefaultFont", 9, "bold")))
                kids[-1].pack(side="left", padx=4)
            info = tk.Label(row, text="%d motor%s" % (c.motors, "" if c.motors == 1 else "s"), bg=bg, fg=T.MUTED, font=("TkFixedFont", 9))
            info.pack(side="right", padx=8)
            kids.append(info)
            for w in kids:
                w.bind("<Button-1>", lambda e, c=c: self._pick(c))
        if self._pending is not None:
            self.lbl_pending.configure(text="Selected: %s. Click 'Apply' to load it for the %s." % (self._pending.name, r.name), fg=T.WARN)
            self.btn_discard.pack(side="right", padx=(0, 6))
            self.btn_apply.pack(side="right")
        else:
            self.lbl_pending.configure(text="Choose a configuration, then click 'Apply'." if mine else "", fg=T.MUTED)
            self.btn_apply.pack_forget()
            self.btn_discard.pack_forget()

    def _pick(self, c):
        cur_path = self._current_path()
        if cur_path and os.path.abspath(c.path) == cur_path and self._current_robot() == self._sel:
            self._pending = None                          # the configuration already in use: nothing to apply
        else:
            self._pending = c
        self._draw_detail()

    def _discard(self):
        self._pending = None
        self._draw_detail()

    # ---------------------------------------------------------------- the buttons
    def _apply(self):
        c, r = self._pending, R.robot(self._sel)
        if c is None or r is None:
            return
        self._apply_config(c, r, confirm=True)

    def _confirm_load(self, c, for_):
        """Ask before a configuration replaces the motors' parameters, and say what it would change: the values that differ are listed
        (the motor, the parameter, now, in the file), as QGroundControl lists them when a parameter file is loaded."""
        tail = ("\n\nThe motors are then selected: every Axon found is read and started." if self._auto else "")
        head = ("Clicking 'Apply' loads the system configuration %s%s.\n\nThe names, limits, home speeds, move defaults and couplings of the motors "
                "are replaced by the ones in the file. The motors found must match the file (number, order and type). Nothing is written to the drives." % (c.file, for_))
        try:
            diffs, same, here, there = P.diff_configs(self.app.syscfg, S.SystemConfig.load(c.path))
        except Exception:
            diffs, same, here, there = None, 0, [], []
        if not diffs:
            note = "\n\nNo parameter value differs from what the motors have now." if diffs == [] else ""
            return messagebox.askyesno("Apply", head + note + tail, parent=self)
        more = ("  %d motor%s in the file %s not among the motors found." % (len(there), "" if len(there) == 1 else "s", "is" if len(there) == 1 else "are")) if there else ""
        summary = "%s loads %d parameter value%s that differ from what the motors have now (%d already match).%s%s" % (
            c.file, len(diffs), "" if len(diffs) == 1 else "s", same, more, tail.replace("\n\n", "  "))
        return _ask_diff(self, "Apply %s" % c.file, summary, diffs)

    def _apply_config(self, c, r, confirm=True):
        """Load the system configuration c (a robots.ConfigInfo) for the robot type r (or none) and, with the tick on, select the motors.
        confirm: ask first (the buttons do; the automatic setup after a connect does not). Returns True when it was loaded."""
        for_ = (" for the %s" % r.name) if r else ""
        if not self.app.syscfg.motors:
            if confirm:
                messagebox.showinfo("Robots", "Connect the EtherCAT interfaces first (the Connect button at the top right, or Connection in the sidebar).\n\n"
                                    "A system configuration is matched against the motors that were found: their number, order and type.", parent=self)
            self._status("Connect the EtherCAT interfaces first (Connect, top right).", "warn")
            return False
        if confirm and not self._confirm_load(c, for_):
            return False
        if not self.app._try_load_syscfg(c.path):
            self._status("%s was not loaded (see the message)." % c.file, "bad")
            self.refresh()
            return False
        if r is not None:
            self.app.syscfg.robot = r.id
        self._pending = None
        try:
            self.app._refresh_syscfg_files()
            self.app._syscfg_status()
        except Exception:
            pass
        msg, kind = "%s loaded%s." % (c.file, for_), "ok"
        if self._auto:
            ok, note = self.app.auto_select_motors()                      # step 2 of the old way (the Select page), done for you
            msg += "  " + note
            kind = "ok" if ok else "warn"
        self._status(msg, kind)
        self.refresh()
        return True

    def auto_setup(self):
        """Right after a connect: identify the robot from the motors found and, when exactly one saved configuration fits them, load it and
        select the motors. With several that fit (more than one version or make), or none, say so and wait for a choice."""
        found = [(m.type, m.part) for m in self.app.syscfg.motors]
        self._found = ", ".join("%s %s" % (t, p or "?") for t, p in found)
        if not found:
            self.lbl_ident.configure(text="No motor was found on the buses.", fg=T.WARN)
            self.refresh()
            return
        matches = R.matching_configs(found)
        names = ", ".join(c.name for c in matches)
        if len(matches) == 1:
            c = matches[0]
            r = R.robot(c.robot)
            if r is not None:
                self._sel = r.id
            what = r.name if r else "a robot (the file is not assigned to a robot type)"
            self.lbl_ident.configure(text="Found %d motor%s (%s). Identified: %s - %s." % (len(found), "" if len(found) == 1 else "s", self._found, what, c.file), fg=T.OK)
            self._apply_config(c, r, confirm=False)
            return
        robots = {c.robot for c in matches if c.robot in R.BY_ID}
        if len(robots) == 1:
            self._sel = next(iter(robots))                                # all the candidates are for one robot: show its card
        self._pending = None
        if matches:
            self.lbl_ident.configure(text="Found %d motor%s (%s). %d saved configurations fit them: %s. Choose one (step 2) and press Apply, "
                                          "or Assign file ... to use another." % (len(found), "" if len(found) == 1 else "s", self._found, len(matches), names), fg=T.WARN)
        else:
            self.lbl_ident.configure(text="Found %d motor%s (%s). No saved configuration fits them. Choose the robot, Save as ... and Assign file ..., "
                                          "or Assign file ... to use a file." % (len(found), "" if len(found) == 1 else "s", self._found), fg=T.WARN)
        self.refresh()

    def _load_file(self):
        """Load a system configuration from any file: for a version or make that has no card of its own, or a file kept elsewhere."""
        if not self.app.syscfg.motors:
            self._status("Connect the EtherCAT interfaces first (Connect, top right).", "warn")
            return
        os.makedirs(R.SYSCFG_DIR, exist_ok=True)
        path = filedialog.askopenfilename(title="Load a system configuration", initialdir=os.path.abspath(R.SYSCFG_DIR), filetypes=[("System configuration", "*.json"), ("All files", "*")])
        if not path:
            return
        info = next((c for c in R.list_configs(os.path.dirname(path) or ".") if os.path.abspath(c.path) == os.path.abspath(path)), None)
        if info is None:
            info = R.ConfigInfo(path, os.path.basename(path), os.path.splitext(os.path.basename(path))[0], "", 0)
        r = R.robot(info.robot) or R.robot(self._sel)                       # the file's own robot, else the card that is selected
        if r is not None:
            self._sel = r.id
        self._apply_config(info, r, confirm=True)

    def _draw_auto(self):
        self.chk_auto.configure(text=("\u2611" if self._auto else "\u2610") + "   Also select the motors (reads every node found)")

    def _toggle_auto(self):
        self._auto = not self._auto
        self._draw_auto()

    def _select_now(self):
        """Select the motors without loading anything: what the Select page's button does, with every Axon found ticked."""
        if not self.app.syscfg.motors:
            self._status("Connect the EtherCAT interfaces first (Connection).", "warn")
            return
        ok, note = self.app.auto_select_motors()
        self._status(note, "ok" if ok else "warn")
        self.refresh()

    def _save_new(self):
        r = R.robot(self._sel)
        if r is None:
            self._status("Select a robot type first.", "warn")
            return
        if not self.app.syscfg.motors:
            self._status("Connect and select the motors first: the configuration saved is the one on the bench now.", "warn")
            return
        prev = self.app.syscfg.robot
        self.app.syscfg.robot = r.id
        self.app._save_syscfg_as()                         # the application's own dialog: asks for a name, saves into systems/
        saved = any(c.robot == r.id and os.path.abspath(c.path) == self._current_path() for c in R.list_configs())
        if not saved:
            self.app.syscfg.robot = prev                   # cancelled, or it did not save
            self._status("Not saved.", "warn")
        else:
            self._status("Saved %s for the %s." % (os.path.basename(self.app.syscfg.path), r.name), "ok")
        self.refresh()

    def _assign_dialog(self):
        """Mark a system configuration file for the selected robot. The file dialog opens in systems/; a file from anywhere else is copied
        in first (that is the former Browse ...), so every configuration a robot owns lives in systems/."""
        from tkinter import filedialog
        import shutil
        r = R.robot(self._sel)
        if r is None:
            self._status("Select a robot type first.", "warn")
            return
        os.makedirs(SYSCFG_DIR, exist_ok=True)
        p = filedialog.askopenfilename(title="Assign a configuration file to the %s" % r.name, initialdir=os.path.abspath(SYSCFG_DIR),
                                       filetypes=[("System configuration", "*.json")], parent=self.winfo_toplevel())
        if not p:
            return
        dest = os.path.join(os.path.abspath(SYSCFG_DIR), os.path.basename(p))
        if os.path.abspath(p) != dest:
            if os.path.exists(dest):
                self._status("%s is already in systems/; assigning that one." % os.path.basename(p), "warn")
            else:
                try:
                    shutil.copy(p, dest)
                except OSError as e:
                    self._status("Could not copy %s into systems/: %s" % (os.path.basename(p), e), "bad"); return
                self.app.log("robots: copied %s into systems/" % os.path.basename(p))
        c = next((x for x in R.list_configs() if os.path.abspath(x.path) == dest), None)
        if c is None:
            self._status("%s is not a valid system configuration." % os.path.basename(p), "bad"); return
        if c.robot and c.robot != r.id:
            self._status("%s belongs to %s; Unassign it there first." % (c.file, c.robot), "warn"); return
        self._assign_file(c)

    def _assign_file(self, c):
        r = R.robot(self._sel)
        if r is None:
            return
        try:
            R.tag_file(c.path, r.id)
        except (OSError, ValueError) as e:
            self._status("Could not assign %s: %s" % (c.file, e), "bad")
            return
        if self._current_path() and os.path.abspath(c.path) == self._current_path():
            self.app.syscfg.robot = r.id                  # it is the configuration in memory
        self._status("%s assigned to the %s." % (c.file, r.name), "ok")
        self.refresh()

    def _unassign(self):
        c = self._pending
        if c is None:
            self._status("Pick a configuration in the list first.", "warn")
            return
        try:
            R.tag_file(c.path, "")
        except (OSError, ValueError) as e:
            self._status("Could not unassign %s: %s" % (c.file, e), "bad")
            return
        if self._current_path() and os.path.abspath(c.path) == self._current_path():
            self.app.syscfg.robot = ""
        self._pending = None
        self._status("%s is no longer assigned to a robot." % c.file, "ok")
        self.refresh()
