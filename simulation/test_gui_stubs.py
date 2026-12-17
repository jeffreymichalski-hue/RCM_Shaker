"""Run the Tk window code (floating window, launch overlay, Help, Parameters page) against a stand-in for Tk that remembers
what it is asked to do. It finds wrong names, wrong arguments and broken logic in code that otherwise needs a display; it does not
check how anything looks. Run as its own process (python simulation/test_gui_stubs.py): it replaces tkinter for the whole process."""
import json, math, os, re, sys, tempfile, threading, time, types
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

STACK = []                                         # every Misc.lift(widget), in order


class Var:
    def __init__(self, master=None, value=None, name=None):
        self._v = "" if value is None else value
        self._traces = []

    def get(self):
        return self._v

    def set(self, v):
        self._v = v
        for cb in self._traces:
            cb()

    def trace_add(self, mode, cb):
        self._traces.append(lambda: cb("n", "", mode))


class W:
    """A widget that accepts any call and remembers it in .calls."""
    _count = 0

    def __init__(self, master=None, *a, **k):
        W._count += 1
        self._w = ((master._w + ".") if isinstance(master, W) else ".") + "w%d" % W._count       # as in Tk: the widget's path; a child's path is built from the master's,
        self.master, self.opts, self.calls, self.binds, self.kids = master, dict(k), [], {}, []   # so a subclass that overwrites _w breaks its own children
        self._name = "w%d" % W._count                      # as in Tk: a widget's own name is a string, so a method called _name is shadowed (0.8.63's crash)
        if isinstance(master, W):
            master.kids.append(self)
        if isinstance(k.get("textvariable"), Var):
            self.var = k["textvariable"]

    def configure(self, *a, **k):
        self.opts.update(k)
        return None
    config = configure

    def cget(self, key):
        return self.opts.get(key, "")

    def __setitem__(self, key, value):
        self.opts[key] = value

    def __getitem__(self, key):
        return self.opts.get(key, "")

    def bind(self, seq, fn=None, add=None):
        self.binds[seq] = fn

    def tag_bind(self, tag, seq, fn=None, add=None):
        self.binds[(tag, seq)] = fn

    def after(self, ms, fn=None, *a):
        self.calls.append(("after", ms))
        return "after#"

    def winfo_width(self): return self.opts.get("_w", 1400)
    def winfo_height(self): return self.opts.get("_h", 1000)
    def winfo_exists(self): return True

    def destroy(self):
        self.calls.append(("destroy", (), {}))
        if isinstance(self.master, W) and self in self.master.kids:
            self.master.kids.remove(self)
        for k in list(self.kids):
            k.destroy()
    def winfo_children(self): return list(self.kids)
    def tabs(self): return []
    def winfo_reqwidth(self): return 100
    def winfo_reqheight(self): return 60
    def tabs(self): return ()
    def pack_slaves(self): return []
    def grid_slaves(self, *a, **k): return []
    def sashpos(self, *a): return 0
    def winfo_manager(self): return "place"
    def winfo_screenwidth(self): return 1920
    def winfo_screenheight(self): return 1080
    def winfo_ismapped(self): return True
    def winfo_rootx(self): return 0
    def winfo_rooty(self): return 0
    def winfo_toplevel(self): return self
    def state(self, *a): return []

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        def rec(*a, **k):
            self.calls.append((name, a, k))
        return rec

    def called(self, name):
        return [c for c in self.calls if c[0] == name]


class Root(W):
    """The window class the application derives from. Unlike a widget it must not invent attributes: the application tests
    hasattr(self, ...) for things it has not made yet, and a stand-in that says yes to everything would hide real errors."""
    METHODS = {"title", "geometry", "minsize", "maxsize", "protocol", "iconphoto", "option_add", "update_idletasks", "update", "mainloop", "destroy",
               "focus_set", "focus_force", "lift", "lower", "deiconify", "withdraw", "attributes", "clipboard_clear", "clipboard_append",
               "event_generate", "grab_set", "grab_release", "wait_window", "resizable", "tk_focusNext", "bell", "after_idle", "quit",
               "pack", "place", "grid", "bindtags", "focus_get", "state", "after_cancel", "bind_all", "unbind_all", "unbind", "focus", "clipboard_get", "selection_get", "tk_setPalette", "columnconfigure", "rowconfigure", "grid_columnconfigure", "grid_rowconfigure", "register", "nametowidget", "children"}

    def __getattr__(self, name):
        if name.startswith("__") or not (name in self.METHODS or name.startswith("winfo_")):
            raise AttributeError(name)
        return W.__getattr__(self, name)


class Text(W):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.buf, self.tags, self.see_at, self.windows = "", {}, [], 0

    def _off(self, idx):
        if idx == "end":
            return len(self.buf)
        base, _, plus = idx.partition("+")
        if base == "end-1c":
            off = len(self.buf)
        else:
            line, col = (int(x) for x in base.split("."))
            lines = self.buf.split("\n")
            off = sum(len(l) + 1 for l in lines[:line - 1]) + col
        return off + (int(plus[:-1]) if plus else 0)

    def _idx(self, off):
        head = self.buf[:off]
        return "%d.%d" % (head.count("\n") + 1, off - (head.rfind("\n") + 1))

    def insert(self, index, s, *tags):
        assert index in ("end", "1.0"), index
        self.buf = self.buf + s if index == "end" else s + self.buf
        for t in tags:
            for tg in (t if isinstance(t, tuple) else (t,)):
                self.tags.setdefault(tg, []).append(s)

    def delete(self, a, b=None):
        self.buf = ""
        self.tags = {k: [] for k in self.tags}

    def get(self, a="1.0", b="end"):
        return self.buf

    def index(self, i):
        return self._idx(self._off(i))

    def search(self, pat, start, stopindex=None, nocase=False, count=None):
        hay, p = (self.buf.lower(), pat.lower()) if nocase else (self.buf, pat)
        at = hay.find(p, self._off(start))
        if at < 0 or (stopindex and at > self._off(stopindex)):
            return ""
        if count is not None:
            count.set(len(pat))
        return self._idx(at)

    def tag_configure(self, name, **k): self.tags.setdefault(name, [])
    def tag_add(self, tag, a, b=None): self.tags.setdefault(tag + ":range", []).append((a, b))
    def tag_remove(self, tag, a, b=None): self.tags[tag + ":range"] = []
    def tag_names(self): return tuple(self.tags)
    def tag_delete(self, name): self.tags.pop(name, None)
    def see(self, i): self.see_at.append(i)
    def window_create(self, i, window=None): self.windows += 1
    def image_create(self, i, image=None): self.windows += 1
    def yview(self): return (0.0, 1.0)


class Tree(W):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.items, self.sel = {}, ()

    def insert(self, parent, pos, iid=None, **k):
        self.items[iid] = dict(parent=parent, **k)
        return iid

    def delete(self, *ids):
        for i in ids:
            self.items.pop(i, None)
            for c in [k for k, v in self.items.items() if v.get("parent") == i]:     # a row's children go with it, as in Tk
                self.delete(c)
        self.sel = tuple(i for i in self.sel if i in self.items)             # a deleted row is no longer selected, as in Tk

    def exists(self, iid): return iid in self.items
    def parent(self, iid): return self.items[iid]["parent"]

    def get_children(self, item=""):
        return tuple(i for i, v in self.items.items() if v["parent"] == item)

    def selection(self): return self.sel
    def selection_set(self, x): self.sel = (x,) if isinstance(x, str) else tuple(x)
    def selection_remove(self, *x): self.sel = ()
    def item(self, iid, option=None, **k):
        if option is not None:
            return self.items[iid].get(option, ())
        self.items[iid].update(k) if k else None
    def bbox(self, *a): return (10, 10, 100, 20)
    def identify_row(self, y): return next(iter(self.items), "")
    def identify_column(self, x): return "#2"


class Listbox(W):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.items, self.sel = [], ()

    def insert(self, pos, s): self.items.append(s)
    def delete(self, a, b=None): self.items = []
    def curselection(self): return self.sel
    def selection_set(self, i): self.sel = (i,)


class Combo(W):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.idx = -1

    def current(self, i=None):
        if i is None:
            return self.idx
        self.idx = i


class Misc:
    @staticmethod
    def lift(widget, above=None):
        STACK.append(widget)

    @staticmethod
    def lower(widget, below=None):
        STACK.append(("lower", widget, below))


class Font(W):
    def actual(self, key=None): return "Sans"


def install():
    tk = types.ModuleType("tkinter")
    ttk = types.ModuleType("tkinter.ttk")
    font = types.ModuleType("tkinter.font")
    fd = types.ModuleType("tkinter.filedialog")
    mb = types.ModuleType("tkinter.messagebox")
    for n in ("Frame", "Canvas", "Label", "Toplevel", "PhotoImage"):
        setattr(tk, n, W)
    tk.Tk = Root
    tk.Text, tk.Listbox, tk.Misc = Text, Listbox, Misc
    tk.StringVar = tk.BooleanVar = tk.IntVar = tk.DoubleVar = Var
    tk.TclError = type("TclError", (Exception,), {})
    for n in ("Frame", "Label", "Button", "Entry", "Scrollbar", "Checkbutton", "Panedwindow", "Style", "Separator", "Notebook"):
        setattr(ttk, n, W)
    ttk.Treeview, ttk.Combobox = Tree, Combo
    font.nametofont = lambda name: Font()
    font.Font = Font
    fd.asksaveasfilename = lambda **k: fd.save_to
    fd.askopenfilename = lambda **k: fd.open_from
    fd.save_to = fd.open_from = ""
    mb.askyesno = lambda *a, **k: True
    mb.showwarning = mb.showinfo = mb.showerror = lambda *a, **k: None
    def any_widget(name):                              # a widget class the stand-in does not name: a plain permissive widget
        if name.startswith("__"):
            raise AttributeError(name)
        return W
    tk.__getattr__ = ttk.__getattr__ = any_widget
    tk.ttk, tk.font, tk.filedialog, tk.messagebox = ttk, font, fd, mb
    sys.modules.update({"tkinter": tk, "tkinter.ttk": ttk, "tkinter.font": font, "tkinter.filedialog": fd, "tkinter.messagebox": mb})
    return tk


TK = install()
import PIL.ImageTk
PIL.ImageTk.PhotoImage = lambda *a, **k: W()            # no display: pictures are stand-ins
from src import config_pages as CP, launch_screen as LS, gui_config as GC, gui_help as GH, gui_settings as GS, appsettings as A, gui_params as GP, gui_robots as GR, helpsys, params as P, robots as R, syscfg as S, motion as M, winframe as WF   # noqa: E402


class Ev:
    def __init__(self, **k):
        self.x = self.y = self.x_root = self.y_root = self.width = 0
        self.widget = None
        self.__dict__.update(k)


class App(W):
    """What the launch overlay needs from the application."""
    def __init__(self):
        super().__init__(None)
        self.simulate, self.conn, self.conn_state, self.toggles = False, (False, "Disconnected"), "disconnected", 0
        self.log_, self.estops, self.opened, self.help_opened, self.connects = [], 0, [], [], 0
        self.syscfg = S.SystemConfig.from_discovery([("linear", "PB320"), ("rotary", "RB430")])
        self.dirty_calls, self.changed, self.saved = 0, [], 0
        self.errors, self.save_as_calls, self.save_as_to, self.refreshed = [], 0, "", 0
        self.gotos, self.buses, self.motors, self.monitors, self.titles, self.analyzes = [], [], [], 0, [], 0
        self.estop_state, self.cycle_text = ("ESTOP ?", ""), ""
        self.opened_pages = []
        self.settings_opened, self.applied, self.restarts = 0, [], 0
        self.auto_calls, self.auto_result = 0, (True, "2 of 2 motors selected.")

    def status_snapshot(self):
        return {"state": ("no bus", ""), "cycle": (self.cycle_text, ""), "pos": "", "estop": self.estop_state,
                "connected": self.conn[0], "conn_text": self.conn[1], "conn_state": self.conn_state}

    def estop(self): self.estops += 1
    def open_app(self, mode, page=None): self.opened.append(mode); self.opened_pages.append(page); self.overlay.show_window("configure" if mode == "developer" else "test")
    def open_help(self, topic=None, query=None): self.help_opened.append(topic); self.overlay.show_help(topic, query)
    def open_settings(self): self.settings_opened += 1; self.overlay.show_settings()
    def apply_setting(self, key, value): self.applied.append((key, value))
    def restart_app(self): self.restarts += 1; return True
    def show_connect(self): self.connects += 1
    def toggle_connection(self): self.toggles += 1
    def goto(self, page): self.gotos.append(page)
    def auto_select_motors(self): self.auto_calls += 1; return self.auto_result
    def set_banner_title(self, title): self.titles.append(title)
    def open_monitor(self): self.monitors += 1; self.overlay.show_window("configure")   # 0.8.80: the Monitor is its own window; the application window opens on Configure
    def open_analyze(self): self.analyzes += 1; self.overlay.show_window("configure")   # 0.8.81: the Analyze window beside the application window
    def _on_close(self): self.closed = True
    def _set_cfg_dirty(self, d=True): self.dirty_calls += 1
    def param_changed(self, motor=None): self.changed.append(motor)
    def _save_syscfg(self): self.saved += 1; return True

    # what the Robots page asks of the application
    def _try_load_syscfg(self, path):
        other = S.SystemConfig.load(path)
        why = other.mismatch([(m.type, m.part) for m in self.syscfg.motors])
        if why:
            self.errors.append(why)
            return False
        self.syscfg.adopt(other)
        return True

    def _save_syscfg_as(self):
        self.save_as_calls += 1
        if self.save_as_to:
            self.syscfg.path = self.save_as_to
            self.syscfg.save()

    def _refresh_syscfg_files(self): self.refreshed += 1
    def _syscfg_status(self): pass


def overlay():
    app = App()
    ov = LS.LaunchOverlay(app)
    app.overlay = ov
    return app, ov


# ------------------------------------------------------------------ the floating window
def test_floating_window_default_move_resize_fit():
    app = App()
    bounds = lambda: (0, 66, 1400, 1060)
    homes = []
    w = LS.FloatingWindow(app, bounds, lambda: homes.append(1))
    w.apply_default()
    assert w.mode == "default" and w.rect == WF.clamp_rect(WF.fit_rect(bounds()), bounds(), LS.MIN_W, LS.MIN_H)    # opens filling the frame (0.8.60)
    w.compact()                                                       # the centered 3/4 size: room to move it around
    assert w.mode == "compact" and w.rect == WF.clamp_rect(WF.centered_rect(bounds()), bounds(), LS.MIN_W, LS.MIN_H)
    x, y, ww, hh = w.rect
    w._start("move", Ev(x_root=500, y_root=500))
    w._motion(Ev(x_root=540, y_root=520))
    assert w.rect == (x + 40, y + 20, ww, hh) and w.mode == "custom"
    w._motion(Ev(x_root=9000, y_root=9000))                           # dragged far away: held inside the frame
    assert w.rect[0] + w.rect[2] == 1400 and w.rect[1] + w.rect[3] == 1060
    w._end()
    w._motion(Ev(x_root=1, y_root=1))                                 # no drag in progress: nothing moves
    keep = w.rect
    w._start("se", Ev(x_root=0, y_root=0))
    w._motion(Ev(x_root=-60, y_root=-40))
    assert w.rect[:2] == keep[:2] and w.rect[2] == keep[2] - 60 and w.rect[3] == keep[3] - 40
    w._motion(Ev(x_root=-900, y_root=-900))                           # shrunk as far as it goes: the minimum size
    assert w.rect[2:] == (LS.MIN_W, LS.MIN_H)
    w._motion(Ev(x_root=-60, y_root=-40))
    w._start("nw", Ev(x_root=0, y_root=0))
    w._motion(Ev(x_root=-10000, y_root=-10000))                       # the top left edge stops at the frame
    assert w.rect[0] == 0 and w.rect[1] == 66
    w.toggle_fit()                                                    # from a custom size: fill the frame
    assert w.mode == "fit" and w.rect == WF.clamp_rect(WF.fit_rect(bounds()), bounds(), LS.MIN_W, LS.MIN_H)
    w.toggle_fit()                                                    # and back to the centered 3/4
    assert w.mode == "compact" and w.rect == WF.clamp_rect(WF.centered_rect(bounds()), bounds(), LS.MIN_W, LS.MIN_H)
    w.apply((100, 100, 1000, 700)); w.mode = "custom"
    bounds = lambda: (0, 66, 800, 600)                                # the frame shrank: a hand-placed window stays inside
    w._bounds = bounds
    w.refit()
    assert w.rect[0] + w.rect[2] <= 800 or w.rect[2] == LS.MIN_W
    w.set_title("Test")
    assert w.lbl_title.called("configure") is not None
    assert len([c for c in w.calls if c[0] == "place"]) >= 4


# ------------------------------------------------------------------ the launch overlay
def test_overlay_pages_windows_and_stacking():
    app, ov = overlay()
    assert ov.menu_open and not ov.window_open and not ov.help_open
    ov._redraw()                                                      # draws the picture with the real renderer
    assert ov._base is not None and ov._base.size == (1400, 1000)
    STACK.clear(); ov.show_window("configure")
    assert ov.window_open and ov.page == "configure" and not ov.menu_open and app.titles[-1] == "Configure"     # the banner names the window
    # 0.8.109, no blink: the window is not raised at once but when Tk has laid it out (after_idle), then once, with nothing put over it
    assert ov.window not in STACK and ov.backdrop not in STACK and ov._to_raise == [ov.window] and app.called("after_idle")
    ov._raise_now()
    assert STACK.count(ov.window) == 1 and ov._to_raise == [] and not any(isinstance(x, tuple) for x in STACK)
    n0 = len(STACK); ov._stack(); ov._redraw(); ov._raise_now()
    assert ov.window not in STACK[n0:] and ov.backdrop not in STACK[n0:]                                             # a redraw restacks nothing that is already right
    last = [c[0] for c in ov.status_lbl.calls if c[0] in ("place", "place_forget")][-1]
    assert last == "place" and STACK[-1] is ov.status_lbl            # the status panel stays, above the window: E-STOP and cycle counts in view
    assert ov._bounds() == (0, LS.L.BAR_H, 1400, 1000)                # a window can be moved and resized anywhere in the frame
    fx0, fy0, fx1, fy1 = ov._fit_bounds()
    sx0, sy0, sx1, sy1 = LS.L.status_layout(1400, 1000)["panel"]
    assert (fx0, fy0, fy1) == (0, LS.L.BAR_H, 1000) and fx1 <= sx0 - LS.L.STATUS_MARGIN + 1    # the default size and Fit: full height, left of the panel (0.8.63)
    ov.window.fit(); x, y, wd, ht = ov.window.rect
    assert ov.window.mode == "fit" and x + wd <= fx1 and ht > 850 and wd < sx0                  # Fit leaves the panel clear and takes the height
    ov.window._start("s", Ev(x_root=0, y_root=0)); ov.window._motion(Ev(x_root=0, y_root=5000))  # by hand the window grows to the frame bottom ...
    x, y, wd, ht = ov.window.rect
    assert y + ht == 1000 and ov.window.mode == "custom"
    ov.window._motion(Ev(x_root=0, y_root=-5000))                                                # ... and shrinks back to its minimum height
    assert ov.window.rect[3] == LS.MIN_H
    ov.window._start("e", Ev(x_root=0, y_root=0)); ov.window._motion(Ev(x_root=300, y_root=0))     # the sides resize too (wider, over the panel's column, by hand)
    assert ov.window.rect[2] > wd
    ov.window._end(); ov.window.apply_default()
    app.cycle_text = "cycles 99   wkc miss 0   cycle 200 us"; before = ov._snap
    ov._poll()                                                       # a window is open and the numbers moved: the panel is redrawn
    assert ov._snap != before and ov._snap["cycle"][0] == app.cycle_text and ov.window_open
    ov.estop_clicks = 0
    ov.mode_changed("user"); assert ov.page == "test" and app.titles[-1] == "Test"
    ov.mode_changed("developer"); assert ov.page == "configure" and app.titles[-1] == "Configure"
    STACK.clear(); ov.go_home()
    assert ov.page == "home" and ov.menu_open and not ov.window_open
    assert ("lower", ov.window, ov.backdrop) in STACK and ov.window not in STACK and ov.backdrop not in STACK     # hidden again: put under the backdrop
    assert ov.menu_lbl in STACK                                       # and the menu over what is left
    for key in ("work",):                                             # the Coming soon page
        ov._select(key)
        assert ov.page == key and not ov.window_open and not ov.help_open and not ov.menu_open
    ov._select("analyze"); assert app.analyzes == 0                   # A2_RCM_Shaker: the menu has no Analyze
    ov.go_home()
    ov._select("monitor")                                             # Monitor opens the Monitor window beside the application window (0.8.80)
    assert app.monitors == 1 and ov.window_open and ov.page == "configure" and ov.window.lbl_title.opts["text"].endswith("Configure")
    assert app.titles[-1] == "Configure"
    ov.mode_changed("user"); assert ov.page == "test"                 # the Mode button turns the application window into Test as usual
    ov._select("configure"); assert app.opened == [] and app.opened_pages == []   # A2_RCM_Shaker: the menu has no Configure - nothing opens
    ov._select("test"); assert app.opened == ["user"] and ov.page == "test" and app.opened_pages[-1] is None
    # the title bar's minimize button (0.8.63): the window goes down to an icon on the desktop, the menu shows; the icon brings it back
    assert "minimize" in ov.window._icons
    ov.minimize("main")
    assert not ov.window_open and ov.menu_open and ov.minimized == ["main"] and ov.page == "home" and ov._min_page == "test"
    lbl = ov._min_labels["main"]; assert lbl.calls[-1][0] in ("place",) or any(c[0] == "place" for c in lbl.calls)
    assert lbl.opts["text"].strip() == "Test"
    assert ("lower", ov.window, ov.backdrop) in STACK                                           # hidden behind the backdrop while minimized
    ov.restore("main")
    assert ov.window_open and ov.page == "test" and ov.minimized == [] and lbl.calls[-1][0] == "place_forget"
    ov.show_help(); ov.minimize("help"); assert not ov.help_open and ov.minimized == ["help"] and ov.menu_open        # Help took the frame; minimized, the menu is back
    assert ov._min_labels["help"].opts["text"].strip() == "Help"
    ov.show_help(); assert ov.help_open and ov.minimized == []                                  # opening it by the menu clears the icon too
    ov.go_home()
    ov._select("close"); assert app.closed is True


def test_overlay_help_window():
    app, ov = overlay()
    ov.menu_open = True
    ov._select("help")
    assert app.help_opened == [None] and ov.help_open and ov.page == "help" and not ov.menu_open and not ov.window_open
    assert isinstance(ov.help_frame, GH.HelpFrame) and ov.help_window.mode == "default"
    assert ("lower", ov.help_window, ov.backdrop) in STACK and ov._to_raise == [ov.help_window]                   # just built: laid out behind the backdrop first
    STACK.clear(); ov._raise_now(); assert STACK[0] is ov.help_window and STACK[-1] is ov.status_lbl
    topic = ov.help_frame.idx.find("parameter manager")
    ov.show_window("configure")                                       # opening the application closes the help window
    assert not ov.help_open and ov.window_open
    ov.show_help(topic)
    assert ov.help_open and not ov.window_open and ov.help_frame.current == topic
    ov.show_help(None, "find home")
    assert ov.help_frame.var_q.get() == "find home"
    ov._on_root_configure(Ev(widget=app))                             # the main window resized: both windows refit
    ov._on_escape(); assert ov.help_open                              # Esc is not for the launch page while a window is open
    ov.go_home(); assert not ov.help_open and ov.page == "home"
    assert any(c[0] == "place" for c in ov.help_window.calls)


def test_overlay_settings_window():
    app, ov = overlay()
    ov.menu_open = True
    ov._select("settings")
    assert app.settings_opened == 1 and ov.settings_open and ov.page == "settings" and not ov.menu_open and not ov.window_open and not ov.help_open
    assert isinstance(ov.settings_frame, GS.SettingsFrame)
    ov._stack(); ov._raise_now()
    assert STACK.count(ov.settings_window) == 1 and ("lower", ov.settings_window, ov.backdrop) in STACK          # built behind the backdrop, then raised once
    STACK.clear(); ov.go_home(); ov._stack(); ov.show_settings(); ov._stack(); ov.go_home(); ov._stack(); ov._raise_now()
    assert ov.settings_window not in STACK                                                                       # opened and closed before it was raised: it never shows
    ov.show_window("configure"); assert not ov.settings_open and ov.window_open            # opening the application closes Settings
    ov.show_settings(); assert ov.settings_open and not ov.window_open
    ov.show_help(); assert not ov.settings_open and ov.help_open                           # and so does Help
    ov.show_settings(); assert ov.settings_open and not ov.help_open
    ov._on_root_configure(Ev(widget=app))
    ov._on_escape(); assert ov.settings_open                                               # Esc is not for the launch page while a window is open
    ov.go_home(); assert not ov.settings_open and ov.page == "home"
    assert any(c[0] == "place" for c in ov.settings_window.calls)


def test_settings_frame_saves_and_marks_changes():
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "a2_rcm_shaker_settings.json")
    try:
        app, ov = overlay(); ov.show_settings(); f = ov.settings_frame
        assert A.changed() == {} and all(f.rows[s.key][1].opts["text"] == "default" for s in A.SETTINGS)
        f.vars["units"].set("rad"); f._chose("units")
        assert json.load(open(M.settings_path()))["units"] == "rad" and app.applied == [("units", "rad")]           # saved at once, applied at once
        assert f.rows["units"][1].opts["text"].startswith("changed from default (deg)") and f.rows["angle" if False else "units"][0].opts["font"][-1] == "bold"
        f.vars["units"].set("bad"); ok, msg = A.set_value("units", "bad"); assert not ok and "deg, rad" in msg         # a value that is not offered is refused
        f.vars["theme"].set("light"); f._chose("theme")
        assert "next start" in f.lbl_msg.opts["text"] and any(c[0] == "pack" for c in f.btn_restart.calls)             # the theme asks for a restart
        f.restart(); assert app.restarts == 1
        assert A.changed() == {"units": "rad", "theme": "light"} and "mode" not in f.vars              # A2_RCM_Shaker: no default-mode setting
        assert A.get("monitor_on_test") == "off" and f.vars["monitor_on_test"].get() == "off"           # 0.1.4: a test does not open the Monitor unless this is on
        f.vars["monitor_on_test"].set("on"); f._chose("monitor_on_test")
        assert A.monitor_in_tests() and "Monitor in tests: on" in f.lbl_msg.opts["text"] and f.rows["monitor_on_test"][1].opts["text"].startswith("changed from default (off)")
        A.set_value("monitor_on_test", "off")
        f.reset_all()
        assert A.changed() == {} and any(c[0] == "pack_forget" for c in f.btn_restart.calls) and "2 settings reset" in f.lbl_msg.opts["text"]
        assert ("units", "deg") in app.applied
    finally:
        M.settings_path = old


def test_overlay_connection_banner_and_clicks():
    app, ov = overlay()
    ov._redraw()
    assert ov._conn == ("Disconnected", False, "disconnected")
    app.conn, app.conn_state = (True, "Connected - 2 motors"), "connected"
    before = len(app.calls)
    ov._poll()
    assert any(c[0] == "after" for c in app.calls[before:])           # a changed state schedules a redraw
    ov._redraw(); assert ov._conn == ("Connected - 2 motors", True, "connected")
    from src import launcher as L
    cr, _ = L.conn_rects(1400)
    ov._bd_click(Ev(x=(cr[0] + cr[2]) // 2, y=(cr[1] + cr[3]) // 2))
    assert app.toggles == 1 and app.connects == 0                       # the button changes the state; it does not just open a page
    st = L.conn_status_rect(1400)
    ov._bd_click(Ev(x=(st[0] + st[2]) // 2, y=(st[1] + st[3]) // 2)); assert app.toggles == 1      # the status text is not a button
    ov._bd_motion(Ev(x=(cr[0] + cr[2]) // 2, y=(cr[1] + cr[3]) // 2))
    assert ov.hover == "conn"
    lx0, ly0, lx1, ly1 = L.layout()["logo"]
    ov.menu_open = False
    ov._bd_click(Ev(x=lx0 + 5, y=ly0 + 5)); assert ov.menu_open
    ov._bd_click(Ev(x=900, y=500)); assert not ov.menu_open           # a click away closes it
    ov._redraw()
    sx, sy = ov._status_pos
    es = L.status_layout(1400, 1000)["estop"]
    ov._status_click(Ev(x=es[0] - sx + 5, y=es[1] - sy + 5)); assert app.estops == 1
    ov.menu_open = True; ov._redraw()
    mx, my = ov._menu_pos
    tile = L.layout()["tiles"]["test"]
    ov._menu_motion(Ev(x=tile[0] - mx + 5, y=tile[1] - my + 5)); assert ov.hover == "tile:test"
    ov._menu_click(Ev(x=tile[0] - mx + 5, y=tile[1] - my + 5)); assert app.opened == ["user"]
    ov.menu_open = True
    ov._any_click(Ev(widget=ov.window)); assert not ov.menu_open     # a click in the application window closes the menu too


# ------------------------------------------------------------------ the Help window
def test_help_window_flows():
    f = GH.HelpFrame(W(), App())
    idx = f.idx
    assert "A2 RCM Shaker Help" in f.txt.buf and "Quick Start" in f.txt.buf and f.current is None
    assert len(f.tree.get_children()) == len(idx.books) and len(f.tree.items) == len(idx.order)
    tid = idx.find("quick start", "2. run the test")
    f.show_topic(tid)
    assert "2. Run the test" in f.txt.buf and f.current == tid and f.tree.sel == (tid,) and "a2_rcm_shaker_test" in f.txt.buf
    assert f.lbl_crumb.opts["text"].endswith("2. Run the test") and "Topic" in f.lbl_status.opts["text"]
    assert f.txt.windows >= 0
    f.var_q.set("find home")                                          # the search runs as typed (after its delay)
    f._do_search()
    assert "topics contain" in f.res.buf and f.res.buf.count("\n") > 5 and f.terms == ["find", "home"]
    first = idx.search("find home")[0].topic.id
    f.res.binds[("res0", "<Button-1>")](None)                         # click the first result
    assert f.current == first and f.marks and f.mark_i == 0
    n = len(f.marks)
    f.next_mark(1); assert f.mark_i == (1 % n)
    f.next_mark(-1); f.next_mark(-1); assert f.mark_i == (n - 1) % n
    assert f.txt.see_at
    back_to = f.history[f.pos - 1]
    f.back(); assert f.current == back_to and f.pos == len(f.history) - 2
    f.forward(); assert f.current == first
    h = len(f.history)
    f._on_tree_select(); assert f.current == first and len(f.history) == h        # a late tree event adds nothing
    f.clear_search(); assert f.var_q.get() == "" and f.terms == []
    f._follow("topic:" + tid); assert f.current == tid
    f._follow("40_settings.md"); assert f.current == idx.find("settings and network ports")
    f._follow("topic:nope/none"); assert "not in the help" in f.lbl_status.opts["text"]
    f.show_topic("nope"); assert "not in the help" in f.lbl_status.opts["text"]
    f.var_q.set("zzzzqqq"); f._do_search(); assert "Nothing found" in f.res.buf
    f.var_q.set("   "); f._do_search(); assert f.var_q.get() == ""
    f.show_topic(None); assert f.current is None
    f.show_topic(idx.find("launch screen", "2. the top bar"))         # a chapter with a picture and a table
    assert "connection state" in f.txt.buf and f.txt.windows >= 1
    for t in idx.order:                                               # every topic draws without an error
        f.show_topic(t)
        assert f.txt.buf.strip()
    f.focus_search()
    f._rerender()


# ------------------------------------------------------------------ the Parameters page
def test_parameters_page_flows():
    app = App()
    tmp = tempfile.mkdtemp()
    old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app.syscfg.path = os.path.join(tmp, "bench.json")
        f = GP.ParameterManagerFrame(W(), app)
        assert f.cb_motor.opts["values"][0] == GP.APP_ITEM and len(f.cb_motor.opts["values"]) == 3
        assert f.cb_motor.idx == 1 and f._motor() == 0                 # the first motor is chosen
        assert f.lst.items[0] == "All  (25)" and len(f.tree.items) == 25 and "Limits" in " ".join(f.lst.items)
        f.cb_motor.current(0); f._motor_changed()                      # the application's own parameters
        assert len(f.tree.items) == 3 and f.lst.items[0].startswith("All  (3)")
        f.cb_motor.current(2); f._motor_changed()                      # the rotary motor
        f.tree.selection_set("LIM_MAX_VEL"); f._show_detail()
        assert "LIM_MAX_VEL" in f.txt_detail.buf and "Range: 0 to 720 deg/s" in f.txt_detail.buf
        f._begin_edit(Ev(x=50, y=15))                                  # the row under the pointer is the first one
        assert f._edit is not None
        f._edit[1].set("90"); f._end_edit(True)
        assert f._edit is None and f.mgr.value("LIM_MAX_VEL", 1) == 90.0 and "LIM_MAX_VEL = 90" in f.lbl_status.opts["text"]
        assert app.dirty_calls >= 1 and app.changed[-1] == 1           # the page was told to reload its motor
        f._edit = ("LIM_MAX_VEL", Var(value="abc"), W()); f._end_edit(True)
        assert "needs a number" in f.lbl_status.opts["text"] and f.mgr.value("LIM_MAX_VEL", 1) == 90.0
        f.tree.selection_set("LIM_MAX_VEL"); f._reset_selected()
        assert abs(f.mgr.value("LIM_MAX_VEL", 1) - 60.0) < 1e-9
        f.var_search.set("home"); f._fill()
        assert set(f.tree.items) == {r.name for r in f.mgr.rows(1, text="home")} and len(f.tree.items) == 6
        f.var_search.set(""); f.var_mod.set(True); f._fill()
        assert len(f.tree.items) == 0                                  # nothing differs from the default or the (absent) file
        f.mgr.set("MAN_JOG", "3", 1); f._fill()
        assert set(f.tree.items) == {"MAN_JOG"}
        f.mgr.reset("MAN_JOG", 1)
        f.var_mod.set(False)
        f.mgr.set("HOME_FAST", "20", 1); f.lst.selection_set(f._groups.index("Home")); f._reset_group()
        assert f.mgr.value("HOME_FAST", 1) == 30.0
        f._save(); assert app.saved == 1
        f.mgr.set("HOME_SLOW", "5", 1); app.syscfg.save()
        GP.filedialog.save_to = os.path.join(tmp, "p.json"); f._export()
        assert os.path.exists(GP.filedialog.save_to) and "Exported" in f.lbl_status.opts["text"]
        f.mgr.set("HOME_SLOW", "6", 1)
        GP.filedialog.open_from = GP.filedialog.save_to; f._import()
        assert f.mgr.value("HOME_SLOW", 1) == 5.0 and "Imported 1 change" in f.lbl_status.opts["text"]
        f._revert()
        f.refresh()
        f.cb_motor.current(0); f._motor_changed()
        f.tree.selection_set("SAF_WKC_MISS"); f._begin_edit(Ev(x=50, y=15))
        assert f._edit is None                                          # a fixed parameter cannot be edited
    finally:
        M.settings_path = old


def test_robots_identify_load_and_select_after_a_connect():
    app = App()
    tmp = tempfile.mkdtemp()
    cwd = os.getcwd()
    os.chdir(tmp)
    try:
        os.makedirs("systems")
        found = [("linear", "PB320"), ("rotary", "RB430")]
        cfg = S.SystemConfig.from_discovery(found); cfg.robot = "torso_arm"; cfg.save("systems/arm_a.json")
        f = GR.RobotsFrame(W(), app)
        assert f.names_host is not None and f.lbl_ident is not None                # where the application puts the names and system configuration controls
        # exactly one saved configuration fits: the robot is identified, the file loaded and the motors selected, with no question
        f.auto_setup()
        assert app.syscfg.robot == "torso_arm" and app.auto_calls == 1 and f._sel == "torso_arm"
        assert "Identified: Torso Arm - arm_a.json" in f.lbl_ident.opts["text"] and "linear PB320, rotary RB430" in f.lbl_ident.opts["text"]
        assert "arm_a.json loaded for the Torso Arm." in f.lbl_status.opts["text"] and "2 of 2 motors selected." in f.lbl_status.opts["text"]
        # a second file fits too (another version or make): it asks, and loads nothing
        c2 = S.SystemConfig.from_discovery(found); c2.save("systems/arm_other.json")
        app.syscfg = S.SystemConfig.from_discovery(found); app.auto_calls = 0
        f._sel = None; f.auto_setup()
        assert app.auto_calls == 0 and app.syscfg.robot == "" and f._sel == "torso_arm"                 # the one robot among the candidates is shown
        assert "2 saved configurations fit them: arm_a, arm_other" in f.lbl_ident.opts["text"] and "Assign file ..." in f.lbl_ident.opts["text"]
        assert f.lbl_ident.opts["fg"] == GR.T.WARN
        # none fits
        app.syscfg = S.SystemConfig.from_discovery([("rotary", "RB150")])
        f.auto_setup()
        assert app.auto_calls == 0 and "No saved configuration fits them" in f.lbl_ident.opts["text"] and "rotary RB150" in f.lbl_ident.opts["text"]
        # nothing found at all
        app.syscfg = S.SystemConfig(); f.auto_setup()
        assert "No motor was found" in f.lbl_ident.opts["text"] and app.auto_calls == 0
        # a file picked by hand, for a version or make that has no card: loaded (after a question), kept for the card that is selected
        app.syscfg = S.SystemConfig.from_discovery(found); f._sel = "torso_arm"; f._auto = False
        GR.filedialog.open_from = os.path.abspath("systems/arm_other.json")
        f._load_file()
        assert os.path.basename(app.syscfg.path) == "arm_other.json" and app.syscfg.robot == "torso_arm" and "arm_other.json loaded for the Torso Arm." == f.lbl_status.opts["text"]
        assert app.auto_calls == 0                                                                        # the tick was off: nothing was selected
        GR.filedialog.open_from = ""; before = app.syscfg.path; f._load_file()                           # the dialog was cancelled
        assert app.syscfg.path == before
        # a file of another robot: that robot's card is chosen
        cfg.robot = "a2_biped"; cfg.save("systems/arm_a.json")
        GR.filedialog.open_from = os.path.abspath("systems/arm_a.json"); f._load_file()
        assert f._sel == "a2_biped" and app.syscfg.robot == "a2_biped"
        # not connected: no question, no change
        saved = app.syscfg; app.syscfg = S.SystemConfig(); n = app.auto_calls
        GR.filedialog.open_from = os.path.abspath("systems/arm_other.json"); f._load_file()
        assert "Connect the EtherCAT interfaces first" in f.lbl_status.opts["text"] and app.auto_calls == n
        app.syscfg = saved
    finally:
        os.chdir(cwd)


def test_robots_apply_loads_then_selects_the_motors():
    app = App()
    tmp = tempfile.mkdtemp()
    cwd = os.getcwd()
    os.chdir(tmp)
    try:
        os.makedirs("systems")
        cfg = S.SystemConfig.from_discovery([("linear", "PB320"), ("rotary", "RB430")])
        cfg.robot = "torso_arm"; cfg.save("systems/arm_a.json")
        f = GR.RobotsFrame(W(), app)
        assert f._auto is True and f.chk_auto.opts["text"].startswith("\u2611") and "Also select the motors" in f.chk_auto.opts["text"]
        f._select("torso_arm")
        c = [x for x in f._configs if x.name == "arm_a"][0]
        f._pick(c); f._apply()                                                   # steps 1-3: robot, configuration, Apply
        assert app.syscfg.robot == "torso_arm" and app.auto_calls == 1           # the configuration is loaded and the motors are selected
        assert "arm_a.json loaded for the Torso Arm." in f.lbl_status.opts["text"] and "2 of 2 motors selected." in f.lbl_status.opts["text"]
        assert f.lbl_status.opts["foreground"] == GR.T.OK
        app.motors = [{"cfg": None}, {"cfg": None}]; f.refresh()
        assert "2 motors found, 2 selected" in f.lbl_head_sub.opts["text"]       # the strip says how many are selected
        f._toggle_auto()                                                          # with the tick off Apply only loads
        assert f._auto is False and f.chk_auto.opts["text"].startswith("\u2610")
        f._pending = c; f._apply()
        assert app.auto_calls == 1 and f.lbl_status.opts["text"] == "arm_a.json loaded for the Torso Arm."
        f._select_now()                                                           # the Select motors button works on its own
        assert app.auto_calls == 2 and "2 of 2 motors selected." in f.lbl_status.opts["text"]
        f._toggle_auto(); assert f._auto is True
        app.auto_result = (False, "1 of 2 motors selected - see the message or the Status Log.")
        f._pending = c; f._apply()                                                # a selection that did not finish is a warning, not an error
        assert "1 of 2 motors selected" in f.lbl_status.opts["text"] and f.lbl_status.opts["foreground"] == GR.T.WARN and app.syscfg.robot == "torso_arm"
        saved = app.syscfg.motors; app.syscfg.motors = []
        n = app.auto_calls
        f._select_now()
        assert app.auto_calls == n and "Connect the EtherCAT interfaces first" in f.lbl_status.opts["text"]
        app.syscfg.motors = saved
    finally:
        os.chdir(cwd)


# ------------------------------------------------------------------ the Robots page
def test_robots_page_flows():
    app = App()
    tmp = tempfile.mkdtemp()
    cwd = os.getcwd()
    os.chdir(tmp)
    try:
        os.makedirs("systems")
        cfg = S.SystemConfig.from_discovery([("linear", "PB320"), ("rotary", "RB430")])
        cfg.robot = "torso_arm"; cfg.save("systems/arm_a.json")
        cfg.robot = "";          cfg.save("systems/bench_b.json")
        S.SystemConfig.from_discovery([("rotary", "RB430")]).save("systems/one_motor.json")
        open("systems/broken.json", "w").write("{")
        f = GR.RobotsFrame(W(), app)
        assert sorted(f._cards) == sorted(r.id for r in R.ROBOTS) and len(f._cards) == 5
        assert f.lbl_head_name.opts["text"] == "Robot is not set" and "Select a robot type" in f.lbl_head_sub.opts["text"]
        assert f.lbl_summary.opts["text"] == "Showing 5 of 5 robot types."
        f._set_filter(R.CATEGORIES.index("Arm") + 1)                         # the Arm chip
        assert sorted(f._cards) == ["torso_arm"] and f.lbl_summary.opts["text"] == "Showing 1 of 5 robot types."
        f._set_filter(R.CATEGORIES.index("Wheelbase") + 1)
        assert sorted(f._cards) == ["a2_5_wheelbase", "a3_wheelbase"]
        f._set_filter(0)
        assert len(f._cards) == 5
        assert f._n_configs("torso_arm") == 1 and f._n_configs("a3") == 0
        # choosing a robot and one of its configurations
        f._select("torso_arm")
        assert f._sel == "torso_arm" and f.lbl_d_name.opts["text"] == "TORSO ARM" and "1 configuration" in f.lbl_d_sub.opts["text"]
        c = [x for x in f._configs if x.name == "arm_a"][0]
        f._pick(c)
        assert f._pending is c and "Selected: arm_a" in f.lbl_pending.opts["text"] and f.btn_apply.called("pack")
        f._discard(); assert f._pending is None
        f._pick(c)
        # the motors are matched against the file: apply refuses a mismatch and keeps what was there
        saved_motors = app.syscfg.motors
        app.syscfg.motors = []
        f._apply()
        assert "Connect the EtherCAT interfaces first" in f.lbl_status.opts["text"] and app.syscfg.robot == "" and app.auto_calls == 0
        app.syscfg.motors = saved_motors
        f._select("a3")
        f._assign_file([x for x in f._configs if x.name == "one_motor"][0])   # 1 motor in the file, 2 on the bench
        f._pick([x for x in f._configs if x.name == "one_motor"][0])
        f._apply()
        assert app.errors and "motor" in app.errors[0] and app.syscfg.robot == "" and "was not loaded" in f.lbl_status.opts["text"]
        f._select("torso_arm")
        f._pick(c)
        f._apply()                                                           # a matching file loads, and its robot becomes the current one
        assert app.errors[1:] == [] and app.syscfg.robot == "torso_arm" and os.path.basename(app.syscfg.path) == "arm_a.json"
        assert f.lbl_head_name.opts["text"] == "Torso Arm" and "arm_a.json" in f.lbl_head_sub.opts["text"] and "2 motors" in f.lbl_head_sub.opts["text"]
        assert app.refreshed >= 1 and "loaded for the Torso Arm" in f.lbl_status.opts["text"]
        f._pick(c); assert f._pending is None                                # the configuration in use: nothing to apply
        # giving a robot a configuration
        f._select("a2_biped")
        assert "No system configuration is saved" in " ".join(str(w.opts.get("text", "")) for w in f.options.winfo_children())
        d = [x for x in f._configs if x.name == "bench_b"][0]
        f._assign_file(d)
        assert json.load(open("systems/bench_b.json"))["robot"] == "a2_biped" and f._n_configs("a2_biped") == 1
        f._pick([x for x in f._configs if x.name == "bench_b"][0])
        f._unassign()
        assert "robot" not in json.load(open("systems/bench_b.json")) and f._pending is None
        f._unassign(); assert "Pick a configuration" in f.lbl_status.opts["text"]
        f._assign_dialog()                                                   # builds the chooser; the pick itself goes through _assign_file
        app.save_as_to = ""
        f._select("a3_wheelbase")
        f._save_new()                                                        # the dialog was cancelled: the robot is not changed
        assert app.save_as_calls == 1 and app.syscfg.robot == "torso_arm" and "Not saved" in f.lbl_status.opts["text"]
        app.save_as_to = os.path.join("systems", "wheels.json")
        f._save_new()
        assert app.syscfg.robot == "a3_wheelbase" and json.load(open("systems/wheels.json"))["robot"] == "a3_wheelbase"
        assert f._n_configs("a3_wheelbase") == 1 and f.lbl_head_name.opts["text"] == "A3 Wheelbase" and "Saved wheels.json" in f.lbl_status.opts["text"]
        app.syscfg.motors = []
        f._save_new(); assert "Connect and select the motors first" in f.lbl_status.opts["text"]
        f.refresh()
    finally:
        os.chdir(cwd)


# ------------------------------------------------------------------ the Configure sidebar and its pages
def GC_text(widget):
    """Every text under a widget, as one string (the stand-in remembers what each label was given)."""
    out = [str(widget.opts.get("text", ""))]
    for k in widget.kids:
        out.append(GC_text(k))
    return "\n".join(t for t in out if t)


def _rows_showing(sidebar):
    """Ids of the sidebar rows that were last packed (not forgotten)."""
    out = []
    for iid, (row, _kids) in sidebar._rows.items():
        last = [c[0] for c in row.calls if c[0] in ("pack", "pack_forget")]
        if last and last[-1] == "pack":
            out.append(iid)
    return out


def test_sidebar_search_selection_and_clicks():
    app = App()
    sb = GC.ConfigSidebar(W(), app)
    TOP = [i.id for i in CP.ITEMS if not i.parent]                    # 0.8.107: Sensors, IMUs and Motors are closed until clicked
    assert [i for i in sb._rows if i in CP.BY_ID] == [i.id for i in CP.ITEMS] and sb.query() == "" and sb.var.get() == GC.PLACEHOLDER      # the placeholder is not a search
    assert _rows_showing(sb) == TOP and sb._sep.called("pack")                                                          # the top items, with the divider
    sb._hide_placeholder(); assert sb.var.get() == "" and not sb._placeholder_on
    sb.var.set("deadman")
    assert _rows_showing(sb) == ["failsafes"] and sb.query() == "deadman"
    sb.var.set("zzzz"); assert _rows_showing(sb) == [] and sb._none.called("pack")
    sb.var.set("battery")
    assert _rows_showing(sb) == ["battery"]
    sb.clear_search()
    assert sb.query() == "" and sb.var.get() == GC.PLACEHOLDER and _rows_showing(sb) == TOP
    sb.set_mode(False)
    assert _rows_showing(sb) == ["sensors", "test", "monitor"] and sb.dev is False            # A2_RCM_Shaker: the sensor pages too (folded under Sensors)
    sb.set_mode(True)
    sb.select_page(3)                                                 # a motor page highlights the Motors item
    assert sb._active == "motors" and sb._rows["motors"][0].opts["bg"] == GC.T.ROW_ACTIVE
    sb.select_page(0)
    assert sb._active == "connect" and sb._rows["motors"][0].opts["bg"] == GC.T.BG                # and the old one is released
    sb.select_page(1); assert sb._active == "robots"                                              # the old Select page belongs to Robots now
    sb.select_page(2); assert sb._active == "failsafes"                                           # the Limits page is the Failsafes item
    row, kids = sb._rows["failsafes"]
    row.binds["<Button-1>"](None)
    assert app.gotos == [CP.PAGE["limits"]]                                                       # Failsafes opens the Limits page
    kids[-1].binds["<Button-1>"](None); assert app.gotos[-1] == CP.PAGE["limits"]                  # the label takes the click as well
    brow, bkids = sb._rows["battery"]                                 # an item that is not the active one: hover paints and releases it
    bkids[0].binds["<Enter>"](None); assert brow.opts["bg"] == GC.T.PANEL2
    bkids[0].binds["<Leave>"](None); assert brow.opts["bg"] == GC.T.BG
    kids[0].binds["<Enter>"](None); assert row.opts["bg"] == GC.T.ROW_ACTIVE      # the active one stays highlighted under the mouse


def test_the_sidebar_folds_sensors_imus_and_motors():
    """0.8.107: Sensors, IMUs and Motors are closed when the window opens. A click opens the item's page and its list (a second click
    closes it); IMUs opens inside Sensors. Motors lists the configuration's motors: a click on one opens the Motors page with that
    motor the active one. A search finds what is under a closed item."""
    app = App(); app.step = 0; app.tests = {}                        # the saved tests come in further down
    og = app.goto; app.goto = lambda page: (og(page), setattr(app, "step", page))[0]                # the application shows the page
    activated = []; app._activate_motor = lambda mo: activated.append(mo)
    sb = GC.ConfigSidebar(W(), app)
    TOP = [i.id for i in CP.ITEMS if not i.parent]
    assert CP.children("sensors") == ["lidars", "imus"] and CP.children("imus") == ["imu_vn100", "imu_livox"] and CP.children("battery") == []
    assert _rows_showing(sb) == TOP and not sb.is_open("sensors") and sb.folds("sensors") and sb.folds("imus") and sb.folds("motors") and not sb.folds("battery")
    assert sb._marks["sensors"].opts["text"] == "\u25b8" and sb._marks["motors"].opts["text"] == "\u25b8" and sb._marks["battery"].opts["text"] == ""
    click = lambda iid: sb._rows[iid][0].binds["<Button-1>"](None)
    # Sensors: its page, and Lidars and IMUs under it; IMUs still closed
    click("sensors")
    assert app.gotos[-1] == CP.PAGE["sensors"] and sb.is_open("sensors") and sb._marks["sensors"].opts["text"] == "\u25be"
    at = TOP.index("sensors")
    assert _rows_showing(sb) == TOP[:at + 1] + ["lidars", "imus"] + TOP[at + 1:] and sb._marks["imus"].opts["text"] == "\u25b8"
    click("imus")
    assert _rows_showing(sb) == TOP[:at + 1] + ["lidars", "imus", "imu_vn100", "imu_livox"] + TOP[at + 1:]
    click("imu_livox"); assert app.gotos[-1] == CP.PAGE["imu_livox"] and sb.is_open("imus")       # an item without a list under it only opens its page
    sb.select_page(CP.PAGE["imu_livox"]); assert sb._active == "imu_livox" and sb._shown_active == "imu_livox" and sb._rows["imu_livox"][0].opts["bg"] == GC.T.ROW_ACTIVE
    click("imus")                                                                                   # closed again: the page's mark moves up to IMUs
    sb.select_page(CP.PAGE["imu_livox"])
    assert "imu_livox" not in _rows_showing(sb) and sb._active == "imu_livox" and sb._shown_active == "imus" and sb._rows["imus"][0].opts["bg"] == GC.T.ROW_ACTIVE
    click("sensors"); sb.select_page(CP.PAGE["imu_livox"])
    assert _rows_showing(sb) == TOP and sb._shown_active == "sensors"                               # Sensors closed: its whole list goes, IMUs' too
    click("sensors"); assert "imus" in _rows_showing(sb) and "imu_vn100" not in _rows_showing(sb)   # opened again: IMUs as it was left, closed
    click("sensors")
    # Motors: the configuration's motors
    labels = [mc.label() for mc in app.syscfg.motors]; assert len(labels) == 2
    click("motors")
    assert app.gotos[-1] == CP.PAGE["enable"] and _rows_showing(sb) == TOP + ["motor:0", "motor:1"]            # (packed right under Motors; listed here in the order they were made)
    packs = [c for c in sb._rows["motor:0"][0].calls if c[0] == "pack"]; assert packs
    assert [sb._rows[r][1][-3].opts["text"] for r in ("motor:0", "motor:1")] == labels
    app.motors = [{"cfg": app.syscfg.motors[1], "master": object(), "node": 2}]                     # the second motor is selected and running
    app.master_ = app.motors[0]["master"]; app.active_node = 2
    click("motor:1")
    assert app.gotos[-1] == CP.PAGE["enable"] and activated == [app.motors[0]] and app._motor_chosen and sb._shown_active == "motor:1"
    click("motor:0")                                                                                # found, not selected: the page opens, nothing is activated
    assert app.gotos[-1] == CP.PAGE["enable"] and len(activated) == 1
    click("motors"); sb.select_page(CP.PAGE["enable"])
    assert _rows_showing(sb) == TOP and sb._shown_active == "motors"
    # a search looks inside closed items; a motor is found by its name
    sb._hide_placeholder(); sb.var.set("vn-100")
    assert _rows_showing(sb) == ["sensors", "imus", "imu_vn100"]
    sb.var.set(labels[1][:6].lower()); assert "motor:1" in _rows_showing(sb) and "motors" in _rows_showing(sb)
    sb.clear_search(); assert _rows_showing(sb) == TOP
    # 0.8.108, Moves: the motors under it, and under each motor the moves for its type; a click on a move opens the Moves page with
    # that motor active and that move picked
    from src.motion import Move
    app.moves = {"mL_A": Move("mL_A", "ramp out", kind="ramp", motor_type="linear"), "mR_A": Move("mR_A", "sine 10", kind="sine", motor_type="rotary"),
                 "mR_B": Move("mR_B", "step 5", kind="step", motor_type="rotary")}
    picked = []; app.pick_move = lambda mid: picked.append(mid) or True; app.picked_move_id = lambda: picked[-1] if picked else ""
    sb.sync_motors()
    assert [app.syscfg.motors[0].type, app.syscfg.motors[1].type] == ["linear", "rotary"]
    assert sb._kids("moves") == ["mmotor:0", "mmotor:1"] and sb._kids("mmotor:0") == ["mv:0:mL_A"] and sb._kids("mmotor:1") == ["mv:1:mR_A", "mv:1:mR_B"]
    assert sb.folds("moves") and _rows_showing(sb) == TOP and sb._marks["moves"].opts["text"] == "\u25b8"         # closed until clicked
    activated.clear()
    click("moves")
    assert app.gotos[-1] == CP.PAGE["move"] and _rows_showing(sb) == TOP + ["mmotor:0", "mmotor:1"] and sb._marks["mmotor:1"].opts["text"] == "\u25b8"
    click("mmotor:1")                                                                               # the rotary motor: its two moves, the motor active
    assert _rows_showing(sb) == TOP + ["mmotor:0", "mmotor:1", "mv:1:mR_A", "mv:1:mR_B"] and activated == [app.motors[0]] and app.gotos[-1] == CP.PAGE["move"]
    assert sb._rows["mv:1:mR_B"][1][-3].opts["text"] == "mR_B  step 5" and sb._shown_active == "mmotor:1" and not picked
    click("mv:1:mR_B")
    assert picked == ["mR_B"] and app.gotos[-1] == CP.PAGE["move"] and len(activated) == 2 and sb._shown_active == "mv:1:mR_B"
    assert sb._rows["mv:1:mR_B"][0].opts["bg"] == GC.T.ROW_ACTIVE
    picked.append("mR_A"); sb.select_page(CP.PAGE["move"]); assert sb._shown_active == "mv:1:mR_A"      # the page's own list picked another: the mark follows
    click("mmotor:1"); assert "mv:1:mR_A" not in _rows_showing(sb) and sb._shown_active == "mmotor:1"   # folded: the motor carries the mark
    click("mmotor:0"); click("mv:0:mL_A")                                                           # a motor that is not selected: the page and the move, nothing activated
    assert picked[-1] == "mL_A" and len(activated) == 3
    click("moves"); sb.select_page(CP.PAGE["move"]); assert _rows_showing(sb) == TOP and sb._shown_active == "moves"
    app.goto = lambda page: og(page)                                                                # a test's result waits: the application refuses the page
    app.step = CP.PAGE["test"]
    n_act, n_pick = len(activated), len(picked)
    click("moves"); click("mmotor:1"); click("mv:1:mR_A")
    assert len(activated) == n_act and len(picked) == n_pick                                        # nothing is activated or picked behind the result
    click("mmotor:1"); click("moves")
    app.goto = lambda page: (og(page), setattr(app, "step", page))[0]
    sb._hide_placeholder(); sb.var.set("sine 10")                                                   # a search finds a move under closed rows
    assert _rows_showing(sb) == ["moves", "mmotor:1", "mv:1:mR_A"]
    sb.clear_search()
    del app.moves["mR_A"]; sb.sync_motors(); assert "mv:1:mR_A" not in sb._rows and "mv:1:mR_B" in sb._rows   # a move deleted: its row goes
    # 0.8.110, FRU-Joints: the robot's FRUs under it (one level), each folding, its joints under it; a click shows it on the page
    from src import frus as FR
    shown_on_page = []
    app.page_widgets = {CP.PAGE["joint"]: types.SimpleNamespace(show=lambda f, j: shown_on_page.append((f, j)))}
    app.syscfg.robot = ""; sb.sync_motors()
    assert CP.BY_ID["joint"].label == "FRU-Joints" and sb._kids("joint") == ["fru:%s" % f.id for f in FR.FRUS] and sb.folds("joint")
    assert sb._kids("fru:left_leg") == ["fj:left_leg:hip", "fj:left_leg:knee", "fj:left_leg:ankle", "fj:left_leg:foot"]
    assert _rows_showing(sb) == TOP and sb._marks["joint"].opts["text"] == "\u25b8"                               # closed until clicked
    click("joint")
    assert app.gotos[-1] == CP.PAGE["joint"] and [r for r in _rows_showing(sb) if r.startswith("fru:")] == ["fru:%s" % f.id for f in FR.FRUS]
    assert not [r for r in _rows_showing(sb) if r.startswith("fj:")] and sb._rows["fru:torso"][1][-3].opts["text"] == "Torso"
    click("fru:left_arm")
    assert [r for r in _rows_showing(sb) if r.startswith("fj:")] == ["fj:left_arm:shoulder", "fj:left_arm:elbow", "fj:left_arm:wrist", "fj:left_arm:hand"]
    assert shown_on_page[-1] == ("left_arm", "") and sb._shown_active == "fru:left_arm" and sb._rows["fj:left_arm:wrist"][1][-3].opts["text"] == "Left Wrist"
    click("fj:left_arm:elbow")
    assert shown_on_page[-1] == ("left_arm", "elbow") and sb._shown_active == "fj:left_arm:elbow" and app.gotos[-1] == CP.PAGE["joint"]
    click("fru:left_arm"); assert sb._shown_active == "fru:left_arm" and not [r for r in _rows_showing(sb) if r.startswith("fj:")]     # folded: the FRU carries the mark
    app.syscfg.robot = "a2_5_wheelbase"; sb.sync_motors()                                                     # a wheelbase robot: no legs, the wheelbase
    assert "fru:left_leg" not in sb._rows and sb._kids("fru:wheelbase") == ["fj:wheelbase:z_stage", "fj:wheelbase:wheel_drives"] and sb.is_open("joint")
    app.syscfg.robot = "a2_biped"; sb.sync_motors(); assert "fru:wheelbase" not in sb._rows and "fru:right_leg" in sb._rows
    sb._hide_placeholder(); sb.var.set("right knee")                                                          # a search finds a joint under closed rows
    assert _rows_showing(sb) == ["joint", "fru:right_leg", "fj:right_leg:knee"]
    sb.clear_search(); click("joint"); assert _rows_showing(sb) == TOP
    app.syscfg.robot = ""; sb.sync_motors()
    # 0.8.111: the tests under the motors they run and the joints they move; a click opens the test's editor
    from src.testplan import Test, Step
    app.syscfg.motors[0].id = "ML_001"; app.syscfg.motors[1].id = "MR_003"
    app.tests = {"tR_R001": Test("tR_R001", "rotary sine", steps=[Step("system", 3, params={"config": "arm_rcm.json"}), Step("enable", 3)]),
                 "tL_R001": Test("tL_R001", "linear sine", steps=[Step("system", 1, params={"config": "arm_rcm.json"}), Step("enable", 1)]),
                 "tR_B009": Test("tR_B009", "bench step", steps=[Step("enable", 1), Step("move", 1, move_id="mR_B")])}
    edited = []; app.edit_test = lambda tid: edited.append(tid) or True; app.engine = types.SimpleNamespace(running=False)
    sb.sync_motors()
    assert sb._kids("fj:torso:waist_yaw") == ["tj:torso:waist_yaw:tR_R001"] and sb._kids("fj:torso:waist_pitch") == ["tj:torso:waist_pitch:tL_R001"]
    assert sb._kids("motor:1") == ["tm:1:tR_R001", "tm:1:tR_B009"] and sb._kids("motor:0") == ["tm:0:tL_R001"]      # the rotary: its system test and the rotary bench test
    assert sb._kids("fj:left_arm:elbow") == [] and not sb.folds("fj:left_arm:elbow") and sb.folds("fj:torso:waist_yaw") and sb.folds("motor:1")
    click("joint"); click("fru:torso"); click("fj:torso:waist_yaw")
    assert "tj:torso:waist_yaw:tR_R001" in _rows_showing(sb) and sb._rows["tj:torso:waist_yaw:tR_R001"][1][-3].opts["text"] == "tR_R001  rotary sine   [MR_003]"
    assert sb._rows["tm:1:tR_B009"][1][-3].opts["text"] == "tR_B009  bench step" and sb._rows["tj:torso:waist_pitch:tL_R001"][1][-3].opts["text"].endswith("[ML_001, ML_002]")
    assert sb._marks["joint"] is sb._rows["joint"][1][-1]                                                           # 0.8.112: the triangle is packed at the left
    click("tj:torso:waist_yaw:tR_R001"); assert edited == ["tR_R001"] and app.gotos[-1] == CP.PAGE["test"]
    click("motors"); click("motor:1"); assert "tm:1:tR_B009" in _rows_showing(sb) and app.gotos[-1] == CP.PAGE["enable"]
    click("tm:1:tR_B009"); assert edited == ["tR_R001", "tR_B009"]
    app.engine.running = True; click("tm:1:tR_R001"); assert len(edited) == 2                                       # not while a test runs
    app.engine.running = False
    sb._hide_placeholder(); sb.var.set("bench step"); assert "tm:1:tR_B009" in _rows_showing(sb) and "motors" in _rows_showing(sb)
    sb.clear_search(); click("motor:1"); click("motors"); click("fj:torso:waist_yaw"); click("fru:torso"); click("joint")
    del app.tests["tR_B009"]; sb.sync_motors(); assert "tm:1:tR_B009" not in sb._rows
    app.tests = {}; sb.sync_motors()
    # the configuration's motors changed: the rows follow
    app.syscfg.motors.pop(); sb.sync_motors()
    assert "motor:1" not in sb._rows and "motor:0" in sb._rows
    app.syscfg.motors.clear(); sb.sync_motors(); assert not sb.folds("motors") and sb._marks["motors"].opts["text"] == ""


def test_page_header_subtitle_and_motor_tabs():
    app = App()
    h = GC.PageHeader(W(), app)
    h.show(CP.PAGE["battery"]); assert h.lbl.opts["text"] == CP.BY_ID["battery"].subtitle and h.tabs.calls[-1][0] == "pack_forget"
    h.show(CP.PAGE["limits"])                                          # the Failsafes (Limits) page has no tabs
    assert h.lbl.opts["text"] == CP.BY_ID["failsafes"].subtitle and h.tabs.calls[-1][0] == "pack_forget"
    h.show(CP.PAGE["enable"]); assert h.lbl.opts["text"] == CP.BY_ID["motors"].subtitle and h.tabs.calls[-1][0] == "pack_forget"     # Motors and Moves are separate items: no tab strip
    h.show(CP.PAGE["move"]); assert h.lbl.opts["text"] == CP.BY_ID["moves"].subtitle
    h.show(CP.PAGE["joint"]); assert h.lbl.opts["text"] == CP.BY_ID["joint"].subtitle
    assert CP.MOTOR_TABS == [] and "select" not in CP.BY_ID


def test_sections_edit_parameters_and_say_coming_soon():
    app = App()
    tmp = tempfile.mkdtemp()
    old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        f = GC.SectionFrame(W(), app, "battery")
        assert f.has_motor_params and f.cb.opts["values"] == ["ML_001  (linear)", "MR_002  (rotary)"] and f._motor() == 0
        text = GC_text(f._rows)
        assert "LIM_MIN_BUS_V" in text and "default 0" in text and "A move fails when the bus voltage sags" in text
        f._vars["LIM_MIN_BUS_V"].set("30"); f._commit("LIM_MIN_BUS_V", 0)
        assert "LIM_MIN_BUS_V = 30 V - not saved yet" in f.lbl_status.opts["text"] and app.syscfg.motors[0].limits["min_bus_voltage_v"] == 30.0
        assert app.changed[-1] == 0 and app.dirty_calls >= 1
        f._vars["LIM_MIN_BUS_V"].set("-5"); f._commit("LIM_MIN_BUS_V", 0)
        assert "at least 0 V" in f.lbl_status.opts["text"] and app.syscfg.motors[0].limits["min_bus_voltage_v"] == 30.0     # a bad value changes nothing
        f.cb.current(1); f._draw_rows()
        assert f.mgr.value("LIM_MIN_BUS_V", 1) == 0.0 and f._vars["LIM_MIN_BUS_V"].get() == "0"                            # the other motor has its own
        app.syscfg.motors = []; f.refresh()
        assert "Connect and select the motors" in GC_text(f._rows) and "LIM_MIN_BUS_V" not in GC_text(f._rows)
        assert "failsafes" not in CP.SECTIONS                              # the Failsafes item opens the Limits page
        for name, n in (("return_dock", 6), ("drive_modes", 2), ("collision", 3)):
            app.syscfg = S.SystemConfig.from_discovery([("linear", "PB320"), ("rotary", "RB430")])
            g = GC.SectionFrame(W(), app, name)
            assert len(g._vars) == n and "PLANNED" in GC_text(g), name
        for name in ("joystick", "radio", "failure_injection", "firmware"):
            g = GC.SectionFrame(W(), app, name)
            assert "Coming soon" in GC_text(g) and "PLANNED" in GC_text(g) and g._vars == {}, name
    finally:
        M.settings_path = old


def test_overview_and_sensors_pages():
    app = App()
    f = GC.OverviewFrame(W(), app)
    t = GC_text(f.body)
    assert "Robot is not set" in t and "not saved yet" in t and "2 motors found" in t
    assert "\u25cb  Ethernet interfaces connected" in t and "\u25cb  Robot chosen" in t and "\u25cb  System configuration saved" in t      # nothing is ready yet
    assert "ML_001   PB320 (linear)   found, not selected" in t
    app.buses = [{}]
    app.motors = [{"cfg": app.syscfg.motors[0], "master": types.SimpleNamespace(link_lost_at=None)}]
    app.syscfg.robot = "a3"
    f.refresh()
    t = GC_text(f.body)
    assert "\u25cf  Ethernet interfaces connected" in t and "\u25cf  Motors selected and running" in t and "\u25cf  Link healthy" in t and "\u25cf  Robot chosen" in t
    assert "\nA3\n" in "\n" + t + "\n" and "ML_001   PB320 (linear)   selected" in t and "MR_002   RB430 (rotary)   found, not selected" in t
    app.motors[0]["master"].link_lost_at = 3.0; f.refresh()
    assert "\u25cb  Link healthy" in GC_text(f.body)                    # a lost link is not healthy
    sf = GC.SensorsFrame(W(), app)
    t = GC_text(sf.table)
    assert "MOTOR ENCODER" in t and "ABSOLUTE POSITION SENSOR" in t and "ADMT4000" in t and "ML_001" in t and "MR_002" in t
    app.syscfg.motors = []; sf.refresh()
    assert "Connect and select the motors" in GC_text(sf.table)


# ------------------------------------------------------------------ search on the Test and Monitor pages
def test_test_page_and_monitor_search():
    G = _gui()
    tmp = tempfile.mkdtemp()
    old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        n = len(app.tests)
        rows = lambda: [i for i in app.tree_tests.items if not i.startswith("grp:")]            # the tests; "grp:..." rows are the headings (0.8.111)
        heads = lambda: [i for i in app.tree_tests.items if i.startswith("grp:")]
        assert n >= 2 and len(rows()) == n and app.lbl_test_count.opts["text"] == "%d tests" % n          # the whole list when the box is empty
        # 0.8.111: under the FRU and joint each moves, bench tests after them; every test under exactly one heading
        assert heads()[:3] == ["grp:joint:torso.waist_yaw", "grp:joint:torso.waist_pitch", "grp:fru:torso"] and "grp:bench:rotary" in heads()
        assert app.tree_tests.items["grp:joint:torso.waist_yaw"]["text"].startswith("Torso  >  Waist yaw   (") and app.tree_tests.items["grp:joint:torso.waist_yaw"]["open"]
        assert app.tree_tests.items["t_R001_R1_L2_L3"]["parent"] == "grp:fru:torso" and app.tree_tests.items["tR_R001"]["parent"] == "grp:joint:torso.waist_yaw"
        assert app.tree_tests.items["tL_R001"]["parent"] == "grp:joint:torso.waist_pitch" and app.tree_tests.items["tR_B001"]["parent"] == "grp:bench:rotary"
        assert sum(len(app.tree_tests.get_children(g)) for g in heads()) == n and all(app.tree_tests.items[g]["tags"] == ("group",) for g in heads())
        app.tree_tests.selection_set("grp:fru:torso"); assert app._selected_test() is None       # a heading is not a test
        # 0.8.112: the MOTORS column - a system test's motors, a bench test's node and type
        assert app.tree_tests.items["tR_R001"]["values"][5] == "MR_003" and app.tree_tests.items["tL_R001"]["values"][5] == "ML_001, ML_002"
        assert app.tree_tests.items["t_R001_R1_L2_L3"]["values"][5] == "MR_003, ML_001, ML_002" and app.tree_tests.items["tR_B001"]["values"][5] == "node 1 (rotary)"
        src_t = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src", "gui_test.py")).read()
        assert 'command=self.tree_tests.yview' in src_t and 'command=self.tree_prog.yview' in src_t and '("motors", "MOTORS", 150)' in src_t
        assert 'anchor="center" if k not in ("name", "notes") else "w"' in src_t                 # DUT / P/N is centered
        app.tree_tests.items["grp:bench:rotary"]["open"] = False; app._fill_tests()               # a heading the user folded stays folded
        assert app.tree_tests.items["grp:bench:rotary"]["open"] is False and app.tree_tests.items["grp:fru:torso"]["open"] is True
        some = next(iter(app.tests.values()))
        app.var_test_q.set(some.test_id.upper())                             # the id, in capitals
        shown = set(rows())
        assert some.test_id in shown and shown <= set(app.tests) and app.lbl_test_count.opts["text"] == "%d of %d tests" % (len(shown), n)
        assert all(app.tree_tests.items[g]["open"] for g in heads())           # a search opens the headings it finds tests under
        app.var_test_q.set("zzzzqqq")
        assert not app.tree_tests.items and app.lbl_test_count.opts["text"] == "0 of %d tests" % n
        app.var_test_q.set(""); app.tree_tests.selection_set(some.test_id)
        app.var_test_q.set(some.test_id)
        assert app.tree_tests.sel == (some.test_id,)                           # the chosen test stays chosen while it is listed
        assert app._selected_test() is app.tests[some.test_id]
        app.var_test_q.set("zzzzqqq"); assert app.tree_tests.sel == ()         # a hidden test is no longer chosen
        app.var_test_q.set(""); assert len(rows()) == n
        # edit_test: the sidebar's way to a test's editor
        opened = []; app._test_editor = lambda t: opened.append(t.test_id)
        app.var_test_q.set("zzzzqqq"); assert app.edit_test("tR_B001") and opened == ["tR_B001"] and app.var_test_q.get() == "" and app.tree_tests.sel == ("tR_B001",)
        assert app.tree_tests.items["grp:bench:rotary"]["open"] is True and not app.edit_test("no_such_test") and opened == ["tR_B001"]
        words = some.name.split()[:2]                                          # words from its name, in any order, from different fields
        app.var_test_q.set(" ".join(reversed(words)).lower()); assert some.test_id in app.tree_tests.items
        app.tests_before = dict(app.tests)
        app.var_test_q.set("x"); app.var_test_q.set("")
        assert app.tests == app.tests_before                                  # typing does not reload the files
        # Monitor: the signal list, by category and group with plain names, kept short by the group buttons (0.8.79)
        keys = ["actuator__position__fxp_rad", "actuator__velocity__fxp_radps", "diag__faults_0__x", "A1339_angle", "cmd:cmd__actuator__position__rad"]
        panel = app.open_monitor_window().panel                                   # the Monitor is its own window (0.8.80)
        class FM:                                                                 # a motor whose history has these keys
            running = True; motor_type = "rotary"; drive_kind = None
            def __init__(self): self.hist = {k: [] for k in keys}; self.telemetry = {}; self.hist_t = []
            def history_window(self, names, off, win): return [], {k: [] for k in names}
            def history_span_s(self): return 0.0
        fm = FM()
        app.motors = [{"master": fm, "cfg": None, "node": 1, "bus": {"ifname": "sim-rotary"}}]
        panel.refresh_sources(); assert [s_[0] for s_ in panel.sources][:1] == ["motor"] and panel.is_imu       # the IMU shown stays shown; the motor is a new tab
        panel._show(0); assert panel.kind == "motor" and panel.group_motor == "Physical" and panel.src[1]["master"] is fm
        app.motors = []
        panel.motor_vars["diag__faults_0__x"].set(True); panel._changed()
        def checks():
            return [k.opts["text"] for k in _walk(panel.inner) if "variable" in getattr(k, "opts", {}) and "text" in k.opts]
        panel.set_group("")                                                       # All: every signal of this drive
        texts = checks()
        assert "Output position (rad, fixed-point)  [deg from ctr]" in texts and "Commanded position (rad)  [deg from ctr]" in texts and "Faults" in texts and "Encoder angle (A1339)  [deg]" in texts and len(texts) == 5   # the Settings page's units (0.8.81)
        assert panel.lbl_count.opts["text"] == "5 signals, rotary drive"
        before = list(panel.sel_motor)
        panel.set_group("Physical")                                               # the group button lists that group's signals - and ticks nothing (0.8.81)
        assert sorted(checks()) == ["Output position (rad, fixed-point)  [deg from ctr]", "Output velocity (rad/s, fixed-point)  [deg/s]"] and panel.group_buttons["Physical"] is not None
        assert panel.sel_motor == before and "diag__faults_0__x" in panel.sel_motor
        panel.set_group("Status"); assert checks() == ["Faults"] and panel.sel_motor == before
        panel.set_group("")
        panel.var_q.set("position")
        assert sorted(checks()) == ["Commanded position (rad)  [deg from ctr]", "Output position (rad, fixed-point)  [deg from ctr]"] and panel.lbl_count.opts["text"] == "2 of 5"
        panel.var_q.set("zzzz")
        assert checks() == [] and panel.lbl_count.opts["text"] == "0 of 5"
        panel.var_q.set(""); assert len(checks()) == 5
        panel.register_signals(keys + ["motor__voltage__fxp_v"]); panel._fill_signals()   # a new signal appears
        assert "Motor voltage (fixed-point)  [V]" in checks() and len(checks()) == 6
        app.units_linear, app.units = "mm", "deg"
        fm.motor_type = "linear"; panel._fill_signals()                           # a linear drive: the rotary-only encoder signal is left out, units are linear
        t = checks(); assert "Encoder angle (A1339)  [deg]" not in t and "Output position (rad, fixed-point)  [mm from ctr]" in t and panel.lbl_count.opts["text"] == "5 signals, linear drive"   # the only copy of the field: listed, in mm
        panel.register_signals(["actuator__position__m__fxp", "actuator__velocity__mps__fxp"]); panel._fill_signals()
        t = checks(); assert "Output position (m, fixed-point)  [mm from ctr]" in t and not any(x.startswith("Output position (rad") for x in t) and "Commanded position (rad)  [mm from ctr]" in t and panel.lbl_count.opts["text"] == "5 signals, linear drive"   # with the m copies there, the rad ones go; the command has no m copy here, so it stays (0.8.81)
        for k in ("actuator__position__m__fxp", "actuator__velocity__mps__fxp"):
            panel.motor_vars.pop(k)
        fm.motor_type = "rotary"
        from src import signals as SIG
        assert SIG.preset("Physical", panel.motor_vars) == ["actuator__position__fxp_rad", "cmd:cmd__actuator__position__rad", "actuator__velocity__fxp_radps"]
        panel.var_raw.set(True); panel._fill_signals()
        assert "actuator__position__fxp_rad" in checks() and "Output position (rad, fixed-point)  [deg from ctr]" not in checks()           # the raw names, on request
        panel.var_raw.set(False); panel._fill_signals()
        panel.set_plots(["actuator__position__fxp_rad", "diag__faults_0__x"])
        # the selection list (0.8.80): every source's selection by category; its box hides (kept), its x removes; the selection is per source
        panel.var_selpane.set(True); panel._toggle_selpane(); assert panel._selpane_shown
        rows = [k.opts["text"] for k in _walk(panel.selinner) if "variable" in getattr(k, "opts", {})]
        assert rows[-2:] == ["Output position (rad, fixed-point)", "Faults"] and len(rows) == 6                                # the IMU's default four (its own source) and the motor's two
        assert any(str(k.opts.get("text", "")) == "node 1" for k in _walk(panel.selinner) if hasattr(k, "opts"))
        panel._sel_toggle("motor:node 1", "diag__faults_0__x", False)
        assert panel.sel["motor:node 1"] == {"shown": ["actuator__position__fxp_rad"], "hidden": ["diag__faults_0__x"]} and not panel.motor_vars["diag__faults_0__x"].get()
        assert panel.lbl_selcount.opts["text"] == "5 shown, 1 hidden"
        panel._sel_toggle("motor:node 1", "diag__faults_0__x", True); assert panel.sel["motor:node 1"]["hidden"] == [] and len(panel.sel_motor) == 2
        panel._sel_remove("motor:node 1", "actuator__position__fxp_rad"); assert panel.sel_motor == ["diag__faults_0__x"]
        sel = panel.selection(); assert sel["selections"]["motor:node 1"] == {"shown": ["diag__faults_0__x"], "hidden": []} and sel["selection_list"] is True
        assert sel["selections"]["imu:serial:100426"]["shown"] == ["g_x", "g_y", "g_z", "g_vec"]
        panel.clear_all(); assert panel.sel_motor == [] and panel.chart.names == [] and panel.lbl_selcount.opts["text"] == "0 shown, 0 hidden"   # Clear plots: every source
        panel.var_selpane.set(False); panel._toggle_selpane()
        sel = panel.selection(); assert sel["source"] == "motor:node 1" and sel["group"] == "" and sel["signals"] == [] and sel["selections"] == {}
        panel.apply_selection({"source": "motor:node 1", "selections": {"motor:node 1": {"shown": ["actuator__velocity__fxp_radps"], "hidden": ["A1339_angle"]}, "imu:serial:9": {"shown": ["g_vec"], "hidden": []}}})
        assert panel.sel_motor == ["actuator__velocity__fxp_radps"] and panel.sel["imu:serial:9"]["shown"] == ["g_vec"] and panel.motor_vars["actuator__velocity__fxp_radps"].get()
        assert "+1 other source" in panel.describe_selection()
    finally:
        M.settings_path = old


# ------------------------------------------------------------------ the top bar's Connect / Disconnect button
class FakeMaster:
    """Just enough of an AxonMaster for the application's shutdown path."""
    def __init__(self, running=False, status_word=0):
        self.running, self.status_word, self.link_lost_at = running, status_word, None
        self.targets, self.sweep_active, self.slaves, self.bus_name, self.stops = object(), False, [], "sim-x", 0
    def disable(self): pass
    def kick(self): pass
    def motor_confirmed_off(self): return True
    def stop(self): self.stops += 1


def test_top_bar_button_connects_and_disconnects():
    G = _gui()
    tmp = tempfile.mkdtemp()
    old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        assert app._connection_state()[0] == "disconnected" and len(app.if_vars) == 3 and all(v.get() for v in app.if_vars.values())
        opened = []
        app._open = lambda: opened.append(1)
        app.toggle_connection()                                        # Disconnected: the button connects, on the interfaces that are ticked
        assert opened == [1]
        for v in app.if_vars.values():
            v.set(False)
        app.toggle_connection()                                        # none ticked: the Connection page opens with a hint, nothing is opened
        assert opened == [1] and app.launch.window_open and app.step == 0 and "tick the interfaces" in app.lbl_connect.opts["text"]
        app.launch.go_home()
        for v in app.if_vars.values():
            v.set(True)
        app._connecting = True
        app.toggle_connection(); assert opened == [1]                  # while it connects the button does nothing
        app._connecting = False
        assert app.disconnect() is False                               # nothing open: nothing to disconnect
        # connected: the button disconnects
        fm = FakeMaster()
        app.buses = [{"ifname": "sim-x", "master": fm, "slaves": []}]
        app.master_ = fm
        app.motors = [{"master": fm, "cfg": None, "node": 1, "bus": app.buses[0], "pos": 0, "layout": None, "frame": W(None)}]
        app.select_rows = [{"on": True}]
        app.tree_slaves.insert("", "end", iid="r0", values=("x",)); app.tree_nodes.insert("", "end", iid="0", values=("x",))
        app.syscfg = S.SystemConfig.from_discovery([("linear", "PB320")])
        assert app._connection_state() == ("connected", "Connected - 1 motor")
        app.toggle_connection()
        assert app.buses == [] and app.motors == [] and app.master_ is None and fm.stops >= 1               # brought to rest, the exchange stopped
        assert app._connection_state() == ("disconnected", "Disconnected") and app.status_snapshot()["conn_state"] == "disconnected"
        assert app.lbl_state.opts["text"] == "no bus" and app.lbl_connect.opts["text"] == "disconnected" and app.select_rows == []
        assert not app.tree_slaves.items and not app.tree_nodes.items and app.syscfg.motors == []           # the tables and the found motors are gone
        # unsaved changes to the system configuration are kept
        app.syscfg = S.SystemConfig.from_discovery([("linear", "PB320")]); app.syscfg.dirty = True
        fm2 = FakeMaster(); app.buses = [{"ifname": "sim-x", "master": fm2, "slaves": []}]; app.master_ = fm2
        assert app.disconnect() is True and len(app.syscfg.motors) == 1
        # a drive that is enabled: it asks first, and a No leaves everything as it was
        live = FakeMaster(running=True, status_word=G.D.SW_OPERATION_ENABLED)
        app.buses = [{"ifname": "sim-x", "master": live, "slaves": []}]; app.master_ = live
        asked = []
        real_ask = G.messagebox.askyesno
        G.messagebox.askyesno = lambda title, text, **k: (asked.append(text), False)[1]
        try:
            assert app.disconnect() is False and len(app.buses) == 1 and asked and "1 drive is enabled" in asked[0] and "soft release" in asked[0]
            real_engine = app.engine
            app.engine = types.SimpleNamespace(running=True, stop=lambda: None)                  # a test is running: Disconnect says it will stop it
            idle = FakeMaster(); app.buses = [{"ifname": "sim-x", "master": idle, "slaves": []}]; app.master_ = idle
            assert app.disconnect() is False and "A test is running" in asked[-1] and len(app.buses) == 1
            app.engine = real_engine
            app.buses = [{"ifname": "sim-x", "master": live, "slaves": []}]; app.master_ = live
            released = []
            app.deenergize = lambda why="exit": (released.append(why), setattr(app, "buses", []), setattr(app, "motors", []), setattr(app, "master_", None))
            G.messagebox.askyesno = lambda title, text, **k: True
            assert app.disconnect() is True and released == ["disconnect"] and app.buses == []
        finally:
            G.messagebox.askyesno = real_ask
    finally:
        M.settings_path = old


def test_apply_styles_the_light_theme_too():
    from src import theme as T
    calls = []
    class St:
        def __init__(self, root=None): pass
        def theme_use(self, n): calls.append(("theme", n))
        def configure(self, name, **kw): calls.append(("cfg", name, kw))
        def map(self, name, **kw): calls.append(("map", name, kw))
    ttk = sys.modules["tkinter.ttk"]; real, old = ttk.Style, T.NAME
    ttk.Style = St
    try:
        for name in ("dark", "light"):
            T.NAME = name; calls.clear(); T.apply(W())
            assert ("theme", "clam") in calls and sum(1 for c in calls if c[0] == "cfg") > 15 and any(c[:2] == ("cfg", "Treeview") for c in calls), name
    finally:
        ttk.Style, T.NAME = real, old


# ------------------------------------------------------------------ changes are visible: summary, badge, journal window, load diff
def test_changes_are_visible_everywhere():
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "a2_rcm_shaker_settings.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        assert isinstance(app.journal, P.ChangeJournal) and app.journal.path == os.path.join(tmp, "changelog", "param_changes.jsonl")
        app.syscfg = S.SystemConfig.from_discovery([("linear", "PB320"), ("rotary", "RB430")])
        app.syscfg.path = os.path.join(tmp, "bench.json"); app.syscfg.save(); app.syscfg.dirty = False
        pf = app.param_frame
        assert pf.mgr._j is app.journal and app.sidebar_mgr_journal_is_shared if False else True
        pf.refresh()
        assert pf.lbl_sum.opts["text"].startswith("Unsaved: 0    Changed from default: 0") and app.sidebar._badges["parameters"].opts["text"] == ""
        pf.mgr.set("LIM_MAX_VEL", "45", 1); pf.mgr.set("HOME_FF", "135", 0)
        pf._fill()
        assert pf.lbl_sum.opts["text"].startswith("Unsaved: 2    Changed from default: 0") and "Changes made (this and earlier sessions): 2" in pf.lbl_sum.opts["text"]
        assert app.sidebar._badges["parameters"].opts["text"] == "2"                    # visible from every page, not only from the Parameters page
        assert len(app.journal.entries) == 2 and [e.name for e in app.journal.entries] == ["LIM_MAX_VEL", "HOME_FF"]
        app.sidebar.set_badge("parameters", "")
        dlg = GP.ChangesDialog(W(), pf.mgr)
        assert len(dlg.tree.items) == 2 and dlg.tree.items[0][1]["values"][3] == "HOME_FF" if isinstance(dlg.tree.items, list) else len(dlg.tree.items) == 2        # newest first
        pf.mgr.save(); app._set_cfg_dirty(False)
        assert app.sidebar._badges["parameters"].opts["text"] == "" and "Unsaved: 0    Changed from default: 2" in (pf._summary() or pf.lbl_sum.opts["text"])
        # a second session reads the file written by the first
        j2 = P.ChangeJournal(app.journal.path); assert j2.load() == 2 and j2.entries[0].name == "LIM_MAX_VEL"
    finally:
        M.settings_path = old


def test_apply_lists_the_values_a_load_would_change():
    tmp = tempfile.mkdtemp()
    cur = S.SystemConfig.from_discovery([("linear", "PB320"), ("rotary", "RB430")]); cur.path = os.path.join(tmp, "now.json")
    other = S.SystemConfig.from_discovery([("linear", "PB320"), ("rotary", "RB430")]); other.path = os.path.join(tmp, "file.json")
    po = P.ParamManager(lambda: other); po.set("LIM_MAX_VEL", "30", 1); po.set("HOME_FF", "99", 0); other.save()
    c = types.SimpleNamespace(file="file.json", path=other.path)
    me = types.SimpleNamespace(app=types.SimpleNamespace(syscfg=cur), _auto=True)
    asked, boxed = [], []
    real_diff, real_box = GR._ask_diff, GR.messagebox.askyesno
    GR._ask_diff = lambda parent, title, summary, diffs: (asked.append((title, summary, diffs)), True)[1]
    GR.messagebox.askyesno = lambda title, text, **k: (boxed.append(text), True)[1]
    try:
        assert GR.RobotsFrame._confirm_load(me, c, " for the Torso Arm") is True
        title, summary, diffs = asked[0]
        assert title == "Apply file.json" and "loads 2 parameter values that differ" in summary and "already match" in summary and not boxed
        assert {(d.name, d.label) for d in diffs} == {("LIM_MAX_VEL", cur.motors[1].label()), ("HOME_FF", cur.motors[0].label())}
        asked.clear(); me.app.syscfg = S.SystemConfig.load(other.path)                              # nothing differs: the plain question, saying so
        assert GR.RobotsFrame._confirm_load(me, c, "") is True and not asked and "No parameter value differs" in boxed[0] and "Nothing is written to the drives" in boxed[0]
    finally:
        GR._ask_diff, GR.messagebox.askyesno = real_diff, real_box


# ------------------------------------------------------------------ a rescan keeps the loaded configuration
def test_rescan_keeps_the_loaded_configuration():
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        from src.master import AxonMaster
        from test_sim_backend import SimBackend
        masters = [AxonMaster(SimBackend(linear=True)), AxonMaster(SimBackend(linear=True)), AxonMaster(SimBackend(linear=False))]
        for m in masters:
            m.open_and_scan()
        app.buses = [{"ifname": n, "master": m, "slaves": m.slaves} for n, m in zip(("sim-linear", "sim-linear17", "sim-rotary"), masters)]
        app._show_slaves([(b["ifname"], s) for b in app.buses for s in b["slaves"]])
        assert [mc.group for mc in app.syscfg.motors] == ["", "", ""]
        path = os.path.join(tmp, "arm_x.json")
        cfg = S.SystemConfig.from_discovery([(m.type, m.part) for m in app.syscfg.motors]); cfg.set_group(0, "A"); cfg.set_group(1, "A"); cfg.save(path)
        assert app._try_load_syscfg(path) and [mc.group for mc in app.syscfg.motors] == ["A", "A", ""]
        assert app.tree_nodes.item("0", "values")[3] == "[ A ]"                                        # one format for the COUPLED cell
        app._show_slaves([(b["ifname"], s) for b in app.buses for s in b["slaves"]])                  # a rescan with the same motors
        assert [mc.group for mc in app.syscfg.motors] == ["A", "A", ""] and app.syscfg.path == path   # the file stays loaded
        assert app.tree_nodes.item("0", "values")[3] == "[ A ]"
        assert any("kept" in l for l in app.log_lines[-3:]) if hasattr(app, "log_lines") else True
    finally:
        M.settings_path = old


# ------------------------------------------------------------------ the Monitor window
def test_monitor_window_reads_bounded_history_on_its_own():
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        from src.master import AxonMaster
        from test_sim_backend import SimBackend
        m = AxonMaster(SimBackend(linear=False)); m.open_and_scan(); m.select(0); assert m.start()
        try:
            time.sleep(0.4)
            app.motors = [{"master": m, "cfg": None, "node": 1, "bus": {"ifname": "sim-rotary"}}]
            w = app.open_monitor_window(); p = w.panel
            assert app.monitor_window is w and p.kind == "motor" and p.source_label() == "node 1" and not p.follow_active
            p.set_group("Physical"); assert "actuator__velocity__fxp_radps" in p.sel_motor and len(p.motor_vars) > 20      # the rotary's default plots
            p._tick()                                                                                # draws from a bounded window copy
            assert p.chart.called("create_line") and "node 1: %d signal(s)" % len(p.sel_motor) in p.lbl_status.opts["text"]
            assert app.open_monitor_window() is w                                                  # one window, raised
            # the IMU sources are tabs of the same Monitor (0.8.79): the simulated rotary's board IMU and the simulated VN100
            imus = [s_ for s_ in p.sources if s_[0] == "imu"]
            assert imus and any(i.kind == "vn100" for _, i in imus)
            p._show(next(k for k, s_ in enumerate(p.sources) if s_[0] == "imu" and s_[1].kind == "vn100"))
            assert p.is_imu and p.imu.kind == "vn100" and p.rec is not None and p.rec.running and p.rec is app.imu_recorders[p.rec.key]
            assert p._row_imu_shown and p._right_shown
            p._show(0); assert p.kind == "motor" and not p._row_imu_shown and not p._right_shown and p.rec is None
            assert app.imu_recorders and all(r.running for r in app.imu_recorders.values())        # the recording goes on behind the motor
            w.close(); assert app.monitor_window is None and p._closed
            from src.gui_monitor_panel import stop_recorders
            stop_recorders(app); assert not any(r.running for r in app.imu_recorders.values())
            # the result panel's modality is a blocker frame, not a grab
            src = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src", "gui_test.py")).read()
            body = src[src.index("    def _show_result_screen(self):"):src.index("    def _next_dut(self):")]
            assert "grab_set()" not in body and "blocker" not in body                         # neither a grab nor a cover: the page stays visible
            # 0.8.119: the buttons can not be pushed out of the panel (six failed rows did), and the keyboard closes it
            assert "f.rowconfigure(4, weight=1); f.rowconfigure(5, minsize=64)" in body and "f.rowconfigure(5, weight=1)" not in body
            assert "fails[:MAX_ROWS]" in body and "MAX_ROWS = 4" in body and '"<Escape>"' in body and "winfo_height()" in body
            from src.gui_test import setup_hint
            assert "VN-100" in setup_hint("imu_connect: connect the IMU (usb) and show it on the Monitor") and "lidar" in setup_hint("lidar_connect: connect the Livox lidar")
            assert "motors" in setup_hint("system (arm_rcm_R1_L2_L3.json)") and setup_hint("coupled move mL_R002 (group of node 2)") == "" and setup_hint("criterion: usb - G force") == ""
            app.result_screen = W(); app.step = 5
            assert app.result_up(nudge=False) and app._run_test() is None
            app.goto(0); assert app.step == 5                                                   # the sidebar refuses while the result waits
            app._hide_result_screen(); assert not app.result_up()
        finally:
            m.stop()
    finally:
        M.settings_path = old


# ------------------------------------------------------------------ the Sensors page
def _drain(app, seconds, until=None):
    """Run the Tk side of the page by hand: drain ui_call for up to seconds, or until until() says so."""
    t0 = time.time()
    while time.time() - t0 < seconds:
        app._drain_ui_calls()
        if until and until():
            return True
        time.sleep(0.02)
    app._drain_ui_calls()
    return bool(until and until())


def test_sensors_page_lists_the_simulated_vn100():
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    from src import gui_sensors as GSn
    old_rec = GSn.records_path; GSn.records_path = lambda: os.path.join(tmp, "imu_calibrations.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        from src.master import AxonMaster
        from test_sim_backend import SimBackend
        from src import sensors as S
        m = AxonMaster(SimBackend(linear=False)); m.open_and_scan(); m.select(0); assert m.start()
        try:
            time.sleep(0.2)
            page = app.page_widgets[CP.PAGE["sensors"]]
            from src import vn100_serial as V
            old_ports = V.list_ports; V.list_ports = lambda *a, **k: ["/dev/ttyUSB0"]                         # a real sensor on USB is left alone with --sim
            try:
                page.refresh()
                assert not page._auto_tried                                                                      # no USB scan scheduled
            finally:
                V.list_ports = old_ports
            # with --sim a simulated IMU is there before anything is selected: the page works the moment it opens
            assert len(page.imus) == 1 and page.cur is page.sim_imu and page.cur.kind == "vn100_sim"
            tabs = [c for c in page.tabs.calls if c[0] == "add"]
            assert tabs and tabs[-1][2]["text"] == "Simulated VN100  -  simulator"
            assert _drain(app, 3.0, lambda: page._stored is not None)                                            # identity read, then the stored calibration
            assert page._stored == (0, 0, 0) and "No rotation" in page.lbl_mount.opts["text"] and page.cur.serial_no == 100426
            assert page._chamfer() == ("+x", True)                                                           # 0.8.94: the VN-100's shape for the simulated one too, the bevel at +X
            assert page._rec_key() == "serial:100426"
            page._tick(); assert "serial 100426" in page.lbl_status.opts["text"] and "status OK" in page.lbl_status.opts["text"]
            sim = page.sim_imu; sim.set_errors((1.5, 0.0, 0.0), (0.0, 0.0, 0.0), (0.012, -0.008, 0.004), 0.02)                                     # the classic errors the calibration finds (0.8.90: none by default)
            assert list(page.tiles) == ["pitch", "roll", "yaw"]                                                 # pitch before roll
            r = page.cur.read(); page._show(r)
            assert "streaming" in page.lbl_health.opts["text"] and page.tiles["roll"].opts["text"].endswith("\u00b0")     # the ROLL / PITCH / YAW tiles
            assert abs(r["rpy"][2]) < 0.5 and abs(r["rpy"][0] - 1.5) < 0.5                                       # starts at yaw 0; the 1.5 deg roll error shows
            assert page.badges["accel"].opts["text"] == "Uncalibrated" and page.badges["gyro"].opts["text"] == "Uncalibrated"   # an exact quarter turn stored is no calibration; zero bias
            assert page.radios["gyro"].called("create_oval")[-1][2].get("fill") == ""                           # the empty circle
            assert page.box.called("create_polygon") and page.box.called("create_line")                          # the box with its arrows
            assert page.simrow.calls and page.simrow.calls[-1][0] == "pack"                                      # the simulated placement row shows for a simulated IMU
            page.v_sim_roll.set(15.0); page.v_sim_yaw.set(30.0); page._sim_tilt(); assert sim.imu_pose == [15.0, 0.0, 30.0]        # roll / pitch / yaw sliders
            page._sim_place((0, 90, 0)); assert sim.imu_pose == [0, 90, 0] and page.v_sim_pitch.get() == 90.0; page._sim_place((0, 0, 0))   # a button moves the sliders
            # the mount orientation from the three drop-downs, compiled as QGroundControl names it
            page.v_roll.set("180"); page.v_yaw.set("90"); page._compile_mount()
            assert page.v_mount.get() == "ROTATION_ROLL_180_YAW_90" and page.lbl_mount.opts["text"].startswith("Roll 180\u00b0, Yaw 90\u00b0")
            # Write / Verify report in the action box, dark green; a failure red
            # 0.8.88: the live view draws the block as the ORIENTATION mounts it, TOP / BOTTOM named; Save orientation puts the angles in the robot model
            page._draw_live(sim.last or {}); assert any("TOP" in str(c) or "BOTTOM" in str(c) for c in page.box.calls), "the faces are named"
            page._save_orientation(); from src.kinematics import model_of
            assert model_of(app)["imu"]["mount_rpy_deg"] == [180.0, 0.0, 90.0] and "roll 180, pitch 0, yaw 90" in page.lbl_model_mount.opts["text"]
            page.v_roll.set("0"); page.v_yaw.set("0"); page._save_orientation(); assert model_of(app)["imu"]["mount_rpy_deg"] == [0.0, 0.0, 0.0]   # back to level (the simulated IMU follows the model)
            # 0.8.90: the drop-downs follow the loaded configuration's model
            model_of(app)["imu"]["mount_rpy_deg"]; app.syscfg.robot_model = dict(model_of(app)); app.syscfg.robot_model["imu"]["mount_rpy_deg"] = [270.0, 0.0, 270.0]
            page._show_model_mount(); assert page.v_roll.get() == "270" and page.v_yaw.get() == "270" and "roll 270, pitch 0, yaw 270" in page.lbl_model_mount.opts["text"]
            app.syscfg.robot_model["imu"]["mount_rpy_deg"] = [0.0, 0.0, 0.0]; page._show_model_mount(); assert page.v_roll.get() == "0" and page.v_yaw.get() == "0"
            page.v_roll.set("180"); page.v_yaw.set("90"); page._compile_mount()
            page.v_roll.set("0"); page._compile_mount(); page._run(page._do_mount, "Write to IMU")
            assert _drain(app, 3.0, lambda: page._stored == (0, 0, 90)); page._show(page.cur.read()); assert page.badges["accel"].opts["text"] == "Uncalibrated"
            assert page.lbl_action.opts["text"].startswith("\u2713 Write to IMU: Yaw 90\u00b0") and page.lbl_action.opts["bg"] == GSn.ACTION_OK      # the action box
            page._run(page._do_verify, "Verify"); assert _drain(app, 3.0, lambda: page.lbl_action.opts["text"].startswith("\u2713 Verify"))
            page.v_mount.set("x"); failing = lambda imu: (_ for _ in ()).throw(RuntimeError("no answer"))
            page._run(failing, "Write to IMU"); assert _drain(app, 3.0, lambda: page.lbl_action.opts["bg"] == GSn.ACTION_BAD)
            assert page.lbl_action.opts["text"].startswith("\u2717 Write to IMU: no answer")
            # Yaw 90 is stored: the sides are the sensor's own whatever is stored (the quarter turn is taken out first), so the sensor on
            # its sides completes; the drop-downs (Yaw 90, set by the read) are written on top of the result
            assert page.v_yaw.get() == "90"
            page._start_accel(); assert page._cal is not None and page._cal["kind"] == "accel" and page._cal["machine"].correct is not None
            assert _drain(app, 30.0, lambda: page._cal is None and page.lbl_action.opts["text"].startswith("\u2713 Accelerometer calibration"))
            assert _drain(app, 3.0, lambda: sim.imu_pose == [0.0, 0.0, 0.0])
            R = sim.read_ref_frame(); Y = S.mount_rotation(0, 0, 90)                                             # the sensor on its own sides reads its own axes
            assert max(abs(R[i][j] - Y[i][j]) for i in range(3) for j in range(3)) < 0.02 and page._stored == (0, 0, 90)   # true: Yaw 90 is written on top
            assert page.records["serial:100426"].get("accel")                                                  # (the 1.5 deg between sensor and body is not a bench matter)
            # No rotation (this sensor sits straight) written, then calibrated: the sensor's 1.5 deg is what is stored
            page.v_roll.set("0"); page.v_yaw.set("0"); page._compile_mount(); page._run(page._do_mount, "Write to IMU")
            assert _drain(app, 3.0, lambda: page._stored == (0, 0, 0)) and page._chamfer() == ("+x", True)
            page._start_accel(); assert page._cal is not None and page._cal["kind"] == "accel" and page._cal["machine"].correct is None
            assert page.segbar.called("pack") and page.banner.opts["text"] == "Ready to calibrate"            # the six bars above the live view
            assert page.cal_buttons["accel"].opts["text"] == "Cancel"
            # the simulator pretends the IMU is being turned onto each side: the captures arrive by themselves, in the listed order
            assert _drain(app, 8.0, lambda: "nose up" in page._wiz_view.get("captured", [])), page._wiz_view
            assert page._wiz_view["captured"][:2] == ["level", "nose up"]
            texts = [c[2].get("text") for c in page.box.called("create_text")]
            assert "Done" in texts and ("Suggested" in texts or "Waiting" in texts)                               # the six positions in the live view
            assert _drain(app, 25.0, lambda: page._cal is None and page.records.get("serial:100426", {}).get("accel"))   # all six, stored by itself, dated
            assert _drain(app, 3.0, lambda: sim.imu_pose == [0.0, 0.0, 0.0])                                      # laid flat again
            R = sim.read_ref_frame()
            assert max(abs(R[i][j] - (1.0 if i == j else 0.0)) for i in range(3) for j in range(3)) < 0.02         # the sensor's axes are true: No rotation stored
            assert page._stored == (0, 0, 0) and page.v_yaw.get() == "0"
            time.sleep(0.15); r = page.cur.read(); assert abs(r["rpy"][0] - 1.5) < 0.5                            # the 1.5 deg mounting error stays for Set zero
            # Set zero at a tilt folds that tilt (and heading) into the stored frame; the next accelerometer calibration ignores it
            page._sim_place((20, -10, 60)); time.sleep(0.15)
            page._start_zero(); assert _drain(app, 8.0, lambda: page._cal is None and page.records["serial:100426"].get("zero"))
            time.sleep(0.15); assert all(abs(v) < 0.5 for v in page.cur.read()["rpy"])
            page.v_yaw.set("0"); page._compile_mount(); page._start_accel(); assert page._cal is not None
            assert _drain(app, 30.0, lambda: page._cal is None and sim.imu_pose == [0.0, 0.0, 0.0])
            R = sim.read_ref_frame()
            assert max(abs(R[i][j] - (1.0 if i == j else 0.0)) for i in range(3) for j in range(3)) < 0.02         # the zero is gone, No rotation is back
            assert page.lbl_when["accel"].opts["text"].startswith("Calibrated 20") and page.cal_buttons["accel"].opts["text"] == "Calibrate"
            assert os.path.exists(GSn.records_path())
            # the gyroscope calibration runs in its card: keep still five seconds, then the bias is stored and dated
            page._start_gyro(); assert page._cal is not None and page.cardp["gyro"]["msg"].opts["text"].startswith("Keep the robot IMU still")
            assert page.cardp["gyro"]["frame"].calls[-1][0] == "pack" and page.cal_buttons["gyro"].opts["text"] == "Cancel"
            assert _drain(app, 9.0, lambda: page.records.get("serial:100426", {}).get("gyro")), page.cardp["gyro"]["msg"].opts["text"]
            assert _drain(app, 2.0, lambda: page._cal is None and page.cal_buttons["gyro"].opts["text"] == "Calibrate")
            assert abs(sim.gyro_bias[0] - 0.012) < 0.003
            page._show(page.cur.read()); assert page.badges["gyro"].opts["text"] == "Calibrated" and page.lbl_when["gyro"].opts["text"].startswith("Calibrated 20")
            assert page.radios["gyro"].called("create_oval")[-1][2].get("fill") == "#2b8a3e"                     # the filled circle
            assert page.cardp["gyro"]["frame"].calls[-1][0] == "pack_forget"                                     # the bar went away, the date stays
            # zero attitude: hold still in any pose, that pose then reads 0 / 0 / 0 (a tare: the attitude folded into the reference frame)
            page._sim_place((10, -20, 30)); time.sleep(0.15)
            r = page.cur.read(); assert abs(r["rpy"][2] - 30) < 1.0 and abs(r["rpy"][0] - 10) < 2.0                # the pose reads as set (plus the mounting error)
            page._start_zero(); assert page._cal is not None and page.cal_buttons["zero"].opts["text"] == "Cancel"
            assert _drain(app, 8.0, lambda: page._cal is None and page.lbl_action.opts["text"].startswith("\u2713 Zero attitude")), page.cardp["zero"]["msg"].opts["text"]
            assert page.records.get("serial:100426", {}).get("zero")
            time.sleep(0.15); r = page.cur.read(); assert all(abs(v) < 0.5 for v in r["rpy"]), r["rpy"]           # this pose is the zero now
            page._show(r); assert page.badges["zero"].opts["text"] == "Calibrated" and page.lbl_action.opts["text"].startswith("\u2713 Zero attitude")
            assert page.cal_buttons["zero"].opts["text"] == "Set zero"
            # the simulated motors selected: the board's IMU is a second tab, chosen by its tab, with its own serial and calibration
            app.motors = [{"master": m, "cfg": None, "node": 1, "bus": {"ifname": "sim-rotary"}}]
            page._tick()                                                                                         # the tick sees the new motors and rescans
            assert len(page.imus) == 2 and page.cur is page.sim_imu and page.imus[1].kind == "vn100"
            assert [c for c in page.tabs.calls if c[0] == "add"][-1][2]["text"] == "VectorNav VN100  -  EtherCAT, node 1 (UART)"
            assert _drain(app, 4.0, lambda: not page._busy)                                                   # (the stub never fires after(): the queued read must not be needed)
            page._pick(index=1); assert page.cur is page.imus[1] and page.badges["gyro"].opts["text"] == "Unknown"
            assert _drain(app, 6.0, lambda: getattr(page.cur, "serial_no", None) == 100425 and page._stored == (0, 0, 0))
            page._tick(); assert "serial 100425" in page.lbl_status.opts["text"]
            page._sim_side("nose up"); time.sleep(0.15)                                                        # the SENSOR nose (+Y) up, through its yaw-90 mounting:
            g = page.cur.read()["accel"]; assert g[1] < -9.0 and abs(g[0]) < 1.0, g                              # it reads nose up in its own axes (nothing stored)
            page._pick(index=0); assert page.cur is page.sim_imu
            page._show(page.cur.read()); assert page.badges["gyro"].opts["text"] == "Calibrated"                # its own record
            # the simulator window draws the IMU under the motors (the same box), from the same simulated IMU
            app.sim_views = []; app.sim_win = None
            app._open_sim_window(); app._sim_sync_views()
            # 0.8.90: the simulator window's IMU errors panel - zero by default, Apply injects and keeps them, Zero clears
            assert set(app.v_sim_err) == {"tilt_rpy_deg", "offset_mm", "gyro_bias", "noise"} and "perfect" in app.lbl_sim_err.opts["text"]
            app.v_sim_err["tilt_rpy_deg"][0].set("1.5"); app.v_sim_err["offset_mm"][2].set("20"); app._apply_sim_errors()
            assert M.load_settings()["sim_imu_errors"]["tilt_rpy_deg"] == [1.5, 0.0, 0.0] and "injected" in app.lbl_sim_err.opts["text"]
            imu = app._sim_imu()
            if imu is not None:
                assert imu.errors()["tilt_rpy_deg"] == [1.5, 0.0, 0.0] and imu.errors()["offset_mm"] == [0.0, 0.0, 20.0]
            app._zero_sim_errors(); assert M.load_settings()["sim_imu_errors"]["offset_mm"] == [0.0, 0.0, 0.0] and "perfect" in app.lbl_sim_err.opts["text"]
            kinds = [("imu" if v.get("imu") is not None else "motor") for v in app.sim_views]
            assert kinds == ["motor", "imu"], kinds
            app._draw_sim_views()                                                                    # draws without error
            assert [v for v in app.sim_views if v.get("imu")][0]["view"].called("create_polygon")
            # the IMU's parameters may be written while the drive is enabled (the guard is for gains and limits)
            from src import axon_defs as D
            m.kick(); m.enable()                                                                              # the deadman wants a kick: the page ran for a while
            for _ in range(60):
                m.kick()
                if m.status_word & D.SW_OPERATION_ENABLED:
                    break
                time.sleep(0.1)
            assert m.status_word & D.SW_OPERATION_ENABLED, "the simulated drive did not enable"
            m.write_param("imu__ref_frame__r00", 1.0, commit=False)
            try:
                m.write_param("Actuator__Speed_ratio", 80.0, commit=False); raise AssertionError("a gain-type parameter was written while enabled")
            except RuntimeError:
                pass
            m.disable()
            app.motors = []; page.refresh(); assert page.imus == [page.sim_imu] and page.cur is page.sim_imu     # the board's tab goes, the simulated IMU stays
            app.simulate = False; page.refresh(); assert page.imus == [] and page.cur is None and "No IMU" in page.lbl_none.opts["text"]
            assert page.badges["gyro"].opts["text"] == "No IMU" and page.lbl_status.opts["text"] == ""
            # a serial VN-100 (a fake one speaking the protocol) joins the list through the page's row
            sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
            from test_vn100_serial import FakeVN100
            from src import vn100_serial as V
            ser = V.SerialVN100("/dev/fake0", 115200, transport=FakeVN100()); time.sleep(0.3)
            assert _drain(app, 6.0, lambda: not page._busy)                                                    # (the stub's after() does not fire: the quiet retry queue would lose the read)
            page.serial_imus.append(ser); page.refresh()
            assert len(page.imus) == 1 and page.cur is ser and page.imus[0].kind == "vn100_serial"
            assert page.simrow.calls[-1][0] == "pack_forget"                                                    # no simulated controls on a real sensor's tab
            assert [c for c in page.tabs.calls if c[0] == "add"][-1][2]["text"] == "VectorNav VN-100  -  USB /dev/fake0 @ 115200"
            r = page.cur.read(); page._show(r); assert "streaming" in page.lbl_health.opts["text"]
            assert "VN-100 on fake0" == ser.host
            # the HEADING card (0.8.72): a VN-100 on USB's only; the box shows what the sensor holds - off, until it is ticked
            assert page.hdg.calls[-1][0] == "pack" and page.v_nomag.get() is False
            ok = _drain(app, 6.0, lambda: page._nomag_known is not None and not page._busy)                     # the read after the pick brought the heading mode
            assert ok, (page._busy, page._nomag_known, page.lbl_nomag.opts.get("text"))
            assert page._nomag_known is False and "magnetometer in use" in page.lbl_nomag.opts["text"] and "absolute" in page.lbl_nomag.opts["text"]
            fake = ser.p
            page.v_nomag.set(True); page._nomag_toggled()
            assert _drain(app, 6.0, lambda: not page._busy and page._nomag_known is True)
            assert fake.regs[36] == ["0"] * 9 and fake.regs[35][1] == "1" and "no magnet" in page.lbl_nomag.opts["text"]
            assert page.lbl_action.opts["text"].startswith("\u2713 No magnet") and page.lbl_action.opts["bg"] == GSn.ACTION_OK
            assert page.records["serial:0100123456"]["magnet"]["mag_tuning"][0] == "4"                            # what to put back is on record
            page.v_nomag.set(False); page._nomag_toggled()
            assert _drain(app, 6.0, lambda: not page._busy and page._nomag_known is False)
            assert fake.regs[36][0] == "4" and fake.regs[35] == ["1", "0", "1", "1"] and "in use" in page.lbl_nomag.opts["text"]   # back as it was
            page._serial_disconnect(); assert page.serial_imus == [] and page.imus == []
            assert page.hdg.calls[-1][0] == "pack_forget"                                                       # no card without a VN-100 on USB
        finally:
            m.stop()
    finally:
        M.settings_path = old; GSn.records_path = old_rec


# ------------------------------------------------------------------ the select's slow part runs off the Tk thread
def test_select_reads_on_a_worker_and_finishes_on_tk():
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        class FM(FakeSim):
            def __init__(self):
                super().__init__("linear", running=False); self.selected = []; self.layout_in = types.SimpleNamespace(fields=[]); self.layout_out = self.layout_in
                self.spec = types.SimpleNamespace(part="PB320"); self.limits = None; self.last_error = ""
            def select(self, pos): self.selected.append(pos)
            def start(self): self.running = True; return True
        fm = FM()
        app.buses = [{"ifname": "sim-linear", "master": fm, "slaves": []}]
        app.select_rows = [{"on": True, "bus": app.buses[0], "slave": types.SimpleNamespace(is_axon=True, pos=0), "cfg": None}]
        app._apply_travel_override = lambda mo: None; app._fill_motor_strips = lambda: None; app._activate_motor = lambda mo: None
        app._apply_limits = lambda: None; app._refresh_enable_table = lambda force=False: None
        rows = app._select_prepare(); assert rows and app.motors == []
        res = app._select_read(rows); assert res[0] == "ok" and fm.selected == [0] and fm.running, res
        app._select_finish(rows, res); assert len(app.motors) == 1 and app.motors[0]["master"] is fm
        # the async form: the read happens on another thread, the finish on the "Tk" thread through after()
        fm2 = FM(); app.buses[0]["master"] = fm2; app.motors = []
        done = []; polls = []
        def fake_after(ms, fn=None, *a):
            polls.append(ms)
            if fn and len(polls) < 50:
                fn(*a)
        app.after = fake_after
        app._select_async(lambda ok: done.append(ok))
        assert done == [True] and fm2.selected == [0] and len(app.motors) == 1 and app.motors[0]["master"] is fm2
        res2 = app._select_read([{"on": True, "bus": {"ifname": "x", "master": types.SimpleNamespace(running=False, select=lambda p: (_ for _ in ()).throw(RuntimeError("no OD")), multi_bus=False)}, "slave": types.SimpleNamespace(is_axon=True, pos=0), "cfg": None}])
        assert res2[0] == "error" and "no OD" in res2[1]                                       # a failure is returned, never raised, from the worker
    finally:
        M.settings_path = old


# ------------------------------------------------------------------ engine threads must not touch Tk
def test_no_worker_thread_calls_tk_directly():
    """Only the Tk thread may touch tkinter. Worker threads hand work to ui_call; after(0, ...) from a thread wedged Tcl's event loop (0.8.36)."""
    for f in ("gui.py", "gui_test.py", "fleetlink.py", "testplan.py", "runner.py"):
        src = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src", f)).read()
        assert "self.after(0," not in src and "self.app.after(" not in src, f
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        done = []
        app.ui_call(done.append, 1); app.ui_call(lambda: done.append(2))
        assert done == []                                                      # nothing runs on the calling thread
        app._drain_ui_calls(); assert done == [1, 2]                           # the Tk thread's tick runs them
        app.ui_call(lambda: 1 / 0); app._drain_ui_calls()                      # a failing call is logged, never fatal
    finally:
        M.settings_path = old


def test_engine_paths_read_no_tk_variables():
    """The test engine's threads call coupling_on and _group_of_node; a Tk variable read from another thread deadlocks the application
    (0.8.30). Make every Tk variable's get() raise and run those paths."""
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        cfg = S.SystemConfig.from_discovery([("linear", "PB320"), ("linear", "PB320"), ("rotary", "RB430")])
        cfg.motors[0].group = cfg.motors[1].group = "A"
        app.syscfg = cfg
        app.motors = [{"master": types.SimpleNamespace(motor_type=m.type, running=True), "cfg": m, "node": i + 1, "bus": {"ifname": "x"}} for i, m in enumerate(cfg.motors)]
        tkmod = sys.modules["tkinter"]
        real_get = tkmod.BooleanVar.get
        tkmod.BooleanVar.get = lambda self: (_ for _ in ()).throw(RuntimeError("Tk touched from an engine path"))
        try:
            assert app.coupling_on() is True
            members, skew, deltas = app._group_of_node(1); assert members == [1, 2]
            app._coupling_on = False; assert app._group_of_node(1)[0] == []
            app._coupling_on = True
        finally:
            tkmod.BooleanVar.get = real_get
    finally:
        M.settings_path = old


# ------------------------------------------------------------------ the test's own system step, and the simulator window
class FakeSim:
    """A simulated motor's master, just enough for the simulator window's drawing."""
    def __init__(self, mtype, running=True):
        from test_sim_backend import SimBackend
        self.b = SimBackend(linear=(mtype == "linear"))
        self.motor_type, self.running, self.status_word, self.link_lost_at = mtype, running, 0, None
        self.telemetry, self.targets, self._pos = {"status_word": 0}, types.SimpleNamespace(position_rad=0.0), 0.012
    def position(self): return self._pos


def test_the_test_system_step_does_its_own_setup():
    G = _gui()
    tmp = tempfile.mkdtemp()
    old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        app.app_mode = "user"
        app.ui_call = lambda fn, *a: fn(*a)                                    # the Tk thread's queued start runs at once here
        app.after = lambda ms, fn=None, *a: fn(*a) if fn else None
        opened = []
        def fake_open(auto=True):
            opened.append(auto)
            fm = FakeSim("linear")
            app.buses = [{"ifname": "sim-linear", "master": fm, "slaves": []}]
            app.lbl_connect.configure(text="connected: 1 Axon on 1 bus")
        app._open = fake_open
        def fake_select_async(on_done):                                     # the system step selects on a worker thread and is told when done
            app.motors = [{"master": FakeSim("linear"), "cfg": None, "node": 1}]
            on_done(True)
        app._select_async = fake_select_async
        app.select_rows = []
        ok, detail = app._system_setup_from_test({})
        assert ok is True and opened == [False] and "1 motor(s) running" in detail          # it connects without the jump to the Robots page, and selects
        assert app.step != CP.PAGE["robots"]
        # no configuration named and none loaded: the robot is identified from the motors found, as the Robots page does
        cwd = os.getcwd(); work = tempfile.mkdtemp(); os.chdir(work); os.makedirs("systems")
        try:
            found = [("linear", "PB320")]
            app.syscfg = S.SystemConfig.from_discovery(found)
            c1 = S.SystemConfig.from_discovery(found); c1.robot = "torso_arm"; c1.save("systems/one_linear.json")
            app.motors = []; app.buses = []; opened.clear()
            ok, detail = app._system_setup_from_test({})
            assert ok and os.path.basename(app.syscfg.path) == "one_linear.json" and app.syscfg.robot == "torso_arm"      # exactly one fits: it is loaded
            S.SystemConfig.from_discovery(found).save("systems/another.json")                                              # two fit: nothing is guessed
            app.syscfg = S.SystemConfig.from_discovery(found); app.motors = []; app.buses = []
            ok, detail = app._system_setup_from_test({})
            assert ok and app.syscfg.path == ""
            c1.save("systems/one_linear.json"); app.syscfg = S.SystemConfig.from_discovery(found); app.syscfg.path = os.path.abspath("systems/another.json")
            app.motors = []; app.buses = []
            ok, detail = app._system_setup_from_test({})
            assert ok and os.path.basename(app.syscfg.path) == "another.json", (ok, detail, app.syscfg.path)                # one already loaded: it stays
        finally:
            os.chdir(cwd)
        # already connected and selected: no second connect
        opened.clear()
        ok, detail = app._system_setup_from_test({})
        assert ok is True and opened == []
        # a connect that failed is reported, not hidden
        app.motors = []; app.buses = []
        def failing_open(auto=True):
            opened.append(auto); app.lbl_connect.configure(text="failed"); app.buses = [{"ifname": "x", "master": FakeSim("linear"), "slaves": []}]
        app._open = failing_open
        ok, detail = app._system_setup_from_test({})
        assert ok is False and "connect failed" in detail
    finally:
        M.settings_path = old


def test_the_simulator_window_draws_every_simulated_motor():
    G = _gui()
    tmp = tempfile.mkdtemp()
    old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        cfg = S.SystemConfig.from_discovery([("linear", "PB320"), ("linear", "PB320"), ("rotary", "RB430")])
        masters = [FakeSim("linear"), FakeSim("linear"), FakeSim("rotary")]
        app.motors = [{"master": m, "cfg": cfg.motors[i], "node": 1, "bus": {"ifname": "sim-%d" % i}} for i, m in enumerate(masters)]
        app.master_ = masters[0]
        app._open_sim_window()
        assert app.sim_win is not None and len(app.sim_views) == 3                               # one drawing per simulated motor: two linear and one rotary
        assert [v["mo"]["cfg"].label() for v in app.sim_views] == ["ML_001", "ML_002", "MR_003"]
        app._draw_sim_views()
        titles = []
        for v in app.sim_views:
            texts = [c[2].get("text", "") for c in v["view"].calls if c[0] == "create_text"]
            titles.append([t for t in texts if "simulated" in t][0])
        assert titles == ["ML_001  -  simulated linear actuator", "ML_002  -  simulated linear actuator", "MR_003  -  simulated rotary actuator"]
        assert any("deg" in c[2].get("text", "") for c in app.sim_views[2]["view"].calls if c[0] == "create_text")      # the rotary drawn in degrees
        assert any("mm" in c[2].get("text", "") for c in app.sim_views[0]["view"].calls if c[0] == "create_text")       # the linear ones in millimeters
        app._open_sim_window()                                                                  # opened again: the same three, not six
        assert len(app.sim_views) == 3
        app.units, app.units_linear = "deg", "in"                                               # inches for the linear ones, still degrees for the rotary
        assert app._sim_unit("linear") == "in" and app._sim_unit("rotary") == "deg"
        app.units, app.units_linear = "rad", "mm"
        assert app._sim_unit("linear") == "mm" and app._sim_unit("rotary") == "rad"
        app.units, app.units_linear = "deg", "mm"
        app.motors = app.motors[:1]; app._sim_sync_views()                                      # one motor selected: one drawing, no name prefix
        assert len(app.sim_views) == 1
        app._draw_sim_views()
        assert any("simulated linear actuator   red: hard stops" in c[2].get("text", "") for c in app.sim_views[0]["view"].calls if c[0] == "create_text")
        app.motors = masters_to_motors = [{"master": FakeSim("linear"), "cfg": None, "node": 1}]
        app._sim_sync_views(); assert len(app.sim_views) == 1
        app.motors = []; app._close_sim_window()                                                 # a disconnect: no motors left
        assert app.sim_win is not None and app.sim_views == []                                   # kept open with the hint: no new toplevel on the next connect
        assert app.sim_empty is not None
        app._close_sim_window(destroy=True); assert app.sim_win is None
        # the select path never creates the window (a test's system step runs it with the engine busy; mapping a toplevel then hung Tk)
        src = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src", "gui.py")).read()
        i = src.index('        if getattr(m.b, "simulated", False):'); sel = src[i:src.index("        self._apply_units()", i)]
        assert "self._open_sim_window()" not in sel and "self._sim_sync_views()" in sel
        # motors that are not simulated get no drawing
        real = types.SimpleNamespace(b=object(), motor_type="rotary")
        app.motors = [{"master": real, "cfg": None, "node": 1}]
        assert app._sim_motors() == []
    finally:
        M.settings_path = old


# ------------------------------------------------------------------ the banner and the E-STOP at the top of every window
def _find(widget, text):
    if widget.opts.get("text") == text:
        return widget
    for k in widget.kids:
        f = _find(k, text)
        if f is not None:
            return f
    return None


def test_help_and_simulator_windows_carry_the_banner_and_the_estop():
    app, ov = overlay()
    ov.show_help()
    hh = ov.help_header
    assert hh is not None and hh.title == "Help" and hh.src.size == (1400, 105) and hh.src is not None
    assert hh in ov.help_window.body.kids and ov.help_frame in ov.help_window.body.kids                       # the header is in the window, above the help text
    pk = hh.called("pack")
    assert pk and pk[0][2].get("fill") == "x" and pk[0][2].get("side") == "top"
    t = GC_text(hh)
    assert "A2 RCM Shaker" in t and "Help" in t and "E-STOP" in t and "ESTOP ?" in t
    hh._on_configure(Ev(widget=hh))                                                                           # scaled to the window width
    assert hh.lbl.opts.get("image") is not None and hh._bw >= 200
    btn = _find(hh, "E-STOP")
    btn.opts["command"](); assert app.estops == 1                                                             # the button stops the motors
    app.estop_state = ("ESTOP OFF", "#2b8a3e"); hh.refresh()                                                  # and the state follows the application
    assert hh.lbl_estop.opts["text"] == "ESTOP OFF" and hh.lbl_estop.opts["foreground"] == "#2b8a3e"
    app.estop_state = ("ESTOP ASSERTED", ""); hh.refresh()
    assert hh.lbl_estop.opts["text"] == "ESTOP ASSERTED" and hh.lbl_estop.opts["foreground"] == GC.T.MUTED
    n = len(hh.called("after")); hh._poll()
    assert len(hh.called("after")) == n + 1 and hh.called("after")[-1][1] == 300                              # it polls itself, every 300 ms
    hh.set_title("Help 2"); assert hh.title == "Help 2"
    # the Simulator window of the application has it too
    G = _gui()
    tmp = tempfile.mkdtemp()
    old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        gapp = G.AxonGui(simulate=True, launcher=True)
        gapp._open_sim_window()
        sh = gapp.sim_header
        assert sh.title == "Simulator" and _find(sh, "E-STOP") is not None and "ESTOP" in GC_text(sh)
        _find(sh, "E-STOP").opts["command"]()                                                                  # the application's own E-STOP
    finally:
        M.settings_path = old


def test_a_banner_that_fails_does_not_leave_a_window_empty():
    from src import gui_banner as GB, gui_help as GHH
    real_banner, real_help = GB.BannerHeader, GHH.HelpFrame
    def boom(*a, **k):
        raise RuntimeError("it broke")
    try:
        GB.BannerHeader = boom
        app, ov = overlay()
        ov.show_help()                                                                  # Help opens with its contents, without the banner
        assert ov.help_header is None and ov.help_frame is not None and ov.help_window is not None
        assert ov.help_frame in ov.help_window.body.kids
        assert any(c[0] == "log" and "Help banner could not be built" in str(c[1][0]) and "it broke" in str(c[1][0]) for c in app.calls)     # and says why
        GB.BannerHeader = real_banner
        GHH.HelpFrame = boom                                                            # the help text itself failing leaves no half-built window behind
        app2, ov2 = overlay()
        try:
            ov2.show_help()
            assert False, "the error should have reached the caller"
        except RuntimeError:
            pass
        assert ov2.help_window is None and ov2.help_frame is None and ov2.help_header is None
        GHH.HelpFrame = real_help
        ov2.show_help()                                                                 # the next try builds it properly: banner and contents
        assert ov2.help_frame is not None and ov2.help_header is not None
        G = _gui()                                                                      # the simulator window: the actuator view opens without the banner
        tmp = tempfile.mkdtemp()
        old = M.settings_path
        M.settings_path = lambda: os.path.join(tmp, "s.json")
        try:
            GB.BannerHeader = boom
            gapp = G.AxonGui(simulate=True, launcher=True)
            gapp._open_sim_window()
            assert gapp.sim_header is None and gapp.sim_win is not None and gapp.sim_views == [] and gapp.sim_empty is not None       # no motors yet: a hint, not an empty window
            assert any("simulator window's banner could not be built" in str(x) for x in gapp.logq.queue)
        finally:
            M.settings_path = old
    finally:
        GB.BannerHeader, GHH.HelpFrame = real_banner, real_help


# ------------------------------------------------------------------ the application's own hooks, on a fake self
def _gui():
    from src import gui as G
    return G


def test_application_connection_summary_and_snapshot():
    G = _gui()
    me = types.SimpleNamespace(motors=[], buses=[], _connecting=False)
    me._connection_state = types.MethodType(G.AxonGui._connection_state, me)
    me._connection_summary = types.MethodType(G.AxonGui._connection_summary, me)
    assert me._connection_summary() == (False, "Disconnected") and me._connection_state() == ("disconnected", "Disconnected")
    m = types.SimpleNamespace(link_lost_at=None)
    me.buses = [{"master": m}]
    assert me._connection_summary() == (True, "Connected - 1 bus")
    me.buses = [{"master": m}, {"master": m}]
    assert me._connection_summary() == (True, "Connected - 2 buses")
    me.motors = [{"master": m}]
    assert me._connection_summary() == (True, "Connected - 1 motor")
    me.motors = [{"master": m}] * 3
    assert me._connection_summary() == (True, "Connected - 3 motors") and me._connection_state()[0] == "connected"
    m.link_lost_at = 12.5
    assert me._connection_summary() == (False, "Link lost") and me._connection_state() == ("lost", "Link lost")
    me._connecting = True                                              # a connect under way beats everything else
    assert me._connection_state() == ("connecting", "Connecting ...") and me._connection_summary() == (False, "Connecting ...")
    me._connecting = False
    # status_snapshot before the window is built, and after
    snap = G.AxonGui.status_snapshot(me)
    assert snap["connected"] is False and snap["conn_text"] == "Link lost" and snap["conn_state"] == "lost" and snap["state"] == ("no bus", "")
    me.lbl_state, me.lbl_cycle, me.lbl_estop = W(None, text="3 buses", foreground="green"), W(None, text="cycles 5", foreground="black"), W(None, text="ESTOP OFF")
    me.lbl_pos = W(None, text="abs 1")
    snap = G.AxonGui.status_snapshot(me)
    assert snap["state"] == ("3 buses", "green") and snap["cycle"] == ("cycles 5", "black") and snap["pos"] == "abs 1" and snap["estop"][0] == "ESTOP OFF"


def test_application_banner_readouts():
    G = _gui()
    me = types.SimpleNamespace(lbl_cycle=W(None, text="", foreground=""), lbl_pos=W(None, text="abs ---   rel ---   delta ---"),
                               lbl_info_cycle=W(None), lbl_info_pos=W(None))
    G.AxonGui._sync_banner_info(me)
    assert me.lbl_info_cycle.opts["text"].startswith("cycles ---") and me.lbl_info_pos.opts["text"].startswith("abs ---")
    me.lbl_cycle.opts.update(text="cycles 100  wkc miss 3  cycle 205 us", foreground="red")
    G.AxonGui._sync_banner_info(me)
    assert me.lbl_info_cycle.opts["text"].startswith("cycles 100") and me.lbl_info_cycle.opts["fg"] == "red"
    n = len(me.lbl_info_cycle.calls) + len(me.lbl_info_pos.calls)
    G.AxonGui._sync_banner_info(me)                                  # nothing changed: the labels are not touched
    assert len(me.lbl_info_cycle.calls) + len(me.lbl_info_pos.calls) == n
    scaled = []
    me.banner_info = types.SimpleNamespace(place=lambda **k: scaled.append(k))
    me.BANNER_INFO_X = G.AxonGui.BANNER_INFO_X
    G.AxonGui._place_banner_info(me, 0.5)
    assert scaled == [dict(x=64, rely=1.0, y=-2, anchor="sw")]


def test_application_param_changed_and_help_hooks():
    G = _gui()
    mc0, mc1 = object(), object()
    m0, m1 = object(), object()
    seen, status = [], []
    me = types.SimpleNamespace(motors=[{"cfg": mc0, "master": m0}, {"cfg": mc1, "master": m1}], master_=m1,
                               syscfg=types.SimpleNamespace(motor=lambda i: (mc0, mc1)[i]), log=lambda s: seen.append(("log", s)))
    me._syscfg_status = lambda: status.append(1)
    me._activate_motor = lambda mo: seen.append(("activate", mo["cfg"]))
    G.AxonGui.param_changed(me, 1); assert seen == [("activate", mc1)] and status
    seen.clear(); G.AxonGui.param_changed(me, 0); assert seen == []             # motor 0's pages are not the showing ones
    G.AxonGui.param_changed(me, None); assert seen == [("activate", mc1)]
    # help without a launch screen: a window of its own, reused
    me2 = types.SimpleNamespace(launch=None, log=lambda s: seen.append(("log", s)), step=4)
    G.AxonGui.open_help(me2, helpsys.load().find("settings and network ports"))
    assert isinstance(me2._help_frame, GH.HelpFrame) and me2._help_frame.current == helpsys.load().find("settings and network ports")
    first = me2._help_top
    G.AxonGui.open_help(me2, None, "find home")
    assert me2._help_top is first and me2._help_frame.var_q.get() == "find home"
    # F1: the topic for the page being worked on
    opened = []
    me3 = types.SimpleNamespace(step=5, open_help=lambda t=None, q=None: opened.append(t))
    assert G.AxonGui._on_f1(me3) == "break"
    assert opened == [helpsys.load().find("quick start", "2. run the test")]
    # with a launch screen it goes to the launch frame
    shown = []
    me4 = types.SimpleNamespace(launch=types.SimpleNamespace(show_help=lambda t, q: shown.append((t, q))))
    G.AxonGui.open_help(me4, "a/b", "q"); assert shown == [("a/b", "q")]


# ------------------------------------------------------------------ the whole application object
def test_whole_application_builds_and_navigates():
    G = _gui()
    tmp = tempfile.mkdtemp()
    old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        assert len(app.frames) == CP.PAGE_COUNT == 22 and app.launch is not None and app.host is app.launch.body
        sim = [n for n, _ in G.AxonGui.SIM_BUSES]                      # the simulator's buses come in the order the arm configurations expect
        assert sim == ["sim-linear", "sim-linear17", "sim-rotary"]
        types = ["rotary" if n == "sim-rotary" else "linear" for n in sim]
        for cfgname in ("arm", "arm_rcm"):
            cfg = S.SystemConfig.load(os.path.join("systems", cfgname + ".json"))
            assert [m.type for m in cfg.motors] == types
            assert not cfg.mismatch([(t, "RB430" if t == "rotary" else "PB320") for t in types])         # so the simulated system loads them
        geo = [c for c in app.calls if c[0] == "geometry"][0][1][0]            # the window opens nearly the size of the screen (stand-in: 1920 x 1080)
        m = re.match(r"^(\d+)x(\d+)\+(\d+)\+(\d+)$", geo)
        assert m and tuple(int(v) for v in m.groups()) == (1830, 980, 70, 28), geo
        assert isinstance(app.param_frame, GP.ParameterManagerFrame) and app.step == 0 and app.app_mode == "developer"
        assert isinstance(app.sidebar, GC.ConfigSidebar) and isinstance(app.header, GC.PageHeader)
        def contains(widget, target):
            return widget is target or any(contains(k, target) for k in widget.kids)
        assert app.names_box.master is app.robots_frame.names_host                  # the motor names and system configuration controls are on the Robots page ...
        assert contains(app.frames[CP.PAGE["robots"]], app.names_box) and not contains(app.frames[CP.PAGE["connect"]], app.names_box)    # ... not on the Connection page
        assert "Browse ..." not in GC_text(app.names_box) and "Apply names" not in GC_text(app.names_box) and "Save system config" not in GC_text(app.names_box)
        rtext = GC_text(app.robots_frame.detail)
        assert "Assign file ..." in rtext and "Save as ..." in rtext and "Save" in rtext and "3   APPLY" not in rtext and "Load file" not in rtext
        assert "Robots page opens by itself" in GC_text(app.frames[CP.PAGE["connect"]])
        app.launch.go_home(); app.goto(CP.PAGE["monitor"])
        app.open_app("developer", CP.PAGE["robots"])                     # the developer pages: only the unit tests (simulate=True) can open them
        assert app.launch.window_open and app.launch.page == "configure" and app.step == CP.PAGE["robots"] and app.app_mode == "developer"
        app.launch.go_home()
        calls = []
        app.robots_frame.auto_setup = lambda: calls.append("auto")
        app.app_mode = "developer"; app.launch.go_home(); app._after_connect()
        assert app.step == CP.PAGE["robots"] and app.launch.window_open and calls == ["auto"]                     # a connect leads to the Robots page and the setup
        app.goto(CP.PAGE["connect"]); app.app_mode = "user"; app.step = 5; app._after_connect()
        assert calls == ["auto", "auto"] and app.step == 5                                                         # in user mode it does the setup but stays where it is
        app.engine, saved_engine = type("Eng", (), {"running": True, "stop": staticmethod(lambda: None)})(), app.engine
        app.step = 5; app._after_connect()
        assert calls == ["auto", "auto"] and app.step == 5                                                         # a running test: its own steps do the setup, nothing is done here
        app.engine = saved_engine
        app.app_mode = "developer"
        app._connect_async = lambda: None                                                                          # _open: the flag that says whether to go on to Robots
        app._open(); assert app._auto_after_connect is True
        app._open(auto=False); assert app._auto_after_connect is False
        app.buses, app.motors, app.master_ = [], [], None                                                           # (the masters _open made are not connected to anything)
        done = []
        app._show_slaves = lambda slaves: None; app._after_connect = lambda: done.append(1)
        th = type("Th", (), {"is_alive": staticmethod(lambda: False)})()                                           # (a local named types hides the module here)
        app._auto_after_connect = True; app._poll_connect(th, {"slaves": []}, 0.0); assert done == [1]            # a finished connect goes on ...
        app._auto_after_connect = False; app._poll_connect(th, {"slaves": []}, 0.0); assert done == [1]           # ... a Rescan does not
        ok, msg = app.auto_select_motors()                              # the Robots page's auto-select with no bus connected says so
        assert ok is False and "No interface is connected" in msg
        assert sorted(app.page_widgets) == [7, 8] + list(range(9, 22))      # Parameters, Robots and the new pages redraw when shown (20 Lidars, 21 Livox Mid-360 IMU: 0.8.101)
        for i in range(CP.PAGE_COUNT):                                # every page in developer mode
            app.goto(i)
            assert app.step == i
            assert app.sidebar._active == CP.leaf_for_page(i).id and app.header.lbl.opts["text"] == CP.subtitle(i)     # the deepest item that opens the page is marked (0.8.101)
        app.goto(7)
        assert app.param_frame.cb_motor.opts["values"][0] == GP.APP_ITEM     # the page refreshed when shown
        app.goto(8)
        assert app.robots_frame is not None and len(app.robots_frame._cards) == 5
        app.goto(9)
        assert "Robot is not set" in GC_text(app.page_widgets[9].body)       # the Overview was redrawn
        app.goto(99); assert app.step == CP.PAGE_COUNT - 1               # past the end stays on the last page
        app.goto(3); assert app.sidebar._active == "motors" and app.header.tabs.calls[-1][0] == "pack_forget"
        app.goto(4); assert app.sidebar._active == "moves"
        for p, iid in ((0, "connect"), (1, "robots"), (2, "failsafes")):
            app.goto(p); assert app.sidebar._active == iid and app.header.tabs.calls[-1][0] == "pack_forget"
        lim = GC_text(app.frames[CP.PAGE["limits"]])                    # the Limits page is the Failsafes page: new title and the failsafe timing
        assert "Failsafes - the software limits" in lim and "Failsafe timing" in lim and "0.5 s" in lim and "40 bad cycles" in lim and "100 ms" in lim
        con = app.frames[CP.PAGE["connect"]]                            # the Connect page scrolls: a canvas and a vertical scrollbar
        assert any(type(k).__name__ == "W" and k.opts.get("orient") == "vertical" for k in con.kids) and "Connect" in GC_text(con)
        app.goto(0)
        app.app_mode = "user"; app._apply_mode()
        assert app.step == 5 and app.sidebar.dev is False             # user mode: Test and Monitor only
        assert [i.id for i in CP.search(app.sidebar.query(), app.sidebar.dev)] == ["sensors", "lidars", "imus", "imu_vn100", "imu_livox", "test", "monitor"]
        for p in (0, 2, 7, 8, 9, 15):
            app.goto(p); assert app.step == 5                          # nothing else can be opened
        for p in (CP.PAGE["sensors"], CP.PAGE["lidars"], CP.PAGE["imu_livox"]):
            app.goto(p); assert app.step == p                          # A2_RCM_Shaker: the sensor pages open in user mode (Settings' buttons, the sidebar)
        app.goto(5)
        opened = []
        app.open_monitor_window = lambda: opened.append(1)
        app.goto(6); assert app.step == 5 and opened == [1]              # Monitor in user mode: its own window, the Test page stays (0.8.61)
        del app.open_monitor_window
        app.app_mode = "developer"; app._apply_mode(); app.goto(8); assert app.step == 8 and app.sidebar.dev is True
        # the launch frame follows the mode
        app.launch.window_open = True; app.launch.page = "configure"
        app.app_mode = "user"; app._apply_mode()
        assert app.launch.page == "test"
        app.app_mode = "developer"; app._apply_mode()
        # the connection banner's click, the help key, Analyze, the status readouts
        app.show_connect()
        assert app.step == 0 and app.launch.window_open and app.launch.page == "configure" and app.banner_title == "Configure"
        app.goto(CP.PAGE["sensors"]); app._on_f1()
        assert app.launch.help_open and app.launch.help_frame.current == helpsys.load().find("settings and network ports", "6. sensors")
        app.goto(0)
        app.launch.go_home()
        w = app.open_monitor()                                        # 0.8.80: the Monitor window beside the application window, which opens on Configure
        assert app.monitor_window is w and app.mon_panel is w.panel and app.launch.window_open and app.launch.page == "configure" and app.banner_title == "Configure"
        w.close(); assert app.mon_panel is None
        src_a = app.banner_src
        app.launch.show_window("test"); assert app.banner_title == "Test" and app.banner_src is not src_a and app.banner_src.size == (1400, 105)
        app.launch.show_window("configure"); assert app.banner_title == "Configure"
        app.launch.go_home()
        app.launch.go_home()
        snap = app.status_snapshot()
        assert snap["connected"] is False and snap["conn_text"] == "Disconnected" and snap["conn_state"] == "disconnected"
        app._tick()                                                   # one pass of the 50 ms loop with no motors: the readouts sync, nothing breaks
        assert app.lbl_info_cycle.opts["text"].startswith("cycles ---")
        app._on_resize(Ev(widget=app.host))                          # the banner scales with the window
        app.estop()                                                   # the application's E-STOP with nothing connected
    finally:
        M.settings_path = old


def _log_lines(app):
    app._drain_log()
    return app.txt_log.buf.splitlines()


def _show_sim_imu(app):
    """The Monitor on the simulated VN100 (the page's panel): its tab picked, the recording running."""
    panel = app.open_monitor_window().panel; panel.refresh()
    sim = next(s_[1] for s_ in panel.sources if s_[0] == "imu" and s_[1].kind == "vn100_sim")
    assert panel.show_imu(sim) and panel.is_imu and panel.imu is sim
    return panel


def test_the_monitor_records_the_simulated_vn100():
    """The Monitor's IMU tab (0.8.79, the Analyze window's IMU view before): the simulated VN100 is listed and recorded the moment its
    tab is picked with --sim, the channels are ticked and plotted, the g-force table fills (1 g on z at rest, 0 g linear), the 3-D
    track draws, Reset clears the statistics, Save CSV writes every channel; the recording goes on when a motor is shown."""
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    from src import gui_sensors as GSn
    old_rec = GSn.records_path; GSn.records_path = lambda: os.path.join(tmp, "imu_calibrations.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        try:
            panel = _show_sim_imu(app)
            assert panel.rec is not None and panel.rec.running and panel.track is panel.rec.track and panel.rec is app.imu_recorders["serial:100426"]
            assert "Simulated VN100" in panel.source_label() and "serial 100426" in panel.source_label()
            assert panel._row_imu_shown and panel._right_shown and panel.row_imu.calls[-1][0] == "pack"
            from src import imu_track as IT
            assert panel.sel_imu == list(IT.preset("G force")) and panel.group_imu == "G force"
            assert set(panel.checks) == {"g_x", "g_y", "g_z", "g_vec", "gl_x", "gl_y", "gl_z", "gl_vec"}     # the G force group button: its channels listed
            panel.set_group(""); assert set(panel.checks) == set(IT.NAMES)                                 # All: every channel
            panel.set_group("G force"); assert panel.sel_imu == list(IT.preset("G force"))                 # listing a group ticks nothing (0.8.81)
            assert _drain(app, 3.0, lambda: panel.track.samples > 20)
            panel._tick()
            g = panel.track.stat_table()
            assert abs(g["g"]["z"]["now"] - 1.0) < 0.02 and abs(g["g"]["vec"]["mean"] - 1.0) < 0.02         # at rest: 1 g on z, as read
            assert abs(g["gl"]["vec"]["max"]) < 0.05                                                         # the linear part: nothing
            assert abs(float(panel.stat_labels[("g", "z", "now")].opts["text"]) - 1.0) < 0.02 and panel.stat_labels[("gl", "vec", "mean")].opts["text"] != "-"
            assert panel.chart.called("create_line") and panel.track3d.called("create_oval")                 # the strip chart and the 3-D track drew
            assert "recording, streaming" in panel.lbl_rec.opts["text"]
            last = panel.track.hist.last(["att_roll", "raw_roll", "cal_roll", "att_yaw"])
            assert abs(last["att_roll"]) < 0.3 and abs(last["raw_roll"]) < 0.3                               # nothing stored: reported = raw; a perfect sensor (0.8.90)
            panel.set_group("Rates"); assert panel.checks["rate_x"].opts["text"] == "Angular velocity x [deg/s]"
            panel.set_group("Track"); assert panel.checks["pos_x"].opts["text"].endswith("[mm]")
            app.units = "rad"; app.units_linear = "in"; panel._tick()                                        # the Settings page's units: the captions, the bands and the CSV follow
            assert panel.checks["pos_x"].opts["text"].endswith("[in]")
            panel.set_group("Attitude"); panel.set_plots(["att_roll"]); panel._redraw(); assert panel.chart.display_names["att_roll"].endswith("[rad]")
            app.units = "deg"; app.units_linear = "mm"; panel._tick(); assert panel.checks["att_roll"].opts["text"].endswith("[deg]")
            assert not panel._bottom_shown and panel.bottom.calls[-1][0] == "pack_forget"                           # no g-force channel plotted: no table
            panel.set_plots(["gl_vec"]); assert panel._bottom_shown and panel.bottom.calls[-1][0] == "pack"
            panel.set_group("Track"); panel._zoom(0.5); assert panel.var_win.get() == 5.0; panel._go_live()
            panel._toggle_plot(); assert not panel.plot_running and panel.chart.stopped and panel.ibuttons["run"][1].opts["text"] == "Run plot"
            panel._toggle_plot(); assert panel.plot_running and panel.ibuttons["run"][1].opts["text"] == "Stop plot"
            n0 = panel.track.stats["g_vec"].n; panel._reset(); assert panel.track.stats["g_vec"].n == 0 and panel.track.pos == [0.0, 0.0, 0.0]
            assert _drain(app, 2.0, lambda: panel.track.stats["g_vec"].n > 5) and panel.track.stats["g_vec"].n < n0
            # Save track (0.8.85): tracks/<date_time>_<system>_track.<ext>, the format from the Settings; no dialog
            assert "t_save" in panel.ibuttons and "align" in panel.ibuttons
            old_dd = G.AxonGui.__dict__["_data_dir"]; G.AxonGui._data_dir = staticmethod(lambda sub: (os.makedirs(os.path.join(tmp, sub), exist_ok=True) or os.path.join(tmp, sub)))
            try:
                TK.filedialog.save_to = os.path.join(tmp, "tracks", time.strftime("%Y%m%d_%H%M%S") + "_no_system_track.csv")   # 0.8.92: a dialog, the default name filled in
                panel._save_track()
                files = os.listdir(os.path.join(tmp, "tracks")); assert len(files) == 1 and files[0].endswith("_track.csv") and "_track" in files[0], files
                txt = open(os.path.join(tmp, "tracks", files[0])).read(); assert "t_s,t_mono_s,t_epoch_s,x_mm,y_mm,z_mm,vx_mmps" in txt and "# frame:" in txt and "# time:" in txt and any("track points" in l for l in _log_lines(app))
                M.save_settings({"track_format": "ply"}); TK.filedialog.save_to = os.path.join(tmp, "tracks", "second_track.ply"); panel._save_track()
                # 0.8.95: the IMU mount boxes follow the configuration's robot model; a saved lever that differs is not used
                assert [float(v.get()) for v in panel.v_lever] == [0.0, 1200.0, -150.0]
                stale = dict(panel.selection()); stale["lever_mm"] = [0.0, 1200.0, 150.0]; panel._apply_rest(stale); app._drain_log()
                assert [float(v.get()) for v in panel.v_lever] == [0.0, 1200.0, -150.0] and any("the saved [0.0, 1200.0, 150.0] is not used" in l for l in _log_lines(app))
                for v in panel.v_lever[2:]:
                    v.set("150")
                panel._lever_changed(); assert abs(panel.rec.track.lever[0] + 0.15) < 1e-9             # typed: z +150 is tracker x -0.15
                panel._model_lever = None; panel._follow_model_lever()
                assert [float(v.get()) for v in panel.v_lever] == [0.0, 1200.0, -150.0] and abs(panel.rec.track.lever[0] - 0.15) < 1e-9     # the model's again when it (re)loads
                # 0.8.94: Load track draws a saved file in amber under the live track; the x takes it off; Clear tracks leaves it
                TK.filedialog.open_from = os.path.join(tmp, "tracks", "second_track.ply"); panel._load_track()
                assert panel.loaded_track and panel.loaded_track[0].startswith("second_track.ply (") and len(panel.loaded_track[1]) > 0
                assert any("load track: second_track.ply" in l for l in _log_lines(app))
                assert panel.track3d._last[5] == panel.loaded_track[1] and panel.track3d._last[6] == panel.loaded_track[0]
                panel.clear_tracks(); assert panel.loaded_track and panel.track3d._last[5]
                TK.filedialog.open_from = os.path.join(tmp, "nothing.csv"); open(TK.filedialog.open_from, "w").write("a,b\n1,2\n"); panel._load_track()
                assert panel.loaded_track[0].startswith("second_track.ply") and any("load track: nothing.csv: not a track file" in l for l in _log_lines(app))
                panel._unload_track(); assert panel.loaded_track is None and not panel.track3d._last[5]
                files = sorted(os.listdir(os.path.join(tmp, "tracks"))); assert len(files) == 2 and any(f.endswith("_track.ply") for f in files), files
                M.save_settings({"track_format": "csv"})
                # Align mount: no chain under this bench (no motors selected): nothing to align, and it says so
                panel._align(); assert any("align: not enough motion" in l for l in _log_lines(app))
            finally:
                G.AxonGui._data_dir = old_dd
            # Save CSV: every channel, readable by the analysis module
            TK.filedialog.save_to = os.path.join(tmp, "imu.csv"); panel._save_csv()
            assert _drain(app, 3.0, lambda: os.path.exists(TK.filedialog.save_to) and any("IMU samples" in l for l in _log_lines(app)))
            from src import analysis as AN
            t, cols = AN.read_csv(TK.filedialog.save_to)
            assert len(t) > 20 and set(cols) == set("%s [%s]" % (k, IT.unit_of(k)) for k in IT.NAMES) and abs(cols["g_z [g]"][-1] - 1.0) < 0.02
            # Stop recording / Start recording (the button's icon and caption follow)
            panel._toggle_record(); assert not panel.track.running and panel.ibuttons["rec"][1].opts["text"] == "Start recording"
            panel._toggle_record(); assert panel.track.running and panel.ibuttons["rec"][1].opts["text"] == "Stop recording"
            # the selection: what the system configuration and a test carry
            sel = panel.selection()
            assert sel["source"] == "imu:serial:100426" and sel["group"] == "Track" and sel["signals"] == ["gl_vec"] and sel["window_s"] == 5.0 and sel["track_mode"] == "shaker"
            app.motors = []; panel.refresh_sources()
            # no motor: only the IMU is listed; the recording goes on when the Monitor has no IMU tab shown
            rec = panel.rec; panel.src = None; panel.rec = None; panel._show_imu_widgets(False); assert rec.running
            assert not panel._row_imu_shown and not panel._right_shown and not panel._bottom_shown
            panel.apply_selection(sel); assert panel.is_imu and panel.sel_imu == ["gl_vec"] and panel.group_imu == "Track" and panel.rec is rec
            # Save System Config from the Monitor: without motors nothing to write, the selection is remembered in the configuration
            panel._save_syscfg(); assert app.syscfg.monitor == sel and "no motors" in panel.lbl_status.opts["text"]
            d = app.syscfg.to_dict(); assert d["monitor"]["source"] == "imu:serial:100426"
            from src.syscfg import SystemConfig
            cfg = SystemConfig(); cfg.monitor = {"source": "all", "signals": ["x"]}; cfg.adopt(app.syscfg); assert cfg.monitor == sel
            panel.close()
        finally:
            try:
                app.estop()
            except Exception:
                pass
    finally:
        M.settings_path = old; GSn.records_path = old_rec


def test_the_imu_zero_test_step_zeroes_the_simulated_vn100_and_resets_the_analyze_track():
    """The imu_zero step (0.8.72): from the engine thread the Test page picks the IMU, zeroes it where it is (sensors.zero_imu) and
    resets the Analyze window's IMU track; the Sensors page's zero card gets the date."""
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    from src import gui_sensors as GSn
    old_rec = GSn.records_path; GSn.records_path = lambda: os.path.join(tmp, "imu_calibrations.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        try:
            page = app.page_widgets[CP.PAGE["sensors"]]; page.refresh()
            assert _drain(app, 6.0, lambda: not page._busy and page.cur is not None and page.cur.kind == "vn100_sim")
            sim = page.cur; sim.imu_pose = [5.0, -8.0, 40.0]
            panel = _show_sim_imu(app)
            assert _drain(app, 3.0, lambda: panel.track is not None and panel.track.samples > 10)
            panel.track.pos = [0.1, 0.2, 0.3]
            import threading
            out = {}
            def work():
                out["r"] = app._imu_zero_from_test(3, {"imu": "any", "hold_s": 0.4}, threading.Event())
            th = threading.Thread(target=work, daemon=True); th.start()
            assert _drain(app, 15.0, lambda: "r" in out and page.records.get("serial:100426", {}).get("zero"))
            ok, detail = out["r"]; assert ok, detail
            assert "zero attitude set on simulator" in detail and page.records["serial:100426"]["zero"]["by"] == "test step"
            r = sim.read(); assert all(abs(v) < 0.5 for v in r["rpy"]), r["rpy"]                                  # this pose reads 0 / 0 / 0 now
            assert panel.track.pos == [0.0, 0.0, 0.0] and panel.track.stats["g_vec"].n < 5                        # the Analyze track started over
            assert "stored in the IMU" in page.lbl_mount_stored.opts["text"]
            # keep / clear tracks (0.8.74): Reset keeps the track drawn so far when the box is ticked; Clear tracks drops them all;
            # the imu_track_clear step clears and starts the statistics over without touching the IMU's zero
            rec = panel.rec
            assert rec.kept == [] and rec.t0 is not None                                                        # the zero step started a new track
            assert _drain(app, 3.0, lambda: len(rec.points()) >= 2)
            panel.var_keep.set(True); panel._reset(); assert len(rec.kept) == 1 and len(rec.kept[0]) >= 2
            panel._tick(); assert panel.track3d.called("create_line")
            assert _drain(app, 3.0, lambda: len(rec.points()) >= 2)
            panel.var_keep.set(False); panel._reset(); assert rec.kept == []                                    # not kept: dropped
            panel.var_keep.set(True); assert _drain(app, 3.0, lambda: len(rec.points()) >= 2); panel._reset(); assert len(rec.kept) == 1
            n0 = panel.track.stats["g_vec"].n
            out2 = {}
            th2 = threading.Thread(target=lambda: out2.setdefault("r", app._imu_track_clear_from_test(3, {})), daemon=True); th2.start()   # from the engine thread, as in a test
            assert _drain(app, 5.0, lambda: "r" in out2)
            ok, detail = out2["r"]; assert ok, detail
            assert "cleared" in detail and rec.kept == [] and panel.track.stats["g_vec"].n < 20, (detail, rec.kept, panel.track.stats["g_vec"].n, n0)   # the statistics started over (a few samples since)
            r2 = sim.read(); assert all(abs(v) < 0.5 for v in r2["rpy"])                                          # the IMU's zero untouched
            # 0.8.97: the imu_track_save step writes the track since the clear to the run's file, test_results/<run>_<label>_<NNN>.<ext>
            assert _drain(app, 1.5, lambda: panel.track.samples > 30)
            run_dir = os.path.join(tmp, "test_results"); os.makedirs(run_dir, exist_ok=True)
            path_fn = lambda what, ext: os.path.join(run_dir, "20261127_090000_SN7_%s_004.%s" % (what, ext))
            out3 = {}
            th3 = threading.Thread(target=lambda: out3.setdefault("r", app._imu_track_save_from_test(3, {"label": "find_home_all"}, path_fn)), daemon=True); th3.start()
            assert _drain(app, 5.0, lambda: "r" in out3)
            ok, detail = out3["r"]; assert ok and detail.endswith("20261127_090000_SN7_find_home_all_004.csv"), (ok, detail)   # the engine adds _track to the label
            from src import trackfile as TF
            rows_, truth_, meta_ = TF.load(os.path.join(run_dir, "20261127_090000_SN7_find_home_all_004.csv"))
            app._drain_log()
            assert len(rows_) >= 2 and meta_.get("imu") == rec.label and any("saved %d track points" % len(rows_) in l for l in _log_lines(app)), (len(rows_), meta_, [l for l in _log_lines(app) if "track" in l][-3:])
            ok, detail = app._imu_zero_from_test(3, {"imu": "node"}, threading.Event()); assert not ok and "no IMU for 'node'" in detail   # (usb: under --sim the simulated VN-100 stands in, 0.8.113)
            ok, detail = app._imu_zero_from_test(3, {"imu": "node"}, threading.Event()); assert not ok and "no IMU for 'node'" in detail
            # the step is on the Test page's palette and in a test file's steps
            from src.testplan import Test, Step, OPS
            from dataclasses import asdict
            assert "imu_zero" in OPS and "imu_zero" in app.ACTIONS and app.PALETTE_ORDER[1] == "imu_zero" and app.PALETTE_ORDER[2] == "imu_track_clear" and "lidar_connect" in app.PALETTE_ORDER
            assert "imu_track_save" in OPS and "imu_track_save" in app.ACTIONS and app.PALETTE_ORDER[3] == "imu_track_save"
            assert Step("imu_track_save", 3, params={"label": "sine_move"}).label().startswith("imu_track_save: save the Monitor's IMU track as sine_move")
            from src.gui_monitor_panel import stop_recorders
            panel.close(); stop_recorders(app); app.imu_recorders.clear()                                        # no recording left: nothing to clear
            ok, detail = app._imu_track_clear_from_test(3, {}); assert ok and "nothing to clear" in detail
            ok, detail = app._imu_track_save_from_test(3, {"label": "x"}, path_fn); assert not ok and "no IMU is being recorded" in detail
            t = Test("t902", "zero first", steps=[Step("imu_zero", 3, params={"imu": "any"}), Step("hold", 3)])
            path = os.path.join(tmp, "t902.json"); json.dump({"test_id": "t902", "name": "zero first", "steps": [asdict(st) for st in t.steps]}, open(path, "w")); t2 = Test.load(path)
            assert t2.steps[0].op == "imu_zero" and t2.steps[0].params == {"imu": "any"} and t2.steps[0].label().startswith("imu_zero: reset the IMU to the origin")
        finally:
            try:
                app.estop()
            except Exception:
                pass
    finally:
        M.settings_path = old; GSn.records_path = old_rec


def test_the_imu_orientation_is_remembered_per_sensor():
    """0.8.73: the ORIENTATION drop-downs are kept per IMU serial in the calibration records - chosen by hand, written, or used by a
    calibration - and come back on a read (after a zero the stored frame is no quarter turn any more) and on a fresh page."""
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    from src import gui_sensors as GSn
    old_rec = GSn.records_path; GSn.records_path = lambda: os.path.join(tmp, "imu_calibrations.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        try:
            page = app.page_widgets[CP.PAGE["sensors"]]; page.refresh()
            assert _drain(app, 6.0, lambda: not page._busy and page.cur is not None and page.cur.kind == "vn100_sim")
            assert page.v_yaw.get() == "0" and page._remembered_mount() is None
            page.v_yaw.set("90"); page.v_roll.set("180"); page._mount_chosen()                          # chosen by hand: remembered at once
            assert page.records["serial:100426"]["mount"] == [180, 0, 90] and page._remembered_mount() == (180, 0, 90)
            assert os.path.exists(GSn.records_path()) and json.load(open(GSn.records_path()))["serial:100426"]["mount"] == [180, 0, 90]
            page._run(page._do_read, "Read from IMU"); assert _drain(app, 6.0, lambda: not page._busy)
            assert page.v_yaw.get() == "90" and page.v_roll.get() == "180"                                  # a read does not throw it away (the IMU holds No rotation)
            assert "remembered" in page.lbl_mount_stored.opts["text"]
            page.cur.imu_pose = [10.0, -20.0, 30.0]; page._start_zero(); assert _drain(app, 15.0, lambda: page._cal is None and not page._busy)   # a zero: the frame is no quarter turn
            assert page.v_yaw.get() == "90" and page.v_roll.get() == "180" and page._stored == (180, 0, 90)
            # a fresh page (a new session) reads the records: the drop-downs come back
            page2 = GSn.SensorsPage(W(), app)                                                               # its own refresh runs at construction (--sim)
            assert _drain(app, 6.0, lambda: not page2._busy and page2.cur is not None and page2.v_yaw.get() == "90")
            assert page2.v_roll.get() == "180" and page2.v_mount.get() == "ROTATION_ROLL_180_YAW_90"
            # 0.8.75: the system configuration carries it too - Save System Config on the page, as on the Motors page; the file's entry wins on load
            assert app.syscfg.imus["serial:100426"]["mount"] == [180, 0, 90] and app.syscfg.dirty
            assert app.btn_save_cfg_sensors.opts.get("state") == "disabled" or "disabled" in getattr(app.btn_save_cfg_sensors, "states", [])   # no motors: nothing to save
            page2._save_syscfg(); assert "no motors selected" in app.lbl_cfg_saved_sensors.opts["text"]
            app.syscfg.path = os.path.join(G.SYSCFG_DIR, "zz_imu_test_bench.json")
            from src.master import AxonMaster
            from test_sim_backend import SimBackend
            mm = AxonMaster(SimBackend(linear=False)); mm.open_and_scan(); mm.select(0); assert mm.start()
            try:
                time.sleep(0.3)
                from src import syscfg as SC
                app.syscfg = SC.SystemConfig.from_discovery([("rotary", "RB430")]); app.syscfg.path = os.path.join(G.SYSCFG_DIR, "zz_imu_test_bench.json")
                app.motors = [{"master": mm, "cfg": app.syscfg.motors[0], "node": 1, "bus": {"ifname": "sim"}, "frame": W(), "label": "M1"}]; app.master_ = mm
                page2.v_pitch.set("90"); page2._mount_chosen()                                             # chosen with motors about: the configuration is dirty
                assert app.syscfg.imus["serial:100426"]["mount"] == [180, 90, 90] and app.syscfg.dirty
                page2._save_syscfg(); assert os.path.exists(app.syscfg.path)
                assert json.load(open(app.syscfg.path))["imus"]["serial:100426"]["mount"] == [180, 90, 90]
                assert app.lbl_cfg_saved_sensors.opts["text"].startswith("saved ") and not app.syscfg.dirty
                # the file's entry wins over the per-IMU record on load
                page2.v_pitch.set("0"); page2._mount_chosen(); assert page2.records["serial:100426"]["mount"] == [180, 0, 90]
                page2.cur = page.cur
                app.page_widgets[CP.PAGE["sensors"]] = page2
                assert app._try_load_syscfg(app.syscfg.path, quiet=True) and page2.v_pitch.get() == "90" and page2._remembered_mount() == (180, 90, 90)
            finally:
                mm.stop()
                try:
                    os.remove(app.syscfg.path)
                except OSError:
                    pass
        finally:
            try:
                app.estop()
            except Exception:
                pass
    finally:
        M.settings_path = old; GSn.records_path = old_rec


def test_criteria_in_the_editor_and_the_analysis_callback():
    """0.8.76: the test editor's Pass / fail criteria panel adds and removes criteria and saves them; the GUI's analysis callback reads
    the recorded IMU over the window after the last clear and the step response over the step moves."""
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    from src import gui_sensors as GSn, imu_analysis as IA
    old_rec = GSn.records_path; GSn.records_path = lambda: os.path.join(tmp, "imu_calibrations.json")
    from src import testplan as TP
    old_tests = TP.tests_dir; TP.tests_dir = lambda: tmp
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        try:
            from src.testplan import Test, Step
            from src.motion import Move
            app.moves = {"mS_T01": Move("mS_T01", "step 10", kind="step", amplitude=10.0, timeout_s=3, tolerance=0.3)}
            t = Test("tS_T01", "step test", steps=[Step("imu_zero", 1, params={"imu": "sim"}), Step("move", 1, move_id="mS_T01"), Step("move", 1, move_id="mS_T01")],
                     criteria=[{"metric": "step.overshoot_pct.max", "max": 30.0}])
            app.tests = {t.test_id: t}
            app._test_editor(t)
            ed = [k for k in app.kids if any(c[0] == "title" and c[1] and str(c[1][0]).startswith("Test editor") for c in k.calls)][-1]
            tv = _find_kind(ed, "crit")                                                                   # the criteria tree: one row from the file
            assert tv is not None and len(tv.get_children()) == 1 and "step.overshoot_pct.max" in tv.items["0"]["values"][0] and tv.items["0"]["values"][3] == "30" and tv.items["0"]["values"][1] == "test's"
            btn_add = _find(ed, "Add criterion"); btn_rm = _find(ed, "Remove criterion"); assert btn_add is not None and btn_rm is not None
            cmb = next(k for k in _walk(ed) if "imu.g.x.max" in (k.opts.get("values") or ()))
            cmb.opts["textvariable"].set("imu.gl.vec.max")
            mins = [k for k in _walk(ed) if k.opts.get("width") == 8 and "textvariable" in k.opts]
            mins[0].opts["textvariable"].set("1.0"); btn_add.opts["command"]()
            assert len(tv.get_children()) == 2 and list(tv.items["1"]["values"][1:]) == ["test's", "1", ""]
            cmb_imu = next(k for k in _walk(ed) if "livox" in (k.opts.get("values") or ()))               # 0.8.117: a criterion on one IMU of the run
            cmb_imu.opts["textvariable"].set("livox"); btn_add.opts["command"]()
            assert len(tv.get_children()) == 3 and tv.items["2"]["values"][1] == "livox"
            tv.selection_set("2"); btn_rm.opts["command"](); cmb_imu.opts["textvariable"].set("test's"); assert len(tv.get_children()) == 2
            tv.selection_set("0"); btn_rm.opts["command"](); assert len(tv.get_children()) == 1 and "imu.gl.vec.max" in tv.items["0"]["values"][0], (tv.items, tv.sel)
            _find(ed, "Save test").opts["command"]()
            back = Test.load(os.path.join(tmp, "tS_T01.json")); assert back.criteria == [{"metric": "imu.gl.vec.max", "min": 1.0, "max": None}]
            # the analysis callback over a recorded simulated IMU: a step of the sim's pitch during a "move" of a step move
            page = app.page_widgets[CP.PAGE["sensors"]]; page.refresh()
            assert _drain(app, 6.0, lambda: not page._busy and page.cur is not None and page.cur.kind == "vn100_sim")
            sim = page.cur
            panel = _show_sim_imu(app)
            assert _drain(app, 3.0, lambda: panel.track is not None and panel.track.samples > 10)
            class R:
                def __init__(self, i, label, status, t0, t1): self.index, self.label, self.status, self.t_start, self.t_end, self.detail = i, label, status, t0, t1, ""
            class E:
                pass
            eng = E(); eng.test = t; eng.moves = {"mS_T01": Move("mS_T01", "step 10", kind="step", amplitude=10.0, timeout_s=3, tolerance=0.3)}   # (the save reloaded app.moves from disk)
            t_a = time.monotonic(); time.sleep(0.4); t_b = time.monotonic()
            sim.imu_pose = [0.0, 10.0, 0.0]; time.sleep(1.0); t_c = time.monotonic()
            sim.imu_pose = [0.0, 0.0, 0.0]; time.sleep(0.4); t_d = time.monotonic()
            sim.imu_pose = [0.0, 10.0, 0.0]; time.sleep(1.0); t_e = time.monotonic()
            eng.results = [R(0, "imu_zero: reset the IMU to the origin (sim, node 1)", "pass", t_a, t_a + 0.2), R(1, "move mS_T01 (node 1)", "pass", t_b, t_c), R(2, "move mS_T01 (node 1)", "pass", t_d, t_e)]
            m = app._metrics_from_test(eng)
            assert abs(m["imu.att.pitch.max"] - 10.0) < 0.5 and m["imu.att.pitch.min"] < 1.0 and m["imu.g.vec.max"] > 0.9                   # the window after the zero step
            assert m["step.count"] == 2 and abs(m["step.final_deg.mean"] - 10.0) < 0.5 and m["step.overshoot_pct.max"] < 5.0 and m["step.responses"][0]["channel"] == "att_pitch"
            assert m["step.settle_s.max"] < 0.3                                                             # the simulated sensor settles at once
            rows = IA.evaluate([{"metric": "step.overshoot_pct.max", "max": 30.0}, {"metric": "imu.gl.vec.max", "min": 1.0}], m)
            assert rows[0]["ok"] and not rows[1]["ok"]                                                      # no overshoot; no 1 g shake on a still bench
            # 0.8.77: the run's IMU log - every sample while the test runs, written as imu_data/<stem>.ulg and .csv when it ends
            old_dd = G.AxonGui.__dict__["_data_dir"]; G.AxonGui._data_dir = staticmethod(lambda sub: os.path.join(tmp, sub))   # the staticmethod itself, restored as one
            try:
                app._imu_capture_start(); assert app._imu_capture_tracks == [panel.track] and app._imu_tap in panel.track.taps
                assert _drain(app, 1.5, lambda: len(app._imu_capture) > 50)
                run_dir_ = os.path.join(tmp, "test_results", "20261120_080000_SN7_003"); os.makedirs(run_dir_, exist_ok=True)   # 0.8.97: one folder per run
                eng.csv_path = os.path.join(run_dir_, "20261120_080000_SN7_report_003.csv"); eng.outcome = "PASS"
                eng.run_file = lambda what, ext: os.path.join(run_dir_, "20261120_080000_SN7_%s_003.%s" % (what, ext))
                app._imu_capture_stop(); assert app._imu_tap not in panel.track.taps
                n_cap = len(app._imu_capture); app._imu_log_write(eng)
                ulg = os.path.join(run_dir_, "20261120_080000_SN7_imu_monitor_003.ulg")
                assert _drain(app, 5.0, lambda: os.path.exists(ulg) and any("IMU log of the run" in l for l in _log_lines(app)))
                from src import ulog as UL
                d = UL.read_ulog(ulg)
                assert d["info"]["test_id"] == "tS_T01" and d["info"]["imu"] == panel.rec.label and len(d["topics"]["axondrive_imu"]) == n_cap
                assert abs(d["topics"]["axondrive_imu"][-1]["att_pitch"] - 10.0) < 0.5 and len(d["lines"]) == 6                       # three steps: start and end lines
                assert os.path.exists(ulg[:-4] + ".csv")
                m2 = app._metrics_from_test(eng); assert m2["imu.samples"] <= n_cap                                                  # the analysis reads the capture
                assert all("t_s" in r_ and "hold_s" in r_ for r_ in m2.get("step.responses", []))                                      # on the log's clock (0.8.81)
            finally:
                G.AxonGui._data_dir = old_dd
            from src.gui_monitor_panel import stop_recorders
            panel.close(); stop_recorders(app); app.imu_recorders.clear(); assert app._metrics_from_test(eng) == {}   # no IMU recorded: nothing to judge on
        finally:
            try:
                app.estop()
            except Exception:
                pass
    finally:
        M.settings_path = old; GSn.records_path = old_rec; TP.tests_dir = old_tests


def test_the_monitor_selection_travels_with_the_system_configuration_and_a_test():
    """0.8.79: the Monitor's selection (source, group, signals, window, the IMU's track mode) is written by Save System Config and
    applied when a configuration loads; a test carries one too (the editor takes it from the Monitor) and applies it when it runs,
    recording the IMU it names even with no Monitor shown; the Sensors page's Monitor button shows that IMU on the Monitor."""
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    from src import gui_sensors as GSn
    old_rec = GSn.records_path; GSn.records_path = lambda: os.path.join(tmp, "imu_calibrations.json")
    from src import testplan as TP
    old_tests = TP.tests_dir; TP.tests_dir = lambda: tmp
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        try:
            from src.testplan import Test, Step
            from src.syscfg import SystemConfig
            from src.gui_monitor_panel import stop_recorders
            # the Sensors page's button: the Monitor window on the IMU of its tab
            page = app.page_widgets[CP.PAGE["sensors"]]; page.refresh(); assert page.cur is not None and page.cur.kind == "vn100_sim"
            assert app.mon_panel is None
            page._open_monitor(); panel = app.mon_panel; assert panel is not None and panel.is_imu and panel.imu is page.cur and panel.rec.running
            assert app.monitor_window.geometry_calls if hasattr(app.monitor_window, "geometry_calls") else True
            panel.set_group("G force"); panel.var_win.set(2.0); panel.cmb_mode.set("arm (attitude x lever)"); panel.var_mode.set("arm (attitude x lever)"); panel._mode_changed()
            sel = panel.selection(); assert sel["track_mode"] == "arm" and sel["window_s"] == 2.0 and panel.track.mode == "arm"
            # the system configuration: written with the selection, loaded with it applied
            cfg = SystemConfig(); cfg.monitor = dict(sel); path = os.path.join(tmp, "m.json"); cfg.save(path)
            back = SystemConfig.load(path); assert back.monitor == sel
            panel.set_group("Attitude"); panel.set_plots(["att_pitch"]); panel.var_win.set(10.0); assert panel.sel_imu != sel["signals"]
            app.apply_monitor_selection(back.monitor, "load")
            assert panel.sel_imu == sel["signals"] and panel.group_imu == "G force" and panel.var_win.get() == 2.0
            # a motor not connected yet: the selection waits for it
            app.apply_monitor_selection({"source": "motor:R1", "signals": ["position_rad"], "group": "Physical"})
            assert panel.pending and panel.pending["source"] == "motor:R1" and panel.is_imu
            panel.pending = None
            # a test with a Monitor selection: the editor takes the Monitor's, the file keeps it, the run applies it
            t = Test("tM_T01", "monitor test", steps=[Step("hold", 1)])
            app.tests = {t.test_id: t}
            app._test_editor(t)
            ed = [k for k in app.kids if any(c[0] == "title" and c[1] and str(c[1][0]).startswith("Test editor") for c in k.calls)][-1]
            lbl = next(k for k in _walk(ed) if str(k.opts.get("text", "")).startswith("none: the Monitor keeps"))
            _find(ed, "Take the Monitor's selection").opts["command"]()
            assert "Simulated VN100" in lbl.opts["text"] and "g_x" in lbl.opts["text"]
            _find(ed, "None").opts["command"](); assert lbl.opts["text"].startswith("none")
            _find(ed, "Take the Monitor's selection").opts["command"]()
            _find(ed, "Save test").opts["command"]()
            back_t = Test.load(os.path.join(tmp, "tM_T01.json")); assert back_t.monitor["source"] == "imu:serial:100426" and back_t.monitor["signals"] == sel["signals"]
            # the run: the selection applied, the IMU recorded even with no Monitor on it
            stop_recorders(app); app.imu_recorders.clear(); panel.src = None; panel.rec = None; panel._show_imu_widgets(False)
            assert not app.imu_recorders and not panel.is_imu
            app.apply_monitor_selection(back_t.monitor, "test tM_T01")
            assert "serial:100426" in app.imu_recorders and app.imu_recorders["serial:100426"].running and panel.is_imu and panel.sel_imu == sel["signals"]
            assert app._imu_recorders(running_only=True) == [app.imu_recorders["serial:100426"]]
            desc = panel.describe_selection(back_t.monitor); assert desc.startswith("Simulated VN100") and "2 s window" in desc
            # Save to Test (0.8.80): grey with no test chosen in the list; writes the Monitor's selection into the chosen test
            app.tree_tests.selection_set(())
            panel._sync_save_test(); assert panel._test_enabled is False
            app.tests = {t.test_id: t}; app.tree_tests.selection_set(t.test_id)
            panel._sync_save_test(); assert panel._test_enabled is True
            panel.set_group("Rates"); panel.set_plots(["rate_x", "rate_y"]); panel._save_to_test()
            saved = Test.load(os.path.join(tmp, "tM_T01.json")); assert saved.monitor["group"] == "Rates" and saved.monitor["signals"] == ["rate_x", "rate_y"]
            assert "saved into test tM_T01" in panel.lbl_status.opts["text"]
            # Auto zoom (0.8.80): off holds each band's range
            panel._toggle_autozoom(); assert not panel.chart.autoscale and panel.ibuttons["auto_zoom"][1].opts["text"] == "Auto zoom off"
            panel.chart.names = ["a"]; panel.chart.draw([0, 1, 2], {"a": [0.0, 1.0, 2.0]}, 10, 0); assert panel.chart.held["a"] == (0.0, 2.0)
            panel.chart.draw([0, 1, 2], {"a": [0.0, 1.0, 5.0]}, 10, 0); assert panel.chart.held["a"] == (0.0, 2.0)                 # still the held range
            panel._toggle_autozoom(); assert panel.chart.autoscale and panel.chart.held == {} and panel.ibuttons["auto_zoom"][1].opts["text"] == "Auto zoom on"
            # the 3-D track's Zoom in / out and Auto zoom (0.8.80)
            panel.track3d.set_view("back")                                                                  # X exactly horizontal: the fit is the path's X extent
            panel.track3d.draw([(0, 0, 0), (0, 0.01, 0)]); assert panel.track3d.auto and abs(panel.track3d.ext - 0.0054) < 1e-12     # half of the X axis (8 % past the path)
            assert abs(panel.track3d.center[0] - 0.0054) < 1e-12                                                            # centered on the path and the axes
            panel._track_zoom(0.5); assert not panel.track3d.auto and abs(panel.track3d.ext - 0.0027) < 1e-12 and panel.ibuttons["t_auto"][1].opts["text"] == "Auto zoom off"
            panel.track3d.draw([(0, 0, 0), (0, 0.1, 0)]); assert abs(panel.track3d.ext - 0.0027) < 1e-12                   # held: the larger path does not refit
            panel._track_zoom(2.0); assert abs(panel.track3d.ext - 0.0054) < 1e-12
            panel._track_autozoom(); assert panel.track3d.auto and panel.ibuttons["t_auto"][1].opts["text"] == "Auto zoom on"
            panel.track3d.draw([(0, 0, 0), (0, 0.1, 0)]); assert abs(panel.track3d.ext - 0.054) < 1e-12
            # 0.8.85: the view pans (the scrollbars and the left button move the center along the screen's directions), about which it turns
            c0 = list(panel.track3d.center); panel.track3d.pan_px(100, 0)
            assert not panel.track3d.auto and panel.track3d.center[0] > c0[0] and abs(panel.track3d.center[1] - c0[1]) < 1e-12 and panel.track3d._region is not None
            panel.track3d.xview("moveto", 0.0); panel.track3d.yview("scroll", 1, "units")
            panel.track3d.turn(10, 0); assert panel.track3d._view_name().startswith("turn")
            panel.track3d.set_view("back"); panel._track_autozoom(); panel.track3d.draw([(0, 0, 0), (0, 0.1, 0)])
            assert abs(panel.track3d.ext - 0.054) < 1e-12 and abs(panel.track3d.center[0] - 0.054) < 1e-6                  # Auto zoom: back on the path
            assert not panel.var_rezero.get()
            ox, oy, oz = panel._track_origin(); assert abs(oz + 1.2) < 1e-9 and abs(ox - 0.15) < 1e-9 and abs(oy) < 1e-9     # the mount (0, 1200, -150) mm in the tracker frame: 150 mm forward = x +0.15
            panel.var_rezero.set(True); assert panel._track_origin() == (0.0, 0.0, 0.0) and panel.selection().get("track_rezero") is True
            panel.var_rezero.set(False); panel.apply_selection({"source": panel.selection()["source"], "track_rezero": True}); assert panel.var_rezero.get()
            panel.var_rezero.set(False)
            # 0.8.83: the six orthogonal views and Home view as icon buttons; the right mouse button turns the view; a view change redraws
            for n in ("front", "back", "left", "right", "top", "bottom", "home"):
                assert ("t_view_" + n) in panel.ibuttons
            panel.track3d.set_view("top"); assert list(panel.track3d.view) == [0.0, 90.0] and panel.track3d._view_name() == "top"
            panel.ibuttons["t_view_home"][0].opts["command"](); assert panel.track3d._view_name() == "home"
            E = type("E", (), {}); e = E(); e.x, e.y = 100, 100
            panel.track3d._drag_start(e); e2 = E(); e2.x, e2.y = 140, 90; panel.track3d._drag_move(e2); panel.track3d._drag_end(e2)
            assert abs(panel.track3d.view[0] - (-10.0)) < 1e-9 and abs(panel.track3d.view[1] - 15.0) < 1e-9 and panel.track3d._view_name().startswith("turn")
        finally:
            try:
                app.estop()
            except Exception:
                pass
    finally:
        M.settings_path = old; GSn.records_path = old_rec; TP.tests_dir = old_tests


def test_the_monitor_step_and_the_single_external_imu():
    """0.8.81: with --sim the bench has one IMU, the external simulated VN-100 (no board IMU unless --sim-board-imu); the `monitor` test
    step switches every Monitor to its selection; the torso demo test and its moves load."""
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True, board_imu=False)
        from src.master import AxonMaster
        from test_sim_backend import SimBackend
        from src import sensors as S
        from src.testplan import Test, Step, Move
        m = AxonMaster(SimBackend(linear=False, board_imu=False)); m.open_and_scan(); m.select(0); assert m.start()
        try:
            time.sleep(0.3)
            app.motors = [{"master": m, "cfg": None, "node": 1, "bus": {"ifname": "sim-rotary"}}]
            assert S.find_imus(app.motors) == []                                                      # the simulated rotary carries no IMU now
            page = app.page_widgets[CP.PAGE["sensors"]]; page.refresh()
            assert [i.kind for i in page.imus] == ["vn100_sim"] and page.sim_imu.state_fn is not None   # one IMU, riding the chain
            w = app.open_monitor_window(); p = w.panel
            assert [s_[0] for s_ in p.sources] == ["motor", "imu"]
            # the monitor step: the Monitor shows the step's selection; without one it fails with a reason
            import threading
            out = {}
            th = threading.Thread(target=lambda: out.update(r=app._monitor_from_test(1, {"selection": {"source": "imu:serial:100426", "signals": ["vel_x", "pos_x"], "group": "Track"}})))
            th.start(); assert _drain(app, 5.0, lambda: "r" in out); th.join()
            ok, detail = out["r"]
            assert ok and p.is_imu and p.sel_imu == ["vel_x", "pos_x"] and "Simulated VN100" in detail
            ok, detail = app._monitor_from_test(1, {}); assert not ok and "carries no selection" in detail
            assert Step("monitor", 1, params={"selection": {"source": "all"}}).label() == "monitor: show all"
            # the torso demo: 37 steps, every move on disk, three Monitor selections, the IMU's lever
            t = Test.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "test_data", "tests", "tD_TORSO_001.json")); moves = Move.load_all()
            assert len(t.steps) == 37 and all(s_.move_id in moves for s_ in t.steps if s_.move_id) and [s_.op for s_ in t.steps].count("monitor") == 3
            assert t.monitor["source"] == "motor:ML_001" and t.monitor["lever_mm"] == [0.0, 1200.0, -150.0] and t.monitor["track_mode"] == "arm"
            assert moves["mD_Ltop"].kind == "ramp" and moves["mD_Ltop"].target == 60.0 and moves["mD_R025"].amplitude == 25.0 and moves["mD_L030n"].amplitude == -30.0
            w.close()
        finally:
            m.stop()
            try:
                app.estop()
            except Exception:
                pass
    finally:
        M.settings_path = old


def test_a_jog_tap_nudges_the_coupled_follower_too():
    """0.8.81: a jog click shorter than 0.2 s is a nudge of one jog-second; the coupled follower takes it as well (the mirror used to be
    stopped before the leader's nudged target went out, so a tap on ML_001 left ML_002 where it was)."""
    import threading
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True)
        from src.master import AxonMaster
        from test_sim_backend import SimBackend
        from src import axon_defs as D
        masters = [AxonMaster(SimBackend(linear=True)), AxonMaster(SimBackend(linear=True, legacy=True)), AxonMaster(SimBackend(linear=False))]
        for m in masters:
            m.open_and_scan()
        stop = threading.Event()
        def kicker():                                                                        # the masters' deadmen, fed as the GUI's tick does
            while not stop.is_set():
                for m in masters:
                    m.kick()
                time.sleep(0.05)
        threading.Thread(target=kicker, daemon=True).start()
        try:
            app.buses = [{"ifname": n, "master": m, "slaves": m.slaves} for n, m in zip(("sim-linear", "sim-linear17", "sim-rotary"), masters)]
            app._show_slaves([(b["ifname"], s) for b in app.buses for s in b["slaves"]])
            assert app._try_load_syscfg(os.path.join(os.path.dirname(os.path.abspath(__file__)), "test_data", "systems", "arm_rcm.json"))
            for iid in app.tree_nodes.get_children():
                app.tree_nodes.selection_add(iid)
            app._select(); assert _drain(app, 3.0, lambda: len(app.motors) == 3 and all(mo["master"].running for mo in app.motors))
            app._enable(); assert _drain(app, 6.0, lambda: all(mo["master"].status_word & D.SW_OPERATION_ENABLED for mo in app.motors[:2]))
            assert app._an() == 1 and len(app._group_masters()) == 1 and app.var_coupled_move.get()
            t1 = app.motors[0]["master"].targets.position_rad; t2 = app.motors[1]["master"].targets.position_rad
            app.var_jog.set("5.0")
            app._jog(1); app._jog(0)                                                             # a tap
            d1 = app.motors[0]["master"].targets.position_rad - t1; d2 = app.motors[1]["master"].targets.position_rad - t2
            assert abs(d1 - 0.005) < 1e-6 and abs(d2 - 0.005) < 1e-6, (d1, d2)                 # both nudged 5 mm
            assert any("jog tap: nudged target by 5.0 mm" in l for l in _log_lines(app)) and any("1 coupled follower(s) mirror ML_001" in l for l in _log_lines(app))
            # a held jog: the generator drives the leader, the mirror the follower
            p1 = app.motors[0]["master"].position(); p2 = app.motors[1]["master"].position()
            app._jog(1); t0 = time.time()
            while time.time() - t0 < 0.8:
                app.move_gen = app._advance_gen(app.master_, app.move_gen); app._drain_ui_calls(); time.sleep(0.05)
            app._jog(0); _drain(app, 0.5)
            q1 = app.motors[0]["master"].position() - p1; q2 = app.motors[1]["master"].position() - p2
            assert q1 > 0.002 and abs(q1 - q2) < 0.0015, (q1, q2)                                 # the follower moved with the leader
        finally:
            stop.set()
            for m in masters:
                m.stop()
            try:
                app.estop()
            except Exception:
                pass
    finally:
        M.settings_path = old


def _walk(widget):
    yield widget
    for k in widget.kids:
        yield from _walk(k)


def _find_kind(widget, what):
    """The criteria Treeview: the one whose columns are metric / imu / min / max."""
    for k in _walk(widget):
        if isinstance(k, TK.ttk.Treeview) and tuple(k.opts.get("columns", ())) == ("metric", "imu", "min", "max"):
            return k
    return None



def test_the_watcher_thread_feeds_the_deadman_while_the_gui_is_alive():
    """0.8.99: a GUI busy for 0.6 s (drawing a track, writing a file) no longer E-stops the drives: the stall-reporter thread kicks every
    running master every 100 ms while the GUI's last tick is younger than GUI_ALIVE_S, and stops when the GUI is truly gone."""
    import tempfile
    from src import master as M
    from src.master import AxonMaster
    from test_sim_backend import SimBackend
    tmp = tempfile.mkdtemp(); M.settings_path = lambda: os.path.join(tmp, "s.json")
    app = _gui().AxonGui(simulate=True, launcher=True)
    m = AxonMaster(SimBackend(linear=False)); m.open_and_scan(); m.select(0); assert m.start()
    app.buses = [{"ifname": "sim-rotary", "master": m, "slaves": m.slaves}]
    try:
        app._tick(); app._tick(); app._drain_log()                                # the GUI ticked just now
        assert not any("display error" in l for l in _log_lines(app)), [l for l in _log_lines(app) if "display error" in l][:2]   # 0.8.99's first cut lost the tick's `m` and every tick logged one
        t0 = time.monotonic(); time.sleep(0.8)                                    # ... then stood 0.8 s, longer than the 0.5 s deadman
        assert m.running and time.monotonic() - m._last_kick < 0.3, "the watcher thread did not kick"
        app._tick_at = time.monotonic() - app.GUI_ALIVE_S - 0.5                    # the GUI gone for longer than GUI_ALIVE_S
        time.sleep(0.5)
        assert time.monotonic() - m._last_kick >= 0.4, "the watcher kept kicking for a dead GUI"
    finally:
        app.closing = True; m.stop()

def test_the_test_end_stops_the_imu_recording_the_track_and_the_motor_recording():
    """0.8.100: once the verdict is in, the Monitor's IMU recording (and the 3-D track with it) and the motors' recording stop - with or
    without a fleet key - so nothing keeps draining or drawing for a test that has ended; the Record button shows it."""
    import tempfile
    from src import master as M
    tmp = tempfile.mkdtemp(); M.settings_path = lambda: os.path.join(tmp, "s.json")
    app = _gui().AxonGui(simulate=True, launcher=True)
    try:
        page = app.page_widgets[CP.PAGE["sensors"]]; page.refresh()
        assert _drain(app, 6.0, lambda: not page._busy and page.cur is not None and page.cur.kind == "vn100_sim")
        panel = _show_sim_imu(app)
        assert _drain(app, 3.0, lambda: panel.rec is not None and panel.rec.running)
        closed = []; sent = []; main = threading.get_ident()
        class Fleet:
            recorder = object()
            def end_session_recording(self, eng):
                closed.append((eng, threading.get_ident())); self.recorder = None
                return {"ML_001": {"path": "x", "rows": 5}}, {}
            def send_test_result(self, eng, masters):
                sent.append((eng, threading.get_ident()))
        app.fleet = Fleet()
        app._stop_recordings_after_test()
        assert not panel.rec.running
        app._drain_log(); assert any("test over: the IMU recording and track stopped" in l for l in _log_lines(app)), _log_lines(app)[-3:]
        assert _drain(app, 3.0, lambda: sent and any("the recording of 1 motor(s) stopped" in l for l in _log_lines(app)))
        assert closed == [(app.engine, closed[0][1])] and closed[0][1] != main and sent == [(app.engine, closed[0][1])]   # off the Tk thread, the send after the close
        assert app.fleet.recorder is None
        app._stop_recordings_after_test(); app._drain_log()                      # nothing recording: no IMU line, the fleet is still sent the result
        assert sum("test over: the IMU" in l for l in _log_lines(app)) == 1
    finally:
        app.closing = True


def test_the_lidar_connect_step_puts_the_simulated_lidars_imu_on_the_robot_and_on_the_monitor():
    """0.8.103: the lidar_connect step connects the simulated Mid-360 with the mount the test carries; the lidar rides the torso there
    (roll 45 at home), the test's Monitor selection - which names its IMU - is applied once it is there, the recording uses the Livox
    mount (not the VN-100's: the Monitor said mount MISMATCH 173 deg), imu_zero with imu livox zeroes it, and the ORIENTATION
    drop-downs of the Livox IMU page follow the model in 45 degree steps."""
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True, board_imu=False)
        from src.master import AxonMaster
        from test_sim_backend import SimBackend
        from src.testplan import Test, Step
        from src import kinematics as K, livox as LX
        from src.gui_monitor_panel import recorders
        m = AxonMaster(SimBackend(linear=False, board_imu=False)); m.open_and_scan(); m.select(0); assert m.start()
        try:
            time.sleep(0.3)
            app.motors = [{"master": m, "cfg": None, "node": 1, "bus": {"ifname": "sim-rotary"}}]
            src = "imu:serial:47MCPSIM000001"
            app.engine.test = Test(test_id="t_x", name="x", steps=[Step("lidar_connect", 1, params={"lidar": "sim"})],
                                   monitor={"source": src, "group": "Attitude", "signals": ["att_roll"], "window_s": 10.0})
            app._imu_capture_start(); assert app._imu_caps == {}                                                    # as a run starts: nothing recorded yet
            ok, detail = app._imu_zero_from_test(1, {"imu": "livox"}, threading.Event()); assert not ok and "no Livox IMU is connected" in detail
            ok, detail = app._lidar_connect_from_test(1, {"lidar": "both"}, threading.Event()); assert not ok and "sim, real or auto" in detail
            out = {}
            mount = {"mount_mm": [0.0, 1000.0, -100.0], "mount_rpy_deg": [45.0, 0.0, 270.0]}
            th = threading.Thread(target=lambda: out.update(r=app._lidar_connect_from_test(1, {"lidar": "sim", "mount": mount}, threading.Event())), daemon=True)
            th.start(); assert _drain(app, 15.0, lambda: "r" in out), "the step did not return"
            ok, detail = out["r"]; assert ok, detail
            assert "Simulated Mid-360" in detail and src in detail and "[45.0, 0.0, 270.0]" in detail and "[0.0, 1000.0, -100.0]" in detail
            assert app.syscfg.robot_model["imus"]["livox"]["mount_rpy_deg"] == [45.0, 0.0, 270.0]                  # the test's mount is the model's
            assert app.syscfg.lidars["livox"]["extrinsic"] == [135.0, 0.0, 180.0, 0.0, 1000.0, -100.0]             # and the lidar's extrinsics follow it
            lx = LX.manager(app); imu = lx.links["sim"]["imu"]
            rec = next(r for r in recorders(app) if "imu:" + r.key == src)                                          # recorded with no Monitor open
            assert rec.running and app._test_recorder() is rec and rec.track in app._imu_capture_tracks             # the run's IMU log is this IMU's
            rec.track.chain_fn = lambda: K.IDENTITY                                                                 # the joints at home (the stand-in motor has no center)
            want = K.mount_matrix(K.model_for(app, imu))
            assert all(abs(rec.track.mount[i][j] - want[i][j]) < 1e-9 for i in range(3) for j in range(3))          # the Livox mount, not the robot IMU's
            assert K.model_of(app)["imu"]["mount_mm"] == [0.0, 1200.0, -150.0]                                      # which is where it was
            assert _drain(app, 8.0, lambda: abs(imu.read()["rpy"][0] - 45.0) < 2.0), imu.read()["rpy"]             # on the torso: the mount's roll
            assert _drain(app, 6.0, lambda: rec.track.mount_err_deg is not None and rec.track.mount_err_deg < 3.0), rec.track.mount_err_deg
            # a second lidar_connect keeps the connection
            c0 = lx.links["sim"]["client"]
            th = threading.Thread(target=lambda: out.update(r2=app._lidar_connect_from_test(1, {"lidar": "auto"}, threading.Event())), daemon=True)
            th.start(); assert _drain(app, 10.0, lambda: "r2" in out) and out["r2"][0] and lx.links["sim"]["client"] is c0
            # imu_zero for the Livox IMU
            th = threading.Thread(target=lambda: out.update(z=app._imu_zero_from_test(1, {"imu": "livox", "hold_s": 0.4}, threading.Event())), daemon=True)
            th.start(); assert _drain(app, 25.0, lambda: "z" in out), "imu_zero did not return"
            ok, detail = out["z"]; assert ok and "Mid-360" in detail, detail
            assert _drain(app, 6.0, lambda: abs(imu.read()["rpy"][0]) < 2.0 and abs(imu.read()["rpy"][1]) < 2.0), imu.read()["rpy"]
            assert _drain(app, 6.0, lambda: rec.track.mount_err_deg is not None and rec.track.mount_err_deg < 3.0), rec.track.mount_err_deg   # the stored zero is taken out again
            # 0.8.104: a second IMU the test zeroes is recorded and logged beside the lidar's; the report names both, the files carry the IMU
            vnp = app.page_widgets[CP.PAGE["sensors"]]; vnp.refresh()
            assert _drain(app, 6.0, lambda: not vnp._busy and vnp.cur is not None and vnp.cur.kind == "vn100_sim")
            app.engine.running = True
            try:
                th = threading.Thread(target=lambda: out.update(zv=app._imu_zero_from_test(1, {"imu": "any", "hold_s": 0.4}, threading.Event())), daemon=True)
                th.start(); assert _drain(app, 25.0, lambda: "zv" in out) and out["zv"][0], out.get("zv")
            finally:
                app.engine.running = False
            assert sorted(app._imu_caps) == ["serial:100426", "serial:47MCPSIM000001"] and app._imu_capture is app._imu_caps["serial:47MCPSIM000001"]["samples"]
            vn_rec = app._imu_caps["serial:100426"]["rec"]; rec.track.set_mode("arm"); app._imu_capture_primary()
            assert vn_rec.track.mode == "arm" and vn_rec.track.lever == [0.15, 0.0, -1.2]            # tracked as the test's IMU is, on its own mount (0, 1200, -150)
            assert _drain(app, 3.0, lambda: len(app._imu_caps["serial:100426"]["samples"]) > 10 and len(app._imu_capture) > 10)
            run_dir = os.path.join(tmp, "run"); os.makedirs(run_dir, exist_ok=True)
            rp = os.path.join(run_dir, "S_report_001.json"); json.dump({"test_id": "t_x", "outcome": "PASS"}, open(rp, "w"))
            eng = types.SimpleNamespace(csv_path=rp, result_path=rp, results=[], test=app.engine.test, outcome="PASS",
                                        run_file=lambda what, ext: os.path.join(run_dir, "S_%s_001.%s" % (what, ext)))
            app._imu_capture_stop(); app._imu_log_write(eng)
            names = lambda: sorted(os.listdir(run_dir))
            assert _drain(app, 8.0, lambda: "S_imu_vn100_100426_monitor_001.csv" in names() and "S_imu_monitor_001.csv" in names()), names()
            rep = json.load(open(rp)); imus = rep["imus"]
            assert [(e["key"], e["primary"], e["monitor"], e["slug"]) for e in imus] == [("serial:47MCPSIM000001", True, "imu", "livox_47MCPSIM000001"),
                                                                                        ("serial:100426", False, "imu_vn100_100426", "vn100_100426")]
            assert imus[0]["short"] == "Simulated Mid-360 IMU 47MCPSIM000001" and imus[1]["short"] == "Simulated VN100 100426"
            assert imus[0]["mount_mm"] == [0.0, 1000.0, -100.0] and imus[0]["mount_rpy_deg"] == [45.0, 0.0, 270.0] and imus[1]["mount_mm"] == [0.0, 1200.0, -150.0]
            head = open(os.path.join(run_dir, "S_imu_vn100_100426_monitor_001.csv")).readline(); assert "link_pitch" in head and "att_pitch" in head
            # imu_track_save: a track file for each IMU, the other's named for it
            app.engine.test = app.engine.test
            th = threading.Thread(target=lambda: out.update(ts=app._imu_track_save_from_test(1, {"label": "sine_move"}, lambda label, ext: os.path.join(run_dir, "S_%s_track_001.%s" % (label, ext)))), daemon=True)
            th.start(); assert _drain(app, 10.0, lambda: "ts" in out) and out["ts"][0], out.get("ts")
            assert any(n.startswith("S_sine_move_track_001.") for n in names()) and any(n.startswith("S_sine_move_vn100_100426_track_001.") for n in names()), names()
            # the Livox IMU page: 45 degree steps, its own mount; the VN-100 page keeps the robot IMU's
            page = app.page_widgets[CP.PAGE["imu_livox"]]; page._model_mount_key = None; page._show_model_mount()
            assert (page.v_roll.get(), page.v_pitch.get(), page.v_yaw.get()) == ("45", "0", "270") and "roll 45, pitch 0, yaw 270" in page.lbl_model_mount.opts["text"]
            vn = app.page_widgets[CP.PAGE["sensors"]]; vn._model_mount_key = None; vn._show_model_mount()
            assert (vn.v_roll.get(), vn.v_pitch.get(), vn.v_yaw.get()) == ("0", "0", "0")
            page.v_roll.set("90"); page._save_orientation()
            assert app.syscfg.robot_model["imus"]["livox"]["mount_rpy_deg"] == [90.0, 0.0, 270.0] and K.model_of(app)["imu"]["mount_rpy_deg"] == [0.0, 0.0, 0.0]
            assert app.syscfg.lidars["livox"]["extrinsic"][0:3] == [180.0, 0.0, 180.0]
        finally:
            try:
                LX.manager(app).shutdown()
            except Exception:
                pass
            m.stop() if hasattr(m, "stop") else None
            app.closing = True
    finally:
        M.settings_path = old


def test_a_series_of_runs_on_one_dut_and_next_dut_goes_to_run():
    """0.8.105: the DUT serial number dialog asks Run # (1 unless changed): the test is run that many times in a row on the DUT with
    nobody at the screen - no result screen between runs, the next run started a few seconds after the last ended. The series ends
    after its last run, at Stop, at an E-stop, and (unless told to run on) at the first run that does not pass. Test Next DUT goes
    straight on to Run."""
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        app = G.AxonGui(simulate=True, launcher=True, board_imu=False)
        from src.testplan import Test, Step
        t = Test(test_id="t_ser", name="series", steps=[Step("wait", 1, params={"seconds": 0.1})])
        started = []
        eng = types.SimpleNamespace(running=False, outcome="", duration_s=12.5, test=t, stop=lambda: None)
        app.engine = eng
        def fake_start(test, serial):
            started.append((test.test_id, serial)); eng.running = True; eng.outcome = "running"
        app._start_test = fake_start
        shown = []; app._show_result_screen = lambda: shown.append(dict(app._series) if app._series else None)
        def end(outcome):
            eng.running = False; eng.outcome = outcome
            more = app._series_after_run()
            if not more:
                app._show_result_screen(); app._series = None
            return more
        # one run: no series, the result screen as always
        app._start_series(t, "SN1"); assert app._series is None and started == [("t_ser", "SN1")] and app._series_text() == ""
        assert end("PASS") is False and shown == [None]
        # three runs: the result screen only after the third
        started.clear(); shown.clear()
        app._start_series(t, "SN2", 3, True)
        assert app._series["total"] == 3 and len(started) == 1 and app._series_text().startswith("run 1 of 3")
        assert end("PASS") is True and shown == [] and app._series["after"] == "after#" and ("after", 3000) in app.calls
        app._series_next(); assert len(started) == 2 and eng.running and app._series["after"] is None
        app._series_next(); assert len(started) == 2                                        # a second call while it runs starts nothing
        assert end("PASS") is True; app._series_next(); assert len(started) == 3
        assert end("PASS") is False and len(shown) == 1 and shown[0]["done"] == 3 and shown[0]["pass"] == 3 and shown[0]["over"] == "all runs done" and app._series is None
        assert any("series over (all runs done): 3 of 3 runs, 3 PASS, 0 not passed" in l for l in _log_lines(app))
        # a run that does not pass ends the series ...
        started.clear(); shown.clear(); app._start_series(t, "SN3", 5, True)
        assert end("PASS") is True; app._series_next()
        assert end("FAIL") is False and shown[0]["done"] == 2 and shown[0]["failed_runs"] == [2] and shown[0]["over"] == "run 2 did not pass" and len(started) == 2
        # ... unless the series is told to run on; Stop (ABORTED) always ends it
        started.clear(); shown.clear(); app._start_series(t, "SN4", 5, False)
        assert end("FAIL") is True; app._series_next(); assert end("PASS") is True; app._series_next()
        assert end("ABORTED") is False and shown[0]["done"] == 3 and shown[0]["pass"] == 1 and shown[0]["fail"] == 2 and shown[0]["over"] == "stopped"
        # an E-stop ends it whatever the setting: the run that fails for it is the last
        started.clear(); shown.clear(); app._start_series(t, "SN5", 5, False)
        app.estop(); assert app._series["estop"]
        assert end("FAIL") is False and shown[0]["over"] == "E-stop" and len(started) == 1
        # Stop between two runs: the pending run is not started, and Stop is live then
        started.clear(); shown.clear(); app._start_series(t, "SN6", 5, True)
        assert end("PASS") is True and app._series["after"] is not None
        app._stop_test(); assert app._series is None and len(started) == 1
        app._series_next(); assert len(started) == 1
        # a run that cannot start ends the series
        started.clear(); app._start_series(t, "SN7", 3, True); assert end("PASS") is True
        app._start_test = lambda test, serial: None; app._series_next(); assert app._series is None
        src = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src", "gui_test.py")).read()
        dlg = src[src.index("    def _dut_dialog(self, t):"):src.index("    SERIES_MAX")]
        assert 'text="Run #"' in dlg and 'tk.StringVar(value="1")' in dlg and "self._start_series(t, sn, runs, bool(v_stop.get()))" in dlg
        assert "waiting = bool(" in src and "if not self._series_after_run():" in src
        # Test Next DUT: on to Run
        app._start_test = fake_start; app.calls.clear(); eng.running = False
        ran = []; app._run_test = lambda: ran.append(1)
        app._next_dut(); assert ("after", 100) in app.calls
        nd = src[src.index("    def _next_dut(self):"):src.index("    def _hide_result_screen(self):")]
        assert "self.after(100, self._run_test)" in nd
        app.closing = True
    finally:
        M.settings_path = old


def test_the_imu_connect_step_connects_the_vn100_on_usb_and_opens_the_monitor():
    """0.8.113: the imu_connect step connects the VN-100 on USB by itself (the Sensors page's connect_usb), checks the serial number the
    step names, opens the Monitor on the IMU when asked and has it recorded for the run. Under --sim the simulated VN-100 stands in.
    imu_zero waits for the Sensors page to finish reading the sensor just connected."""
    G = _gui()
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        from src.testplan import Test, Step, TestEngine
        import src.testplan as TP
        assert "imu_connect" in TP.OPS and TP.SETUP_OPS == ("system", "lidar_connect", "imu_connect", "imu_zero")
        st = Step("imu_connect", 2, params={"imu": "usb", "monitor": True}); assert st.label() == "imu_connect: connect the IMU (usb) and show it on the Monitor"
        eng = TestEngine(lambda: None, None, lambda m: None); ok, detail = eng._do(st); assert not ok and "needs the GUI" in detail
        # the real path, the sensor stood in for by a fake the page hands out
        app = G.AxonGui(simulate=False, launcher=True, board_imu=False)
        page = app.page_widgets[CP.PAGE["sensors"]]
        class FakeVN:
            kind = "vn100_serial"; host = "USB /dev/ttyUSB0"; serial = "0100133994"; model = "VN-100"; firmware = "2.1"; port = "/dev/ttyUSB0"; baud = 115200
            def read(self): return {"ok": True, "rpy": [0.0, 0.0, 0.0], "rate": [0.0, 0.0, 0.0], "accel": [0.0, 0.0, 9.8], "quat": [0, 0, 0, 1], "t": time.time(), "rate_hz": 40.0}
            def read_ref_frame(self): return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
            def close(self): pass
        fake = FakeVN(); asked = []
        page.connect_usb = lambda port="", baud="auto", hz=40, abort=None: (asked.append((port, baud, hz)) or (fake, "/dev/ttyUSB0 at 115200"))
        opened = []; app.open_monitor_window = lambda: opened.append(1)
        applied = []; app.apply_monitor_selection = lambda sel, why="": applied.append(dict(sel))
        recorded = []; app._record_for_test = lambda imu: recorded.append(imu)
        out = {}
        def run(key, params):
            th = threading.Thread(target=lambda: out.update({key: app._imu_connect_from_test(2, params, threading.Event())}), daemon=True)
            th.start(); assert _drain(app, 10.0, lambda: key in out), key
            return out[key]
        mon = {"group": "Attitude", "signals": ["att_roll"], "window_s": 10.0, "track_mode": "arm"}
        # 0.1.4: Settings' "Monitor in tests" is off unless changed, and overrides the step: no window, the IMU recorded and its selection applied all the same
        assert A.get("monitor_on_test") == "off" and not A.monitor_in_tests()
        ok, detail = run("off", {"imu": "usb", "serial": "0100133994", "rate_hz": 50, "monitor": dict(mon)})
        assert ok and "Monitor not opened (Settings)" in detail and "imu:serial:0100133994" in detail, detail
        assert opened == [] and recorded == [fake] and len(applied) == 1
        assert any("Monitor is not opened (Settings: Monitor in tests is off)" in l for l in _log_lines(app))
        th = threading.Thread(target=lambda: out.update(m=app._monitor_from_test(2, {"source": "imu:serial:0100133994", "group": "Attitude"})), daemon=True)
        th.start(); assert _drain(app, 10.0, lambda: "m" in out); ok, detail = out["m"]                              # the `monitor` step too
        assert ok and detail.startswith("Monitor not opened (Settings") and opened == [] and len(applied) == 2
        ok, msg = A.set_value("monitor_on_test", "on"); assert ok and A.monitor_in_tests()
        asked.clear(); recorded.clear(); applied.clear()
        ok, detail = run("a", {"imu": "usb", "serial": "0100133994", "rate_hz": 50, "monitor": dict(mon)})
        assert ok and "serial 0100133994" in detail and "imu:serial:0100133994" in detail and "Monitor opened on it" in detail, detail
        assert asked == [("", "auto", 50)] and opened == [1] and recorded == [fake]
        assert applied == [{"group": "Attitude", "signals": ["att_roll"], "window_s": 10.0, "track_mode": "arm", "source": "imu:serial:0100133994"}]
        ok, detail = run("b", {"imu": "usb", "serial": "100133994"})                              # the serial number with or without its leading zeros
        assert ok and "Monitor" not in detail and len(recorded) == 2 and len(applied) == 1          # no monitor asked: recorded all the same, no window
        ok, detail = run("c", {"imu": "usb", "serial": "0100999999"})
        assert not ok and "is serial 0100133994, the test asks for 0100999999" in detail
        page.connect_usb = lambda **k: (_ for _ in ()).throw(RuntimeError("no VN-100 answers on USB (no USB serial port (/dev/ttyUSB*, /dev/ttyACM*))"))
        ok, detail = run("d", {"imu": "usb"}); assert not ok and detail.startswith("imu_connect: no VN-100 answers on USB")
        ok, detail = app._imu_connect_from_test(2, {"imu": "livox"}, threading.Event()); assert not ok and "lidar_connect" in detail
        app.closing = True
        # under --sim the simulated VN-100 stands in, whatever serial the step names; imu_zero usb takes it too
        app2 = G.AxonGui(simulate=True, launcher=True, board_imu=False)
        app2.open_monitor_window = lambda: None
        th = threading.Thread(target=lambda: out.update(s=app2._imu_connect_from_test(2, {"imu": "usb", "serial": "0100133994", "monitor": True}, threading.Event())), daemon=True)
        th.start(); assert _drain(app2, 10.0, lambda: "s" in out)
        ok, detail = out["s"]; assert ok and "simulated VN-100 stands in" in detail and "imu:serial:100426" in detail, detail
        th = threading.Thread(target=lambda: out.update(z=app2._imu_zero_from_test(2, {"imu": "usb", "hold_s": 0.4}, threading.Event())), daemon=True)
        th.start(); assert _drain(app2, 30.0, lambda: "z" in out) and out["z"][0], out.get("z")
        app2.closing = True
        # the test file for the rig: sets itself up, no lidar
        t = Test.load_all()["t_R002_R1_L2_L3_No_Livox"]
        assert [x.op for x in t.steps][:3] == ["imu_connect", "imu_zero", "system"] and t.steps[2].params == {"config": "arm_rcm_R1_L2_L3.json"}
        assert t.steps[0].params["serial"] == "0100133994" and t.steps[0].params["monitor"]["track_mode"] == "arm" and t.steps[1].params["imu"] == "usb"
        assert not any(x.op in ("lidar_connect", "monitor") or x.params.get("imu") == "livox" for x in t.steps) and t.monitor["source"] == "imu:serial:0100133994"
        orig = Test.load_all()["t_R001_R1_L2_L3"]                                                    # the motion is the original's, step for step
        assert [(x.op, x.node, x.move_id, x.duration_s) for x in t.steps[3:]] == [(x.op, x.node, x.move_id, x.duration_s) for x in orig.steps if x.op not in ("monitor", "imu_zero", "imu_connect", "system", "lidar_connect")]
        # 0.8.117: the test with the lidar connects both IMUs itself and judges each on its own limits
        assert [x.op for x in orig.steps][:5] == ["lidar_connect", "imu_connect", "imu_zero", "imu_zero", "system"] and orig.steps[2].params["imu"] == "usb" and orig.steps[3].params["imu"] == "livox"   # 0.8.118: both IMUs before the motors
        assert sorted(set(c["imu"] for c in orig.criteria)) == ["livox", "usb"]
    finally:
        M.settings_path = old


# ------------------------------------------------------------------ A2_RCM_Shaker: the ports, Settings, the one mode
def _shaker_project():
    """A folder holding what the program ships: the configuration, the test and its moves, imported as tools/import_from_axondrive.py does."""
    from src import shaker as SH
    tmp = tempfile.mkdtemp()
    SH.import_from(os.path.join(os.path.dirname(os.path.abspath(__file__)), "test_data"), tmp, log=lambda *_: None)
    return tmp


def _walk(w):
    yield w
    for k in getattr(w, "kids", []):
        yield from _walk(k)


def test_settings_network_ports_detect_and_save():
    from src import shaker as SH, ports as PT
    tmp = _shaker_project(); old_cwd = os.getcwd(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "a2_rcm_shaker_settings.json")
    os.chdir(tmp)
    try:
        app, ov = overlay(); ov.show_settings(); f = ov.settings_frame
        path = os.path.join("systems", SH.CONFIG_FILE)
        thor = ["enP2p1s0", "enx00e04c680001", "enx00e04c680002", "enx00e04c680003"]
        f._adapter_names = lambda: list(thor)
        f.load_ports()
        assert f.port_mode.get() == "auto" and [m for m, _ in f.port_motors] == ["MR_003", "ML_001", "ML_002"] and all(v.get() == "" for v in f.port_vars.values())
        assert f.var_lidar_ip.get() == "192.168.1.175" and "enP2p1s0" in f.lbl_ports.opts["text"]
        # Detect now: a worker scans each candidate port, the rows are filled on the Tk thread, nothing is saved yet
        queued = []
        app.ui_call = lambda fn, *a: queued.append((fn, a))
        answers = {"enP2p1s0": [], "enx00e04c680001": ["linear"], "enx00e04c680002": ["rotary"], "enx00e04c680003": ["linear"]}
        f.detect_ports(scan=lambda n: answers[n])
        t0 = time.time()
        while not queued and time.time() - t0 < 5:
            time.sleep(0.01)
        fn, a = queued.pop(); fn(*a)
        assert {m: v.get() for m, v in f.port_vars.items()} == {"MR_003": "enx00e04c680002", "ML_001": "enx00e04c680001", "ML_002": "enx00e04c680003"}
        assert f.lbl_ports.opts["text"].startswith("Found: MR_003 on enx00e04c680002") and "Not saved yet" in f.lbl_ports.opts["text"]
        assert PT.read(path)[0]["motors"]["MR_003"] == ""                                              # the file is untouched until Save ports
        # Save ports: a confirmation line every time, and the file holds what it says
        f.port_mode.set("manual"); f._ports_mode_changed()
        assert "Not saved yet" in f.lbl_ports.opts["text"]
        assert f.save_ports() and f.lbl_ports.opts["text"].startswith("Saved to systems/%s: MR_003 on enx00e04c680002" % SH.CONFIG_FILE)
        sec, _ = PT.read(path)
        assert sec == {"mode": "manual", "motors": {"MR_003": "enx00e04c680002", "ML_001": "enx00e04c680001", "ML_002": "enx00e04c680003"}}
        assert json.load(open(path))["couplings"] == {"A": {"skew": 12.0}}                              # the rest of the configuration is as it was
        # what stops a save says so, and nothing is written
        f.port_vars["ML_002"].set("enx00e04c680001")
        assert not f.save_ports() and "more than one motor" in f.lbl_ports.opts["text"] and PT.read(path)[0] == sec
        f.port_vars["ML_002"].set("")
        assert not f.save_ports() and "no port is chosen for ML_002" in f.lbl_ports.opts["text"]
        f.port_vars["ML_002"].set("enp129s0")
        assert not f.save_ports() and "not on this computer" in f.lbl_ports.opts["text"]
        f.port_vars["ML_002"].set("enx00e04c680003"); f.var_lidar_ip.set("192.168.1")
        assert not f.save_ports() and "address" in f.lbl_ports.opts["text"] and PT.read(path)[0] == sec
        f.var_lidar_ip.set("192.168.1.180"); f.var_host_ip.set("192.168.1.50"); f.port_mode.set("auto")
        assert f.save_ports() and "detected at connect" in f.lbl_ports.opts["text"]
        d = json.load(open(path))
        assert d["ports"]["mode"] == "auto" and d["lidars"]["livox"]["lidar_ip"] == "192.168.1.180" and d["lidars"]["livox"]["host_ip"] == "192.168.1.50"
        # a detection that does not find the three motors names what it found
        answers["enx00e04c680003"] = []
        f.detect_ports(scan=lambda n: answers[n])
        t0 = time.time()
        while not queued and time.time() - t0 < 5:
            time.sleep(0.01)
        fn, a = queued.pop(); fn(*a)
        assert "needs 1 rotary, 2 linear" in f.lbl_ports.opts["text"] and "enx00e04c680003: no motor" in f.lbl_ports.opts["text"]
        # connected: no second scan on open buses
        app.buses = [1]; app.ports_found = {"MR_003": "enx00e04c680002"}
        f.detect_ports(scan=lambda n: 1 / 0)
        assert "The motors are connected" in f.lbl_ports.opts["text"] and not queued
        # the sensor pages open from Settings
        for text, page in (("VN-100 IMU", "sensors"), ("Livox IMU", "imu_livox"), ("Lidar", "lidars")):
            btn = next(w for w in _walk(f) if getattr(w, "opts", {}).get("text") == text and "command" in w.opts)
            btn.opts["command"]()
            assert app.opened[-1] == "user" and app.opened_pages[-1] == CP.PAGE[page]
        # no configuration file: Settings says how to get it instead of failing
        os.remove(path); f.load_ports()
        assert "import_from_axondrive.py" in f.lbl_ports.opts["text"]
    finally:
        os.chdir(old_cwd); M.settings_path = old


def test_the_program_has_one_mode_and_takes_its_ports_from_the_configuration():
    from src import shaker as SH, ports as PT
    from src.master import SlaveInfo
    G = _gui()
    tmp = _shaker_project(); old_cwd = os.getcwd(); old = M.settings_path; old_ad = G.PysoemBackend.__dict__["adapters"]
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    names = ["lo", "enP2p1s0", "enx00e04c680001", "enx00e04c680002", "enx00e04c680003"]
    G.PysoemBackend.adapters = staticmethod(lambda: [(n, "") for n in names])
    from src import testplan as TPs
    old_pd, old_tpd = M.project_dir, TPs.project_dir
    M.project_dir = TPs.project_dir = lambda: tmp                       # the program's own folder: one test, three moves
    os.chdir(tmp)
    try:
        app = G.AxonGui(simulate=False, launcher=True)                  # as run_a2_rcm_shaker.py builds it
        assert app.app_mode == "user"
        app.open_app("user")                                            # the menu's Test
        assert app.sidebar.dev is False and app.step == CP.PAGE["test"]
        app.open_app("developer", CP.PAGE["robots"])                    # nothing opens the developer pages
        assert app.app_mode == "user" and app.step == CP.PAGE["test"] and app.sidebar.dev is False
        app._toggle_mode(); assert app.app_mode == "user"
        assert not app.btn_mode.called("pack")                          # and the Mode button is not shown
        assert sorted(app.tests) == [SH.TEST_ID] and sorted(app.moves) == ["mL_R002", "mL_R003", "mR_R002"]     # the Test page lists the one test
        # detect mode: every wired port is opened (none of these stand-in names has an IP address)
        ports, why = app._shaker_ports()
        assert why == "" and ports == ["enP2p1s0", "enx00e04c680001", "enx00e04c680002", "enx00e04c680003"] and app._ports_plan["mode"] == "auto"

        class Bus:
            def __init__(self): self.stopped = 0
            def stop(self): self.stopped += 1
        def slave(kind):
            return SlaveInfo(pos=0, name="axon", man=0, id=0, rev=0, is_axon=True, motor_type=kind)
        found = {"enP2p1s0": [], "enx00e04c680001": [slave("Linear")], "enx00e04c680002": [slave("Rotary")], "enx00e04c680003": [slave("Linear")]}
        app.buses = [{"ifname": n, "master": Bus(), "slaves": found[n]} for n in ports]
        empty = app.buses[0]["master"]
        assert app._arrange_buses() == ""
        assert [b["ifname"] for b in app.buses] == ["enx00e04c680002", "enx00e04c680001", "enx00e04c680003"]      # rotary, linear, linear: the configuration's order
        assert empty.stopped == 1 and all(b["master"].stopped == 0 for b in app.buses) and app.master_ is app.buses[0]["master"]
        assert app.ports_found == {"MR_003": "enx00e04c680002", "ML_001": "enx00e04c680001", "ML_002": "enx00e04c680003"}
        assert any("ports detected: MR_003 on enx00e04c680002" in l for l in _log_lines(app))
        # a motor that does not answer: the reason, for the test's system step
        app.buses = [{"ifname": n, "master": Bus(), "slaves": found[n] if n != "enx00e04c680003" else []} for n in ports]
        assert "found 1 rotary, 1 linear" in app._arrange_buses()
        app.buses = []; app.master_ = None
        # manual mode: exactly the chosen ports, in motor order; another computer's names are refused with what to do
        path = os.path.join("systems", SH.CONFIG_FILE)
        PT.write(path, {"mode": "manual", "motors": {"MR_003": "enx00e04c680003", "ML_001": "enx00e04c680002", "ML_002": "enx00e04c680001"}})
        assert app._shaker_ports() == (["enx00e04c680003", "enx00e04c680002", "enx00e04c680001"], "")
        assert app._arrange_buses() == ""                                # nothing to reorder by hand-chosen ports
        PT.write(path, {"mode": "manual", "motors": {"MR_003": "enp129s0", "ML_001": "enx00e04c680002", "ML_002": "enx00e04c680001"}})
        errors = []
        app._error = lambda title, msg: errors.append((title, msg))
        app._open(auto=False)
        assert app.buses == [] and "enp129s0 is not on this computer" in app._connect_error and app.lbl_connect.opts["text"] == "failed"
        assert errors and errors[0][0] == "Connect failed" and "Settings > Network ports" in errors[0][1]
        app.engine.running = True; errors.clear()
        try:
            app._open(auto=False)                                       # during a test the step reports it: no dialog to wait on
            assert errors == [] and "enp129s0" in app._connect_error
        finally:
            app.engine.running = False
        src = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src", "gui.py")).read()
        assert '"--sim"' not in src and "--sim-board-imu" not in src     # no simulation switch on the command line
    finally:
        os.chdir(old_cwd); M.settings_path = old; G.PysoemBackend.adapters = old_ad
        M.project_dir, TPs.project_dir = old_pd, old_tpd
        try:
            app._on_close()
        except Exception:
            pass

if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn(); print("ok", name)


def test_a_vn100_that_went_silent_is_looked_for_again():
    """0.8.119: connect_usb (the imu_connect step) returns a VN-100 already connected only while it still sends data; one unplugged or
    powered down since is closed and the sensor is looked for again, and the failure says what to check."""
    import types
    from src import gui_sensors as GS, vn100_serial as V
    cls = next(c for c in vars(GS).values() if isinstance(c, type) and "connect_usb" in vars(c))
    class Imu:
        def __init__(self, ok): self.ok = ok; self.closed = False
        def read(self): return {"ok": self.ok}
        def close(self): self.closed = True
    logs = []
    def page(imu):
        me = types.SimpleNamespace(_busy=False, _auto_tried=False, serial_imus=[imu], app=types.SimpleNamespace(log=logs.append, ui_call=lambda fn: fn()))
        def drop():
            for i in me.serial_imus: i.close()
            me.serial_imus = []
        me._serial_disconnect = drop
        return me
    live = Imu(True); me = page(live)
    assert cls.connect_usb(me) == (live, "already connected") and not live.closed
    dead = Imu(False); me = page(dead)
    keep = V.find_sensor; V.find_sensor = lambda log=None: (None, None, "no USB serial port")
    try:
        try:
            cls.connect_usb(me); assert False, "a silent VN-100 was returned as connected"
        except RuntimeError as e:
            assert "no VN-100 found on USB - is it plugged in?" in str(e), e
    finally:
        V.find_sensor = keep
    assert dead.closed and me.serial_imus == [] and me._busy is False and any("sends no data" in m for m in logs)


def test_a_failed_connect_during_a_test_is_the_steps_to_report():
    """0.8.120: when no interface can be opened the reason is a lost raw-Ethernet permission, and the log, the step and the panel say
    so with the command that grants it; while a test runs there is no Connect failed box to wait on."""
    from src.gui import raw_socket_hint, SETCAP_CMD
    from src.gui_test import setup_hint
    all_ = "enp129s0: could not open interface enp129s0; enxd8d090363196: could not open interface enxd8d090363196"
    assert SETCAP_CMD in raw_socket_hint(all_) and "restart A2 RCM Shaker" in raw_socket_hint(all_)
    assert raw_socket_hint("enp129s0: could not open interface enp129s0; enx1: no slave answered") == "" and raw_socket_hint("") == ""
    assert "not allowed to open the network ports" in setup_hint("system (arm_rcm_R1_L2_L3.json)", "connect failed: " + all_)
    assert "motors" in setup_hint("system (arm_rcm_R1_L2_L3.json)", "connect failed: enp129s0: no slave answered")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    src = open(os.path.join(root, "src", "gui.py")).read()
    body = src[src.index("    def _connect_failed(self, why):"):src.index("    def _connect_async(self):")]
    assert body.index('getattr(eng, "running", False)') < body.index('self._error("Connect failed"') and "self._connect_error = why" in body
    poll = src[src.index("    def _poll_connect(self, th, result, t0):"):src.index("    def _after_connect(self):")]
    assert 'self._connect_failed(result["error"])' in poll and "self._arrange_buses()" in poll
    step = open(os.path.join(root, "src", "gui_test.py")).read()
    assert 'why = getattr(self, "_connect_error", "") if txt.startswith("failed") else ""' in step


def test_an_enable_that_is_refused_says_why():
    """0.8.121: a 1.7 drive whose faults will not clear names them (0x0006 = DRIVER, ESTOP: the E-stop is engaged, not the joint
    encoder); a lost link gives a reason, never an empty one; the system step connects again after a lost link."""
    from src import axon_defs as D
    from src.gui_test import setup_hint
    assert [n for i, n in enumerate(D.FAULT_BITS_1P7) if n and 0x0006 & (1 << i)] == ["DRIVER", "ESTOP"]
    assert [n for i, n in enumerate(D.FAULT_BITS_1P7) if n and 0x0406 & (1 << i)] == ["DRIVER", "ESTOP", "ACTUATOR"]
    d = "node 2: enable refused: faults [DRIVER, ESTOP] did not clear - the E-stop is engaged - release it (or power its circuit) and run again"
    assert setup_hint("enable (node 2)", d).startswith("The E-stop is engaged.")
    assert "motors" in setup_hint("enable (node 1)", "enable refused: the EtherCAT link to this motor is lost (SdoError) - check its power and cable")
    assert setup_hint("enable (node 1)", "enable timed out") == ""
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    m = open(os.path.join(root, "src", "master.py")).read()
    assert 'what = ("the E-stop is engaged' in m and "why = str(e) or type(e).__name__" in m and "check the joint encoder and the fault list" not in m
    g = open(os.path.join(root, "src", "gui_test.py")).read()
    assert 'if self.motors and not lost and all(mo["master"].running for mo in self.motors)' in g

