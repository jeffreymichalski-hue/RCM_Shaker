"""A2 RCM Shaker launch screen and its floating application window.

The launch screen is the frame: a backdrop (Apollo picture, top bar with the logo button) that fills the
application window. The application itself (Configure and Test) lives in a FloatingWindow inside that frame:
it opens at 3/4 of the frame, centered, and can be moved by its title bar and resized by its edges and corners, always
inside the frame. The menu panel and the status panel (cycle, WKC, position, ESTOP, E-STOP) are separate small
widgets so they stay above the window. The application keeps running whichever page is showing, so an open
bus stays open.

The pictures are drawn by launcher.py (Pillow) and the window geometry is in winframe.py; this file is the
Tk glue: widgets, mouse and keys.
"""
import tkinter as tk

from PIL import ImageTk          # an ImportError here makes the application open without a launch screen

from . import config_pages as CP
from . import launcher as L
from . import theme as T
from . import winframe as W

COMING_SOON = ("work",)
TITLES = {"configure": "Configure", "test": "Test"}
POLL_MS = 250
GRIP, CORNER, TITLE_H = 5, 14, 32
MIN_W, MIN_H = 960, 680


class FloatingWindow(tk.Frame):
    """A window inside its parent: title bar to move, edges and corners to resize, Fit and Home buttons.
    The application's widgets are built in .body."""

    def __init__(self, parent, bounds, on_home, fit_bounds=None, on_minimize=None):
        super().__init__(parent, bg=T.EDGE, bd=0, highlightthickness=0)
        self._bounds = bounds                              # callable: (x0, y0, x1, y1) the window may be moved and resized within: the whole frame
        self._fit_bounds = fit_bounds or bounds            # callable: where the default size and Fit put it: the frame above the status panel's strip
        self.rect = (12, L.BAR_H + 12, 1000, 700)
        self.mode = "default"                              # "default": 3/4 of the frame, centered; "fit": fills it; "custom": moved or resized by hand
        self._drag = None
        self._icons = {}
        self.bar = tk.Frame(self, bg=T.TITLE_BG, height=TITLE_H, bd=0, highlightthickness=0, cursor="fleur")
        self.bar.pack(fill="x", padx=GRIP, pady=(GRIP, 0))
        self.bar.pack_propagate(False)
        self.lbl_title = tk.Label(self.bar, text="", bg=T.TITLE_BG, fg=T.TEXT, font=("TkDefaultFont", 11, "bold"), cursor="fleur")
        self.lbl_title.pack(side="left", padx=10)
        self.lbl_hint = tk.Label(self.bar, text="", bg=T.TITLE_BG, fg=T.MUTED, font=("TkDefaultFont", 9))
        self._bar_button("home", on_home, "Home - back to the launch screen")
        self._bar_button("fit", self.toggle_fit, "Fit to the frame / restore")
        if on_minimize is not None:
            self._bar_button("minimize", on_minimize, "Minimize - down to an icon on the desktop")
        self.lbl_hint.pack(side="right", padx=(0, 8))
        self.body = tk.Frame(self, bg=T.BG, bd=0, highlightthickness=0)
        self.body.pack(fill="both", expand=True, padx=GRIP, pady=(0, GRIP))
        for w in (self.bar, self.lbl_title):
            w.bind("<ButtonPress-1>", lambda e: self._start("move", e))
            w.bind("<B1-Motion>", self._motion)
            w.bind("<ButtonRelease-1>", self._end)
            w.bind("<Double-Button-1>", lambda e: self.toggle_fit())
        specs = {
            "n": dict(relx=0, rely=0, x=CORNER, y=0, relwidth=1, width=-2 * CORNER, height=GRIP),
            "s": dict(relx=0, rely=1, x=CORNER, y=-GRIP, relwidth=1, width=-2 * CORNER, height=GRIP),
            "w": dict(relx=0, rely=0, x=0, y=CORNER, width=GRIP, relheight=1, height=-2 * CORNER),
            "e": dict(relx=1, rely=0, x=-GRIP, y=CORNER, width=GRIP, relheight=1, height=-2 * CORNER),
            "nw": dict(relx=0, rely=0, x=0, y=0, width=CORNER, height=CORNER),
            "ne": dict(relx=1, rely=0, x=-CORNER, y=0, width=CORNER, height=CORNER),
            "sw": dict(relx=0, rely=1, x=0, y=-CORNER, width=CORNER, height=CORNER),
            "se": dict(relx=1, rely=1, x=-CORNER, y=-CORNER, width=CORNER, height=CORNER),
        }
        for edge, spec in specs.items():
            g = tk.Frame(self, bg=T.EDGE, bd=0, highlightthickness=0, cursor=W.CURSORS[edge])
            g.place(**spec)
            g.bind("<ButtonPress-1>", lambda e, edge=edge: self._start(edge, e))
            g.bind("<B1-Motion>", self._motion)
            g.bind("<ButtonRelease-1>", self._end)

    def _bar_button(self, kind, command, hint):
        """An icon button in the title bar (a house for Home, a square for Fit); its hint shows while the mouse is over it."""
        self._icons[kind] = ImageTk.PhotoImage(L._icon(kind, 18, (255, 255, 255, 255), 9))
        b = tk.Label(self.bar, image=self._icons[kind], bg=T.BTN, bd=0, highlightthickness=0, padx=8, pady=4, cursor="hand2")
        b.pack(side="right", padx=(0, 6), pady=3)
        b.bind("<Button-1>", lambda e: command())
        b.bind("<Enter>", lambda e: (b.configure(bg=T.BTN_HOVER), self.lbl_hint.configure(text=hint)))
        b.bind("<Leave>", lambda e: (b.configure(bg=T.BTN), self.lbl_hint.configure(text="")))
        return b

    def set_title(self, text):
        self.lbl_title.configure(text="A2 RCM Shaker  -  %s" % text)

    # ---- geometry
    def apply(self, rect):
        self.rect = tuple(int(v) for v in rect)
        x, y, w, h = self.rect
        self.place(x=x, y=y, width=w, height=h)

    def default_rect(self):
        """How a window opens: filling the frame's height, up and to the left of the status panel (0.8.63; 0.8.60 filled the width above
        the panel's strip instead), so the Test page's Progress list, the Sensors page's live view and the status panel's E-STOP are all in
        view. The centered three-quarter size is the alternative the Fit button toggles to."""
        return W.clamp_rect(W.fit_rect(self._fit_bounds()), self._bounds(), MIN_W, MIN_H)

    def compact_rect(self):
        b = self._fit_bounds()
        return W.clamp_rect(W.centered_rect(b, 0.75), self._bounds(), MIN_W, MIN_H)

    def apply_default(self):
        """Fill the frame above the status strip (how a window opens)."""
        self.mode = "default"
        self.apply(self.default_rect())

    def fit(self):
        """Fill the frame (the same rectangle as the default since 0.8.60; kept for the callers that ask for it by name)."""
        self.mode = "fit"
        self.apply(W.clamp_rect(W.fit_rect(self._fit_bounds()), self._bounds(), MIN_W, MIN_H))

    def compact(self):
        """Three quarters of the frame, centered."""
        self.mode = "compact"
        self.apply(self.compact_rect())

    def toggle_fit(self):
        """The Fit button and a double-click on the title bar: the centered three-quarter size, or back to filling the frame."""
        self.compact() if self.mode in ("default", "fit") else self.fit()

    def refit(self):
        """The frame changed size: a default or fitted window keeps filling it, a compact one stays 3/4 and centered, a moved or resized
        one stays inside."""
        if self.mode == "default":
            self.apply_default()
        elif self.mode == "fit":
            self.fit()
        elif self.mode == "compact":
            self.compact()
        else:
            self.apply(W.clamp_rect(self.rect, self._bounds(), MIN_W, MIN_H))

    # ---- mouse
    def _start(self, kind, e):
        self._drag = (kind, self.rect, e.x_root, e.y_root)

    def _motion(self, e):
        if not self._drag:
            return
        kind, r0, x0, y0 = self._drag
        dx, dy = e.x_root - x0, e.y_root - y0
        b = self._bounds()
        rect = W.move_rect(r0, dx, dy, b, MIN_W, MIN_H) if kind == "move" else W.resize_rect(r0, kind, dx, dy, b, MIN_W, MIN_H)
        self.mode = "custom"
        self.apply(rect)

    def _end(self, _e=None):
        self._drag = None


class LaunchOverlay:
    def __init__(self, app):
        self.app = app
        self.page = "home"
        self.menu_open = True                        # like QGroundControl, the menu is open when the program starts
        self.window_open = False
        self.help_open = False
        self.help_window = None                      # the Help window, made the first time Help is opened
        self.help_frame = None
        self.help_header = None                      # the banner and E-STOP row at the top of the Help window
        self.settings_open = False
        self.settings_window = None                  # the Settings window, made the first time Settings is opened
        self.settings_frame = None
        self.settings_header = None
        self.hover = None
        self._base = None                            # the last backdrop picture (PIL)
        self._photo = self._menu_photo = self._status_photo = None
        self._menu_pos = self._status_pos = (0, 0)
        self._snap = None
        self._conn = ("Disconnected", False, "disconnected")       # what the top bar shows: the state and the button (redrawn when it changes)
        self._pending = None
        self.backdrop = tk.Canvas(app, bg=T.BG, highlightthickness=0, bd=0)
        self._image_item = self.backdrop.create_image(0, 0, anchor="nw")
        self.window = FloatingWindow(app, self._bounds, self.go_home, self._fit_bounds, on_minimize=lambda: self.minimize("main"))
        self.body = self.window.body                 # the application's widgets are built in here
        self.minimized = []                          # the windows minimized to icons on the desktop, in the order they went down: "main", "help", "settings"
        self._min_labels = {}
        self._min_icons = {}
        self._min_page = None                        # the page the main window showed when it was minimized
        self.menu_lbl = tk.Label(app, bd=0, highlightthickness=0, padx=0, pady=0, bg=T.BG)
        self.status_lbl = tk.Label(app, bd=0, highlightthickness=0, padx=0, pady=0, bg=T.BG)
        self.backdrop.place(x=0, y=0, relwidth=1, relheight=1)
        self.window.apply(self.window.rect)          # mapped from the start (hidden behind the backdrop) so its layout is real
        self._stack()
        self.backdrop.bind("<Motion>", self._bd_motion)
        self.backdrop.bind("<Leave>", lambda e: self._set_hover(None))
        self.backdrop.bind("<Button-1>", self._bd_click)
        self.menu_lbl.bind("<Motion>", self._menu_motion)
        self.menu_lbl.bind("<Leave>", lambda e: self._set_hover(None))
        self.menu_lbl.bind("<Button-1>", self._menu_click)
        self.status_lbl.bind("<Motion>", self._status_motion)
        self.status_lbl.bind("<Leave>", lambda e: self._set_hover(None))
        self.status_lbl.bind("<Button-1>", self._status_click)
        app.bind("<Button-1>", self._any_click, add="+")
        app.bind("<Escape>", self._on_escape, add="+")
        app.bind("<Configure>", self._on_root_configure, add="+")
        app.after(60, self.window.refit)             # fit once the real window size is known
        app.after(50, self._redraw)
        app.after(POLL_MS, self._poll)

    # ---------------------------------------------------------------- pages
    def show_window(self, page):
        """Configure or Test: the application window opens (3/4 of the frame, centered, unless the operator moved it)."""
        if "main" in self.minimized:
            self.minimized.remove("main")
        self.page = page
        self.window_open = True
        self.help_open = False
        self.settings_open = False
        self.menu_open = False
        self.window.set_title(TITLES.get(page, "A2 RCM Shaker"))
        if page in TITLES:
            self.app.set_banner_title(TITLES[page])              # the banner inside the window names it: A2 RCM Shaker Configure / Test / Monitor
        self.window.refit()
        self._redraw()
        self.window.body.focus_set()

    def go_home(self):
        """Back to the launch screen; the application keeps running behind it."""
        self.page = "home"
        self.window_open = False
        self.help_open = False
        self.settings_open = False
        self.menu_open = True
        self._redraw()

    # ---------------------------------------------------------------- minimized windows: icons on the desktop
    def minimize(self, which):
        """The title bar's minimize button: the window goes down to an icon at the bottom left of the frame (the desktop); a click on
        the icon brings it back as it was. With nothing left open the menu is shown, as after Home."""
        if which == "main":
            if not self.window_open:
                return
            self._min_page = self.page; self.window_open = False; self.page = "home"
        elif which == "help":
            if not self.help_open:
                return
            self.help_open = False
        elif which == "settings":
            if not self.settings_open:
                return
            self.settings_open = False
        else:
            return
        if which not in self.minimized:
            self.minimized.append(which)
        if not (self.window_open or self.help_open or self.settings_open):
            self.menu_open = True
        self._redraw()

    def restore(self, which):
        """The icon on the desktop clicked: the window comes back."""
        if which in self.minimized:
            self.minimized.remove(which)
        if which == "main":
            self.show_window(self._min_page or "configure")
        elif which == "help":
            self.show_help()
        elif which == "settings":
            self.show_settings()

    def _draw_minimized(self):
        """One icon per minimized window, along the bottom left of the frame (left of the status panel), named for the window."""
        names = {"main": TITLES.get(self._min_page, "A2 RCM Shaker") if self._min_page else "A2 RCM Shaker", "help": "Help", "settings": "Settings"}
        kinds = {"main": self._min_page or "configure", "help": "help", "settings": "settings"}
        for which, lbl in list(self._min_labels.items()):
            if which not in self.minimized:
                lbl.place_forget()
        w, h = self._size()
        x = 16; y = h - L.BOTTOM_H + 14
        for which in self.minimized:
            lbl = self._min_labels.get(which)
            if lbl is None:
                lbl = tk.Label(self.app, bg=T.TITLE_BG, fg=T.TEXT, font=("TkDefaultFont", 10, "bold"), padx=10, pady=6, cursor="hand2", compound="left", bd=0, highlightthickness=1, highlightbackground=T.EDGE)
                lbl.bind("<Button-1>", lambda e, which=which: self.restore(which))
                lbl.bind("<Enter>", lambda e, lbl=lbl: lbl.configure(bg=T.BTN_HOVER))
                lbl.bind("<Leave>", lambda e, lbl=lbl: lbl.configure(bg=T.TITLE_BG))
                self._min_labels[which] = lbl
            try:
                icon = ImageTk.PhotoImage(L._icon(kinds[which] if kinds[which] in ("configure", "test", "monitor", "analyze", "help", "settings", "work") else "work", 22, (255, 255, 255, 255), 8))
                self._min_icons[which] = icon
                lbl.configure(image=icon, text="  " + names[which])
            except Exception:
                lbl.configure(text=names[which])
            lbl.place(x=x, y=y)
            tk.Misc.lift(lbl)
            x += lbl.winfo_reqwidth() + 10

    def show_settings(self):
        """The Settings window, like Help's: three quarters of the frame, centered, with the banner and the E-STOP row."""
        if "settings" in self.minimized:
            self.minimized.remove("settings")
        if self.settings_window is None:
            from .gui_settings import SettingsFrame
            win = FloatingWindow(self.app, self._bounds, self.go_home, self._fit_bounds, on_minimize=lambda: self.minimize("settings"))
            win.set_title("Settings")
            try:
                from .gui_banner import BannerHeader
                self.settings_header = BannerHeader(win.body, self.app, "Settings")
                self.settings_header.pack(fill="x", side="top")
            except Exception as e:                                                            # decoration: Settings opens without it
                self.settings_header = None
                self.app.log("the Settings banner could not be built (%s: %s); Settings opens without it" % (type(e).__name__, e))
            try:
                self.settings_frame = SettingsFrame(win.body, self.app)
                self.settings_frame.pack(fill="both", expand=True)
            except Exception:
                win.destroy()
                self.settings_header = self.settings_frame = None
                raise
            self.settings_window = win
            self.settings_window.apply_default()
        self.page = "settings"
        self.settings_open = True
        self.window_open = False
        self.help_open = False
        self.menu_open = False
        self.settings_window.refit()
        self.settings_frame.refresh()
        self._redraw()

    def show_help(self, topic=None, query=None):
        """The Help window: three quarters of the frame, centered, like the application window. topic: a topic id to open at;
        query: words to search for."""
        if "help" in self.minimized:
            self.minimized.remove("help")
        if self.help_window is None:
            from .gui_help import HelpFrame
            win = FloatingWindow(self.app, self._bounds, self.go_home, self._fit_bounds, on_minimize=lambda: self.minimize("help"))
            win.set_title("Help")
            try:
                from .gui_banner import BannerHeader
                self.help_header = BannerHeader(win.body, self.app, "Help")                  # the same top as the application window:
                self.help_header.pack(fill="x", side="top")                                   # logo, "A2 RCM Shaker Help", running figure, E-STOP
            except Exception as e:                                                            # the banner is decoration: Help opens without it
                self.help_header = None
                self.app.log("the Help banner could not be built (%s: %s); Help opens without it" % (type(e).__name__, e))
            try:
                self.help_frame = HelpFrame(win.body, self.app)
                self.help_frame.pack(fill="both", expand=True)
            except Exception:
                win.destroy()                                                                  # no half-built window is left behind to be reused
                self.help_header = self.help_frame = None
                raise
            self.help_window = win
            self.help_window.apply_default()
        self.page = "help"
        self.help_open = True
        self.settings_open = False
        self.window_open = False
        self.menu_open = False
        self.help_window.refit()
        if topic:
            self.help_frame.show_topic(topic)
        if query:
            self.help_frame.var_q.set(query)
        self._redraw()
        self.help_frame.focus_search() if not topic else self.help_frame.txt.focus_set()

    def mode_changed(self, mode):
        """The Mode button inside the application: the title and the top bar follow it."""
        if self.window_open:
            self.page = "configure" if mode == "developer" else "test"
            self.window.set_title(TITLES[self.page])
            self.app.set_banner_title(TITLES[self.page])
            self._schedule()

    def _select(self, key):
        if key in COMING_SOON:
            self.page = key
            self.window_open = False
            self.help_open = False
            self.menu_open = False
            self._redraw()
        elif key == "settings":
            self.app.open_settings()
        elif key == "help":
            self.app.open_help()
        elif key == "monitor":
            self.app.open_monitor()
        elif key == "test":
            self.app.open_app("user")
        else:                                        # close: the application's own orderly shutdown
            self.app._on_close()

    # ---------------------------------------------------------------- geometry and stacking
    def _size(self):
        return self.app.winfo_width(), self.app.winfo_height()

    def _bounds(self):
        w, h = self._size()
        if w <= 1 or h <= 1:                         # not mapped yet
            w, h = 1400, 1000
        return (0, L.BAR_H, w, h)                    # a window can be moved and resized anywhere in the frame (the status panel is drawn over it)

    def _fit_bounds(self):
        """Where the default size and Fit put a window (0.8.63): the full height of the frame, and the width up to the status panel's
        column at the right, so the E-STOP and the cycle counts are clear of it and the window has the height a page needs (the Sensors
        page's live view, the Test page's Progress list). Before 0.8.63 it was the full width above the panel's strip, which gave up the
        height instead."""
        x0, y0, x1, y1 = self._bounds()
        return (x0, y0, max(x0 + 600, x1 - L.STATUS_W - 2 * L.STATUS_MARGIN), y1)

    def _stack(self):
        """The windows that are shown sit above the backdrop; the ones that are not sit below it (still laid out, so their widgets
        keep working); the menu and the status panel are above everything, so the E-STOP and the cycle counts stay visible and clickable
        whichever window is open.
        0.8.109: only what changed is restacked. Before, every redraw - a window opened, the mouse over the logo or the Connect button,
        the connection state changing - raised each window, then the backdrop over them, then the shown windows again: the X server
        painted a window, covered it and painted it once more, which is the blink seen when changing screens. Now a window that
        stays shown is not touched, a window that goes away is put under the backdrop, and one that appears is raised once."""
        wins = [w for w in (self.window, self.help_window, self.settings_window) if w is not None]
        shown = ([self.window] if self.window_open else []) + ([self.help_window] if self.help_open and self.help_window is not None else []) \
            + ([self.settings_window] if self.settings_open and self.settings_window is not None else [])
        key = (tuple(id(w) for w in wins), tuple(id(w) for w in shown), bool(self.menu_open))
        prev = getattr(self, "_stack_key", None)
        if key == prev:
            return
        self._stack_key = key
        if prev is None:                             # the first time: the backdrop over everything, the panels over it
            tk.Misc.lift(self.backdrop)
            was_shown = ()
        else:
            was_shown = prev[1]
        for w in wins:
            new = prev is not None and id(w) not in prev[0]
            if (w not in shown and (prev is None or id(w) in was_shown)) or new:
                tk.Misc.lower(w, self.backdrop)      # under the backdrop: gone from view, or just built and not laid out yet
        up = [w for w in shown if id(w) not in was_shown]
        self._to_raise = [w for w in getattr(self, "_to_raise", []) if w in shown] + up
        if up:
            self._raise_when_settled()
        if prev is None or (self.menu_open and not prev[2]):
            if self.menu_open:
                tk.Misc.lift(self.menu_lbl)
            tk.Misc.lift(self.status_lbl)            # also with a window open: the E-STOP and the cycle counts are always in view

    SETTLE_TURNS = 2

    def _raise_when_settled(self):
        """A window that is to appear is raised once Tk has laid it out, not at once (0.8.109). It is mapped behind the backdrop all the
        time, so its page is packed, sized and - the first time - built out of sight; raised straight away it showed each of those
        steps: the empty frame, the panes, then their contents. Two turns of Tk's idle work are enough for the nested geometry to settle;
        the wait is a few milliseconds."""
        self._raise_gen = getattr(self, "_raise_gen", 0) + 1
        gen = self._raise_gen
        def turn(n):
            if gen != self._raise_gen:
                return                               # something else was opened or closed meanwhile: its own raise is on the way
            if n <= 0:
                self._raise_now(); return
            self.app.after_idle(lambda: self.app.after(1, lambda: turn(n - 1)))
        turn(self.SETTLE_TURNS)

    def _raise_now(self):
        """Raise the windows that wait to appear (those still meant to be shown), then the menu and the status panel over them."""
        shown = ([self.window] if self.window_open else []) + ([self.help_window] if self.help_open and self.help_window is not None else []) \
            + ([self.settings_window] if self.settings_open and self.settings_window is not None else [])
        todo, self._to_raise = [w for w in getattr(self, "_to_raise", []) if w in shown], []
        for w in todo:
            tk.Misc.lift(w)                          # Misc.lift: the widget's own raise (Canvas.lift would raise canvas items)
        if todo:
            if self.menu_open:
                tk.Misc.lift(self.menu_lbl)
            tk.Misc.lift(self.status_lbl)

    # ---------------------------------------------------------------- drawing
    def _schedule(self):
        """Redraw once the window has stopped changing size."""
        if self._pending is not None:
            self.app.after_cancel(self._pending)
        self._pending = self.app.after(40, self._redraw)

    def _redraw(self):
        """The backdrop picture, then the menu and status panels over it."""
        self._pending = None
        w, h = self._size()
        if w < 50 or h < 50:                         # not laid out yet
            self.app.after(50, self._redraw)
            return
        lit = "logo" if (self.menu_open or self.hover == "logo") else None
        self._conn = self._conn_state()
        self._base = L.render(w, h, self.page, False, "conn" if self.hover == "conn" else lit, self.app.simulate, conn=self._conn)
        self._photo = ImageTk.PhotoImage(self._base)
        self.backdrop.itemconfigure(self._image_item, image=self._photo)
        self._draw_menu()
        self._draw_status()
        self._stack()
        self._draw_minimized()

    def _draw_menu(self):
        if not self.menu_open or self._base is None:
            self.menu_lbl.place_forget()
            return
        tile = self.hover if (self.hover or "").startswith("tile:") else None
        patch, pos = L.render_menu(self._base, tile, panel_alpha=246)
        self._menu_photo = ImageTk.PhotoImage(patch)
        self._menu_pos = pos
        self.menu_lbl.configure(image=self._menu_photo)
        self.menu_lbl.place(x=pos[0], y=pos[1])
        tk.Misc.lift(self.menu_lbl)

    def _draw_status(self):
        """The bottom-right panel: the bus state, cycle counts, position and the E-STOP. It is always shown, also while the Configure,
        Test, Monitor or Help window is open (the windows keep clear of its strip)."""
        if self._base is None:
            self.status_lbl.place_forget()
            return
        w, h = self._size()
        self._snap = self.app.status_snapshot()
        patch, pos = L.render_status(self._base, w, h, self._snap, "estop" if self.hover == "estop" else None, panel_alpha=246)
        self._status_photo = ImageTk.PhotoImage(patch)
        self._status_pos = pos
        self.status_lbl.configure(image=self._status_photo)
        self.status_lbl.place(x=pos[0], y=pos[1])
        tk.Misc.lift(self.status_lbl)

    def _conn_state(self):
        snap = self.app.status_snapshot()
        return (snap.get("conn_text", "Disconnected"), bool(snap.get("connected")), snap.get("conn_state") or ("connected" if snap.get("connected") else "disconnected"))

    def _poll(self):
        try:
            if self._conn_state() != self._conn:                 # Connected / Disconnected changed: the top bar needs redrawing
                self._schedule()
            elif self.app.status_snapshot() != self._snap:           # the cycle counts keep moving while a window is open
                self._draw_status()
        finally:
            self.app.after(POLL_MS, self._poll)

    # ---------------------------------------------------------------- mouse and keys
    def _set_hover(self, name):
        if name == self.hover:
            return
        old, self.hover = self.hover, name
        if "logo" in (old, name) or "conn" in (old, name):
            self._schedule()
            return
        if (old or "").startswith("tile:") or (name or "").startswith("tile:"):
            self._draw_menu()
        if "estop" in (old, name):
            self._draw_status()

    def _bd_hit(self, e):
        w, h = self._size()
        return L.hit_test(e.x, e.y, False, w, h)

    def _bd_motion(self, e):
        hit = self._bd_hit(e)
        name = hit if hit in ("logo", "conn") else None
        self.backdrop.configure(cursor="hand2" if name else "")
        self._set_hover(name)

    def _bd_click(self, e):
        hit = self._bd_hit(e)
        if hit == "logo":
            self.menu_open = not self.menu_open
            self._redraw()
        elif hit == "conn":                          # the Connect / Disconnect button next to the connection state
            self.app.toggle_connection()
        elif self.menu_open:                         # a click outside the panel closes it
            self.menu_open = False
            self._redraw()

    def _menu_hit(self, e):
        return L.hit_test(e.x + self._menu_pos[0], e.y + self._menu_pos[1], True)

    def _menu_motion(self, e):
        hit = self._menu_hit(e)
        name = hit if (hit or "").startswith("tile:") else None
        self.menu_lbl.configure(cursor="hand2" if name else "")
        self._set_hover(name)

    def _menu_click(self, e):
        hit = self._menu_hit(e)
        if hit and hit.startswith("tile:"):
            self._select(hit[5:])

    def _status_hit(self, e):
        w, h = self._size()
        return L.hit_test(e.x + self._status_pos[0], e.y + self._status_pos[1], False, w, h)

    def _status_motion(self, e):
        name = "estop" if self._status_hit(e) == "estop" else None
        self.status_lbl.configure(cursor="hand2" if name else "")
        self._set_hover(name)

    def _status_click(self, e):
        if self._status_hit(e) == "estop":
            self.app.estop()
            self._draw_status()

    def _any_click(self, e):
        """A click anywhere else in the application also closes an open menu."""
        if self.menu_open and e.widget not in (self.backdrop, self.menu_lbl):
            self.menu_open = False
            self._schedule()

    def _on_escape(self, _e=None):
        if self.window_open or self.help_open or self.settings_open:
            return
        if self.menu_open:
            self.menu_open = False
        elif self.page != "home":
            self.page = "home"
        self._redraw()

    def _on_root_configure(self, e):
        if e.widget is not self.app:
            return
        self.window.refit()
        if self.help_window is not None:
            self.help_window.refit()
        if self.settings_window is not None:
            self.settings_window.refit()
        self._schedule()
