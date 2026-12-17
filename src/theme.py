"""A2 RCM Shaker colors. The dark theme matches the launch screen; the light theme is a bright version of the same design (white fields,
cool gray pages, the same green accent darkened to read on white) for daylight and print.

Choose in the Settings window (launch menu), with the environment variable AXONDRIVE_THEME=light|dark, or "theme" in
a2_rcm_shaker_settings.json; the default is dark. The palette is read once, when this module is first imported, so a change
takes effect at the next start (Settings offers Restart now).

Only the stdlib is needed to import this file; apply() imports Tk when it is called.
"""
import os

DARK = dict(
    NAME="dark",
    BG="#1b1f23",               # page background (the launch screen's background too)
    FIELD="#262c33",            # entries, lists, tables, the log
    PANEL2="#2b3138",           # raised surfaces: tabs, headings, title bars
    EDGE="#3a424a",             # borders and separators
    TEXT="#e8ebee",
    MUTED="#9aa5ab",
    DISABLED_FG="#6b757d",
    ACCENT="#34a862",           # highlights and text accents (the launch screen's green)
    SELECT_BG="#1f7a45",        # selected rows and text
    BTN="#1f7a45", BTN_HOVER="#27915a", BTN_DISABLED="#39424a", BTN_DISABLED_FG="#7c868d",
    RED_BTN="#c92a2a", WARN_BTN="#c94c09",
    OK="#4cc38a", BAD="#ff7b72", WARN="#f0a03c",
    TITLE_BG="#2b3138",
    ACTUATOR_BG="#3b434b", ACT_TEXT="#f2f4f5", ACT_TEXT2="#cfd5d9", ACT_CAPTION="#c3cad0",
    PLOT_BG="#14181c", PLOT_GRID="#262c33", PLOT_GRID2="#313941", PLOT_TEXT="#8a949b",
    PALETTE=("#3bc9db", "#69db7c", "#ffa94d", "#da77f2", "#ff8787", "#74c0fc", "#9775fa", "#adb5bd"),
    CHIP_OFF_BG="#2b3138", CHIP_OFF_FG="#9aa5ab",
    ROW_ACTIVE="#24433a",
    BANNER_BG="#1b1f23", BANNER_FILE="a2_rcm_shaker_banner_dark.png",
)

LIGHT = dict(
    NAME="light",
    BG="#eef1f4",               # page background: a cool light gray
    FIELD="#ffffff",            # entries, lists, tables, the log
    PANEL2="#e1e6eb",           # raised surfaces: tabs, headings, title bars
    EDGE="#c3cbd3",
    TEXT="#1a1f24",
    MUTED="#58636d",
    DISABLED_FG="#8b959e",
    ACCENT="#16794a",           # the launch screen's green, darkened to read on white
    SELECT_BG="#1f7a45",
    BTN="#1f7a45", BTN_HOVER="#17633a", BTN_DISABLED="#a3acb4", BTN_DISABLED_FG="#f4f6f8",
    RED_BTN="#c92a2a", WARN_BTN="#c4510c",
    OK="#1c7a46", BAD="#c4261d", WARN="#a85a08",
    TITLE_BG="#e1e6eb",
    ACTUATOR_BG="#f5f7f9", ACT_TEXT="#14181c", ACT_TEXT2="#38424b", ACT_CAPTION="#58636d",
    PLOT_BG="#ffffff", PLOT_GRID="#eceff2", PLOT_GRID2="#d9dee3", PLOT_TEXT="#6b757e",
    PALETTE=("#0b7285", "#2b8a3e", "#e8590c", "#862e9c", "#c92a2a", "#1864ab", "#5f3dc4", "#495057"),
    CHIP_OFF_BG="#e1e6eb", CHIP_OFF_FG="#4b565f",
    ROW_ACTIVE="#d5ecdf",
    BANNER_BG="#ffffff", BANNER_FILE="a2_rcm_shaker_banner_light.png",
)


def choose():
    name = (os.environ.get("AXONDRIVE_THEME") or "").strip().lower()
    if name not in ("dark", "light"):
        try:
            from .motion import load_settings
            name = str(load_settings().get("theme", "dark")).strip().lower()
        except Exception:
            name = "dark"
    return LIGHT if name == "light" else DARK


P = choose()
NAME = P["NAME"]
BG, FIELD, PANEL2, EDGE, TEXT, MUTED, DISABLED_FG = (P[k] for k in ("BG", "FIELD", "PANEL2", "EDGE", "TEXT", "MUTED", "DISABLED_FG"))
ACCENT, SELECT_BG = P["ACCENT"], P["SELECT_BG"]
BTN, BTN_HOVER, BTN_DISABLED, BTN_DISABLED_FG = P["BTN"], P["BTN_HOVER"], P["BTN_DISABLED"], P["BTN_DISABLED_FG"]
RED_BTN, WARN_BTN = P["RED_BTN"], P["WARN_BTN"]
OK, BAD, WARN = P["OK"], P["BAD"], P["WARN"]
TITLE_BG = P["TITLE_BG"]
ACTUATOR_BG, ACT_TEXT, ACT_TEXT2, ACT_CAPTION = P["ACTUATOR_BG"], P["ACT_TEXT"], P["ACT_TEXT2"], P["ACT_CAPTION"]
PLOT_BG, PLOT_GRID, PLOT_GRID2, PLOT_TEXT, PALETTE = P["PLOT_BG"], P["PLOT_GRID"], P["PLOT_GRID2"], P["PLOT_TEXT"], list(P["PALETTE"])
CHIP_OFF_BG, CHIP_OFF_FG, ROW_ACTIVE = P["CHIP_OFF_BG"], P["CHIP_OFF_FG"], P["ROW_ACTIVE"]
BANNER_BG, BANNER_FILE = P["BANNER_BG"], P["BANNER_FILE"]


def is_dark():
    return NAME == "dark"


def _try(fn, *a, **kw):
    """Style options differ a little between Tk versions; a rejected option must not stop A2 RCM Shaker starting."""
    try:
        fn(*a, **kw)
    except Exception:
        pass


def apply(root):
    """ttk styles and Tk defaults for the chosen theme, for every widget created afterwards.
    Call right after the root window exists, before any widget is built."""
    from tkinter import ttk
    st = ttk.Style(root)
    _try(st.theme_use, "clam")
    _try(root.configure, bg=BG)
    cfg = lambda name, **kw: _try(st.configure, name, **kw)
    mp = lambda name, **kw: _try(st.map, name, **kw)
    cfg(".", background=BG, foreground=TEXT, fieldbackground=FIELD, bordercolor=EDGE, lightcolor=EDGE, darkcolor=EDGE,
        troughcolor=FIELD, focuscolor=ACCENT, selectbackground=SELECT_BG, selectforeground="#ffffff", insertcolor=TEXT)
    mp(".", foreground=[("disabled", DISABLED_FG)])
    cfg("TFrame", background=BG)
    cfg("TLabel", background=BG, foreground=TEXT)
    cfg("TLabelframe", background=BG, bordercolor=EDGE)
    cfg("TLabelframe.Label", background=BG, foreground=MUTED)
    cfg("TSeparator", background=EDGE)
    cfg("TEntry", fieldbackground=FIELD, foreground=TEXT, insertcolor=TEXT, bordercolor=EDGE)
    cfg("TSpinbox", fieldbackground=FIELD, foreground=TEXT, arrowcolor=TEXT, bordercolor=EDGE)
    cfg("TCombobox", fieldbackground=FIELD, background=PANEL2, foreground=TEXT, arrowcolor=TEXT, bordercolor=EDGE)
    mp("TCombobox", fieldbackground=[("readonly", FIELD)], foreground=[("readonly", TEXT)],
       selectbackground=[("readonly", FIELD)], selectforeground=[("readonly", TEXT)])
    for name in ("TCheckbutton", "TRadiobutton"):
        cfg(name, background=BG, foreground=TEXT, indicatorbackground=FIELD, indicatorforeground=TEXT)
        mp(name, background=[("active", BG)], indicatorbackground=[("selected", ACCENT), ("disabled", BTN_DISABLED)])
    cfg("TMenubutton", background=PANEL2, foreground=TEXT, arrowcolor=TEXT)
    cfg("TNotebook", background=BG, bordercolor=EDGE)
    cfg("TNotebook.Tab", background=PANEL2, foreground=MUTED, padding=(10, 4))
    mp("TNotebook.Tab", background=[("selected", BTN), ("active", EDGE)], foreground=[("selected", "#ffffff"), ("active", TEXT)])
    cfg("Treeview", background=FIELD, fieldbackground=FIELD, foreground=TEXT, bordercolor=EDGE)
    mp("Treeview", background=[("selected", SELECT_BG)], foreground=[("selected", "#ffffff")])
    cfg("Treeview.Heading", background=PANEL2, foreground=TEXT, bordercolor=EDGE)
    mp("Treeview.Heading", background=[("active", EDGE)])
    cfg("TScrollbar", background=PANEL2, troughcolor=BG, bordercolor=EDGE, arrowcolor=TEXT)
    mp("TScrollbar", background=[("active", EDGE)])
    cfg("TProgressbar", background=ACCENT, troughcolor=FIELD, bordercolor=EDGE)
    cfg("TScale", background=BG, troughcolor=FIELD, bordercolor=EDGE)
    # classic Tk widgets take their colors from the option database
    opt = lambda pattern, value: _try(root.option_add, pattern, value)
    for cls in ("Text", "Listbox"):
        opt("*%s.background" % cls, FIELD); opt("*%s.foreground" % cls, TEXT)
        opt("*%s.selectBackground" % cls, SELECT_BG); opt("*%s.selectForeground" % cls, "#ffffff")
        opt("*%s.highlightBackground" % cls, EDGE); opt("*%s.highlightColor" % cls, ACCENT)
    opt("*Text.insertBackground", TEXT)
    opt("*Frame.background", BG); opt("*Toplevel.background", BG)
    opt("*Canvas.highlightBackground", EDGE)
    opt("*PanedWindow.background", EDGE); opt("*Panedwindow.background", EDGE)
    opt("*Menu.background", PANEL2); opt("*Menu.foreground", TEXT)
    opt("*Menu.activeBackground", SELECT_BG); opt("*Menu.activeForeground", "#ffffff")
    opt("*TCombobox*Listbox.background", FIELD); opt("*TCombobox*Listbox.foreground", TEXT)
    opt("*TCombobox*Listbox.selectBackground", SELECT_BG); opt("*TCombobox*Listbox.selectForeground", "#ffffff")


def contrast(fg, bg):
    """WCAG contrast ratio of two '#rrggbb' colors (named colors black and white are understood)."""
    def lum(c):
        c = {"black": "#000000", "white": "#ffffff"}.get(c, c).lstrip("#")
        r, g, b = (int(c[i:i + 2], 16) / 255.0 for i in (0, 2, 4))
        f = lambda v: v / 12.92 if v <= 0.03928 else ((v + 0.055) / 1.055) ** 2.4
        return 0.2126 * f(r) + 0.7152 * f(g) + 0.0722 * f(b)
    a, b = lum(fg), lum(bg)
    return (max(a, b) + 0.05) / (min(a, b) + 0.05)
