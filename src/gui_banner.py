"""The header every sub-window carries: the banner (logo, "A2 RCM Shaker <window>", running figure) with the E-STOP status and the E-STOP button
under it. The Configure, Test and Analyze windows get this from the application itself (gui.py: its banner and top row, retitled by
LaunchOverlay); the Help window and the Simulator window use this widget.
"""
import tkinter as tk
from tkinter import ttk

from . import banner as BN
from . import theme as T

try:
    from PIL import Image, ImageTk
except ImportError:                                  # no Pillow: no picture, the row with the E-STOP is still there
    Image = ImageTk = None

POLL_MS = 300


class BannerHeader(tk.Frame):
    def __init__(self, parent, app, title):
        super().__init__(parent, bg=T.BANNER_BG)
        self.app = app
        self.title = title
        self._bw = 0
        self._img = None
        self.src = BN.render(title) if Image is not None else None
        self.lbl = tk.Label(self, bg=T.BANNER_BG, bd=0)
        self.lbl.pack(fill="x")
        row = ttk.Frame(self, padding=6)
        row.pack(fill="x")
        from . import __version__
        ttk.Label(row, text="A2 RCM Shaker", style="Big.TLabel").pack(side="left")
        ttk.Label(row, text="v%s" % __version__, foreground=T.MUTED, font=("TkDefaultFont", 9)).pack(side="left", padx=(4, 0), pady=(3, 0))
        ttk.Label(row, text=title, foreground=T.MUTED).pack(side="left", padx=14)
        ttk.Button(row, text="E-STOP", style="Estop.TButton", command=self._estop, width=10).pack(side="right")
        self.lbl_estop = ttk.Label(row, text="ESTOP ?", font=("TkDefaultFont", 11, "bold"), foreground=T.MUTED)
        self.lbl_estop.pack(side="right", padx=10)
        self.bind("<Configure>", self._on_configure)
        self._poll()

    def _estop(self):
        self.app.estop()

    def _apply(self, w):
        if self.src is None:
            return
        h = BN.compact_height(w)                                 # the compact banner (0.8.63), as the application's own
        try:
            self._img = ImageTk.PhotoImage(BN.render_sized(self.title, w, h))
            self.lbl.configure(image=self._img)
        except Exception:
            pass

    def _on_configure(self, event):
        """Scale the banner to the width of the window (aspect kept), as the application's own banner does."""
        if event.widget is not self:
            return
        w = max(200, self.winfo_width())
        if w != self._bw:
            self._bw = w
            self._apply(w)

    def set_title(self, title):
        self.title = title
        if Image is not None:
            self.src = BN.render(title)
            self._apply(max(200, self._bw or self.winfo_width()))

    def refresh(self):
        """The E-STOP state as the application reports it (the same text and colour as the launch frame's panel)."""
        text, color = self.app.status_snapshot().get("estop", ("ESTOP ?", None))
        self.lbl_estop.configure(text=text, foreground=color or T.MUTED)

    def _poll(self):
        try:
            if self.winfo_exists():
                self.refresh()
        except tk.TclError:
            return
        self.after(POLL_MS, self._poll)
