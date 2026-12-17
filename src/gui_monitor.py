"""The Monitor in its own window (the Test window's Monitor): gui_monitor_panel.MonitorPanel on its own timer. It reads the masters'
histories through bounded copies and the IMU recordings the application owns, and never touches the test, the pages or the result
panel, so it can be opened from the Test window while a test runs and keeps working while the result panel waits (0.8.61; one
Monitor for the motors and the IMUs since 0.8.79)."""
import tkinter as tk

from .gui_monitor_panel import MonitorPanel


class MonitorWindow(tk.Toplevel):
    def __init__(self, app):
        super().__init__(app)
        self.app = app
        self.title("A2 RCM Shaker Monitor")
        self.geometry(self._beside(app))
        self.minsize(900, 500)
        self.protocol("WM_DELETE_WINDOW", self.close)
        self._closed = False
        self.panel = MonitorPanel(self, app, follow_active=False, close_cmd=self.close)
        self.panel.pack(fill="both", expand=True, padx=6, pady=6)
        self.panel.refresh()                                        # the IMUs of the motors connected since the Sensors page last looked
        try:
            sel = getattr(getattr(app, "syscfg", None), "monitor", None)
            if sel:
                self.panel.apply_selection(sel)                     # the configuration's selection, every time the window opens
        except Exception:
            pass

    @staticmethod
    def _beside(app, width=1280, height=760):
        """The window's place: at the right of the application window, the same height, pulled back onto the screen when it would not
        fit (and over the right part of the application window when the screen is too narrow for both)."""
        try:
            app.update_idletasks()
            x = int(app.winfo_x()) + int(app.winfo_width()) + 8; y = int(app.winfo_y())
            sw = int(app.winfo_screenwidth()); sh = int(app.winfo_screenheight())
            height = max(500, min(height, int(app.winfo_height()) or height, sh - 80))
            if x + width > sw:
                x = max(0, sw - width - 8)
            y = max(0, min(y, sh - height - 40))
            return "%dx%d+%d+%d" % (width, height, x, y)
        except Exception:
            return "%dx%d" % (width, height)

    def show_imu(self, imu):
        return self.panel.show_imu(imu)

    def close(self):
        self._closed = True
        try:
            self.panel.close()
        except Exception:
            pass
        try:
            self.app.monitor_window = None
        except Exception:
            pass
        self.destroy()
