"""A widget subclass must not overwrite the names Tkinter keeps for itself.

Tk stores each widget's path in `_w` (a child's path is built from its master's), and a ttk widget has methods such as `state` and `info`;
a class that assigns `self._w = 0` or `self.state = ...` breaks its own children or its own methods, and only on a real display (the stand-in
widgets of test_gui_stubs.py now build `_w` paths like Tk, which catches the first kind there too). This reads the source of every class in src/
that derives from a tk or ttk class and fails on an assignment to one of those names. No Tk needed.
"""
import ast, glob, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# names Tkinter's Misc / Pack / Place / Grid / Widget classes use as attributes or methods (a subset that is easy to hit by accident)
RESERVED = {"_w", "_name", "master", "tk", "children", "widgetName", "_tclCommands", "_last_child_ids",
            "info", "keys", "size", "slaves", "propagate", "focus", "grid", "pack", "place", "lift", "lower", "update", "config", "configure",
            "bind", "after", "destroy", "quit", "forget", "cget", "state", "image_names", "register", "setvar", "getvar", "wait_window", "event_generate"}
WIDGET_MODULES = {"tk", "ttk", "tkinter"}


def _bases_are_tk(cls):
    for b in cls.bases:
        node = b
        while isinstance(node, ast.Attribute):
            node = node.value
        if isinstance(node, ast.Name) and node.id in WIDGET_MODULES and isinstance(b, ast.Attribute):
            return True
    return False


def _self_assignments(cls):
    for node in ast.walk(cls):
        targets = []
        if isinstance(node, ast.Assign):
            targets = node.targets
        elif isinstance(node, (ast.AugAssign, ast.AnnAssign)):
            targets = [node.target]
        for t in targets:
            for sub in ast.walk(t):
                if isinstance(sub, ast.Attribute) and isinstance(sub.value, ast.Name) and sub.value.id == "self":
                    yield sub.attr, sub.lineno


def test_no_widget_overwrites_a_tkinter_name():
    seen = 0
    bad = []
    for path in sorted(glob.glob(os.path.join(HERE, "src", "*.py"))):
        tree = ast.parse(open(path, encoding="utf-8").read())
        for cls in [n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)]:
            if not _bases_are_tk(cls):
                continue
            seen += 1
            for attr, line in _self_assignments(cls):
                if attr in RESERVED:
                    bad.append("%s:%d  %s.%s" % (os.path.basename(path), line, cls.name, attr))
    assert seen >= 15, seen                                    # it did look at the widget classes (BannerHeader, ConfigSidebar, RobotsFrame ...)
    assert not bad, "assigns a name Tkinter uses: " + ", ".join(bad)


def test_the_check_itself_catches_the_bug():
    src = "import tkinter as tk\nclass B(tk.Frame):\n    def __init__(self, p):\n        super().__init__(p)\n        self._w = 0\n"
    cls = [n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.ClassDef)][0]
    assert _bases_are_tk(cls) and [a for a, _ in _self_assignments(cls) if a in RESERVED] == ["_w"]
    ok = "import tkinter as tk\nclass B(tk.Frame):\n    def __init__(self, p):\n        super().__init__(p)\n        self._bw = 0\n"
    cls = [n for n in ast.walk(ast.parse(ok)) if isinstance(n, ast.ClassDef)][0]
    assert not [a for a, _ in _self_assignments(cls) if a in RESERVED]


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn(); print("ok", name)
