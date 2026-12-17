"""The search rule shared by the lists (tests, signals), and its use on the Test and Monitor pages (source check, no Tk)."""
import os, re, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from src.search import matches, terms

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_terms():
    assert terms("") == [] and terms("   ") == [] and terms(None) == []
    assert terms("Find  HOME") == ["find", "home"] and terms('"skew guard" tm01') == ["skew guard", "tm01"]


def test_matches():
    assert matches("", "anything") and matches("   ", "anything")                      # an empty box shows everything
    assert matches("rcm", "tm01", "RCM tester: coupled linear sine, 30 s")            # case does not matter; any field
    assert matches("coupled sine", "RCM tester: coupled linear sine")                   # every word, in any order
    assert matches("sine coupled", "RCM tester: coupled linear sine") and not matches("coupled rotary", "RCM tester: coupled linear sine")
    assert matches("pos", "Sensing__Joint__Pos__value_ro") and matches("joint pos", "Sensing__Joint__Pos__value_ro")     # parts of words
    assert matches('"linear sine"', "coupled linear sine, 30 s") and not matches('"sine linear"', "coupled linear sine, 30 s")   # a quoted phrase is in order
    assert not matches("zzz", "a", "b") and matches("a b", "a", "b")                    # the words may be in different fields
    assert matches("1", 1.0)                                                            # non-text fields are accepted


def test_the_pages_use_it():
    gt = open(os.path.join(HERE, "src", "gui_test.py"), encoding="utf-8").read()
    gui = open(os.path.join(HERE, "src", "gui.py"), encoding="utf-8").read()
    for need in ("def _fill_tests(self):", "from .search import matches", "matches(q, t.test_id, t.name, dut, t.type, t.description)",
                 'self.var_test_q.trace_add("write", lambda *a: self._fill_tests())', "self.lbl_test_count"):
        assert need in gt, need
    assert "self.tests = Test.load_all(); self.moves = Move.load_all()\n        self._fill_tests()" in gt        # typing does not re-read the disk
    mon = open(os.path.join(HERE, "src", "gui_monitor_panel.py"), encoding="utf-8").read()          # the Monitor's signal list (0.8.79)
    for need in ("self.var_q = tk.StringVar()", 'self.var_q.trace_add("write", lambda *a: self._fill_signals())',
                 "cat = SIG.catalog(self.motor_vars.keys(), drive, q)", "No signals match."):
        assert need in mon, need
    assert "var_signal_q" not in gui


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn(); print("ok", name)
