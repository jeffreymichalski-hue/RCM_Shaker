"""The production test's square wave, on simulated buses: built from plain step moves, no ramp, on the coupled linear pair."""
import sys, os, time, threading
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from test_coupled_sync import setup


def test_square_from_two_step_moves():
    """The production test's square wave is made of plain step moves: a +30 step clamped by a +10 limit, then a -30 step clamped by a
    -10 limit, each held for the step's duration. On the coupled pair the levels stay at +/-10 mm from center with no drift."""
    from src.testplan import Test, Step, TestEngine
    from src.motion import Move
    logs = []
    masters, r = setup(logs)
    kw = dict(kind="step", node=1, motor_type="linear", units="mm", kp=20000, kd=300, completion="continuous", timeout_s=0.8)
    moves = {"UP": Move("UP", "to +10", amplitude=30.0, plus_limit=10, minus_limit=30, **kw), "DN": Move("DN", "to -10", amplitude=-30.0, plus_limit=30, minus_limit=10, **kw)}
    assert all(m.validate() == [] for m in moves.values())
    try:
        eng = TestEngine(lambda: masters[0], r, logs.append, group_of=lambda node: ([1, 2], 0.012))
        steps = [Step("coupled_move", 1, move_id=("UP", "DN")[k % 2], duration_s=0.8) for k in range(8)]
        t0 = time.time()
        assert eng.start(Test("SQ2", "square from steps", steps=steps), moves)
        seen = []
        while eng.running:
            seen.append((masters[0].position() or 0.0) * 1000.0); time.sleep(0.02)
        assert eng.outcome == "PASS", [(x.label, x.detail) for x in eng.results if x.status == "fail"]
        took = time.time() - t0
        print("8 half waves in %.2f s (6.4 s commanded), leader swung %.2f .. %.2f mm" % (took, min(seen), max(seen)))
        c = r._cal(1).center_rad * 1000.0                       # the simulated pair starts, and is centered, at +10 mm
        assert 6.3 < took < 8.0 and 9.5 < max(seen) - c < 12.0 and -12.0 < min(seen) - c < -9.5
    finally:
        for m in masters:
            m.stop()
