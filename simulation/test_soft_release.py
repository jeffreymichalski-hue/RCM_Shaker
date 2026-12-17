"""Soft release: a loaded (ff) linear is lowered to rest, its gains ramp to zero, and the drive ends disabled."""
import sys, time, threading; sys.path.insert(0, ".")
from src.master import AxonMaster
from test_sim_backend import SimBackend
from src.runner import MotionRunner
from src import axon_defs as D
logs = []
m = AxonMaster(SimBackend(linear=True), log=logs.append); m.open_and_scan()
r = MotionRunner(lambda node=None: m, lambda: m, logs.append); r.select(1)
assert r.enable(1, hold=True, kp=55000.0, kd=1000.0, ff=78.0)[0]
time.sleep(0.3)
p0 = m.position()
t0 = time.monotonic()
note = r.soft_release(m, ff=78.0, kp=55000.0, kd=1000.0, log_tag="ML_sim")
dt = time.monotonic() - t0
assert "disabled" in note, note
for _ in range(100):
    m.kick(); time.sleep(0.01)
    if not (m.status_word & D.SW_OPERATION_ENABLED): break
assert not (m.status_word & D.SW_OPERATION_ENABLED), "drive still enabled after release"
assert m.targets.kp == 0.0 and m.targets.kd == 0.0 and m.targets.effort_nm == 0.0, (m.targets.kp, m.targets.kd, m.targets.effort_nm)
assert 2.5 < dt < 60.0, dt
# a group release runs members in parallel and leaves the homing counter balanced
m2 = AxonMaster(SimBackend(linear=True), log=logs.append); m2.open_and_scan()
r2 = MotionRunner(lambda node=None: (m2 if node in (None, 1) else None), lambda: m2, logs.append); r2.select(1)
r2.enable(1, hold=True, kp=55000.0, kd=1000.0, ff=0.0)
outs = r2.soft_release_many([(m2, {"ff": 0.0, "kp": 55000.0, "kd": 1000.0, "tag": "one"})])
assert len(outs) == 1 and "disabled" in outs[0] and r2.homing == 0, (outs, r2.homing)
m.stop(); m2.stop(); print("ok test_soft_release")
