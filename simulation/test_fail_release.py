"""A failed step releases the test's motors softly; Stop does too (E-STOP is the only hard cut)."""
import sys, time, threading; sys.path.insert(0, ".")
from src.master import AxonMaster
from test_sim_backend import SimBackend
from src.runner import MotionRunner
from src.testplan import TestEngine, Step, Test, Dut
from src import axon_defs as D
logs = []
m = AxonMaster(SimBackend(linear=True), log=logs.append); m.open_and_scan()
r = MotionRunner(lambda node=None: m, lambda: m, logs.append); r.select(1)
eng = TestEngine(lambda: m, r, logs.append)
# a hold that is fine, then a move on a move id that does not exist -> the step fails
t = Test(test_id="tx", name="x", description="", type="sequential", dut=Dut(name="x", part_number="", require_serial=False),
         steps=[Step(op="enable", node=1, params={"hold": True}), Step(op="sync", node=1, params={"label": "never", "timeout_s": 0.3}), Step(op="hold", node=1)])
# a sync nobody else joins passes (barrier of one); force a failure through a disabled-drive move instead
# the drive is enabled and holding; a rotary move on a linear motor is refused -> the step fails while the drive is live
t.steps = [Step(op="enable", node=1, params={"hold": True}), Step(op="move", node=1, move_id="mR_B001"), Step(op="hold", node=1)]
from src.motion import Move
mv = Move.load_all()
assert eng.start(t, mv)
while eng.running: time.sleep(0.1)
st = [(x.label, x.status) for x in eng.results]
assert eng.outcome == "FAIL" and st[1][1] == "fail", st
assert any("step 2 failed: soft release of 1 motor(s)" in l for l in logs), [l for l in logs if "release" in l][:5]
for _ in range(100):
    m.kick(); time.sleep(0.01)
    if not (m.status_word & D.SW_OPERATION_ENABLED): break
assert not (m.status_word & D.SW_OPERATION_ENABLED), "the motor must be released after the failed step"
m.stop(); print("ok test_fail_release")
