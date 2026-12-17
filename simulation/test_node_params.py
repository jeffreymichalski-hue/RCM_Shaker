"""The engine must see each motor's saved home set, ff and gains through node_params (tL05 ran with none on Nov 4)."""
import sys, time, threading; sys.path.insert(0, ".")
from src.master import AxonMaster
from test_sim_backend import SimBackend
from src.runner import MotionRunner
from src.testplan import TestEngine, Step, Test, Dut
from src.syscfg import MotorCfg, home_params

logs = []
m = AxonMaster(SimBackend(linear=True), log=logs.append); m.open_and_scan()
r = MotionRunner(lambda node=None: m, lambda: m, logs.append); r.select(1)
cfg = MotorCfg(id="ML_001", type="linear", part="PB320", name="ML_001", home={"fast": 25.0, "slow": 8.0, "slow_zone": 20.0, "center": 25.0, "ff": 78.0},
               mode_gains={"5": {"kp": 55000.0, "kd": 1000.0}})
def node_params(node):
    p = home_params("linear", cfg.home); p.update({"kp": 55000.0, "kd": 1000.0}); return p
eng = TestEngine(lambda: m, r, logs.append); eng.node_params = node_params
t = Test(test_id="tx", name="x", description="", type="sequential", dut=Dut(name="x", part_number="", require_serial=False),
         steps=[Step(op="enable", node=1, params={"hold": True}), Step(op="find_center", node=1), Step(op="hold", node=1)])
assert eng.start(t, {}); 
while eng.running: time.sleep(0.1)
assert eng.outcome == "PASS", [(x.label, x.status, x.detail) for x in eng.results]
eff = [l for l in logs if "effective params" in l]
assert any("fast 25" in l and "ff 78" in l and "kp 55000" in l for l in eff), eff
assert any("search force 300 N above ff 78 N" in l for l in logs), [l for l in logs if "search force" in l]
assert "ff 78" in eng.results[0].detail and "ff 78" in eng.results[2].detail, (eng.results[0].detail, eng.results[2].detail)
m.stop(); print("ok test_node_params")
