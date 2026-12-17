"""Find Home on three simulated buses at the same time, through one runner: the node context is
thread-local, so three threads homing three motors do not disturb each other."""
import sys, os, time, threading
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from src.master import AxonMaster
from test_sim_backend import SimBackend
from src.runner import MotionRunner
from src.syscfg import home_params


def test_home_all():
    logs = []
    masters = []
    for name, b in (("sim-rotary", SimBackend()), ("sim-linear", SimBackend(linear=True)), ("sim-linear17", SimBackend(linear=True, legacy=True))):
        m = AxonMaster(b, log=logs.append); m.bus_name = name; m.multi_bus = True; m.open_and_scan(); masters.append(m)
    r = MotionRunner(lambda node=None: masters[(node or 1) - 1], lambda: masters[0], logs.append)
    try:
        for n in (1, 2, 3):
            assert r.select(n)[0]
            lin = masters[n - 1].motor_type == "linear"
            assert r.apply_limits({"max_velocity_radps": 10.0, "max_kp": 1e6, "max_kd": 1e4, "max_spring_nm": 1e6, "max_motor_current_a": 1e3} if lin else
                                  {"max_velocity_radps": 1.2, "max_kp": 200.0, "max_kd": 5.0, "max_spring_nm": 8.0, "max_motor_current_a": 3.0}, n)[0]
            assert r.enable(n)[0], logs[-3:]
        ab = threading.Event(); res = {}
        def work(n):
            res[n] = r.find_center(n, home_params(masters[n - 1].motor_type), ab)
        ths = [threading.Thread(target=work, args=(n,)) for n in (1, 2, 3)]
        t0 = time.time()
        for t in ths: t.start()
        for t in ths: t.join(180)
        for n in (1, 2, 3):
            ok, detail = res.get(n, (False, "no result"))
            assert ok, (n, detail)
            assert r._cal_valid(n), n
        # each calibration carries its own motor type and unit: none of them bled into another
        assert r.nodes[1].motor_type == "rotary" and r.nodes[2].motor_type == "linear" and r.nodes[3].motor_type == "linear"
        assert r.nodes[1].serial == "sim-rotary" and r.nodes[2].serial == "sim-linear"
        print("three motors homed together in %.1f s" % (time.time() - t0))
    finally:
        for m in masters:
            m.stop()


if __name__ == "__main__":
    test_home_all(); print("ok test_home_all")
