"""System configuration: ids from discovery, names, per-motor limits and move settings, file round trip,
and the mismatch rule that keeps the discovery when a file describes different motors."""
import sys, os, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from src.syscfg import SystemConfig, motor_id, MOVE_SETTING_KEYS


def test_syscfg():
    found = [("linear", "PB320"), ("rotary", "RB430"), ("linear", "PB320")]
    cfg = SystemConfig.from_discovery(found)
    assert [m.id for m in cfg.motors] == ["ML_001", "MR_002", "ML_003"]
    assert cfg.labels() == ["ML_001", "MR_002", "ML_003"]
    cfg.motors[1].name = "shoulder pitch"
    cfg.motors[1].limits = {"max_velocity_radps": 1.0, "max_kp": 200.0}
    cfg.motors[0].moves["step"] = {k: 1.0 for k in MOVE_SETTING_KEYS}
    d = tempfile.mkdtemp(); p = os.path.join(d, "bench.json")
    cfg.save(p); assert not cfg.dirty
    back = SystemConfig.load(p)
    assert back.mismatch(found) is None
    assert back.motors[1].name == "shoulder pitch" and back.motors[1].limits["max_kp"] == 200.0
    assert back.motors[0].moves["step"]["kp"] == 1.0
    # a different system: count, then type
    assert back.mismatch(found[:2]) is not None
    assert "rotary" in back.mismatch([("linear", "PB320"), ("linear", "PB320"), ("linear", "PB320")])
    # adopt keeps the discovery ids, takes names and settings
    fresh = SystemConfig.from_discovery(found); fresh.adopt(back)
    assert fresh.motors[1].id == "MR_002" and fresh.motors[1].label() == "shoulder pitch"
    assert motor_id(7, "rotary") == "MR_007"


if __name__ == "__main__":
    test_syscfg(); print("ok test_syscfg")
