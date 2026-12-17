"""What makes this build the A2 RCM Shaker and not AxonDrive: the one system configuration, the one test, and the moves that test uses.

The files come from an AxonDrive checkout (tools/import_from_axondrive.py copies them and gives them these names):

    AxonDrive                              A2 RCM Shaker
    systems/arm_rcm_R1_L2_L3.json     ->   systems/a2_rcm_shaker_test_config.json
    tests/t_R001_R1_L2_L3.json        ->   tests/a2_rcm_shaker_test.json
    moves/<each move the test names>  ->   moves/<same name>

Nothing here needs Tk or a bus, so it is tested headless (simulation/test_shaker.py).
"""
import json
import os
from typing import Dict, List

CONFIG_FILE = "a2_rcm_shaker_test_config.json"          # in systems/
TEST_FILE = "a2_rcm_shaker_test.json"                   # in tests/
TEST_ID = "a2_rcm_shaker_test"
SOURCE_CONFIG = "arm_rcm_R1_L2_L3.json"                 # their names in AxonDrive
SOURCE_TEST = "t_R001_R1_L2_L3.json"
SOURCE_TEST_ID = "t_R001_R1_L2_L3"
CONTEXT = "R"                                           # the RCM fixture's moves: mL_R###, mR_R###


def moves_of(test: dict) -> List[str]:
    """The move ids a test's steps name, each once, in the order they first appear."""
    out = []
    for s in test.get("steps", []):
        mid = str(s.get("move_id") or "")
        if mid and mid not in out:
            out.append(mid)
    return out


def convert_test(test: dict) -> dict:
    """AxonDrive's t_R001_R1_L2_L3 as this build's test: its id, and its system step naming this build's configuration file.
    Every step, limit and criterion is kept exactly as it is."""
    t = json.loads(json.dumps(test))
    t["test_id"] = TEST_ID
    if "description" in t:
        t["description"] = str(t["description"]).replace(SOURCE_CONFIG, CONFIG_FILE)
    for s in t.get("steps", []):
        p = s.get("params") or {}
        if s.get("op") == "system" and p.get("config") in (SOURCE_CONFIG, CONFIG_FILE, "", None):
            p["config"] = CONFIG_FILE
            p.pop("interfaces", None)              # the ports are this computer's: Settings > Network ports, not the test
            s["params"] = p
    return t


def convert_config(config: dict, keep_ports: dict = None) -> dict:
    """AxonDrive's configuration as this build's: unchanged, plus the "ports" section (ports.py). keep_ports: the section of the file
    being replaced, so an import does not undo the ports chosen on this computer."""
    from . import ports as PT
    c = json.loads(json.dumps(config))
    ids = [(m.get("id", ""), m.get("type", "rotary")) for m in c.get("motors", [])]
    c["ports"] = PT.normalize(keep_ports if keep_ports is not None else c.get("ports"), [i for i, _ in ids])
    return c


def import_from(axondrive_dir: str, here: str, log=print) -> Dict[str, str]:
    """Copy the configuration, the test and the test's moves out of an AxonDrive checkout into this project, under this build's names.
    Returns {file written: its source}. Raises FileNotFoundError naming the first file that is missing."""
    def need(*parts):
        p = os.path.join(axondrive_dir, *parts)
        if not os.path.isfile(p):
            raise FileNotFoundError("%s not found - is %s an AxonDrive checkout?" % (p, axondrive_dir))
        return p

    def read(p):
        with open(p) as f:
            return json.load(f)

    def write(p, data):
        os.makedirs(os.path.dirname(p), exist_ok=True)
        tmp = p + ".tmp"
        with open(tmp, "w") as f:
            json.dump(data, f, indent=2)
            f.write("\n")
        os.replace(tmp, p)

    done = {}
    src_cfg, src_test = need("systems", SOURCE_CONFIG), need("tests", SOURCE_TEST)
    test = read(src_test)
    moves = moves_of(test)
    src_moves = [need("moves", m + ".json") for m in moves]            # all found before anything is written
    dst_cfg = os.path.join(here, "systems", CONFIG_FILE)
    old_ports = None
    if os.path.isfile(dst_cfg):
        try:
            old_ports = read(dst_cfg).get("ports")
        except Exception:
            old_ports = None
    write(dst_cfg, convert_config(read(src_cfg), keep_ports=old_ports)); done[dst_cfg] = src_cfg
    dst_test = os.path.join(here, "tests", TEST_FILE)
    write(dst_test, convert_test(test)); done[dst_test] = src_test
    mdir = os.path.join(here, "moves")
    os.makedirs(mdir, exist_ok=True)
    for old in os.listdir(mdir):                                        # only the moves this test needs
        if old.endswith(".json") and old[:-5] not in moves:
            os.remove(os.path.join(mdir, old)); log("removed moves/%s (the test does not use it)" % old)
    for m, p in zip(moves, src_moves):
        d = os.path.join(mdir, m + ".json")
        write(d, read(p)); done[d] = p
    for d, s in done.items():
        log("%s  <-  %s" % (os.path.relpath(d, here), s))
    return done
