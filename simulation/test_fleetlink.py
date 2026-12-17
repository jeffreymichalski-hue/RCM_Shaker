"""The AxonFleet link: beacon, endpoint, key and configuration push, hash agreement (no Tk, loopback only)."""
import json, os, socket, sys, tempfile, time, types, urllib.request, urllib.error
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from src import fleetlink as FL, syscfg as S

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def app(tmp):
    cfg = S.SystemConfig.from_discovery([("linear", "PB320"), ("linear", "PB320"), ("rotary", "RB430")]); cfg.robot = "torso_arm"
    cfg.path = os.path.join(tmp, "systems", "arm_rcm.json")
    a = types.SimpleNamespace(syscfg=cfg, logs=[], calls=[])
    a.log = lambda m: a.logs.append(m)
    a.after = lambda ms, fn: a.calls.append(fn())
    a.ui_call = lambda fn, *args: a.calls.append(fn(*args))              # the Tk thread's queue, run at once here
    a.fleet_config_arrived = lambda n, p: ("arrived", n, p)
    return a


def post(url, obj):
    req = urllib.request.Request(url, data=json.dumps(obj).encode(), headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read().decode())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode())


def test_hash_matches_axonfleet_and_to_dict_is_the_saved_file():
    tmp = tempfile.mkdtemp(); a = app(tmp)
    a.syscfg.save()
    assert json.load(open(a.syscfg.path)) == a.syscfg.to_dict()
    want = __import__("hashlib").sha256(json.dumps({"format": "axondrive.system/1", "system": a.syscfg.to_dict()}, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()).hexdigest()
    assert FL.payload_hash(a.syscfg.to_dict()) == want


def test_beacon_endpoint_key_and_push():
    tmp = tempfile.mkdtemp(); a = app(tmp)
    lis = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); lis.bind(("127.0.0.1", 0)); lis.settimeout(3)
    link = FL.FleetLink(a, os.path.join(tmp, "a2_rcm_shaker_settings.json"), beacon_port=lis.getsockname()[1], endpoint_port=0, beacon_target="127.0.0.1", simulate=True)
    assert link.robot_id.startswith("sim-") and link.info()["type"] == "torso_arm" and link.info()["imported"] is False
    link.start()
    link.send_beacon()
    b = json.loads(lis.recv(4096).decode())
    assert b["beacon"] == 1 and b["id"] == link.robot_id and b["port"] == link.port and b["hash"] == FL.payload_hash(a.syscfg.to_dict()) and b["motors"] == 3
    base = "http://127.0.0.1:%d" % link.port
    info = json.loads(urllib.request.urlopen(base + "/axondrive/info").read())
    assert info["id"] == link.robot_id and info["config"] == "arm_rcm"
    cfgr = json.loads(urllib.request.urlopen(base + "/axondrive/config").read())
    assert cfgr["payload"]["system"] == a.syscfg.to_dict() and cfgr["name"] == "arm_rcm"
    st, r = post(base + "/axondrive/key", {"key": "k1", "fleet_url": "http://fleet:8470", "robot": "ARM-7"})
    assert st == 200 and r["id"] == "ARM-7" and json.load(open(os.path.join(tmp, "fleet.json")))["key"] == "k1"
    assert post(base + "/axondrive/key", {"key": "k2", "fleet_url": "x"})[0] == 409                          # the first key is kept
    assert post(base + "/axondrive/key", {"key": "k1", "fleet_url": "x"})[0] == 200                          # the same key again is fine
    assert link.info()["imported"] is True and link.info()["id"] == "ARM-7"
    # the fleet pushes a configuration
    sysd = a.syscfg.to_dict(); sysd["motors"][0]["limits"]["max_kp"] = 12345.0
    old = S.SYSCFG_DIR; S.SYSCFG_DIR = os.path.join(tmp, "systems")
    try:
        assert post(base + "/axondrive/config", {"key": "bad", "name": "arm_rcm", "payload": {"format": FL.FORMAT, "system": sysd}})[0] == 403
        st, r = post(base + "/axondrive/config", {"key": "k1", "name": "arm_rcm", "payload": {"format": FL.FORMAT, "system": sysd}, "version": "v-1"})
        assert st == 200 and json.load(open(r["result"]["path"]))["motors"][0]["limits"]["max_kp"] == 12345.0
        assert link.pushed[-1][0] == "arm_rcm.json" and a.calls[-1][0] == "arrived" and json.load(open(os.path.join(tmp, "fleet.json")))["assigned_version"] == "v-1"
        assert post(base + "/axondrive/config", {"key": "k1", "name": "../evil", "payload": {"format": "nope"}})[0] == 403
    finally:
        S.SYSCFG_DIR = old
    assert any("imported into the fleet" in m for m in a.logs)
    link.stop()


def test_log_lines_and_test_results_go_to_the_fleet():
    import threading
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    got = []
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a): pass
        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])).decode()); got.append((self.path, body))
            d = b'{"ok": true, "sync": "in_sync"}'; self.send_response(200); self.send_header("Content-Length", str(len(d))); self.end_headers(); self.wfile.write(d)
    srv = ThreadingHTTPServer(("127.0.0.1", 0), H); threading.Thread(target=srv.serve_forever, daemon=True).start()
    tmp = tempfile.mkdtemp(); a = app(tmp)
    link = FL.FleetLink(a, os.path.join(tmp, "a2_rcm_shaker_settings.json"), endpoint_port=0, beacon_target="127.0.0.1", beacon_port=1)
    a.fleet_activity = lambda: {"cycles": 5, "estop": False}
    assert link.report_once() is None                                                      # no key: nothing sent
    link.accept_key("k", "http://127.0.0.1:%d" % srv.server_address[1], "ARM-1")
    link.note_log("10:00:00  something happened"); link.note_log("10:00:01  and again")
    link.report_once()
    path, body = got[-1]
    assert path == "/api/robot/report" and body["activity"]["cycles"] == 5 and body["log"] == ["10:00:00  something happened", "10:00:01  and again"] and body["session"] == link.session
    link.report_once(); assert got[-1][1]["log"] == []                                       # sent once
    # a finished test: the report JSON and every motor's recording, decimated
    from collections import deque
    import threading as th
    class M:
        lock = th.RLock(); label = "ML_001"; node = 1
        hist_t = deque([i / 400.0 for i in range(800)]); hist = {"pos": deque([float(i) for i in range(800)]), "vel": deque([0.5] * 800)}
    rp = os.path.join(tmp, "reports", "t_R001_x"); os.makedirs(os.path.dirname(rp))
    json.dump({"test_id": "t_R001", "name": "n", "outcome": "PASS", "started": "2026-11-09 10:00:00", "duration_s": 3.0, "steps": [{"index": 0, "label": "l", "status": "pass", "detail": "d"}]}, open(rp + ".json", "w"))
    eng = types.SimpleNamespace(csv_path=rp + ".csv", outcome="PASS", started_str="x", results=[], test=types.SimpleNamespace(test_id="t_R001", name="n"))
    out = link.send_test_result(eng, [M()])
    path, body = got[-1]
    assert path == "/api/robot/test_result" and body["report"]["outcome"] == "PASS" and body["report_file"] == "t_R001_x.csv" and body["session"] == link.session
    lines = body["monitor"]["ML_001"].split("\n"); assert lines[0] == "t_s,pos,vel" and len(lines) == 101 and lines[1].startswith("0.0000,0,0.5") and lines[2].startswith("0.0200,8,")
    assert link.results_sent == 1 and any("sent to the fleet" in m for m in a.logs)
    srv.shutdown()


def test_disabled_link_does_nothing_and_app_wiring_is_in_source():
    tmp = tempfile.mkdtemp(); a = app(tmp)
    link = FL.FleetLink(a, os.path.join(tmp, "s.json"), enabled=False); link.start(); assert link.server is None and not a.logs
    g = open(os.path.join(HERE, "src", "gui.py")).read()
    assert "app.after(500, app.start_fleet_link)" in g and "def fleet_config_arrived" in g and "self.fleet.stop()" in g


if __name__ == "__main__":
    for n, f in sorted(globals().items()):
        if n.startswith("test_") and callable(f):
            f(); print("ok", n)
