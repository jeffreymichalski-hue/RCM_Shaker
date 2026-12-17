"""The link between this A2 RCM Shaker and AxonFleet, so a bench or a robot is found, imported and tracked without typing anything.

Three parts, all standard library, all optional (nothing here is needed to drive a motor):
  beacon    every BEACON_S seconds a UDP broadcast on the LAN: who I am (robot id, type), what I run (configuration, hash), where to reach me
  endpoint  a small HTTP server: GET /axondrive/info and /config (what I run), POST /axondrive/config (the fleet sends a configuration:
            written to systems/<name>.json), POST /axondrive/key (the fleet hands me my key, once: the first key is kept, a second is refused)
  reporter  with a key: every REPORT_S seconds POST what I run to the fleet (the same report the stand-alone agent makes)
The robot id is the hostname unless fleet.json next to a2_rcm_shaker_settings.json says otherwise. The hash is AxonFleet's payload hash: SHA-256 of
the canonical JSON of {"format": "axondrive.system/1", "system": <the file>}.
"""
import hashlib
import json
import os
import socket
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

FORMAT = "axondrive.system/1"
BEACON_PORT, ENDPOINT_PORT = 8471, 8472
BEACON_S, REPORT_S = 3.0, 5.0


def canonical(obj):
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), ensure_ascii=False)


def payload_of(system: dict) -> dict:
    return {"format": FORMAT, "system": system}


def payload_hash(system: dict) -> str:
    return hashlib.sha256(canonical(payload_of(system)).encode("utf-8")).hexdigest()


class FleetFile:
    """fleet.json: this robot's id, type, and the key and fleet URL once imported."""
    def __init__(self, path):
        self.path = path
        self.data = {}
        if os.path.exists(path):
            try:
                self.data = json.load(open(path, encoding="utf-8"))
            except (OSError, ValueError):
                self.data = {}

    def save(self):
        os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
        json.dump(self.data, open(self.path, "w", encoding="utf-8"), indent=2)

    def get(self, k, d=None):
        return self.data.get(k, d)


class FleetLink:
    def __init__(self, app, settings_path, enabled=True, beacon_port=BEACON_PORT, endpoint_port=ENDPOINT_PORT, beacon_target="255.255.255.255",
                 simulate=False):
        """app: the application (reads .syscfg; its log()); settings_path: a2_rcm_shaker_settings.json, fleet.json goes beside it."""
        self.app, self.enabled, self.sim = app, enabled, simulate
        self.file = FleetFile(os.path.join(os.path.dirname(settings_path), "fleet.json"))
        self.beacon_port, self.beacon_target = beacon_port, beacon_target
        self.robot_id = self.file.get("robot_id") or (("sim-" if simulate else "") + socket.gethostname().split(".")[0])
        self.server = None
        self.port = endpoint_port
        self._stop = threading.Event()
        self.last_report = None
        self.recorder = None
        self.last_session = (None, None)                  # the files and analysis of the last closed recording (0.8.100)
        self.pushed = []
        self.session = time.strftime("%Y%m%d_%H%M%S") + "_" + socket.gethostname().split(".")[0]      # the id of this A2 RCM Shaker session
        self._log_lines = []                                 # status log lines not yet sent
        self._log_lock = threading.Lock()
        self.results_sent = 0                                     # (name, path) of configurations the fleet sent, newest last

    # ---------------------------------------------------------------- what I run
    def system(self):
        try:
            return self.app.syscfg.to_dict()
        except Exception:
            return {"version": 1, "motors": [], "couplings": {}}

    def info(self):
        cfg = self.app.syscfg
        sysd = self.system()
        return {"id": self.robot_id, "type": str(getattr(cfg, "robot", "") or "unknown"), "config": os.path.splitext(os.path.basename(getattr(cfg, "path", "") or ""))[0],
                "hash": payload_hash(sysd), "motors": len(sysd.get("motors", [])), "port": self.port, "simulator": bool(self.sim),
                "imported": bool(self.file.get("key")), "fleet": self.file.get("fleet_url", ""), "axondrive": _version()}

    # ---------------------------------------------------------------- start / stop
    def start(self):
        if not self.enabled:
            return
        try:
            self.server = _QuietServer(("0.0.0.0", self.port), _handler(self))      # no getfqdn: a DNS lookup blocked the window for seconds
            self.port = self.server.server_address[1]
            threading.Thread(target=self.server.serve_forever, daemon=True).start()
        except OSError as e:
            self._log("fleet link: the endpoint could not listen on port %d (%s); another A2 RCM Shaker may be running" % (self.port, e))
            self.server = None
        threading.Thread(target=self._beacon_loop, daemon=True).start()
        threading.Thread(target=self._report_loop, daemon=True).start()
        self._log("fleet link: announcing as %s on the LAN (UDP %d), endpoint on port %d" % (self.robot_id, self.beacon_port, self.port))

    def stop(self):
        self._stop.set()
        if self.server:
            self.server.shutdown()

    def _log(self, msg):
        try:
            self.app.log(msg)
        except Exception:
            pass

    # ---------------------------------------------------------------- beacon and report
    def beacon_bytes(self):
        return json.dumps(dict(self.info(), beacon=1)).encode("utf-8")

    def send_beacon(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            s.sendto(self.beacon_bytes(), (self.beacon_target, self.beacon_port))
        finally:
            s.close()

    def _beacon_loop(self):
        while not self._stop.wait(BEACON_S):
            try:
                self.send_beacon()
            except OSError:
                pass

    def report_once(self):
        url, key = self.file.get("fleet_url"), self.file.get("key")
        if not (url and key):
            return None
        i = self.info()
        try:
            act = self.app.fleet_activity()
        except Exception:
            act = {}
        body = {"robot": self.robot_id, "key": key, "version": self.file.get("assigned_version"), "hash": i["hash"], "drift": [], "status": "ok", "activity": act,
                "session": self.session, "log": self._take_log()}
        req = urllib.request.Request(url.rstrip("/") + "/api/robot/report", data=json.dumps(body).encode(), headers={"Content-Type": "application/json"}, method="POST")
        with urllib.request.urlopen(req, timeout=10) as r:
            self.last_report = json.loads(r.read().decode())
        return self.last_report

    def note_log(self, line):
        """Every Status Log line, queued for the fleet (sent with the next report, in batches)."""
        with self._log_lock:
            self._log_lines.append(line)
            del self._log_lines[:-500]

    def _take_log(self):
        with self._log_lock:
            lines, self._log_lines = self._log_lines, []
        return lines

    def _post(self, path, body, timeout=20):
        url = self.file.get("fleet_url")
        req = urllib.request.Request(url.rstrip("/") + path, data=json.dumps(body).encode(), headers={"Content-Type": "application/json"}, method="POST")
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode())

    def start_session_recording(self, eng, masters):
        """Called when a test starts: record every motor for the whole test."""
        stem = os.path.splitext(getattr(eng, "csv_path", "") or "")[0]
        if not stem:
            return None
        try:
            for m in masters:
                m.label = getattr(m, "label", None) or "node%d" % getattr(m, "node", 0)
            name_fn = (lambda lab: eng.run_file(lab + "_monitor", "csv")) if hasattr(eng, "run_file") else None
            rec = SessionRecorder(masters, stem, name_fn=name_fn)
            rec.start()
            self.recorder = rec
            self._log("fleet link: recording %d motor(s) for the test (%s)" % (len(masters), os.path.basename(name_fn("<motor>")) if name_fn else os.path.basename(stem) + "_monitor_*.csv"))
            return rec
        except Exception as e:
            self._log("fleet link: the session recording could not start (%s)" % e)
            return None

    def finish_session_recording(self, analysis_path=None):
        """Called when the test ends: stop the recording and analyze it. Returns (files, analysis) or (None, None). The analysis JSON goes to
        analysis_path when given (0.8.100: the run's folder after its _PASSED/_FAILED rename), else next to the recorder's stem."""
        rec = getattr(self, "recorder", None)
        self.recorder = None
        if rec is None:
            return None, None
        files = rec.stop()
        analysis = analyze_session(files)
        try:
            with open(analysis_path or (rec.stem + "_analysis.json"), "w", encoding="utf-8") as fh:
                json.dump({"files": files, "analysis": analysis, "started": rec.started, "recorded_s": time.time() - rec.started}, fh, indent=1)
            from . import analysis as AN
            for lab, a in analysis.items():
                if "signals" in a:
                    self._log("analysis %s: %s" % (lab, "; ".join(AN.summary_lines(a))))
        except Exception as e:
            self._log("fleet link: the analysis was not written (%s)" % e)
        return files, analysis

    @staticmethod
    def _analysis_path(eng):
        try:
            return eng.run_file("report_analysis", "json") if hasattr(eng, "run_file") else None
        except Exception:
            return None

    def end_session_recording(self, eng):
        """The test is over: the motors' recording stops and is analyzed whether or not a fleet is configured (0.8.100; before, a station
        without a fleet key kept recording after the test - the drain every second went on for as long as the window was open)."""
        try:
            self.last_session = self.finish_session_recording(self._analysis_path(eng))
        except Exception as e:
            self._log("fleet link: the recording was not closed (%s)" % e)
            self.last_session = (None, None)
        return self.last_session

    def send_test_result(self, eng, masters):
        """A finished test: its report (steps, verdict) and the Monitor's recording of every motor over the test, decimated to 50 Hz, to the fleet.
        Returns what the fleet answered, or None without a key. Never raises."""
        if not (self.file.get("fleet_url") and self.file.get("key")):
            return None
        try:
            t = eng.test
            report = None
            jp = os.path.splitext(eng.csv_path)[0] + ".json" if getattr(eng, "csv_path", "") else ""
            if jp and os.path.exists(jp):
                report = json.load(open(jp, encoding="utf-8"))
            if report is not None:
                report.setdefault("axondrive", _version())
            if report is None:
                report = {"test_id": t.test_id, "name": t.name, "outcome": eng.outcome, "started": eng.started_str,
                          "steps": [{"index": r.index, "label": r.label, "status": r.status, "detail": r.detail} for r in eng.results]}
            if getattr(self, "recorder", None) is not None:
                files, analysis = self.finish_session_recording(self._analysis_path(eng))
            else:
                files, analysis = getattr(self, "last_session", (None, None))   # 0.8.100: closed by the GUI at the test's end (end_session_recording)
            monitor = {}
            if files:                                            # the whole test, decimated to 50 Hz for the fleet; the full file stays on disk
                from . import analysis as AN
                for lab, f in files.items():
                    try:
                        t_, cols = AN.read_csv(f["path"], every=8)
                        keys = sorted(cols)
                        monitor[lab] = "\n".join(["t_s," + ",".join(keys)] + ["%.4f," % t_[i] + ",".join("%.6g" % cols[k][i] for k in keys) for i in range(len(t_))])
                    except Exception:
                        continue
            else:
                for m in masters:
                    try:
                        monitor[getattr(m, "label", None) or "node%d" % getattr(m, "node", 0)] = self._history_csv(m, every=8)
                    except Exception:
                        continue
            root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            rel = lambda p: os.path.relpath(p, root) if p else ""
            stem = os.path.splitext(getattr(eng, "csv_path", "") or "")[0]
            body = {"robot": self.robot_id, "key": self.file.get("key"), "session": self.session, "report": report, "monitor": monitor,
                    "report_file": os.path.basename(getattr(eng, "csv_path", "") or ""), "analysis": analysis or {},
                    "files": {"root": root, "report_csv": rel(stem + ".csv") if stem else "", "report_json": rel(stem + ".json") if stem else "",
                              "report_txt": rel(stem + ".txt") if stem and os.path.exists(stem + ".txt") else "", "analysis": rel(self._analysis_path(eng) or (stem + "_analysis.json")) if files else "",
                              "monitor": {lab: rel(f["path"]) for lab, f in (files or {}).items()}}}
            out = self._post("/api/robot/test_result", body, timeout=60)
            self.results_sent += 1
            self._log("fleet link: test result %s %s sent to the fleet (%d recording(s), analysis %s)" % (report.get("test_id"), report.get("outcome"), len(monitor), "included" if analysis else "none"))
            return out
        except Exception as e:
            self._log("fleet link: the test result was not sent (%s)" % e)
            return None

    @staticmethod
    def _history_csv(m, every=8):
        """The master's 400 Hz history as CSV text, one row in `every` (8: 50 Hz), relative time."""
        with m.lock:
            ts = list(m.hist_t)
            keys = sorted(m.hist.keys())
            cols = {k: list(m.hist[k]) for k in keys}
        if not ts:
            return ""
        t0 = ts[0]
        lines = ["t_s," + ",".join(keys)]
        for i in range(0, len(ts), every):
            lines.append("%.4f," % (ts[i] - t0) + ",".join(("%.6g" % cols[k][i]) if i < len(cols[k]) else "" for k in keys))
        return "\n".join(lines)

    def _report_loop(self):
        failing = False
        while not self._stop.wait(REPORT_S):
            try:
                self.report_once()
                if failing:
                    self._log("fleet link: reporting to %s again" % self.file.get("fleet_url")); failing = False
            except Exception as e:
                if not failing and self.file.get("key"):
                    self._log("fleet link: cannot report to %s (%s); check fleet_url in fleet.json" % (self.file.get("fleet_url"), e)); failing = True

    # ---------------------------------------------------------------- what the fleet may do to me
    def accept_key(self, key, fleet_url, robot_id=None):
        if self.file.get("key") and self.file.get("key") != key:
            return False, "this A2 RCM Shaker already belongs to a fleet; remove fleet.json to re-import it"
        self.file.data.update({"key": key, "fleet_url": fleet_url, "robot_id": robot_id or self.robot_id, "imported": time.strftime("%Y-%m-%d %H:%M:%S")})
        self.file.save()
        self.robot_id = self.file.data["robot_id"]
        self._log("fleet link: imported into the fleet at %s as %s" % (fleet_url, self.robot_id))
        return True, "imported"

    def accept_config(self, key, name, payload, version=None):
        if not key or key != self.file.get("key"):
            return False, "wrong key"
        if payload.get("format") != FORMAT or "motors" not in payload.get("system", {}):
            return False, "not an A2 RCM Shaker system payload"
        from .syscfg import SYSCFG_DIR
        name = os.path.basename(str(name or "fleet")).replace(" ", "_")
        if not name.endswith(".json"):
            name += ".json"
        path = os.path.join(SYSCFG_DIR, name)
        os.makedirs(SYSCFG_DIR, exist_ok=True)
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(payload["system"], fh, indent=2)
        os.replace(tmp, path)
        self.file.data["assigned_version"] = version; self.file.data["assigned_hash"] = payload_hash(payload["system"]); self.file.save()
        self.pushed.append((name, path))
        self._log("fleet link: the fleet sent %s (%s); load it from the Robots page (Load file ...) or restart to use it" % (name, version or "no version id"))
        try:
            self.app.ui_call(lambda: self.app.fleet_config_arrived(name, path))        # from the HTTP thread: never touch Tk directly
        except Exception:
            pass
        return True, {"path": path, "hash": self.file.data["assigned_hash"]}


class _QuietServer(ThreadingHTTPServer):
    """HTTPServer.server_bind calls socket.getfqdn(), a reverse DNS lookup that can block for seconds on a laptop with several
    interfaces and no resolver; the window starts the server on the Tk thread, so the lookup is skipped."""
    def server_bind(self):
        import socketserver
        socketserver.TCPServer.server_bind(self)
        host, port = self.server_address[:2]
        self.server_name = host
        self.server_port = port


class SessionRecorder:
    """Records every motor's 400 Hz history to a CSV for the whole of a test, however long: a thread drains each master's ring every second,
    from the moment the test starts to the moment it ends. Files: test_results/<run>/<start stamp>_<serial>_<motor>_monitor_<NNN>.csv, next
    to the test's report (0.8.97; <stem>_monitor_<motor>.csv before)."""
    def __init__(self, masters, stem, drive_of=None, name_fn=None):
        self.masters = list(masters)
        self.stem = stem
        self.name_fn = name_fn                   # label -> path (0.8.97: the test run's names, test_results/<run>/<run>_<motor>_monitor_<NNN>.csv); None: <stem>_monitor_<label>.csv
        self.drive_of = drive_of or (lambda m: getattr(m, "drive_kind", None) or getattr(m, "motor_type", "rotary"))   # drive_kind: from the system configuration
        self.paths = {}
        self._stop = threading.Event()
        self._thread = None
        self.started = time.time()

    def _label(self, m):
        return (getattr(m, "label", None) or "node%d" % getattr(m, "node", 0)).replace(" ", "_")

    def start(self):
        os.makedirs(os.path.dirname(self.stem) or ".", exist_ok=True)
        self._state = {}
        for m in self.masters:
            lab = self._label(m)
            path = self.name_fn(lab) if self.name_fn else "%s_monitor_%s.csv" % (self.stem, lab)
            with m.lock:
                keys = sorted(m.hist.keys())
                last_t = m.hist_t[-1] if m.hist_t else None
            fh = open(path, "w", encoding="utf-8")
            fh.write("t_s," + ",".join(keys) + ",t_mono_s,t_epoch_s\n")                   # 0.8.86: the clocks per row (analysis.CLOCK_COLS)
            self._state[lab] = {"m": m, "keys": keys, "last_t": last_t, "fh": fh, "t0": None, "rows": 0, "last_count": getattr(m, "hist_count", 0)}
            self.paths[lab] = path
        self._thread = threading.Thread(target=self._loop, daemon=True); self._thread.start()

    def _drain(self):
        """Copy only the samples recorded since the last pass (by the master's running count), under the lock for microseconds, and
        write them. Copying the whole two-minute ring under the lock (0.8.31 to 0.8.60) held the cycle thread off and let the drives
        miss process-data deadlines on the rig (0.8.61). The 0.8.32/0.8.39 freezes once blamed on the recorder were the Tk layout storm."""
        for lab, st in self._state.items():
            m = st["m"]
            count = getattr(m, "hist_count", None)
            if count is None:                                     # a master without the counter (tests' fakes): the whole ring, as before
                with m.lock:
                    ts = list(m.hist_t); cols = {k: list(m.hist[k]) for k in st["keys"] if k in m.hist}
                start = 0
                if st["last_t"] is not None:
                    while start < len(ts) and ts[start] <= st["last_t"]:
                        start += 1
                keep = len(ts) - start
                ts = ts[start:]; cols = {k: v[len(v) - keep:] if keep <= len(v) else v for k, v in cols.items()}
            else:
                new = count - st.get("last_count", 0)
                if new <= 0:
                    continue
                ts, cols = m.history_tail(st["keys"], new)
                st["last_count"] = count
            if not ts:
                continue
            if st["t0"] is None:
                st["t0"] = ts[0]
            n = len(ts)
            lines = []
            from .analysis import epoch_of
            off = epoch_of(0.0)
            keys = [k for k in st["keys"] if k in cols]
            series = [cols[k] for k in keys]
            t0 = st["t0"]
            for i in range(n):                                   # 0.8.100: a few milliseconds of GIL for every 40 rows, so the cycle threads keep their cadence
                j = i - n                                        # while the second's 400 rows x 77 columns are formatted (nothing here holds the master's lock)
                lines.append("%.4f," % (ts[i] - t0) + ",".join(("%.6g" % c[j]) if j >= -len(c) else "" for c in series) + ",%.4f,%.4f" % (ts[i], ts[i] + off))
                if i % 40 == 39:
                    time.sleep(0.002)
            st["fh"].write("\n".join(lines) + "\n"); st["rows"] += len(lines); st["last_t"] = ts[-1]

    def _loop(self):
        from .trace import trace
        while not self._stop.wait(1.0):
            try:
                self._drain()
                trace("recorder: pass done, rows %s" % {k: v["rows"] for k, v in self._state.items()})
            except Exception as e:
                trace("recorder: pass raised %r" % e)

    def stop(self):
        """Stop, drain the last second, close the files. Returns {motor label: {"path", "rows"}}."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5)
        try:
            self._drain()
        except Exception:
            pass
        out = {}
        for lab, st in self._state.items():
            st["fh"].close()
            path = self.paths[lab]
            if not os.path.exists(path) and self.name_fn:        # 0.8.100: the run's folder was renamed _PASSED/_FAILED while the file was open: it lives there now
                try:
                    moved = self.name_fn(lab)
                    if os.path.exists(moved):
                        path = self.paths[lab] = moved
                except Exception:
                    pass
            out[lab] = {"path": path, "rows": st["rows"], "drive": self.drive_of(st["m"])}
        return out


def analyze_session(files):
    """{motor: analysis dict} for the recorder's files (analysis.py), and the JSON written next to them."""
    from . import analysis as AN
    out = {}
    for lab, f in files.items():
        try:
            out[lab] = AN.analyze_file(f["path"], f.get("drive", "rotary"))
        except Exception as e:
            out[lab] = {"error": str(e)}
    return out


def _version():
    try:
        from . import __version__
        return __version__
    except Exception:
        return "?"


def _handler(link):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, obj):
            data = json.dumps(obj).encode()
            self.send_response(code); self.send_header("Content-Type", "application/json"); self.send_header("Content-Length", str(len(data))); self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == "/axondrive/info":
                return self._send(200, link.info())
            if self.path == "/axondrive/config":
                return self._send(200, {"name": link.info()["config"], "payload": payload_of(link.system())})
            self._send(404, {"error": "not found"})

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n).decode() or "{}")
            except ValueError:
                return self._send(400, {"error": "bad json"})
            if self.path == "/axondrive/key":
                ok, msg = link.accept_key(body.get("key", ""), body.get("fleet_url", ""), body.get("robot"))
                return self._send(200 if ok else 409, {"ok": ok, "message": msg, "id": link.robot_id})
            if self.path == "/axondrive/config":
                ok, r = link.accept_config(body.get("key"), body.get("name"), body.get("payload", {}), body.get("version"))
                return self._send(200 if ok else 403, {"ok": ok, "result" if ok else "error": r})
            self._send(404, {"error": "not found"})
    return H
