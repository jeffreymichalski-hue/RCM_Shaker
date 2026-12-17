"""Analysis of a test session's recording: per motor, per signal statistics, and the tracking error where a commanded position was recorded.

Works on the CSV the session recorder writes (t_s, then one column per history key). Standard library only, so it runs on the robot at the end
of a test and the same numbers can be recomputed anywhere from the same file."""
import csv
import math

from . import signals as SIG

TRACK_PAIRS = (("actuator__position__fxp_rad", "cmd:cmd__actuator__position__rad"), ("actuator__velocity__fxp_radps", "cmd:cmd__actuator__velocity__fxp_radps"),
               ("actuator__effort__fxp_nm", "actuator__effortDes__fxp"))


CLOCK_COLS = ("t_mono_s", "t_epoch_s")      # 0.8.86: every recording also carries the host's monotonic clock (one clock for the motors, the IMU
                                            # and the track, so files of one run line up) and the wall clock (Unix seconds, UTC); read_csv drops them


def epoch_of(t_mono: float) -> float:
    """The wall-clock time (Unix seconds) of a host monotonic time stamp."""
    import time
    return t_mono + (time.time() - time.monotonic())


def read_csv(path, every=1):
    """(t list, {name: value list}) from a recording; every: keep one row in n. The clock columns (CLOCK_COLS) are left out."""
    t, cols = [], {}
    with open(path, newline="") as fh:
        r = csv.reader(fh)
        head = next(r)
        skip = {i for i, n in enumerate(head) if n in CLOCK_COLS}
        for i, n in enumerate(head[1:], 1):
            if i not in skip:
                cols[n] = []
        for i, row in enumerate(r):
            if i % every or not row:
                continue
            try:
                t.append(float(row[0]))
            except ValueError:
                continue
            for j, (n, v) in enumerate(zip(head[1:], row[1:]), 1):
                if j in skip:
                    continue
                try:
                    cols[n].append(float(v))
                except ValueError:
                    cols[n].append(float("nan"))
    return t, cols


def stats(values):
    xs = [v for v in values if v == v]
    if not xs:
        return None
    n = len(xs); mean = sum(xs) / n
    rms = math.sqrt(sum(v * v for v in xs) / n)
    sd = math.sqrt(sum((v - mean) ** 2 for v in xs) / n)
    return {"n": n, "min": min(xs), "max": max(xs), "mean": mean, "rms": rms, "std": sd, "p2p": max(xs) - min(xs)}


def analyze(t, cols, drive="rotary"):
    """{"duration_s", "samples", "signals": {name: {label, unit, stats...}}, "tracking": {name: {label, unit, max_abs, rms, mean}}}"""
    out = {"duration_s": (t[-1] - t[0]) if len(t) > 1 else 0.0, "samples": len(t), "rate_hz": round((len(t) - 1) / (t[-1] - t[0]), 1) if len(t) > 1 and t[-1] > t[0] else None,
           "drive": drive, "signals": {}, "tracking": {}}
    for name, vals in cols.items():
        st = stats(vals)
        if st is None:
            continue
        d = SIG.describe(name, drive)
        if not d["applies"]:
            continue
        out["signals"][name] = dict(st, label=d["label"], unit=d["unit"], category=d["category"], group=d["group"])
    for meas, cmd in TRACK_PAIRS:
        if meas in cols and cmd in cols:
            err = [m - c for m, c in zip(cols[meas], cols[cmd]) if m == m and c == c]
            if err:
                d = SIG.describe(meas, drive)
                out["tracking"][meas] = {"label": d["label"] + " tracking error", "unit": d["unit"], "max_abs": max(abs(e) for e in err),
                                         "rms": math.sqrt(sum(e * e for e in err) / len(err)), "mean": sum(err) / len(err), "n": len(err)}
    return out


def analyze_file(path, drive="rotary", every=1):
    t, cols = read_csv(path, every)
    return analyze(t, cols, drive)


def summary_lines(a):
    """A few readable lines for a report or a log."""
    lines = ["%d samples, %.1f s%s" % (a["samples"], a["duration_s"], (" at %s Hz" % a["rate_hz"]) if a.get("rate_hz") else "")]
    for name, tr in a["tracking"].items():
        lines.append("%s: max %.4g %s, rms %.4g %s" % (tr["label"], tr["max_abs"], tr["unit"], tr["rms"], tr["unit"]))
    return lines
