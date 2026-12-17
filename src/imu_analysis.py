"""The IMU analysis at the end of a test, and the pass / fail criteria judged on it. Standard library only.

Metrics are named "<group>.<channel>.<statistic>" and come in a catalog the test editor offers:
- imu.g.{x,y,z,vec}.{max,min,mean,range}      the g force as the accelerometer reads it (gravity included), g
- imu.gl.{x,y,z,vec}.{max,min,mean}           the linear g force (gravity removed: the shaker's figure), g
- imu.att.{pitch,roll,yaw}.{max,min,mean,range}   the attitude as the IMU reports it (zero corrected), deg
- imu.rate.{x,y,z,vec}.{max,min,mean}         the angular velocity, deg/s
- step.{rise_s,peak_s,overshoot_pct,settle_s,sse_deg,peak_deg,final_deg}.{max,min,mean}   the step response of the IMU's attitude
  over the step moves of the test (see step_response): the worst, the best and the average over the repeats
A criterion is {"metric": name, "min": float or None, "max": float or None}: the test fails when the metric is below min or above
max, or when the metric could not be computed (no IMU recorded).
"""
import math
from typing import Dict, List, Optional, Sequence, Tuple

G = 9.80665

AXES4 = ("x", "y", "z", "vec")
STATS4 = ("max", "min", "mean", "range")
STATS3 = ("max", "min", "mean")
STEP_METRICS = (("rise_s", "rise time 10-90 %", "s"), ("peak_s", "time to the peak", "s"), ("overshoot_pct", "overshoot", "%"),
                ("settle_s", "settling time (2 % band)", "s"), ("sse_deg", "steady-state error", "deg"), ("peak_deg", "peak", "deg"),
                ("final_deg", "final value", "deg"))


def catalog() -> List[Tuple[str, str, str]]:
    """[(metric name, label, unit)] in the order the editor lists them."""
    out = []
    for ax in AXES4:
        for st in STATS4:
            out.append(("imu.g.%s.%s" % (ax, st), "G force %s (gravity included), %s" % (ax, st), "g"))
    for ax in AXES4:
        for st in STATS3:
            out.append(("imu.gl.%s.%s" % (ax, st), "G force %s (gravity removed, linear), %s" % (ax, st), "g"))
    for ch in ("pitch", "roll", "yaw"):
        for st in STATS4:
            out.append(("imu.att.%s.%s" % (ch, st), "Attitude %s (zero corrected), %s" % (ch, st), "deg"))
    for ax in AXES4:
        for st in STATS3:
            out.append(("imu.rate.%s.%s" % (ax, st), "Angular velocity %s, %s" % (ax, st), "deg/s"))
    for key, label, unit in STEP_METRICS:
        for st in STATS3:
            out.append(("step.%s.%s" % (key, st), "Step response: %s, %s over the step moves" % (label, st), unit))
    out.append(("step.count", "Step moves analyzed (how many step responses were measured)", "")); out.append(("imu.samples", "IMU samples analyzed", ""))
    return out


CATALOG = catalog()
UNITS = {k: u for k, _, u in CATALOG}
LABELS = {k: l for k, l, _ in CATALOG}


def _stats(values: Sequence[float]) -> Dict[str, float]:
    vals = [v for v in values if v == v]
    if not vals:
        return {}
    return {"max": max(vals), "min": min(vals), "mean": sum(vals) / len(vals), "range": max(vals) - min(vals)}


def imu_metrics(t: Sequence[float], cols: Dict[str, Sequence[float]], t_from: Optional[float] = None, t_to: Optional[float] = None) -> Dict[str, float]:
    """The imu.* metrics from a recording (t and the channel columns as imu_track keeps them: g_x .. gl_vec, att_pitch .., rate_x ..),
    over [t_from, t_to] (None: all)."""
    idx = [i for i, ti in enumerate(t) if (t_from is None or ti >= t_from) and (t_to is None or ti <= t_to)]
    out = {}
    if not idx:
        return out
    def col(name):
        c = cols.get(name) or []
        return [c[i] for i in idx if i < len(c)]
    for ax in AXES4:
        for st, v in _stats(col("g_" + ax)).items():
            out["imu.g.%s.%s" % (ax, st)] = v
        for st, v in _stats(col("gl_" + ax)).items():
            if st != "range":
                out["imu.gl.%s.%s" % (ax, st)] = v
    for ch in ("pitch", "roll", "yaw"):
        for st, v in _stats(col("att_" + ch)).items():
            out["imu.att.%s.%s" % (ch, st)] = v
    rx, ry, rz = col("rate_x"), col("rate_y"), col("rate_z")
    rates = {"x": rx, "y": ry, "z": rz, "vec": [math.sqrt(a * a + b * b + c * c) for a, b, c in zip(rx, ry, rz)]}
    for ax in AXES4:
        for st, v in _stats(rates[ax]).items():
            if st != "range":
                out["imu.rate.%s.%s" % (ax, st)] = v
    out["imu.samples"] = float(len(idx)); out["imu.span_s"] = float(t[idx[-1]] - t[idx[0]])
    return out


# ------------------------------------------------------------------------------------------------------------ the step response
def step_response(t: Sequence[float], y: Sequence[float], t_step: float, settle_band: float = 0.02, hold_s: float = 0.3) -> Dict[str, float]:
    """The step response of a signal y(t) (the IMU's attitude, deg) to a step commanded at t_step: the initial value is the mean just
    before the step, the final value the mean over the last hold_s of the record; rise time 10 -> 90 % of the change, time to the
    peak, overshoot in % of the change, settling time (the last time y leaves a +-settle_band band around the final value, as a
    fraction of the change, 2 % by default), the steady-state error (final - the commanded amplitude is left to the caller: here
    final - the last value's mean is zero by construction, so sse_deg is the peak-to-peak of the last hold_s instead), the peak and
    the final value. Times are from t_step. An empty dict when there is too little to go on."""
    pts = [(ti, yi) for ti, yi in zip(t, y) if yi == yi]
    if len(pts) < 6:
        return {}
    before = [yi for ti, yi in pts if t_step - hold_s <= ti < t_step] or [pts[0][1]]
    y0 = sum(before) / len(before)
    t_end = pts[-1][0]
    last = [yi for ti, yi in pts if ti >= t_end - hold_s] or [pts[-1][1]]
    y1 = sum(last) / len(last)
    change = y1 - y0
    if abs(change) < 1e-6:
        return {"final_deg": y1, "peak_deg": y1, "overshoot_pct": 0.0, "rise_s": 0.0, "peak_s": 0.0, "settle_s": 0.0, "sse_deg": max(last) - min(last)}
    sgn = 1.0 if change > 0 else -1.0
    after = [(ti, yi) for ti, yi in pts if ti >= t_step]
    if len(after) < 3:
        return {}
    def frac(yi):
        return sgn * (yi - y0) / abs(change)
    t10 = next((ti for ti, yi in after if frac(yi) >= 0.1), None); t90 = next((ti for ti, yi in after if frac(yi) >= 0.9), None)
    rise = (t90 - t10) if (t10 is not None and t90 is not None) else float("nan")
    tp, yp = max(after, key=lambda p: sgn * p[1])
    overshoot = max(0.0, (frac(yp) - 1.0) * 100.0)
    settle = 0.0
    for ti, yi in after:
        if abs(frac(yi) - 1.0) > settle_band:
            settle = ti - t_step
    return {"rise_s": rise, "peak_s": tp - t_step, "overshoot_pct": overshoot, "settle_s": settle, "sse_deg": max(last) - min(last),
            "peak_deg": yp, "final_deg": y1, "change_deg": change}


def step_metrics(responses: List[Dict[str, float]]) -> Dict[str, float]:
    """The step.* metrics: max / min / mean of each response figure over the step moves."""
    out = {}
    for key, _, _ in STEP_METRICS:
        vals = [r[key] for r in responses if key in r and r[key] == r[key]]
        for st, v in _stats(vals).items():
            if st != "range":
                out["step.%s.%s" % (key, st)] = v
    out["step.count"] = float(len(responses))
    return out


def pick_attitude_channel(cols: Dict[str, Sequence[float]], idx: Sequence[int]) -> str:
    """The attitude channel a step move shows on: the one with the largest swing over the move."""
    best, best_r = "att_pitch", -1.0
    for ch in ("att_pitch", "att_roll", "att_yaw"):
        c = cols.get(ch) or []
        vals = [c[i] for i in idx if i < len(c) and c[i] == c[i]]
        if vals:
            r = max(vals) - min(vals)
            if r > best_r:
                best, best_r = ch, r
    return best


# ------------------------------------------------------------------------------------------------------------ the criteria
IMU_CHOICES = ("", "usb", "livox", "sim")      # a criterion's "imu": "" the test's IMU, else which IMU of the run (or part of a serial number)


def imu_matches(want: str, kind: str, serial: str) -> bool:
    """Does a criterion's "imu" name this IMU of the run (0.8.117)? "usb": the VN-100 (the simulated one stands in under --sim);
    "sim": the simulated VN-100; "livox": the lidar's IMU; anything else: part of its serial number."""
    want = str(want or "").strip().lower(); kind = str(kind or "").lower(); serial = str(serial or "").lower()
    if want == "usb":
        return kind.startswith("vn100")
    if want == "sim":
        return kind == "vn100_sim"
    if want == "livox":
        return kind.startswith("livox")
    return bool(want) and want in serial


def metrics_of(metrics: Dict, want: str):
    """(metrics, label) of the IMU a criterion names among the run's IMUs (metrics["imus"]); ({}, "") when the run has none like it."""
    for e in metrics.get("imus") or []:
        if isinstance(e, dict) and imu_matches(want, e.get("kind", ""), e.get("serial", "")):
            return e.get("metrics") or {}, str(e.get("label", ""))
    return {}, ""


def evaluate(criteria: List[Dict], metrics: Dict[str, float]) -> List[Dict]:
    """[{"metric", "min", "max", "value", "ok", "text"}] for each criterion against the metrics. A criterion with "imu" (0.8.117: usb,
    livox, sim or part of a serial number) is judged on that IMU of the run, the others on the test's own IMU, as before."""
    out = []
    for c in criteria or []:
        name = str(c.get("metric", "")); lo = c.get("min"); hi = c.get("max")
        want = str(c.get("imu", "") or "").strip()
        if want:
            m_, who = metrics_of(metrics, want)
            v = m_.get(name)
            unit = UNITS.get(name, "")
            bounds = " ".join(x for x in (("min %g" % lo) if lo is not None else "", ("max %g" % hi) if hi is not None else "") if x) or "no bound"
            if v is None or v != v:
                ok, text = False, "%s [%s]: not measured (%s)" % (name, who or ("no %s IMU in the run" % want), bounds)
            else:
                ok = (lo is None or v >= float(lo)) and (hi is None or v <= float(hi))
                text = "%s [%s] = %.4g %s (%s)" % (name, who, v, unit, bounds)
            out.append({"metric": name, "imu": want, "imu_label": who, "min": lo, "max": hi, "value": v, "ok": bool(ok), "text": text})
            continue
        v = metrics.get(name)
        unit = UNITS.get(name, "")
        bounds = " ".join(x for x in (("min %g" % lo) if lo is not None else "", ("max %g" % hi) if hi is not None else "") if x) or "no bound"
        if v is None or v != v:
            ok, text = False, "%s: not measured (%s)" % (name, bounds)
        else:
            ok = (lo is None or v >= float(lo)) and (hi is None or v <= float(hi))
            text = "%s = %.4g %s (%s)" % (name, v, unit, bounds)
        out.append({"metric": name, "min": lo, "max": hi, "value": v, "ok": bool(ok), "text": text})
    return out


def g_table_lines(metrics: Dict[str, float]) -> List[str]:
    """The g-force table of the Analyze window, from the metrics, as text for the report."""
    lines = []
    for grp, title in (("g", "G force, gravity included (as read), g"), ("gl", "G force, gravity removed (linear), g")):
        if not any(k.startswith("imu.%s." % grp) for k in metrics):
            continue
        lines.append(title)
        lines.append("  %-7s %9s %9s %9s" % ("", "max", "min", "mean"))
        for ax in AXES4:
            row = [metrics.get("imu.%s.%s.%s" % (grp, ax, st)) for st in STATS3]
            lines.append("  %-7s %s" % (ax.upper() if ax != "vec" else "Vector", " ".join(("%9.3f" % v) if v is not None else "%9s" % "-" for v in row)))
    return lines
