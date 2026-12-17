"""Plain names, categories and units for the telemetry signals, and the drive kinds each applies to.

The firmware's field names (actuator__effort__fxp_nm, cmd:gain__actuator_impedance_kp__fxp_nmprad, slow:bus_voltage__fxp_v, ...) are kept as
the keys of the history and the CSV columns; this module gives each one a label an operator reads, the category and group it is listed
under, its unit for a rotary or a linear drive, and whether it matters for that kind of drive. Standard library only (no Tk)."""
import re

CATEGORIES = ("Physical", "Mechanical", "Electrical", "Temperature", "Command", "Encoders / Feedback", "Sensors", "Status")
GROUP_ORDER = {"Physical": ("Position", "Velocity", "Acceleration"), "Mechanical": ("Effort", "Spring", "Load"), "Electrical": ("Currents", "Voltages", "Power"),
               "Temperature": ("Drive", "Motor", "Encoder", "Sensor"), "Command": ("Position", "Velocity", "Effort", "Gains", "Mode"),
               "Encoders / Feedback": ("Absolute encoder", "Quadrature", "Stepper", "Position sensor"),
               "Sensors": ("IMU acceleration", "IMU rate", "IMU attitude", "IMU health"), "Status": ("Faults", "Status words", "Link and timing", "Other")}
PRESETS = {"Physical": ("actuator__position__fxp_rad", "cmd:cmd__actuator__position__rad", "actuator__velocity__fxp_radps"),
           "Mechanical": ("actuator__effort__fxp_nm", "actuator__effortDes__fxp", "cmd:cmd__actuator__effort__nm"),
           "Electrical": ("motor__effort__a__fxp", "vbus_current__a__fxp", "motor__voltage__fxp_v", "slow:bus_voltage__fxp_v"),
           "Temperature": ("driver_fet_temp_A_c", "driver_fet_temp_B_c", "driver_fet_temp_C_c", "motor__core_2_temp_c"),
           "Faults": ("diag__faults_0__x", "diag__status_0__x", "status_word", "ecat_miss_count"),
           "IMU": ("imu__delta_vel_x__mps", "imu__delta_vel_y__mps", "imu__delta_vel_z__mps", "imu__c1_gyro_x__radps__c2_delta_theta_x__deg",
                   "imu__c1_gyro_y__radps__c2_delta_theta_y__deg", "imu__c1_gyro_z__radps__c2_delta_theta_z__deg", "imu__accel_z__mps2")}

_RULES = [
    # (pattern on the bare name, category, group, label, rotary unit, linear unit, kinds)
    (r"^cmd__actuator__position", "Command", "Position", "Commanded position", "rad", "m", "both"),
    (r"^cmd__actuator__velocity", "Command", "Velocity", "Commanded velocity", "rad/s", "m/s", "both"),
    (r"^cmd__actuator__effort", "Command", "Effort", "Commanded effort", "N m", "N", "both"),
    (r"^cmd__motor__position", "Command", "Position", "Commanded motor angle", "rad", "rad", "both"),
    (r"^cmd__motor__velocity", "Command", "Velocity", "Commanded motor speed", "rad/s", "rad/s", "both"),
    (r"^cmd__motor__effort", "Command", "Effort", "Commanded motor current", "A", "A", "both"),
    (r"^cmd__joint__position", "Command", "Position", "Commanded joint position", "rad", "m", "both"),
    (r"^cmd__joint__velocity", "Command", "Velocity", "Commanded joint velocity", "rad/s", "m/s", "both"),
    (r"^cmd__joint__effort", "Command", "Effort", "Commanded joint effort", "N m", "N", "both"),
    (r"^gain__actuator_impedance_kp", "Command", "Gains", "Stiffness Kp", "N m/rad", "N/m", "both"),
    (r"^gain__actuator_impedance_kd", "Command", "Gains", "Damping Kd", "N m s/rad", "N s/m", "both"),
    (r"^gain__", "Command", "Gains", None, "", "", "both"),
    (r"^control_mode$", "Command", "Mode", "Control mode", "", "", "both"),
    (r"^control_word$", "Command", "Mode", "Control word", "", "", "both"),
    (r"^status_word$", "Status", "Status words", "Status word", "", "", "both"),
    (r"^actuator__position", "Physical", "Position", "Output position", "rad", "m", "both"),
    (r"^joint__position", "Physical", "Position", "Joint position", "rad", "m", "both"),
    (r"^motor__position", "Physical", "Position", "Motor angle", "rad", "rad", "both"),
    (r"^aps__position", "Encoders / Feedback", "Position sensor", "Absolute position sensor", "rad", "m", "both"),
    (r"^actuator__velocity", "Physical", "Velocity", "Output velocity", "rad/s", "m/s", "both"),
    (r"^joint__velocity", "Physical", "Velocity", "Joint velocity", "rad/s", "m/s", "both"),
    (r"^motor__velocity", "Physical", "Velocity", "Motor speed", "rad/s", "rad/s", "both"),
    (r"^actuator__accel|^motor__accel|^joint__accel", "Physical", "Acceleration", None, "rad/s\u00b2", "m/s\u00b2", "both"),
    (r"^actuator__effortDes", "Mechanical", "Effort", "Desired effort", "N m", "N", "both"),
    (r"^actuator__effort", "Mechanical", "Effort", "Output effort", "N m", "N", "both"),
    (r"^joint__effort", "Mechanical", "Effort", "Joint effort", "N m", "N", "both"),
    (r"^spring|^actuator__spring", "Mechanical", "Spring", None, "N m", "N", "both"),
    (r"^load|^force_sensor", "Mechanical", "Load", None, "N", "N", "both"),
    (r"^motor__effortDes", "Electrical", "Currents", "Desired motor current", "A", "A", "both"),
    (r"^motor__effort", "Electrical", "Currents", "Motor current (q)", "A", "A", "both"),
    (r"^motor__phase_current_([ABC])_a", "Electrical", "Currents", "Phase \\1 current", "A", "A", "both"),
    (r"^vbus_current", "Electrical", "Currents", "Bus current", "A", "A", "both"),
    (r"^motor__voltage", "Electrical", "Voltages", "Motor voltage", "V", "V", "both"),
    (r"^bus_voltage", "Electrical", "Voltages", "Bus voltage", "V", "V", "both"),
    (r"^diag__ref1p5", "Electrical", "Voltages", "1.5 V reference", "V", "V", "both"),
    (r"^power|^vbus_power", "Electrical", "Power", None, "W", "W", "both"),
    (r"^driver_fet_temp_([ABC])_c", "Temperature", "Drive", "FET \\1 temperature", "C", "C", "both"),
    (r"^driver_temp|^board_temp", "Temperature", "Drive", None, "C", "C", "both"),
    (r"^motor__core_2_temp", "Temperature", "Motor", "Motor core temperature", "C", "C", "both"),
    (r"^motor__.*temp", "Temperature", "Motor", None, "C", "C", "both"),
    (r"^A1339_temp", "Temperature", "Encoder", "Encoder temperature", "C", "C", "rotary"),
    (r"^A1339_angle", "Encoders / Feedback", "Absolute encoder", "Encoder angle (A1339)", "deg", "deg", "rotary"),
    (r"^A1339_(error|status|warning)$", "Encoders / Feedback", "Absolute encoder", "Encoder \\1 (A1339)", "", "", "rotary"),
    (r"^A1339_field_strength", "Encoders / Feedback", "Absolute encoder", "Encoder field strength", "mT", "mT", "rotary"),
    (r"^A1339", "Encoders / Feedback", "Absolute encoder", None, "", "", "rotary"),
    (r"^quad_", "Encoders / Feedback", "Quadrature", None, "", "", "both"),
    (r"^stepper", "Encoders / Feedback", "Stepper", None, "", "", "linear"),
    (r"^imu__delta_vel_([xyz])__mps", "Sensors", "IMU acceleration", "IMU delta velocity \\1", "m/s", "m/s", "both"),
    (r"^imu__accel_([xyz])__mps2", "Sensors", "IMU acceleration", "IMU acceleration \\1", "m/s\u00b2", "m/s\u00b2", "both"),
    (r"^imu__delta_time__s", "Sensors", "IMU rate", "IMU delta time", "s", "s", "both"),
    (r"^imu__c1_gyro_([xyz])__radps__c2_delta_theta_[xyz]__deg$", "Sensors", "IMU rate", "IMU gyro \\1", "rad/s", "rad/s", "both"),
    (r"^imu__gyro_([xyz])__radps", "Sensors", "IMU rate", "IMU gyro \\1", "rad/s", "rad/s", "both"),
    (r"^imu__quaternion_([xyzw])__x", "Sensors", "IMU attitude", "IMU quaternion \\1", "", "", "both"),
    (r"^imu__temperature__c", "Temperature", "Sensor", "IMU temperature", "C", "C", "both"),
    (r"^imu__status__bits", "Sensors", "IMU health", "IMU status", "", "", "both"),
    (r"^imu__config_detected", "Sensors", "IMU health", "IMU output configuration", "", "", "both"),
    (r"^imu__packets_sent", "Sensors", "IMU health", "IMU packets sent", "", "", "both"),
    (r"^imu__packets_dropped", "Sensors", "IMU health", "IMU packets dropped", "", "", "both"),
    (r"^imu__rx_errors", "Sensors", "IMU health", "IMU receive errors", "", "", "both"),
    (r"^imu__timestamp__ns", "Sensors", "IMU health", "IMU timestamp", "ns", "ns", "both"),
    (r"^diag__status_1__x", "Status", "Status words", "Status flags 1 (IMU)", "", "", "both"),
    (r"^diag__faults", "Status", "Faults", "Faults", "", "", "both"),
    (r"^diag__status", "Status", "Status words", "Status flags", "", "", "both"),
    (r"^ecat_miss_count", "Status", "Link and timing", "EtherCAT misses", "", "", "both"),
    (r"^loop_dt_ns", "Status", "Link and timing", "Loop period", "ns", "ns", "both"),
    (r"^packet_counter", "Status", "Link and timing", "Packet counter", "", "", "both"),
    (r"^timestamp__(s|ns)$", "Status", "Link and timing", "Timestamp (\\1)", "", "", "both"),
    (r"^uptime_s", "Status", "Link and timing", "Uptime", "s", "s", "both"),
    (r"^slow_comms__mux", "Status", "Link and timing", "Slow channel mux", "", "", "both"),
]
_COMPILED = [(re.compile(p), c, g, l, ur, ul, k) for p, c, g, l, ur, ul, k in _RULES]


def describe(name, drive="rotary"):
    """{"name", "label", "full", "category", "group", "unit", "applies", "source"} for a history key (cmd: and slow: prefixes understood).
    "label" is the plain name of the quantity; "full" adds what tells the field's variants apart - (rad) / (m), fixed-point, raw - and
    is unique within a group: the Monitor lists and captions signals by it (0.8.80)."""
    source, bare = "telemetry", name
    if name.startswith("cmd:"):
        source, bare = "command", name[4:]
    elif name.startswith("slow:"):
        source, bare = "slow", name[5:]
    for rx, cat, grp, label, ur, ul, kinds in _COMPILED:
        m = rx.match(bare)
        if m:
            lab = (rx.sub(label, bare) if label and "\\" in label else label) or _plain(bare)
            if source == "command" and cat != "Command":
                lab = "Commanded " + lab[0].lower() + lab[1:]
                cat, grp = "Command", grp if grp in GROUP_ORDER["Command"] else "Mode"
            if source == "slow":
                lab += " (slow)"
            unit = ul if drive == "linear" else ur
            full = lab + _qualifier(bare, ur != ul)                 # the variants of one field told apart: (rad) / (m), fixed-point, raw (0.8.80)
            return {"name": name, "label": lab, "full": full, "category": cat, "group": grp, "unit": unit, "applies": kinds in ("both", drive), "source": source,
                    "unit_kind": _unit_kind(bare), "base": _base(bare)}
    lab = _plain(bare) + (" (slow)" if source == "slow" else "")
    return {"name": name, "label": lab, "full": lab + _qualifier(bare, False), "category": "Status", "group": "Other", "unit": "", "applies": True, "source": source}


def export_rules():
    """The catalog as plain data, for AxonFleet's page (web/signal_rules.json): the same rules, so both programs group and name alike."""
    return {"categories": list(CATEGORIES), "group_order": {k: list(v) for k, v in GROUP_ORDER.items()}, "presets": {k: list(v) for k, v in PRESETS.items()},
            "rules": [{"pattern": p, "category": c, "group": g, "label": l, "unit_rotary": ur, "unit_linear": ul, "kinds": k} for p, c, g, l, ur, ul, k in _RULES]}


_UNIT_WORDS = {"rad": "rad", "radps": "rad/s", "m": "m", "mps": "m/s", "nm": "N m", "n": "N", "deg": "deg", "nmprad": "N m/rad", "npm": "N/m", "nmsprad": "N m s/rad", "nspm": "N s/m"}


_ROTARY_TOKENS = {"rad", "radps", "nmprad", "nmsprad", "nm"}
_LINEAR_TOKENS = {"m", "mps", "npm", "nspm", "n"}
_UNIT_HEADS = ("actuator", "motor", "joint", "cmd", "gain", "aps")


def _tokens(bare):
    head, _, tail = bare.partition("__")
    return head, (set(t for t in tail.replace("__", "_").split("_") if t) if tail else set())


def _unit_kind(bare):
    """"rotary" for a field in rad / rad/s / N m, "linear" for one in m / m/s / N (the actuator, motor, joint, command and gain fields
    carry both copies), None otherwise."""
    head, tokens = _tokens(bare)
    if head not in _UNIT_HEADS:
        return None
    if tokens & _ROTARY_TOKENS:
        return "rotary"
    if tokens & _LINEAR_TOKENS:
        return "linear"
    return None


def _base(bare):
    """What is measured, without the unit and the copy: actuator__position for actuator__position__fxp_rad and actuator__position__m__fxp."""
    parts = [p for p in bare.split("__") if p]
    n = 3 if parts and parts[0] == "cmd" else 2                   # cmd__actuator__position, actuator__position, gain__actuator_impedance_kp
    return "__".join(parts[:n]) if len(parts) >= n else bare


def _fits_drive(d, drive, bases):
    """The catalog's rule (0.8.81): a drive lists the copies of a field in its own unit - a linear drive the m / m/s / N ones, a rotary
    the rad / rad/s / N m ones - when both copies are there (bases: {base: {unit kinds present}}); a field with one copy only is
    listed whatever its unit. A linear actuator never lists the motor's angle and speed."""
    bare = d["name"].split(":", 1)[-1]
    if drive == "linear" and bare.startswith(("motor__position", "motor__velocity", "cmd__motor__position", "cmd__motor__velocity")):
        return False
    uk = d.get("unit_kind")
    if uk and uk != drive and drive in bases.get(d.get("base"), set()):
        return False
    return True


def _qualifier(bare, unit_varies):
    """What tells the variants of one field apart, from the tokens after the field's name: the unit it is in (when the field exists in
    more than one - rad or m, rad/s or m/s), "fixed-point" for the fxp copy, "raw" for the uncorrected one. Empty for a plain field."""
    head, _, tail = bare.partition("__")
    tokens = [t for t in tail.replace("__", "_").split("_") if t][1:] if tail else []
    parts = []
    if unit_varies:
        unit = next((_UNIT_WORDS[t] for t in tokens if t in _UNIT_WORDS), None)
        if unit:
            parts.append(unit)
    if "fxp" in tokens:
        parts.append("fixed-point")
    if "raw" in tokens:
        parts.append("raw")
    return (" (%s)" % ", ".join(parts)) if parts else ""


def _plain(bare):
    s = re.sub(r"__fxp(_[a-z]+)?$|__fxp__|__fxp", "", bare)
    s = re.sub(r"__(rad|radps|nm|a|v|c|m|mps|n|x|s|ns|mt)$", "", s)
    return s.replace("__", " ").replace("_", " ").strip().capitalize()


def catalog(names, drive="rotary", query=""):
    """{category: {group: [describe(...)]}} for the names that apply to the drive and match the query (words in the label or the name)."""
    from .search import matches
    out = {c: {} for c in CATEGORIES}
    descs = [describe(n, drive) for n in sorted(names)]
    bases = {}
    for d in descs:
        if d.get("unit_kind"):
            bases.setdefault(d["base"], set()).add(d["unit_kind"])
    for d in descs:
        n = d["name"]
        if not d["applies"] or not _fits_drive(d, drive, bases) or not matches(query, d["label"] + " " + n + " " + d["group"] + " " + d["category"]):
            continue
        out.setdefault(d["category"], {}).setdefault(d["group"], []).append(d)
    for c in list(out):
        if not out[c]:
            del out[c]
        else:
            order = GROUP_ORDER.get(c, ())
            out[c] = dict(sorted(out[c].items(), key=lambda kv: (order.index(kv[0]) if kv[0] in order else 99, kv[0])))
            for g in out[c]:
                out[c][g].sort(key=lambda d: d["label"])
    return out


def preset(name, available):
    """The signals of a preset that exist in `available` (history keys)."""
    want = PRESETS.get(name, ())
    return [n for n in want if n in available]
