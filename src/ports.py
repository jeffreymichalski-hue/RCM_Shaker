"""Which Ethernet port each motor is on.

AxonDrive asks on its Connection page; this build has no such page, and on another computer (the NVIDIA Thor) the ports have other names.
The answer lives in the system configuration file, in a "ports" section, and can be set three ways:

  1. Settings > Network ports: pick a port per motor and Save.
  2. Detection (mode "auto", the default): at connect every wired port is opened and scanned, except the computer's network port and
     the lidar's port; the port with the rotary actuator becomes the rotary motor's, the ports with linear actuators the linear motors'
     in port-name order.
  3. By hand, in systems/a2_rcm_shaker_test_config.json:

         "ports": {"mode": "manual", "motors": {"MR_003": "enP2p1s0", "ML_001": "enx00e04c680001", "ML_002": "enx00e04c680002"}}

     mode "auto" ignores the names; mode "manual" opens exactly these, in the configuration's motor order.

Two ports are never opened in auto mode: the one the computer reaches its network through (it carries the default route) and the one
whose address is on the lidar's network. Any other wired port is opened, whether or not it has an IP address (0.1.3: on AL-0427 the
rotary's port, enp129s0, holds an address, and 0.1.2 skipped it - "the test needs 1 rotary, 2 linear but detection found 2 linear").
Nothing here needs Tk or pysoem, so it is tested headless (simulation/test_ports.py).
"""
import json
import os
import socket
import struct
from typing import Dict, List, Optional, Tuple

MODES = ("auto", "manual")
SKIP = ("lo", "wl", "docker", "veth", "br-", "virbr", "tun", "tap", "vmnet", "vbox", "can", "usb", "l4tbr", "rndis", "dummy")


def normalize(section, motor_ids: List[str]) -> dict:
    """The "ports" section in its full form: a mode and a port name ("" = not chosen) for every motor of the configuration."""
    s = section if isinstance(section, dict) else {}
    mode = str(s.get("mode", "auto")).lower()
    given = s.get("motors") if isinstance(s.get("motors"), dict) else {}
    return {"mode": mode if mode in MODES else "auto", "motors": {mid: str(given.get(mid, "") or "").strip() for mid in motor_ids}}


def is_wired(name: str) -> bool:
    """A wired Ethernet port by its kernel name (en*, eth*): never loopback, Wi-Fi, a bridge, docker or a virtual link."""
    return name.startswith(("en", "eth")) and not name.startswith(SKIP)


def ipv4_of(name: str) -> str:
    """The port's IPv4 address, "" when it has none (or this is not Linux)."""
    try:
        import fcntl
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            return socket.inet_ntoa(fcntl.ioctl(s.fileno(), 0x8915, struct.pack("256s", name[:15].encode()))[20:24])   # SIOCGIFADDR
        finally:
            s.close()
    except Exception:
        return ""


def default_route_ports() -> List[str]:
    """The ports that carry a default route: the computer's way to its network. [] when that cannot be read."""
    out = []
    try:
        with open("/proc/net/route") as f:
            for line in f.read().splitlines()[1:]:
                c = line.split()
                if len(c) > 3 and c[1] == "00000000" and int(c[3], 16) & 2 and c[0] not in out:
                    out.append(c[0])
    except (OSError, ValueError):
        pass
    return out


def same_network(a: str, b: str) -> bool:
    """Two IPv4 addresses with the same first three numbers (a /24, what the lidar's network is)."""
    pa, pb = str(a).strip().split("."), str(b).strip().split(".")
    return len(pa) == 4 and len(pb) == 4 and pa[:3] == pb[:3]


def skip_reason(name: str, ipv4=ipv4_of, lidar_ip: str = "", routed=None) -> str:
    """Why detection does not open a wired port, "" when it does: the computer's network port, or the lidar's."""
    ip = ipv4(name)
    if name in (default_route_ports() if routed is None else routed):
        return "the computer's network port%s" % ((" (%s)" % ip) if ip else "")
    if ip and lidar_ip and same_network(ip, lidar_ip):
        return "the lidar's port (%s)" % ip
    return ""


def skipped(adapter_names: List[str], ipv4=ipv4_of, lidar_ip: str = "", routed=None) -> List[Tuple[str, str]]:
    """[(port, why)] for the wired ports detection leaves alone."""
    routed = default_route_ports() if routed is None else routed
    out = [(n, skip_reason(n, ipv4, lidar_ip, routed)) for n in sorted(adapter_names) if is_wired(n)]
    return [(n, why) for n, why in out if why]


def candidates(adapter_names: List[str], ipv4=ipv4_of, lidar_ip: str = "", routed=None) -> List[str]:
    """The ports detection opens: wired, not the computer's network port and not the lidar's, in name order."""
    routed = default_route_ports() if routed is None else routed
    return sorted(n for n in adapter_names if is_wired(n) and not skip_reason(n, ipv4, lidar_ip, routed))


def chosen(section: dict, motor_ids: List[str], adapter_names: List[str], ipv4=ipv4_of, lidar_ip: str = "", routed=None) -> Tuple[List[str], str]:
    """(the ports to open in order, "") or ([], why not). Manual: the motors' ports in the configuration's motor order.
    Auto: every candidate port; arrange() puts the buses in motor order once they are scanned."""
    p = normalize(section, motor_ids)
    if p["mode"] == "manual":
        names = [p["motors"][m] for m in motor_ids]
        blank = [m for m in motor_ids if not p["motors"][m]]
        if blank:
            return [], "no port is chosen for %s - choose it in Settings > Network ports (or set the mode to detect)" % ", ".join(blank)
        dup = sorted({n for n in names if names.count(n) > 1})
        if dup:
            return [], "port %s is chosen for more than one motor - each motor is on its own port (Settings > Network ports)" % ", ".join(dup)
        gone = [n for n in names if n not in adapter_names]
        if gone:
            return [], "port %s is not on this computer (it has: %s) - choose the ports in Settings > Network ports" % (
                ", ".join(gone), ", ".join(sorted(n for n in adapter_names if is_wired(n))) or "no wired port")
        return names, ""
    c = candidates(adapter_names, ipv4, lidar_ip, routed)
    if not c:
        return [], "no wired Ethernet port to open was found - are the EtherCAT adapters plugged in?%s" % skipped_text(skipped(adapter_names, ipv4, lidar_ip, routed))
    return c, ""


def skipped_text(items: List[Tuple[str, str]]) -> str:
    """" Not opened: <port> - <why>; ..." for a message, "" when nothing was skipped."""
    return (" Not opened: %s." % "; ".join("%s - %s" % (n, why) for n, why in items)) if items else ""


def lidar_ip_of(path: str) -> str:
    """The lidar's address in a system configuration file, "" when it has none or the file cannot be read."""
    try:
        with open(path) as f:
            return str(((json.load(f).get("lidars") or {}).get("livox") or {}).get("lidar_ip", "") or "").strip()
    except (OSError, ValueError, AttributeError):
        return ""


def arrange(found: List[Tuple[str, List[str]]], motor_types: List[str]) -> Tuple[List[str], str]:
    """Put scanned buses in the configuration's motor order.
    found: (port, [type of each Axon on it, "rotary" | "linear"]) for every opened port; motor_types: the configuration's, in order.
    Returns (ports in order, "") or ([], why not). Ports with no Axon are left out. Ports of one kind keep their name order."""
    left = sorted((p, list(t)) for p, t in found if t)
    have = sorted(t for _, ts in left for t in ts)
    if have != sorted(motor_types):
        def count(ts):
            return ", ".join("%d %s" % (ts.count(k), k) for k in ("rotary", "linear") if ts.count(k)) or "no motor"
        where = "; ".join("%s: %s" % (p, count(t)) for p, t in sorted(found)) or "no port answered"
        return [], "the test needs %s but detection found %s (%s) - check the motors' power and cables" % (count(list(motor_types)), count(have), where)
    order, i = [], 0
    while i < len(motor_types):
        hit = next((k for k, (_, ts) in enumerate(left) if ts == list(motor_types[i:i + len(ts)])), None)
        if hit is None:
            return [], "the motors found cannot be put in the configuration's order (%s) - choose the ports by hand in Settings > Network ports" % ", ".join(motor_types)
        p, ts = left.pop(hit)
        order.append(p); i += len(ts)
    return order, ""


def assignment(order: List[str], found: List[Tuple[str, List[str]]], motor_ids: List[str]) -> Dict[str, str]:
    """{motor id: port} for buses in arrange()'s order."""
    types = dict(found)
    out, i = {}, 0
    for p in order:
        for _ in types.get(p, []):
            if i < len(motor_ids):
                out[motor_ids[i]] = p; i += 1
    return out


def read(path: str) -> Tuple[dict, List[Tuple[str, str]]]:
    """(the "ports" section in full form, [(motor id, type)]) of a system configuration file."""
    with open(path) as f:
        data = json.load(f)
    motors = [(str(m.get("id", "")), str(m.get("type", "rotary"))) for m in data.get("motors", [])]
    return normalize(data.get("ports"), [i for i, _ in motors]), motors


def write(path: str, section: dict, lidar: Optional[dict] = None) -> dict:
    """Save the "ports" section (and, when given, the lidar's and this computer's addresses) into the configuration file; every other
    key stays as it is. Returns the section as saved."""
    with open(path) as f:
        data = json.load(f)
    ids = [str(m.get("id", "")) for m in data.get("motors", [])]
    data["ports"] = normalize(section, ids)
    if lidar:
        lv = data.setdefault("lidars", {}).setdefault("livox", {})
        for k in ("lidar_ip", "host_ip"):
            if k in lidar:
                lv[k] = str(lidar[k]).strip()
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(data, f, indent=2)
        f.write("\n")
    os.replace(tmp, path)
    return data["ports"]


def valid_ip(text: str, allow_blank: bool = False) -> bool:
    t = str(text).strip()
    if not t:
        return allow_blank
    try:
        socket.inet_aton(t)
        return t.count(".") == 3
    except OSError:
        return False
