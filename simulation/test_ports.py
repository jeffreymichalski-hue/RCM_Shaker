"""ports.py: which Ethernet port each motor is on - the "ports" section of the system configuration, detection, and the checks
Settings makes before it saves."""
import json

from src import ports as PT

IDS = ["MR_003", "ML_001", "ML_002"]
TYPES = ["rotary", "linear", "linear"]
THOR = ["lo", "wlP1p1s0", "docker0", "can0", "enP2p1s0", "enx00e04c680001", "enx00e04c680002", "enx00e04c680003", "enx00e04cc16fb9"]
IP = {"enP2p1s0": "10.0.0.20", "enx00e04cc16fb9": "192.168.1.50"}.get


def no_ip(name):
    return IP(name, "")


def test_a_missing_or_partial_section_becomes_detect_with_a_blank_port_for_every_motor():
    assert PT.normalize(None, IDS) == {"mode": "auto", "motors": {"MR_003": "", "ML_001": "", "ML_002": ""}}
    p = PT.normalize({"mode": "MANUAL", "motors": {"ML_001": " eth1 ", "other": "eth9"}}, IDS)
    assert p == {"mode": "manual", "motors": {"MR_003": "", "ML_001": "eth1", "ML_002": ""}}
    assert PT.normalize({"mode": "sometimes"}, IDS)["mode"] == "auto"


LIDAR = "192.168.1.175"
ROUTED = ["enP2p1s0"]                                    # the Thor's network port carries the default route
LAPTOP = ["lo", "wlp0s20f3", "enp129s0", "enxd8d090363196", "enx00e04cc449da", "enx00e04cc16fb9", "enx00e04cbc720a"]     # AL-0427
LAPTOP_IP = {"wlp0s20f3": "10.1.4.77", "enp129s0": "169.254.7.12", "enx00e04cc16fb9": "192.168.1.50"}


def test_detection_opens_every_wired_port_but_the_network_port_and_the_lidars():
    assert PT.candidates(THOR, ipv4=no_ip, lidar_ip=LIDAR, routed=ROUTED) == ["enx00e04c680001", "enx00e04c680002", "enx00e04c680003"]
    assert PT.skipped(THOR, ipv4=no_ip, lidar_ip=LIDAR, routed=ROUTED) == [("enP2p1s0", "the computer's network port (10.0.0.20)"),
                                                                           ("enx00e04cc16fb9", "the lidar's port (192.168.1.50)")]


def test_a_motor_port_that_holds_an_address_is_still_opened():
    """0.1.3: on AL-0427 the rotary's port, enp129s0, holds an address. 0.1.2 skipped every port with one and found "2 linear"."""
    ip = lambda n: LAPTOP_IP.get(n, "")
    ports = PT.candidates(LAPTOP, ipv4=ip, lidar_ip=LIDAR, routed=["wlp0s20f3"])
    assert ports == ["enp129s0", "enx00e04cbc720a", "enx00e04cc449da", "enxd8d090363196"]            # all but the lidar's
    found = [("enp129s0", ["rotary"]), ("enx00e04cbc720a", ["linear"]), ("enx00e04cc449da", []), ("enxd8d090363196", ["linear"])]
    order, why = PT.arrange(found, TYPES)
    assert why == "" and order == ["enp129s0", "enx00e04cbc720a", "enxd8d090363196"]
    assert PT.assignment(order, found, IDS) == {"MR_003": "enp129s0", "ML_001": "enx00e04cbc720a", "ML_002": "enxd8d090363196"}
    assert PT.skipped_text(PT.skipped(LAPTOP, ipv4=ip, lidar_ip=LIDAR, routed=["wlp0s20f3"])) == " Not opened: enx00e04cc16fb9 - the lidar's port (192.168.1.50)."
    assert PT.skipped_text([]) == "" and PT.same_network("192.168.1.50", "192.168.1.175") and not PT.same_network("192.168.2.50", "192.168.1.175")
    assert not PT.skip_reason("enp129s0", ipv4=ip, lidar_ip="", routed=[])                            # no lidar address known: nothing is taken for the lidar's


def test_wired_ports_are_told_from_the_rest_by_name():
    assert not PT.is_wired("wlP1p1s0") and not PT.is_wired("lo") and not PT.is_wired("docker0") and not PT.is_wired("can0")
    assert PT.is_wired("eth0") and PT.is_wired("enP2p1s0")


def test_manual_mode_opens_the_motors_ports_in_motor_order():
    sec = {"mode": "manual", "motors": {"ML_002": "enx00e04c680003", "MR_003": "enx00e04c680002", "ML_001": "enx00e04c680001"}}
    assert PT.chosen(sec, IDS, THOR, ipv4=no_ip) == (["enx00e04c680002", "enx00e04c680001", "enx00e04c680003"], "")


def test_manual_mode_says_what_is_wrong_with_the_ports():
    blank = {"mode": "manual", "motors": {"MR_003": "enx00e04c680001"}}
    ports, why = PT.chosen(blank, IDS, THOR, ipv4=no_ip)
    assert ports == [] and "ML_001, ML_002" in why and "Settings" in why
    twice = {"mode": "manual", "motors": {"MR_003": "eth0", "ML_001": "eth0", "ML_002": "eth1"}}
    assert "more than one motor" in PT.chosen(twice, IDS, ["eth0", "eth1"], ipv4=no_ip)[1]
    laptop = {"mode": "manual", "motors": {"MR_003": "enp129s0", "ML_001": "enx00e04c680001", "ML_002": "enx00e04c680002"}}   # the laptop's names, on the Thor
    ports, why = PT.chosen(laptop, IDS, THOR, ipv4=no_ip)
    assert ports == [] and "enp129s0 is not on this computer" in why and "enP2p1s0" in why


def test_detect_mode_opens_every_candidate_and_reports_when_there_is_none():
    assert PT.chosen({"mode": "auto"}, IDS, THOR, ipv4=no_ip, lidar_ip=LIDAR, routed=ROUTED)[0] == ["enx00e04c680001", "enx00e04c680002", "enx00e04c680003"]
    ports, why = PT.chosen({}, IDS, ["lo", "enP2p1s0"], ipv4=no_ip, routed=ROUTED)
    assert ports == [] and "plugged in" in why and "Not opened: enP2p1s0 - the computer's network port" in why


def test_detection_puts_the_rotary_first_and_the_linears_in_name_order():
    found = [("enx00e04c680003", ["linear"]), ("enx00e04c680001", ["linear"]), ("enx00e04c680002", ["rotary"]), ("enP9p1s0", [])]
    order, why = PT.arrange(found, TYPES)
    assert why == "" and order == ["enx00e04c680002", "enx00e04c680001", "enx00e04c680003"]
    assert PT.assignment(order, found, IDS) == {"MR_003": "enx00e04c680002", "ML_001": "enx00e04c680001", "ML_002": "enx00e04c680003"}


def test_detection_handles_motors_that_share_a_port():
    found = [("eth1", ["linear", "linear"]), ("eth0", ["rotary"])]
    order, why = PT.arrange(found, TYPES)
    assert (order, why) == (["eth0", "eth1"], "")
    assert PT.assignment(order, found, IDS) == {"MR_003": "eth0", "ML_001": "eth1", "ML_002": "eth1"}
    order, why = PT.arrange([("eth0", ["linear", "rotary"]), ("eth1", ["linear"])], TYPES)       # chained the wrong way round: no port order fixes it
    assert order == [] and "by hand" in why


def test_detection_says_which_motor_is_missing():
    order, why = PT.arrange([("eth0", ["rotary"]), ("eth1", ["linear"]), ("eth2", [])], TYPES)
    assert order == [] and "needs 1 rotary, 2 linear" in why and "found 1 rotary, 1 linear" in why and "eth2: no motor" in why
    order, why = PT.arrange([], TYPES)
    assert order == [] and "no port answered" in why


def test_saving_the_section_keeps_every_other_key_of_the_file(tmp_path):
    path = str(tmp_path / "cfg.json")
    data = {"version": 1, "motors": [{"id": i, "type": t} for i, t in zip(IDS, TYPES)], "couplings": {"A": {"skew": 12.0}},
            "lidars": {"livox": {"lidar_ip": "192.168.1.175", "host_ip": "", "claim": True}}, "robot_model": {"joints": []}}
    json.dump(data, open(path, "w"))
    saved = PT.write(path, {"mode": "manual", "motors": {"MR_003": "eth0", "ML_001": "eth1", "ML_002": "eth2", "ghost": "eth9"}},
                     lidar={"lidar_ip": "192.168.1.180", "host_ip": "192.168.1.50"})
    assert saved == {"mode": "manual", "motors": {"MR_003": "eth0", "ML_001": "eth1", "ML_002": "eth2"}}
    back = json.load(open(path))
    assert back["ports"] == saved and back["couplings"] == data["couplings"] and back["motors"] == data["motors"] and back["robot_model"] == data["robot_model"]
    assert back["lidars"]["livox"] == {"lidar_ip": "192.168.1.180", "host_ip": "192.168.1.50", "claim": True}
    section, motors = PT.read(path)
    assert section == saved and motors == list(zip(IDS, TYPES))


def test_the_ports_section_survives_a_configuration_save(tmp_path):
    from src.syscfg import SystemConfig
    path = str(tmp_path / "cfg.json")
    json.dump({"version": 1, "motors": [{"id": i, "type": t} for i, t in zip(IDS, TYPES)],
               "ports": {"mode": "manual", "motors": {"MR_003": "eth0", "ML_001": "eth1", "ML_002": "eth2"}}}, open(path, "w"))
    cfg = SystemConfig.load(path)
    cfg.save()
    assert json.load(open(path))["ports"] == {"mode": "manual", "motors": {"MR_003": "eth0", "ML_001": "eth1", "ML_002": "eth2"}}
    fresh = SystemConfig.from_discovery([(t, "") for t in TYPES]); fresh.adopt(cfg)
    assert fresh.ports["mode"] == "manual"


def test_addresses_are_checked_before_they_are_saved():
    assert PT.valid_ip("192.168.1.175") and PT.valid_ip("", allow_blank=True)
    assert not PT.valid_ip("") and not PT.valid_ip("192.168.1") and not PT.valid_ip("lidar") and not PT.valid_ip("192.168.1.999")
