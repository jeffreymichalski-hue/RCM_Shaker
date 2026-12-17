"""The simulated EtherCAT bus the unit tests run on: a one-joint Axon stand-in (CiA 402 state machine, a mass-spring-damper joint,
the rotary and linear firmware layouts). Test-only code: the A2_RCM_Shaker application has no simulation mode and does not import
this file. simulation/conftest.py hands it to src.master for the tests (master.SIM_BACKEND).
"""
import math
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional

from src import axon_defs as D
from src.codec import PdoLayout, FxpScale, decode_pdo, encode_pdo, parse_pdo_mapping
import src.master as _src

globals().update({k: v for k, v in vars(_src).items() if not k.startswith("__")})   # the module's own names, private ones included


def _linear_layout(entries):
    """Rename a rotary layout table into the linear firmware's names (bench 3.0 style)."""
    ren = {"cmd__actuator__position__rad": ("cmd__actuator__position__m__fxp", 16, "fxp"), "cmd__actuator__velocity__fxp_radps": ("cmd__actuator__velocity__mps__fxp", 16, "fxp"),
           "cmd__actuator__effort__fxp_nm": ("cmd__actuator__effort__n__fxp", 16, "fxp"), "gain__actuator_impedance_kp__fxp_nmprad": ("gain__actuator_impedance_kp__npm__fxp", 16, "fxp"),
           "gain__actuator_impedance_kd__fxp_nmsprad": ("gain__actuator_impedance_kd__nspm__fxp", 16, "fxp"),
           "actuator__position__fxp_rad": ("actuator__position__m__fxp", 16, "fxp"), "actuator__velocity__fxp_radps": ("actuator__velocity__mps__fxp", 16, "fxp"),
           "actuator__effort__fxp_nm": ("actuator__effort__n__fxp", 16, "fxp"), "aps__position__fxp_rad": ("aps__position__m__fxp", 16, "fxp")}
    out = []
    for e in entries:
        name = e[0]
        if name in ren:
            out.append((ren[name][0],) + tuple(e[1:]))
        else:
            out.append(e)
    return out


SIM_IMU_FIELDS = ["imu__delta_vel_x__mps", "imu__delta_vel_y__mps", "imu__delta_vel_z__mps", "imu__delta_time__s",
                  "imu__c1_gyro_x__radps__c2_delta_theta_x__deg", "imu__c1_gyro_y__radps__c2_delta_theta_y__deg", "imu__c1_gyro_z__radps__c2_delta_theta_z__deg",
                  "imu__quaternion_x__x", "imu__quaternion_y__x", "imu__quaternion_z__x", "imu__quaternion_w__x", "imu__timestamp__ns", "imu__status__bits",
                  "imu__config_detected", "imu__packets_sent__x", "imu__packets_dropped__x", "imu__rx_errors__x", "diag__status_1__x"]
SIM_IMU_PARAMS = ["imu__ref_frame__r%d%d" % (i, j) for i in range(3) for j in range(3)] + ["imu__gyro_cal__gain%d%d" % (i, j) for i in range(3) for j in range(3)] + \
                 ["imu__gyro_cal__bias_x", "imu__gyro_cal__bias_y", "imu__gyro_cal__bias_z"]


class SimBackend(Backend):
    simulated = True
    """A one-joint Axon stand-in: CiA 402 state machine plus a mass-spring-damper joint."""
    KT_N = 0.046 * 100.0       # Nm per A at the joint (Kt x N)
    STOP_POS, STOP_NEG = math.radians(100.0), math.radians(-100.0)   # simulated rotary end stops: +/-100 deg about 0 (200 deg travel, as the bench RB430)
    J = 0.05                   # kg m^2 reflected
    B = 0.6                    # viscous friction Nm s/rad

    def __init__(self, debug_build=True, linear=False, legacy=False, board_imu=True):
        self.linear = linear
        self.legacy = legacy            # 1.7-style control: 'mode' service instead of a control word
        self.svc_mode = 0
        self.svc_mode_pending = 0
        self.svc_clear_pending = False
        self.fsm17 = 3                  # the bench unit powers up latched faulted (JOINT_ENCODER)
        self.svc_faults = 0x0402
        mi = D.MISO_LAYOUT_DEBUG if debug_build else D.MISO_LAYOUT_PROD
        mo = D.MOSI_LAYOUT_DEBUG if debug_build else D.MOSI_LAYOUT_PROD
        if linear:
            mi, mo = _linear_layout(mi), _linear_layout(mo)
        if legacy:
            mo = [e for e in mo if e[0] not in ("control_word", "control_mode")]
            mi = [e for e in mi if e[0] not in ("diag__status_0__x", "diag__faults_0__x")] + [("fsm_state", 16, "u"), ("diag__faults__x", 16, "u"), ("diag__warnings__x", 16, "u")]
        self.imu = (not linear) and (not legacy) and bool(board_imu)   # the simulated rotary can carry a VectorNav VN100 on its board, as the PMU does; --sim leaves it out (the bench has one external IMU, 0.8.81)
        if self.imu:
            mi = list(mi) + [(n, 32, "u" if n in ("imu__timestamp__ns", "imu__status__bits", "imu__config_detected", "imu__packets_sent__x",
                                                   "imu__packets_dropped__x", "imu__rx_errors__x") else "f") for n in SIM_IMU_FIELDS]
            self.imu_params = {n: 0.0 for n in SIM_IMU_PARAMS}
            for k in ("imu__ref_frame__r00", "imu__ref_frame__r11", "imu__ref_frame__r22", "imu__gyro_cal__gain00", "imu__gyro_cal__gain11", "imu__gyro_cal__gain22"):
                self.imu_params[k] = 1.0
            self.imu_nvm = dict(self.imu_params)              # what the IMU itself holds; READ copies it out, WRITE copies it in
            self.imu_cmds = {"imu__ref_frame__rw_cmd": 0, "imu__gyro_cal__rw_cmd": 0}
            self.imu_pose = [0.0, 0.0, 0.0]                   # roll, pitch, yaw (deg) of the simulated body; the page can tilt it
            self.imu_follow_motor = False                     # True while a test runs: the body pitches with the rotary's output (from imu_follow_base), so
            self.imu_follow_base = 0.0                        #   a step move shows the simulated plant's own response on the IMU (0.8.78)
            self.imu_packets = 0
            # what the firmware does not know yet: the IMU is really mounted yawed 90 deg with a 1.5 deg roll error, and the gyro has a bias.
            # The six-side calibration finds the mounting, the level trim the residual, the hold-still capture the bias (0.8.53)
            from src import sensors as _S0
            self.imu_true_mount = _S0._mul(_S0.MOUNT_ORIENTATIONS["ROTATION_YAW_90"], _S0._rot("x", 1.5))
            self.imu_true_bias = (0.012, -0.008, 0.004)       # rad/s
            self.imu_noise = 0.02                             # m/s^2 on the accelerometer, scaled on the gyro
        self.layout_in = PdoLayout.from_entries(mi)
        self.layout_out = PdoLayout.from_entries(mo)
        self.scales = {"fxp_rad": FxpScale(0.0, 7.85 / 65536), "fxp_radps": FxpScale(0.0, 25.0 / 65536),
                       "fxp_nm": FxpScale(0.0, 500.0 / 65536), "fxp_nmprad": FxpScale(8192.0, 20480.0 / 65536),
                       "fxp_nmsprad": FxpScale(256.0, 640.0 / 65536), "fxp_v": FxpScale(45.0, 112.5 / 65536),
                       "fxp_c": FxpScale(62.5, 156.25 / 65536), "actuator__effortDes__fxp": FxpScale(0.0, 500.0 / 65536),
                       "motor__effort__a__fxp": FxpScale(0.0, 86.5 / 65536), "motor__effortDes__a__fxp": FxpScale(0.0, 86.5 / 65536),
                       "motor__position__rad__fxp": FxpScale(0.0, 785.0 / 65536), "motor__velocity__radps__fxp": FxpScale(0.0, 2500.0 / 65536),
                       "diag__ref1p5__v__fxp": FxpScale(1.5, 3.75 / 65536), "vbus_current__a__fxp": FxpScale(0.0, 100.0 / 65536),
                       "cmd__motor__effort__a__fxp": FxpScale(0.0, 86.5 / 65536), "cmd__motor__position__rad__fxp": FxpScale(0.0, 785.0 / 65536),
                       "cmd__motor__velocity__radps__fxp": FxpScale(0.0, 2500.0 / 65536)}
        if linear:
            # linear fields carry their own whole-name groups: a 100 mm stroke, 0.5 m/s, 2 kN, 50 kN/m, 1 kN s/m
            self.scales.update({"cmd__actuator__position__m__fxp": FxpScale(0.0, 0.25 / 65536), "actuator__position__m__fxp": FxpScale(0.0, 0.25 / 65536),
                                "aps__position__m__fxp": FxpScale(0.0, 0.25 / 65536),
                                "cmd__actuator__velocity__mps__fxp": FxpScale(0.0, 1.0 / 65536), "actuator__velocity__mps__fxp": FxpScale(0.0, 1.0 / 65536),
                                "cmd__actuator__effort__n__fxp": FxpScale(0.0, 4000.0 / 65536), "actuator__effort__n__fxp": FxpScale(0.0, 4000.0 / 65536),
                                "gain__actuator_impedance_kp__npm__fxp": FxpScale(40000.0, 100000.0 / 65536),
                                "gain__actuator_impedance_kd__nspm__fxp": FxpScale(1000.0, 2500.0 / 65536)})
            self.pos, self.STOP_POS, self.STOP_NEG = 0.010, 0.0345, -0.0345   # metres: the PB320's 69 mm working stroke about 0
            self.KT_N = 0.046 * 4000.0      # N per A at the output (Kt x lead ratio, rad/m)
            self.J, self.B = 2.0, 50.0      # kg, N s/m
        else:
            self.pos = 0.1
        self.vel = 0.0
        self.cur = 0.0
        self.sw = D.SW_SWITCH_ON_DISABLED | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
        self.fault = False
        self.t = 0.0
        self.mux_i = 0
        self.packet = 0

    def open(self): pass

    def scan(self):
        if self.linear:
            return [SlaveInfo(0, "Apptronik", D.APPTRONIK_VENDOR_ID, 0x92530001, 0, True, "Linear", "6.2.0", "axon_linear (sim)")]
        return [SlaveInfo(0, "Apptronik", D.APPTRONIK_VENDOR_ID, 0x92530000, 0, True, "Rotary", "6.2.0", "axon_rotary (sim)")]

    def prepare(self, pos): pass

    def sdo_read(self, pos, index, sub, size):
        if index == D.IDX_PARAMS and sub == 1 and size == 4:       # Actuator__Speed_ratio
            return struct.pack("<f", 4000.0 if self.linear else 80.0)
        if getattr(self, "imu", False):
            if index == D.IDX_PARAMS and 0x40 <= sub < 0x40 + len(SIM_IMU_PARAMS):
                return struct.pack("<f", float(self.imu_params[SIM_IMU_PARAMS[sub - 0x40]]))[:size]
            if index == D.IDX_SERVICES and sub in (0x60, 0x61):
                return struct.pack("<H", self.imu_cmds["imu__ref_frame__rw_cmd" if sub == 0x60 else "imu__gyro_cal__rw_cmd"])[:size]
            if index == D.IDX_SERVICES and sub == 0x62:
                return struct.pack("<I", 100425)[:size]
            if index == D.IDX_SERVICES and sub == 0x63:
                return struct.pack("<I", 0x0205)[:size]
        if self.legacy and index == D.IDX_SERVICES and sub == 0x82:
            return struct.pack("<H", self.svc_mode)[:size]
        return b"\x00" * size

    def sdo_write(self, pos, index, sub, data):
        if getattr(self, "imu", False):
            if index == D.IDX_PARAMS and 0x40 <= sub < 0x40 + len(SIM_IMU_PARAMS):
                self.imu_params[SIM_IMU_PARAMS[sub - 0x40]] = struct.unpack("<f", bytes(data[:4]))[0]; return
            if index == D.IDX_SERVICES and sub in (0x60, 0x61):
                cmd = int.from_bytes(bytes(data[:2]), "little")
                group = [n for n in SIM_IMU_PARAMS if n.startswith("imu__ref_frame")] if sub == 0x60 else [n for n in SIM_IMU_PARAMS if n.startswith("imu__gyro_cal")]
                if cmd == 1:                                   # READ: the IMU's copy into the parameters
                    for n in group:
                        self.imu_params[n] = self.imu_nvm[n]
                elif cmd == 2:                                 # WRITE: the parameters into the IMU (and flash)
                    for n in group:
                        self.imu_nvm[n] = self.imu_params[n]
                self.imu_cmds["imu__ref_frame__rw_cmd" if sub == 0x60 else "imu__gyro_cal__rw_cmd"] = 0   # done at once: back to IDLE
                return
        if self.legacy and index == D.IDX_SERVICES and sub == 0x82:
            self.svc_mode_pending = int.from_bytes(bytes(data[:2]), "little")
        if self.legacy and index == D.IDX_SERVICES and sub == 0x7F:
            self.svc_clear_pending = True
        if self.legacy and index == D.IDX_SERVICES and sub == 0x84:      # parameters_updated applies the pending writes
            if self.svc_clear_pending:
                self.svc_clear_pending = False
                self.svc_faults &= ~0x0400
                if self.fsm17 == 3:
                    self.fsm17 = 1
            if self.fsm17 != 3:
                self.svc_mode = self.svc_mode_pending
                self.fsm17 = 2 if self.svc_mode != 0 else 1
            else:
                self.svc_mode = 0

    def od_names(self, pos):
        """Names of the simulated layouts, so the master's type detection and aliasing see them."""
        names = {}
        for i, f in enumerate(self.layout_in.fields, start=1):
            names[(D.IDX_MISO, i)] = (f.name, 8)
        for i, f in enumerate(self.layout_out.fields, start=1):
            names[(D.IDX_MOSI, i)] = (f.name, 8)
        names[(D.IDX_PARAMS, 1)] = ("Actuator__Speed_ratio", 8)
        if getattr(self, "imu", False):
            for i, n in enumerate(SIM_IMU_PARAMS, start=0x40):
                names[(D.IDX_PARAMS, i)] = (n, 8)
            names[(D.IDX_SERVICES, 0x60)] = ("imu__ref_frame__rw_cmd", 6); names[(D.IDX_SERVICES, 0x61)] = ("imu__gyro_cal__rw_cmd", 6)
            names[(D.IDX_SERVICES, 0x62)] = ("imu__serial_number", 7); names[(D.IDX_SERVICES, 0x63)] = ("imu__firmware_version", 7)
        if self.legacy:
            names[(D.IDX_SERVICES, 0x82)] = ("mode", 6)
            names[(D.IDX_SERVICES, 0x7F)] = ("clear_faults", 6)
            names[(D.IDX_SERVICES, 0x84)] = ("parameters_updated", 6)
        return names

    def pdo_mapping(self, pos, map_index):
        return []

    def go_op(self, pos): return True

    def _step_fsm(self, cw: int):
        st = D.cia402_state_name(self.sw)
        if self.fault:
            if cw & D.CW_FAULT_RESET:
                self.fault = False
                self.sw = D.SW_SWITCH_ON_DISABLED | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
            else:
                self.sw = D.SW_FAULT | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
            return
        low = cw & 0x000F
        if (cw & 0x0006) == 0x0002:        # quick stop
            self.sw = D.SW_SWITCH_ON_DISABLED | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
        elif (cw & 0x0007) == 0x0006:      # shutdown
            self.sw = D.SW_READY_TO_SWITCH_ON | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
        elif low == 0x0007 and "ready" in st or (low == 0x0007 and "switched on" in st):
            self.sw = D.SW_READY_TO_SWITCH_ON | D.SW_SWITCHED_ON | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
        elif low == 0x000F and ("switched on" in st or "operation" in st):
            self.sw = D.SW_READY_TO_SWITCH_ON | D.SW_SWITCHED_ON | D.SW_OPERATION_ENABLED | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
        elif low == 0x0000:
            self.sw = D.SW_SWITCH_ON_DISABLED | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP

    def exchange(self, pos, outputs: bytes):
        cmd = decode_pdo(self.layout_out, outputs, self.scales)
        if self.legacy:
            cmd["control_mode"] = self.svc_mode if self.fsm17 == 2 else 0
            cmd["control_word"] = 0x000F if self.fsm17 == 2 else 0x0000
            if self.fsm17 == 2:
                self.sw = D.SW_READY_TO_SWITCH_ON | D.SW_SWITCHED_ON | D.SW_OPERATION_ENABLED | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
            else:
                self.sw = D.SW_SWITCH_ON_DISABLED | D.SW_VOLTAGE_ENABLED | D.SW_QUICK_STOP
        if self.linear:   # fold the linear names back onto the canonical keys the physics below uses
            for a, b in (("cmd__actuator__position__m__fxp", "cmd__actuator__position__rad"), ("cmd__actuator__velocity__mps__fxp", "cmd__actuator__velocity__fxp_radps"),
                         ("cmd__actuator__effort__n__fxp", "cmd__actuator__effort__fxp_nm"), ("gain__actuator_impedance_kp__npm__fxp", "gain__actuator_impedance_kp__fxp_nmprad"),
                         ("gain__actuator_impedance_kd__nspm__fxp", "gain__actuator_impedance_kd__fxp_nmsprad")):
                if a in cmd:
                    cmd[b] = cmd[a]
        if not self.legacy:
            self._step_fsm(int(cmd.get("control_word", 0)))
        dt = D.CYCLE_PERIOD_S
        mode = int(cmd.get("control_mode", 0))
        tau = 0.0
        enabled = bool(self.sw & D.SW_OPERATION_ENABLED)
        if enabled:
            if mode == D.MODES["ACTUATOR_IMPEDANCE"]:
                tau = cmd["gain__actuator_impedance_kp__fxp_nmprad"] * (cmd["cmd__actuator__position__rad"] - self.pos) \
                    + cmd["gain__actuator_impedance_kd__fxp_nmsprad"] * (cmd["cmd__actuator__velocity__fxp_radps"] - self.vel) \
                    + cmd["cmd__actuator__effort__fxp_nm"]
            elif mode == D.MODES["ACTUATOR_VELOCITY"]:
                tau = 8.0 * (cmd["cmd__actuator__velocity__fxp_radps"] - self.vel)
            elif mode == D.MODES["ACTUATOR_EFFORT"]:
                tau = cmd["cmd__actuator__effort__fxp_nm"]
            elif mode == D.MODES["MOTOR_CURRENT"] and "cmd__motor__effort__a__fxp" in cmd:
                tau = cmd["cmd__motor__effort__a__fxp"] * self.KT_N
        self.cur = tau / self.KT_N
        acc = (tau - self.B * self.vel) / self.J
        self.vel += acc * dt
        self.pos += self.vel * dt
        # mechanical end stops, like the bench joint: the rotor stalls against them
        if self.pos > self.STOP_POS:
            self.pos, self.vel = self.STOP_POS, 0.0
        elif self.pos < self.STOP_NEG:
            self.pos, self.vel = self.STOP_NEG, 0.0
        self.t += dt
        self.packet = (self.packet + 1) & 0xFFFF
        self.mux_i = (self.mux_i + 1) % 12
        mux_val = {1: self.scales["fxp_v"].encode(47.6 + 0.3 * math.sin(self.t)), 3: mode,
                   8: self.scales["fxp_c"].encode(41.0), 9: self.scales["fxp_c"].encode(38.0 + 0.1 * abs(self.cur)),
                   10: self.scales["fxp_c"].encode(45.0)}.get(self.mux_i, 0) & 0xFFFF
        vals = {"actuator__position__fxp_rad": self.pos, "actuator__velocity__fxp_radps": self.vel,
                "actuator__effort__fxp_nm": tau, "actuator__effortDes__fxp": tau, "aps__position__fxp_rad": self.pos,
                "motor__effort__a__fxp": self.cur, "motor__effortDes__a__fxp": self.cur,
                "motor__position__rad__fxp": self.pos * 100, "motor__velocity__radps__fxp": self.vel * 100,
                "motor__position__rad": self.pos * 100, "motor__voltage__fxp_v": 47.6,
                "slow_comms__mux": (self.mux_i << 16) | mux_val,
                "diag__status_0__x": (0 if (enabled and mode != 0) else 4096) | (256 if self.fault else 0),
                "diag__faults_0__x": (1 if self.fault else 0), "packet_counter": self.packet, "uptime_s": int(self.t),
                "loop_dt_ns": 2500000, "timestamp__s": int(self.t), "timestamp__ns": int((self.t % 1) * 1e9),
                "A1339_temp_c": 33.0, "driver_fet_temp_A_c": 36.0, "driver_fet_temp_B_c": 36.5, "driver_fet_temp_C_c": 35.8,
                "motor__phase_current_A_a": self.cur * 0.8, "motor__phase_current_B_a": -self.cur * 0.4,
                "motor__phase_current_C_a": -self.cur * 0.4, "vbus_current__a__fxp": abs(self.cur) * 0.2}
        if self.imu:
            import random
            from src import sensors as _S
            r, pch, y = self.imu_pose
            if self.imu_follow_motor and not self.linear:
                pch += math.degrees(self.pos - self.imu_follow_base)          # the IMU rides on the rotary's output
            Rpose = _S.rpy_to_matrix(r, pch, y)                               # world <- body
            Rstored = _S.unflat([self.imu_nvm[n] for n in _S.REF_FRAME])        # what the IMU applies (sensor -> body, as calibrated)
            Rtrue = self.imu_true_mount                                        # how it is really mounted (sensor -> body)
            g_body = _S.apply(_S.transpose(Rpose), (0.0, 0.0, _S.G))           # gravity in the body frame for this pose
            g_sens = _S.apply(_S.transpose(Rtrue), g_body)                     # what the sensor's axes feel
            g_out = _S.apply(Rstored, g_sens)                                  # what the IMU reports after its stored reference frame
            g_out = [v + random.gauss(0.0, self.imu_noise) for v in g_out]
            # attitude as the IMU reports it: right once the stored frame equals the true one
            Rrep = _S._mul(_S._mul(Rpose, Rtrue), _S.transpose(Rstored))
            q = _S.matrix_to_quat(Rrep)
            gain = _S.unflat([self.imu_nvm[n] for n in _S.GYRO_GAIN]); bias_cal = [self.imu_nvm[n] for n in _S.GYRO_BIAS]
            prev = getattr(self, "_imu_prev_pose", None)                      # the body's turn since the last cycle is what the gyro feels
            rate_body = _S.body_rate(prev, Rpose, dt) if prev is not None else [0.0, 0.0, 0.0]
            self._imu_prev_pose = Rpose
            rate_sens = _S.apply(_S.transpose(Rtrue), rate_body)
            raw = [rate_sens[i] + self.imu_true_bias[i] + random.gauss(0.0, self.imu_noise * 0.05) for i in range(3)]
            gy = _S.apply(Rstored, _S.apply(gain, [raw[i] - bias_cal[i] for i in range(3)]))   # the stored gyro calibration and the reference frame applied
            self.imu_packets += 1
            vals.update({"imu__delta_vel_x__mps": g_out[0] * dt, "imu__delta_vel_y__mps": g_out[1] * dt, "imu__delta_vel_z__mps": g_out[2] * dt,
                         "imu__delta_time__s": dt,
                         "imu__c1_gyro_x__radps__c2_delta_theta_x__deg": gy[0], "imu__c1_gyro_y__radps__c2_delta_theta_y__deg": gy[1],
                         "imu__c1_gyro_z__radps__c2_delta_theta_z__deg": gy[2],
                         "imu__quaternion_x__x": q[0], "imu__quaternion_y__x": q[1], "imu__quaternion_z__x": q[2], "imu__quaternion_w__x": q[3],
                         "imu__timestamp__ns": int(self.t * 1e9) & 0xFFFFFFFF, "imu__status__bits": 0, "imu__config_detected": 1,
                         "imu__packets_sent__x": self.imu_packets & 0xFFFFFFFF, "imu__packets_dropped__x": 0, "imu__rx_errors__x": 0,
                         "diag__status_1__x": 0})
        if self.legacy:
            vals["fsm_state"] = self.fsm17
            vals["diag__faults__x"] = (self.svc_faults | (0x0002 if self.fsm17 != 2 else 0)) & 0xFFFF   # idle over-current reading, as on the bench
            vals["diag__warnings__x"] = 0x0800
        else:
            vals["status_word_sim"] = self.sw
        if self.linear:
            ratio = 4000.0
            vals.update({"actuator__position__m__fxp": self.pos, "actuator__velocity__mps__fxp": self.vel, "actuator__effort__n__fxp": tau,
                         "aps__position__m__fxp": self.pos, "motor__position__rad__fxp": self.pos * ratio, "motor__velocity__radps__fxp": self.vel * ratio,
                         "motor__position__rad": self.pos * ratio})
        data = bytearray(encode_pdo(self.layout_in, vals, self.scales))
        return bytes(data), True

    def close(self): pass
