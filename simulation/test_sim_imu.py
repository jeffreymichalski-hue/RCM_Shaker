"""The simulated VN-100 the unit tests use: an IMU that rides the torso model, with errors that can be set. Test-only code: the A2_RCM_Shaker application has no simulation mode and does not import this file.
simulation/conftest.py puts the class back into src.sensors for the unit tests.
"""
import math
import os
import random
import socket
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import src.sensors as _src

globals().update({k: v for k, v in vars(_src).items() if not k.startswith("__")})   # the module's own names, private ones included


class SimImu:
    """A simulated VN100 with nothing behind it: a plain sensor on the bench - straight, nothing stored, and from 0.8.90 perfect: no
    tilt, no gyro bias, no noise, no mount offset unless set_errors injects them (the simulator window's IMU errors panel; the
    calibration tests inject a 1.5 degree roll and a bias to have something to find). It reads pitch 0, roll 0, yaw 0 at rest and
    the Sensors page has an IMU to show and calibrate the moment it opens with --sim, no robot selected. The page tilts it through imu_pose (roll, pitch, yaw in
    degrees); the calibrations store into its own non-volatile copy (ref_frame, gyro gain and bias)."""
    kind = "vn100_sim"
    imu = True                                                   # as the simulator backend's flag: the page's placement buttons apply

    def __init__(self):
        import random
        self._random = random
        self.host = "simulator"
        self.serial_no = 100426; self.firmware_no = "sim 1.0"
        self.imu_pose = [0.0, 0.0, 0.0]
        self.imu_true_mount = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]   # 0.8.90: perfect by default - no tilt, no bias, no noise, no
        self.imu_true_bias = (0.0, 0.0, 0.0)                     # offset; set_errors injects them (the simulator window's IMU errors panel, the tests)
        self.imu_noise = 0.0
        self.err_tilt_deg = [0.0, 0.0, 0.0]                      # the injected mount tilt (roll, pitch, yaw of the case from where the model says)
        self.err_offset_mm = [0.0, 0.0, 0.0]                     # the injected mount offset (robot frame): the IMU really sits here, the model does not know
        self.ref_frame = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        self.gyro_gain = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]; self.gyro_bias = [0.0, 0.0, 0.0]
        self.writes = 0
        self.last = {}
        self.state_fn = None                                     # () -> (kinematics model, {motor id: position}) : the IMU rides the robot (0.8.81)
        self._ride = None                                        # (t, p_track_m, v_track) of the last read, for the linear acceleration
        self.ride_window_s = 0.0                                 # > 0: the ride's acceleration over this window (the simulated lidar's body, 0.8.103)
        self._ride_hist = []
        self.ride_pos = [0.0, 0.0, 0.0]                          # where the chain puts it, mm in the robot frame (the Sensors page shows it)

    def _ride_pose(self):
        """The IMU's orientation (tracker world <- IMU case) and its linear acceleration (tracker world, m/s2) from the robot's chain:
        the hip rotary turns it, the bow pitches it, the mount's offsets swing it on their arcs, and the case sits on the link turned
        as the model's mount_rpy_deg says (0.8.85: the torso's VN-100 is on the back plate, taken as a half turn about X, so at rest it
        reports roll 180 - the Monitor's arm mode takes the mount back out). None and 0 with no chain."""
        if self.state_fn is None:
            return None, [0.0, 0.0, 0.0]
        try:
            from src import kinematics as K
            model, positions = self.state_fn()
            if any(self.err_offset_mm):                                              # the IMU really sits at the mount plus the injected offset
                model = dict(model); model["imu"] = dict(model["imu"])
                model["imu"]["mount_mm"] = [a + b for a, b in zip(model["imu"]["mount_mm"], self.err_offset_mm)]
            R_link, p_mm = K.imu_pose(model, K.joint_angles(model, positions))
        except Exception:
            return None, [0.0, 0.0, 0.0]
        self.ride_pos = list(p_mm)
        R_case = _mul(R_link, K.mount_matrix(model))                                 # robot <- case: the case sits on the link as the model's mount says (0.8.85)
        Rk = _mul(K.C_ROBOT_TO_TRACK, R_case)                                        # tracker world <- case
        p = [v / 1000.0 for v in K.robot_to_track(p_mm)]
        now = time.monotonic(); acc = [0.0, 0.0, 0.0]
        if self.ride_window_s > 0.0:
            # 0.8.103, the simulated lidar (read 200 times a second, in bursts when its thread catches up): the acceleration from three
            # positions a window apart, p(t) - 2 p(t - h) + p(t - 2h) over h squared - a difference over two reads a fraction of a
            # millisecond apart came out as hundreds of g
            h = self.ride_window_s; hist = self._ride_hist
            if not hist or now - hist[-1][0] >= 0.002:
                hist.append((now, p))
            while len(hist) > 2 and now - hist[1][0] >= 2.0 * h:
                hist.pop(0)
            if len(hist) >= 3 and now - hist[0][0] >= 1.5 * h:
                t0, p0 = hist[0]; mid = min(hist, key=lambda e: abs(e[0] - (t0 + now) / 2.0)); tm, pm = mid
                h1, h2 = tm - t0, now - tm
                if h1 > 1e-3 and h2 > 1e-3:
                    acc = [2.0 * ((c - b) / h2 - (b - a) / h1) / (h1 + h2) for a, b, c in zip(p0, pm, p)]
            self._ride = (now, p, [0.0, 0.0, 0.0])
            return Rk, acc
        if self._ride is not None:
            t0, p0, v0 = self._ride; dt = now - t0
            if 1e-4 < dt < 0.5:
                v = [(a - b) / dt for a, b in zip(p, p0)]
                acc = [(a - b) / dt for a, b in zip(v, v0)]
                self._ride = (now, p, v)
            else:
                self._ride = (now, p, [0.0, 0.0, 0.0])
        else:
            self._ride = (now, p, [0.0, 0.0, 0.0])
        return Rk, acc

    def set_errors(self, tilt_rpy_deg=(0.0, 0.0, 0.0), offset_mm=(0.0, 0.0, 0.0), gyro_bias=(0.0, 0.0, 0.0), noise=0.0):
        """Inject errors the model does not know about (0.8.90): a mount tilt (roll, pitch, yaw, deg, about the case's own axes), a mount
        offset (mm, robot frame, added to the model's mount), a gyro bias (rad/s per axis) and accelerometer noise (m/s2, 1 sigma; the
        gyro gets 5 % of it). All zero: a perfect sensor on a perfect mount."""
        r, p, y = (float(v) for v in tilt_rpy_deg)
        self.imu_true_mount = _mul(_mul(_rot("z", y), _rot("y", p)), _rot("x", r))
        self.err_tilt_deg = [r, p, y]
        self.err_offset_mm = [float(v) for v in offset_mm]
        self.imu_true_bias = tuple(float(v) for v in gyro_bias)
        self.imu_noise = max(0.0, float(noise))

    def errors(self) -> Dict:
        return {"tilt_rpy_deg": list(self.err_tilt_deg), "offset_mm": list(self.err_offset_mm), "gyro_bias": list(self.imu_true_bias), "noise": self.imu_noise}

    def read(self) -> Dict:
        r, p, y = self.imu_pose
        Rpose = rpy_to_matrix(r, p, y)
        Rk, a_world = self._ride_pose()
        if Rk is not None:
            Rpose = _mul(Rk, Rpose)                                # the chain's turn, then the page's tilt as a tilt of the mount
        g_body = apply(transpose(Rpose), (0.0 - a_world[0], 0.0 - a_world[1], G - a_world[2]))   # gravity (+G down) less the motion: the accelerometer feels both
        g_sens = apply(transpose(self.imu_true_mount), g_body)
        g_out = [v + self._random.gauss(0.0, self.imu_noise) for v in apply(self.ref_frame, g_sens)]
        Rrep = _mul(_mul(Rpose, self.imu_true_mount), transpose(self.ref_frame))
        q = matrix_to_quat(Rrep)
        now = time.monotonic(); prev = getattr(self, "_prev", None)                 # the body's turn since the last read is what the gyro feels
        rate_body = body_rate(prev[0], Rpose, now - prev[1]) if prev is not None else [0.0, 0.0, 0.0]
        self._prev = (Rpose, now)
        rate_sens = apply(transpose(self.imu_true_mount), rate_body)
        raw = [rate_sens[i] + self.imu_true_bias[i] + self._random.gauss(0.0, self.imu_noise * 0.05) for i in range(3)]
        gy = apply(self.ref_frame, apply(self.gyro_gain, [raw[i] - self.gyro_bias[i] for i in range(3)]))
        out = {"kind": self.kind, "host": self.host, "ok": True, "accel": g_out, "gyro": gy, "quat": list(q), "rpy": quat_to_rpy(*q), "config": 1,
               "faults": [], "packets": (0, 0, 0), "no_data": False, "dropped": False}
        if self.state_fn is not None:
            out["true_pos_mm"] = list(self.ride_pos)                 # where the chain really put it (robot frame): the Monitor draws it beside the estimate
        self.last = out
        return out

    def read_ref_frame(self):
        return [row[:] for row in self.ref_frame]

    def write_ref_frame(self, matrix) -> bool:
        if not is_rotation(matrix):
            raise ValueError("not a rotation matrix")
        self.ref_frame = [[float(v) for v in row] for row in matrix]; self.writes += 1
        return True

    def verify_ref_frame(self) -> bool:
        return True

    def read_gyro_cal(self):
        return [row[:] for row in self.gyro_gain], list(self.gyro_bias)

    def write_gyro_cal(self, gain, bias) -> bool:
        self.gyro_gain = [[float(v) for v in row] for row in gain]; self.gyro_bias = [float(v) for v in bias]; self.writes += 1
        return True

    def identity(self) -> Dict:
        return {"serial": self.serial_no, "firmware": self.firmware_no}
