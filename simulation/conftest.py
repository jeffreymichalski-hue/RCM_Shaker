"""Set-up for the unit tests (pytest loads this file by its name, before any test).

A2_RCM_Shaker ships one system configuration, one test and the three moves that test uses. The unit tests of the functions kept from
A2 RCM Shaker need more than that to exercise them (other motor types, other moves, other configurations), so they run against the
A2 RCM Shaker files kept under simulation/test_data/, and against the simulated EtherCAT bus, IMU and lidar kept in this folder
(test_sim_*.py). None of it is used by the application: the application has no simulation mode.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DATA = os.path.join(HERE, "test_data")
for p in (ROOT, HERE):
    if p not in sys.path:
        sys.path.insert(0, p)

from src import master, motion, testplan    # noqa: E402
import test_sim_backend                     # noqa: E402

master.SIM_BACKEND = test_sim_backend.SimBackend   # the simulated bus, for the tests only

from src import sensors, livox              # noqa: E402
import test_sim_imu                         # noqa: E402
import test_sim_lidar                       # noqa: E402

sensors.SimImu = test_sim_imu.SimImu        # the simulated VN-100 and the simulated lidar: back where the tests look for them
livox.SimMid360 = test_sim_lidar.SimMid360

motion.project_dir = lambda: DATA           # moves/, tests/, the settings file and the results of a test run
testplan.project_dir = motion.project_dir
os.chdir(DATA)                              # systems/ and templates/ are looked up from the working directory
