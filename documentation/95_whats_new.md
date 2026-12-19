# What's New and How to Test It

*The versions of A2 RCM Shaker, what each contains, and a checklist to run on the fixture.*

## 1. Versions

| Version | Built from | What it contains |
|---|---|---|
| 0.1.6 | AxonDrive 0.8.121 | **The production test.** A new test, `a2_rcm_production`, runs square waves on all three motors at the same time for 5 minutes, with the VN-100 only (no lidar). It is made of steps and moves alone: each half of a square wave is one step move that jumps the target to +10 or -10 from center with no ramp and holds it for the step's duration - `mL_R005` / `mL_R006` on the coupled linear pair (0.8 s each) and `mR_R005` / `mR_R006` on the rotary (1.07 s each). A move kind `square`, which does the same swing in one move, is also there for moves of your own. |
| 0.1.5 | AxonDrive 0.8.121 | **A test run without pressing Connect first failed at the lidar step: fixed.** The lidar step runs before the step that loads the configuration, so it asked the built-in default address (192.168.1.3), not the fixture's (192.168.1.175). The lidar's address is now read from the configuration file whenever no configuration is loaded yet. The footer reads v0.1.5. |
| 0.1.4 | AxonDrive 0.8.121 | **Settings: Monitor in tests**, off unless you turn it on. Off, a test does not open the Monitor window, even though its file asks for it; the motors and both IMUs are recorded and judged all the same. On, the test opens the Monitor as before. The footer reads v0.1.4. |
| 0.1.3 | AxonDrive 0.8.121 | **Detection found "2 linear" on the laptop: fixed.** The rotary's port (enp129s0) holds an IP address, and detection skipped every port that had one. It now skips only the computer's network port and the lidar's port, and a failed detection names the ports it left alone. **Settings** is one compact page with a scrollbar; Reset stays in view at the foot. The launch picture and the document photo are remade from the front-view photo, with all four casters whole. The footer reads v0.1.3. |
| 0.1.2 | AxonDrive 0.8.121 | The launch picture shows the whole fixture - the torso on its base stand - cut from the photo of December 8. The help and the user guide describe the base stand and what to check on it before a run. The footer reads v0.1.2. |
| 0.1.1 | AxonDrive 0.8.121 | Its own look, made from the torso arm photo: the launch picture, the icon (in the top bar, the window banners and the desktop), in place of AxonDrive's Apollo picture and AxD logo. The footer reads v0.1.1. |
| 0.1.0 | AxonDrive 0.8.121 | The first build: Test, Monitor, Settings and Help; one configuration, one test and its three moves; network ports chosen in Settings, detected, or edited in the file; no simulation mode in the program. The launch menu's footer reads v0.1.0. |

## 2. What differs from AxonDrive in A2 RCM Shaker 0.1.6

| Area | AxonDrive | A2 RCM Shaker |
|---|---|---|
| Launch menu | Work, Test, Monitor, Analyze, Configure, Settings, Close, Help | Test, Monitor, Settings, Help, Close |
| Modes | developer and user, with a Mode button | one mode: Test, Monitor and the sensor pages |
| Configuration | every file in `systems/` | only `systems/a2_rcm_shaker_test_config.json` (AxonDrive's `arm_rcm_R1_L2_L3.json`) |
| Tests | every file in `tests/` | only `tests/a2_rcm_shaker_test.json` (AxonDrive's `t_R001_R1_L2_L3.json`) |
| Moves | every file in `moves/` | the three that test uses: `mL_R002`, `mL_R003`, `mR_R002` |
| Motor ports | ticked on the Connection page | the configuration's `ports` section: Settings, detection, or by hand |
| Simulator | `--sim` runs without hardware | not in the program; the simulated motors, IMU and lidar are unit-test code in `simulation/` |
| Look | the Apollo picture, the AxD logo | the picture of the fixture on its base stand, the RCM icon |
| Monitor during a test | the test opens it when its file says so | opened only when Settings, Monitor in tests, is on |
| Settings file | `axondrive_settings.json` | `a2_rcm_shaker_settings.json` |

## 3. Checklist for the fixture

0.1.2 was started on the laptop at the fixture and its detection failed (fixed in 0.1.3). Nothing has run on a Thor yet, and no test run has finished on the motors. This list is the first check on hardware. The fuller test plan is in the [A2 RCM Shaker User Guide](A2_RCM_Shaker_User_Guide.md), section 9.

1. `python3 -m pytest simulation/` ends with no failure.
2. `python3 run_a2_rcm_shaker.py` shows the launch screen with five tiles, the picture of the fixture on its base stand and v0.1.6 in the footer.
3. **Settings**, **Detect now** with the motors powered: the three boxes fill in with three different ports, the rotary's in MR_003.
4. **Save ports** shows a line that says what was saved.
5. **Settings**, **VN-100 IMU**, **Livox IMU** and **Lidar** each open their page; each sensor connects.
6. **Test**: the list holds `a2_rcm_shaker_test`. Run it. The system step reports 3 buses and 3 motors, with MR_003 first.
7. The run ends in PASS or FAIL with the five g-force rows, and its folder is in `test_results/`.
8. Unplug one motor's EtherCAT cable and run again: the panel reads **The test did not run** and names what detection found.
