# A2 RCM Shaker User Guide

*A2 RCM Shaker 0.1.5, built from AxonDrive 0.8.121. Installing it on the NVIDIA Thor, setting it up for the fixture, running the test, and keeping it in step with AxonDrive.*

## 1. What it is

A2 RCM Shaker runs the Apollo 2 torso shaker test on the fixture's own computer, the NVIDIA Thor. It is a part of AxonDrive with the same code for the motors, the IMUs, the lidar, the test engine and the Monitor, and with everything a fixture operator does not need taken out.

| Kept from AxonDrive | Left in AxonDrive |
|---|---|
| the Test page, run only | Configure: connection, robots, motors, moves, limits, parameters, firmware |
| the Monitor | Analyze |
| Settings, with the network ports added | the test and move editors |
| Help | the built-in simulator |
| the VN-100, Livox IMU and Lidar pages | every other configuration, test and move |

### The fixture

![The torso shaker fixture: the Apollo 2 torso on its base stand](images/fixture.png)

| Part | What it is |
|---|---|
| Torso | the Apollo 2 torso with the RCM at its foot; the VN-100 and the Livox Mid-360 are mounted on it |
| RCM | the hip rotary and the two linear actuators that turn and bow the torso |
| Base stand | an aluminum frame that carries the RCM on a mounting plate at the top of two columns |
| Casters and leveling feet | four casters to move the stand; each has a leveling foot, set down with its knob, for a run |
| Weight plates | stacked on the rear rails, to hold the stand down while the torso shakes |
| Handle post | at the rear, for moving the stand |
| Cables | motor power, EtherCAT, the VN-100's USB and the lidar's cable hang from the torso to the computer and supplies |

The stand is part of what is measured. A stand that rolls, rocks or has lost its weight plates takes up some of the shake, and the IMUs then read a lower g force.

The motors and sensors: the hip rotary **MR_003** (node 1) and the coupled linear pair **ML_001** and **ML_002** (nodes 2 and 3), each on its own Ethernet port; a VectorNav **VN-100** on USB; a **Livox Mid-360** on its own Ethernet port.

## 2. The files

| Folder or file | Holds |
|---|---|
| `run_a2_rcm_shaker.py` | starts the program |
| `src/` | the program |
| `systems/a2_rcm_shaker_test_config.json` | the system configuration: AxonDrive's `arm_rcm_R1_L2_L3.json`, plus the `ports` section |
| `tests/a2_rcm_shaker_test.json` | the test: AxonDrive's `t_R001_R1_L2_L3.json` |
| `moves/` | the three moves the test uses: `mL_R002`, `mL_R003`, `mR_R002` |
| `simulation/` | the unit tests, the simulated motors, IMU and lidar they run on (`test_sim_*.py`), and AxonDrive's moves, tests and configurations as test data (`test_data/`) |
| `tools/import_from_axondrive.py` | brings the configuration, the test and its moves over from an AxonDrive checkout |
| `tools/` (others) | `livox_probe.py`, `livox_mount.py`, `imu_probe.py`, `retrack.py`: the same command-line helpers as in AxonDrive |
| `help/`, `documentation/` | the help pages and this guide |
| `test_results/` | made by the program: one folder per run |
| `a2_rcm_shaker_settings.json` | made by the program: units, theme (not in git) |

## 3. Installing on the Thor

These steps are the same as AxonDrive's on the laptop. They have not been run on a Thor yet; the notes say where the Thor may differ.

    sudo apt install python3-venv python3-tk python3-dev build-essential
    cd ~/repos/A2_RCM_Shaker
    python3 -m venv venv
    source venv/bin/activate
    pip install -r requirements.txt

- `pysoem` may have no ready-made package for the Thor's processor (aarch64). `pip` then builds it, which is what `python3-dev` and `build-essential` are for.
- Python needs permission to open raw Ethernet. Give it once, and again after any system update that replaces Python:

      sudo setcap cap_net_raw,cap_net_admin+eip $(readlink -f $(which python3))
      getcap $(readlink -f $(which python3))

- The VN-100's serial port needs the `dialout` group: `sudo usermod -aG dialout $USER`, then log out and in.
- The lidar's Ethernet port needs an address on the lidar's network, for example 192.168.1.50 with mask 255.255.255.0. The motor ports need no setting.

Then check the installation:

    python3 -m pytest simulation/

## 4. Network ports

The test needs to know which port each motor is on. There are three ways, all kept in the `ports` section of `systems/a2_rcm_shaker_test_config.json`.

### Detection

The default. At every connect the program opens each wired port, except the computer's network port (the one with the default route) and the lidar's port (the one with an address on the lidar's network), and orders the ports by the actuator that answers: the rotary first, then the two linears in the order of their port names. Nothing to set.

### Settings

**Settings**, **Network ports**: choose **Use the ports chosen below**, pick a port for each motor (or press **Detect now** to fill them in), and press **Save ports**. The line under the buttons confirms what was saved.

### By hand

    "ports": {
      "mode": "manual",
      "motors": {
        "MR_003": "enP2p1s0",
        "ML_001": "enx00e04c680001",
        "ML_002": "enx00e04c680002"
      }
    }

`"mode": "auto"` is detection. `ip -br link` lists the port names of the computer.

The same Settings box holds the lidar's address and, if it is needed, this computer's address on the lidar port.

## 5. Running the test

Before a run, at the stand:

- the stand is on its four leveling feet, on a level floor, and does not rock when pushed;
- the weight plates are on the rear rails;
- nothing leans on the stand or the torso, and the cables hang free through the whole movement;
- nobody is within reach of the torso: it bows forward and turns.

Then:

1. `python3 run_a2_rcm_shaker.py`
2. **Test** on the launch screen. Click `a2_rcm_shaker_test`, press **Run**, enter the serial number.
3. The test connects the lidar and the VN-100, zeroes both IMUs, connects the motors and loads the configuration. Both joints find home, the three motors run their sines together for 30 seconds, and the torso is parked leaning forward.
4. The result panel shows PASS or FAIL. Each IMU is judged on its own:

| IMU | Measured | Passes at |
|---|---|---|
| VN-100 (1200 mm up the torso) | peak g force, vector | 0.2 g or more |
| VN-100 | peak g force on X | 0.15 g or more |
| VN-100 | peak g force on Y, and on Z | 0.08 g or more |
| Livox IMU (1000 mm up) | peak g force, vector | 0.17 g or more |

The test file asks for the Monitor window, as it does in AxonDrive. Here that is decided by **Settings**, **Monitor in tests**, which is off unless you turn it on: off, no Monitor window opens during a run; on, the test opens it. The recording, the run's files and the limits are the same either way.

The limits are in the test file. They are changed in AxonDrive and brought over (section 7), not here.

## 6. The files of a run

Each run writes a folder in `test_results/`, named by start time, serial number and run number: the report (`.csv`, `.json`), the status log, the monitor data of the three motors and both IMUs, and the IMU tracks `find_home_all` and `sine_move`. Copy the folder to a computer with AxonDrive to open it in Analyze.

## 7. Keeping in step with AxonDrive

The configuration, the test and its moves are AxonDrive's. When one of them changes there (a limit, a gain, a move), bring it over:

    python3 tools/import_from_axondrive.py ~/repos/axondrive
    python3 -m pytest simulation/

| AxonDrive | A2 RCM Shaker |
|---|---|
| `systems/arm_rcm_R1_L2_L3.json` | `systems/a2_rcm_shaker_test_config.json` (this computer's `ports` section is kept) |
| `tests/t_R001_R1_L2_L3.json` | `tests/a2_rcm_shaker_test.json` (its id, and the configuration its system step names, are changed) |
| `moves/` - the moves the test names | `moves/` (a move the test no longer names is removed) |

If AxonDrive is not on the Thor, run the import on the laptop in its copy of this repository, commit, and pull on the Thor.

Changes to the program itself (`src/`) do not come over by themselves: this build was cut from AxonDrive 0.8.121, and a later AxonDrive fix has to be carried into it by hand.

## 8. The unit tests and the simulator

The program has no simulation mode: `run_a2_rcm_shaker.py` takes no `--sim`, and `src/` holds no simulated motor, IMU or lidar. Those classes are in `simulation/test_sim_backend.py`, `test_sim_imu.py` and `test_sim_lidar.py`, and `simulation/conftest.py` gives them to the program only while the unit tests run. The tests cover what this build keeps: the motor master and its codec, the test engine, coupled moves, the IMU and lidar code, the Monitor and Test pages, Settings, Help, the launch screen, the ports, and the shipped configuration, test and moves.

    python3 -m pytest simulation/

The tests use AxonDrive's full set of moves, tests and configurations, kept in `simulation/test_data/`, so that they exercise the same cases as in AxonDrive.

## 9. Testing this program

Nothing in this version has run on a Thor or on the motors. Section 9.1 is the first check on the fixture; section 9.2 is the fuller plan suggested before the program is relied on.

### 9.1 First check on the fixture (8 steps)

| # | Do | Expect |
|---|---|---|
| 1 | `python3 -m pytest simulation/` | ends with no failure |
| 2 | `python3 run_a2_rcm_shaker.py` | the launch screen with five tiles, the picture of the fixture on its base stand, and v0.1.5 in the menu's footer |
| 3 | **Settings**, **Detect now**, with the motors powered | the three boxes fill in with three different ports, the rotary's in MR_003 |
| 4 | **Save ports** | a line under the buttons says what was saved |
| 5 | **Settings**, then **VN-100 IMU**, **Livox IMU** and **Lidar** | each opens its page, and each sensor connects |
| 5a | close the program, start it again, and go straight to **Test** without pressing **Connect** | step 6 must work from here: the test connects everything itself |
| 6 | **Test**: run `a2_rcm_shaker_test` | the list holds only that test; its system step reports 3 buses and 3 motors, MR_003 first |
| 6a | during that run | no Monitor window opens (Settings, Monitor in tests, is off); the step reads *recorded, Monitor not opened (Settings)* |
| 7 | let the run finish | PASS or FAIL with the five g-force rows; the run's folder is in `test_results/` |
| 8 | unplug one motor's EtherCAT cable and run again | **The test did not run**, naming what detection found on each port |

### 9.2 Suggested test plan

Do stages A to C on the laptop the fixture runs on today, where AxonDrive is known to work, so that a difference points at this program and not at the Thor. Then move to the Thor for D and E.

**A. Same result as AxonDrive (laptop).** This is the most important test: the program must do what AxonDrive does.

| # | Do | Expect |
|---|---|---|
| A1 | in AxonDrive run `t_R001_R1_L2_L3` three times; then here run `a2_rcm_shaker_test` three times, same unit, same day | the same outcome; the five peak g values of the two programs overlap run for run (no step between the two sets) |
| A2 | compare one report of each, step by step | the same 20 steps in the same order, the same find-home travel and the same move times within the run-to-run spread |
| A3 | open a run folder made here in AxonDrive's Analyze | it opens, with both IMU tracks |
| A4 | note the state of the base stand for every run of A1: on its leveling feet, weight plates on, the same floor spot | the same for both programs, so that the stand is not the difference |

**B. Ports.**

| # | Do | Expect |
|---|---|---|
| B1 | detection, with the lidar port holding its address | the status log says `ports: ... is not opened - the lidar's port`, and the network port likewise; every other wired port is opened, also one that holds an address |
| B2 | swap the two linear motors' cables between their ports, run | the test still runs; ML_001 and ML_002 are named by port order |
| B3 | choose the ports by hand, save, close, start again, run | the saved ports are used; the system step reports MR_003 first |
| B4 | by hand, put the rotary's port in a linear motor's box, run | **The test did not run**: the configuration is not accepted; no motor moves |
| B5 | edit the `ports` section in the file to a port name that does not exist, run | **The test did not run**, naming the port and pointing at Settings |

**C. What goes wrong must be reported, and the panel must always close.**

| # | Do | Expect |
|---|---|---|
| C1 | E-stop pressed, run | the enable step fails and names ESTOP; the panel closes with its button or Esc |
| C2 | VN-100 unplugged, run | **The test did not run**; no motor is connected |
| C3 | lidar powered off, run | **The test did not run**, naming the lidar |
| C4 | motors unpowered, run | **The test did not run**, with what detection found |
| C5 | press **Stop** during the 30 s of sines | ABORTED; the three drives are off within about a second |
| C6 | press **E-STOP** during the sines | every drive off at once; the next run starts normally after the E-stop is cleared |
| C7 | power the motors off and on between two runs, run again without restarting the program | the system step reconnects by itself |
| C8 | `sudo setcap -r $(readlink -f $(which python3))`, run; then give the permission back (section 3) | the panel says Python may not open the network ports and shows the `setcap` command |

**D. On the Thor.**

| # | Do | Expect |
|---|---|---|
| D1 | install as in section 3; `python3 -m pytest simulation/` | no failure. Note whether `pysoem` installed ready-made or was built |
| D2 | the 8 steps of section 9.1 | as listed |
| D3 | three runs; read the banner's cycle time and wkc miss, and the motors' monitor data | wkc miss stays 0; the cycle time stays near its set value with no gap of tens of milliseconds |
| D4 | the same three runs with the Thor Stress Test Monitor running beside it | no core pinned at 100 % and no thermal throttling during the sines |
| D5 | compare the g values with stage A's from the laptop | the same band. A lower or more scattered result on the Thor points at timing, not at the fixture |

D3 matters most on the Thor. The run of December 2 on the laptop failed because the computer stopped for about 0.8 s as the sines began: the command jumped, the linears ran above their speed limit and all three drives faulted. A computer that stalls the cycle will fail this test in the same way, so look for it on purpose before trusting a soak.

**E. Soak (Thor).**

| # | Do | Expect |
|---|---|---|
| E1 | **Run #** 10, with somebody at the E-stop | 10 of 10 the same outcome; the g values do not drift from the first run to the last |
| E2 | **Run #** 50 | the series ends by itself; the disk has room (each run writes monitor data for three motors and two IMUs) |
| E3 | leave the program open overnight after the motors are powered down, run in the morning | the system step reconnects; nothing has to be restarted |

**F. The base stand.** These show how much the result depends on the stand, so that a later low reading can be explained. Keep a hand at the E-stop: the stand may move.

| # | Do | Expect |
|---|---|---|
| F1 | three runs with the stand on its leveling feet and the weight plates on (the normal state) | the reference g values |
| F2 | one run with the stand on its casters, wheels locked | the g values, compared with F1. If they differ by more than the run-to-run spread, the leveling feet are a condition of the test and belong in the procedure |
| F3 | watch the stand's feet and the weight plates during the sines | nothing creeps, rocks or rattles. A plate that rattles shows in the IMUs' data as a sharp peak |
| F4 | mark the feet's positions on the floor before a soak (stage E), check after | the stand has not walked |

**G. Keeping in step with AxonDrive.**

| # | Do | Expect |
|---|---|---|
| G1 | change one limit in AxonDrive's `t_R001_R1_L2_L3.json`, run `tools/import_from_axondrive.py`, run the unit tests | the limit shows in the result panel here; this computer's `ports` section is unchanged |
| G2 | `git status` after the import | only the configuration, the test or the moves changed |

**What to keep from each run:** the run's folder from `test_results/`, and a note of the program version from the menu's footer. A failure in any stage is easiest to explain with the folder of the failing run and the folder of the last good one.

## 10. What is still to be done

- Some code that only AxonDrive's Configure pages use is still in `src/` and cannot be reached from the menus. It was left in place because the Test and Monitor pages share files with it.
- Results are not sent to AxonFleet unless a `fleet.json` is put beside the program, as in AxonDrive.
