# Quick Start

*Running the shaker test, start to finish.*

## 1. Before you start

- The base stand is on its leveling feet (not rolling on its casters), on a level floor, with its weight plates on the rear rails and nothing leaning on it.
- Nothing and nobody is within reach of the torso: it bows forward and turns during the run.
- The cables from the torso hang free and are long enough for the whole movement.
- The three motors have 48 V and the E-stop circuit has its 24 V; the E-stop is released.
- Each motor's EtherCAT cable goes to its own Ethernet port on the computer.
- The VN-100 is plugged into USB; the Livox Mid-360 is powered and its cable is in its own port.
- The first time on a computer: set the ports ([Settings and Network Ports](40_settings.md)).

## 2. Run the test

1. Start the program: `python3 run_a2_rcm_shaker.py`.
2. On the launch screen choose **Test**. The Test page lists one test, `a2_rcm_shaker_test`.
3. Click the test and press **Run**. Type the unit's serial number when the prompt asks for it. **Run #** in the same prompt is how many times the test runs in a row (1 unless you change it).
4. The test sets itself up. It connects the lidar and the VN-100, zeroes both IMUs, connects the three motors and loads the configuration. Then both joints find home, the three motors run their sines together for 30 seconds, and the torso is parked.
5. The **Progress** table shows one row per step with its status and what was measured. **Stop** ends the run and turns the drives off. **E-STOP** stops everything at once.
6. At the end the result panel shows **PASS** in green or **FAIL** in red.

## 3. Reading the result

- **PASS**: every step passed and every limit was met.
- **FAIL**: a step failed, or a g-force limit was not met. The panel lists what failed and what was measured.
- **The test did not run**: a sensor or the motors did not connect. The panel says what to check - a cable, the power, the E-stop, or a port in Settings.
- **ABORTED**: Stop or E-STOP was pressed.

The limits are in the test file, one row per IMU:

| IMU | Measured | Passes at |
|---|---|---|
| VN-100 | peak g force, vector | 0.2 g or more |
| VN-100 | peak g force on X | 0.15 g or more |
| VN-100 | peak g force on Y, and on Z | 0.08 g or more |
| Livox IMU | peak g force, vector | 0.17 g or more |

When a step fails the limits are not judged: the rows read *not judged: the run stopped at step N*.

**Show Report** opens the report. **Test Next DUT** runs the same test for the next unit. **Close** (or **Esc**) returns to the Test page.

## 4. Where the files of a run are

Every run has its own folder in `test_results/`, named by start time, serial number and run number. It holds the report (`.csv` and `.json`), the status log, the motors' and both IMUs' monitor data, and the two IMU tracks (`find_home_all` and `sine_move`). Hand the whole folder to the test's developer when a run needs explaining; AxonDrive's Analyze window reads it.

## 5. The Monitor

**Monitor** on the launch screen (or in the sidebar) opens the Monitor in its own window: the motors' and the IMUs' signals plotted live, with a tab for each IMU. A test does not open it: the test file asks for the Monitor, but **Settings**, **Monitor in tests**, is off unless you turn it on. Either way both IMUs and the motors are recorded and the limits are judged. Open the Monitor yourself whenever you want to watch.
