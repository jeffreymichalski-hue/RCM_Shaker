# Troubleshooting

*What a message or a symptom means and what to do.*

## 1. The test did not run

The result panel reads **The test did not run** when a sensor or the motors could not be connected. The line under it says what to check.

| It says | It means | Do |
|---|---|---|
| `no port is chosen for ...` | the ports are set by hand and a motor has none | open **Settings**, **Network ports**; choose the port or switch to detection |
| `port ... is not on this computer` | the saved port names are another computer's | open **Settings**, press **Detect now**, then **Save ports** |
| `no wired Ethernet port to open was found` | detection has no port to open; the message lists the ports it left alone and why | plug in the EtherCAT adapters |
| `the test needs 1 rotary, 2 linear but detection found ...` | a motor did not answer; the message lists what each port found and, after `Not opened:`, the ports detection left alone | check that motor's power and cable. If its port is in the `Not opened` list, choose the ports by hand in **Settings** |
| `could not open interface` on **every** port | Python has lost its permission to open raw Ethernet (a system update replaces Python and removes it) | `sudo setcap cap_net_raw,cap_net_admin+eip $(readlink -f $(which python3))`, then start the program again; check with `getcap $(readlink -f $(which python3))` |
| `no VN-100 found on USB` | the VN-100 is not plugged in, or the user may not open the serial port | plug it in; `sudo usermod -aG dialout $USER`, then log out and in |
| the lidar step says `the lidar at ... did not answer` | the address in the message is not the lidar's, or the lidar is off | compare the address with **Settings**, lidar address (192.168.1.175 on this fixture); correct it and press **Save ports** |
| the lidar step fails | the Mid-360 has no power, or the computer's lidar port has no address on its network | power it; give the port an address such as 192.168.1.50/24; check **Settings**, lidar address |
| `system configuration ... was not accepted` | the motors found are not rotary, linear, linear in that order | with ports chosen by hand, the ports are in the wrong boxes: press **Detect now** and save |

## 2. A step fails

| You see | It means | Do |
|---|---|---|
| `enable refused: faults [DRIVER, ESTOP] did not clear` | the E-stop is engaged, or its circuit has no 24 V | release the E-stop, check its supply, run again |
| `drive left operation-enabled: faults [...]` | the firmware faulted during a move | the fault name says why; save the run's folder for the test's developer |
| `skew ... exceeds the coupling limit` | the two linears moved apart more than allowed | check the mechanism; the drives are already off |
| wkc miss counting up | frames are being lost on that port | check that motor's cable and connector |
| a g-force row fails | the shake was weaker than the limit at that IMU | check the IMU's mounting and the base stand (on its leveling feet, weight plates in place, nothing touching it); the limits are in the test file and are changed in AxonDrive |
| the rows read *not judged* | an earlier step failed, so the limits were not checked | fix the failed step first |
| **Link lost** at the top right | a motor stopped answering | check its cable and power, then run the test again: its system step reconnects |

## 3. The program

| Symptom | Do |
|---|---|
| it starts without the launch screen | the terminal says why: `pip install pillow`, or `sudo apt install python3-tk` |
| the Test page lists no test | `tests/a2_rcm_shaker_test.json` is missing: bring it over with `python3 tools/import_from_axondrive.py` and the path of the AxonDrive checkout |
| the window is off to one side or too small | click the square icon in its title bar |
| the screens are hard to read in dark colors | **Settings**, Appearance, light |
| the display stops updating during a test | start with `AXONDRIVE_TRACE=1 python3 run_a2_rcm_shaker.py` and keep the terminal output |

## 4. Safety

- Keep the E-stop wired and within reach. Release it before a run.
- Put the base stand on its leveling feet before a run and keep its weight plates on. Do not move the stand while a drive is enabled.
- Keep clear of the torso while it runs: it bows forward and turns.
- Do not pull EtherCAT cables while a drive is enabled; use Stop or E-STOP first.
- Close the program from the menu's **Close** (or the window's X) so the motors are stopped and de-energized in order.
- Do not edit files in `tests/`, `moves/` or `systems/` by hand, except the `ports` section. They come from AxonDrive.
