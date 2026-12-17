# A2_RCM_Shaker

The Apollo 2 torso RCM shaker test, for the NVIDIA Thor at the fixture. A subset of AxonDrive (built from 0.8.121): **Test**, **Monitor**, **Settings** and **Help**. No Configure, no Analyze, no simulation mode.

The fixture is the Apollo 2 torso on its base stand (see `documentation/images/fixture.png`): an aluminum frame on casters with leveling feet, with weight plates on its rear rails.

It runs one test, `tests/a2_rcm_shaker_test.json`, on one system configuration, `systems/a2_rcm_shaker_test_config.json`, with the three moves that test uses.

## Run

    python3 run_a2_rcm_shaker.py

## Unit tests

    python3 -m pytest simulation/

## Install (Ubuntu 24.04; not yet verified on a Thor)

    sudo apt install python3-venv python3-tk python3-dev build-essential
    python3 -m venv venv
    source venv/bin/activate
    pip install -r requirements.txt
    sudo setcap cap_net_raw,cap_net_admin+eip $(readlink -f $(which python3))

## Network ports

Each motor is on its own Ethernet port. The program finds them at connect (every wired port except the computer's network port and the lidar's, ordered by the actuator that answers), or uses the ports chosen in **Settings > Network ports**, or the `ports` section of `systems/a2_rcm_shaker_test_config.json` edited by hand. See `help/40_settings.md`.

## Bring a changed test over from AxonDrive

    python3 tools/import_from_axondrive.py ~/repos/axondrive

| AxonDrive | here |
|---|---|
| `systems/arm_rcm_R1_L2_L3.json` | `systems/a2_rcm_shaker_test_config.json` |
| `tests/t_R001_R1_L2_L3.json` | `tests/a2_rcm_shaker_test.json` |
| `moves/mL_R002.json`, `mL_R003.json`, `mR_R002.json` | `moves/` |

## Layout

| Folder | Holds |
|---|---|
| `src/` | the program |
| `systems/`, `tests/`, `moves/` | the one configuration, the one test, its moves |
| `simulation/` | unit tests; the simulated motors, IMU and lidar (`test_sim_*.py`) used only by them; AxonDrive's data files as test data (`test_data/`) |
| `tools/` | `import_from_axondrive.py` and the sensor command-line helpers |
| `help/`, `documentation/` | the in-program help and the user guide (`.md` and `.pdf`) |

Full guide: `documentation/A2_RCM_Shaker_User_Guide.pdf`.
