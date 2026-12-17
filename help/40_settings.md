# Settings and Network Ports

*What the Settings window holds, and the three ways to tell the program which Ethernet port each motor is on.*

## 1. Why the ports must be set

Each of the three motors is on its own Ethernet port, and the test counts on their order: the rotary MR_003 is node 1, the linear pair ML_001 and ML_002 are nodes 2 and 3. Port names differ from computer to computer, so the order is not taken from the names. It is kept in the system configuration, `systems/a2_rcm_shaker_test_config.json`, in a section called `ports`.

## 2. Way 1 - detection (the default)

With **Detect at connect** chosen, every time the motors are connected the program opens each wired Ethernet port, **except the computer's network port and the lidar's port**, sees which actuator answers, and orders them itself: the port with the rotary actuator is MR_003's, and the two ports with linear actuators are ML_001's and ML_002's **in the order of their port names**.

- Two ports are never opened: the one the computer reaches its network through (the port that carries the default route), and the one whose address is on the lidar's network (the same first three numbers as the lidar address below). The line under the buttons in Settings names them.
- Any other wired port is opened, whether or not it has an IP address.
- A wired port with nothing on it is opened, found empty and closed again.
- ML_001 and ML_002 are told apart only by port name. The pair is coupled and runs the same move, so the test runs either way; if it matters which is which on your fixture (for the monitor data's names), choose the ports yourself.

**Detect now** runs the same detection at once and fills in the three boxes so you can see what it found. The motors must have power, and they must not be connected already.

## 3. Way 2 - choose the ports in Settings

1. Open **Settings** from the launch menu.
2. In **Network ports** choose **Use the ports chosen below**.
3. Pick a port for each motor (or press **Detect now** and correct what it found).
4. Press **Save ports**. The line under the buttons says what was saved, or why it was not: a motor with no port, the same port twice, or a port this computer does not have.

The change takes effect the next time the motors are connected.

## 4. Way 3 - edit the configuration file

Open `systems/a2_rcm_shaker_test_config.json` in an editor and set the `ports` section:

    "ports": {
      "mode": "manual",
      "motors": {
        "MR_003": "enP2p1s0",
        "ML_001": "enx00e04c680001",
        "ML_002": "enx00e04c680002"
      }
    }

`"mode": "auto"` is detection (the names are then ignored); `"mode": "manual"` opens exactly these ports. List the names this computer has with `ip -br link`.

## 5. The lidar's addresses

The same box holds the **lidar address** (the Mid-360's IP address, 192.168.1.175 on this fixture) and **this computer's address on the lidar port** (leave it blank to have it found from the lidar's address). The computer's lidar port needs an address on the lidar's network, for example 192.168.1.50 with mask 255.255.255.0. **Save ports** saves these too.

## 6. Sensors

Three buttons open the sensor pages, which are also in the sidebar of the Test window under **Sensors**:

| Button | Page |
|---|---|
| **VN-100 IMU** | connect the VN-100 on USB, see its live attitude, set its mount orientation, zero it |
| **Livox IMU** | the IMU inside the Mid-360: connection, live attitude, mount orientation |
| **Lidar** | the Mid-360's connection and its point cloud |

Use them to check a sensor before a run. The test connects both sensors by itself.

## 7. Units, appearance and files

The last box holds one line per setting. **Monitor in tests** is off unless you turn it on: a test then does not open the Monitor window, even when its file has a step that asks for it. Nothing else changes - both IMUs and the motors are recorded, the run's files are written and the g-force limits are judged. Turn it on to have the test open the Monitor by itself; it takes effect at the next run. Then the **angle unit** (degrees or radians), the **length unit** (millimeters or inches), the **color theme** (dark or light; it changes at the next start) and the **track file format** the IMU tracks are saved in. A setting that differs from its default is shown bold. **Reset all to defaults**, at the foot of the page, puts these back; it does not touch the ports.

The page scrolls: when the window is too short to show every box, use the scrollbar at its right edge or the mouse wheel. The foot with **Reset all to defaults** stays in view.
