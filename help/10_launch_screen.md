# The Launch Screen and Windows

*How A2 RCM Shaker starts, what the top bar and the menu do, and how to work with the application window inside the frame.*

## 1. The launch screen

A2 RCM Shaker opens on the launch screen: the picture of the fixture (the torso on its base stand), a **top bar** with the A2 RCM Shaker logo at the left and the connection state at the right, and the **menu** open at the left. The launch screen is the frame around everything else: when you open Test or Test, the application appears as a window inside it, and the top bar stays in view above it.

Click the logo to open or close the menu. A click anywhere outside the menu closes it, and so does **Esc**.

## 2. The top bar and the connection state

At the top right the bar shows the connection state and, next to it, a button that changes it. They look different on purpose: the **state** is plain coloured text with a dot (nothing to press), the **button** is a solid, raised rectangle with a verb on it that lightens under the mouse.

![The connection state and its button in each state](../documentation/images/topbar_connection.png)

| State (text and dot) | Button | Means |
|---|---|---|
| **Disconnected** (red) | **Connect** (green) | no EtherCAT bus is open. Connect opens the motors' ports: the ones chosen in Settings, or the ones detection finds ([Settings and Network Ports](40_settings.md)) |
| **Connecting ...** (amber) | **Connecting ...** (grey) | the buses are being opened and scanned; the button does nothing until it ends |
| **Connected - N bus(es)** (green) | **Disconnect** (slate) | one or more buses are open and scanned; no motors are selected yet |
| **Connected - N motor(s)** (green) | **Disconnect** (slate) | N motors are selected and their cyclic exchange is running |
| **Link lost** (amber) | **Connect** (green) | a master reported that the link to its motor was lost; the motor has been stopped. Connect opens the buses again |

**Disconnect** brings every motor to rest (a soft release, then the drive is disabled), stops the cyclic exchange, and closes every bus. If a drive is enabled it asks first. A system configuration with unsaved changes is kept so you can still save it. Alongside the state and the button, **Simulator** (an amber tag) shows that A2 RCM Shaker was started with `--sim`: the motors are simulated.

The bar stays in view whichever page or window is showing.

## 3. The menu

| Item | What it does |
|---|---|
| **Test** | opens the Test window: the shaker test, and in its sidebar the Monitor and the Sensors pages |
| **Monitor** | opens the **Monitor** in its own window beside the application window: the motors' and the IMUs' signals plotted live (one Monitor for every source since 0.8.79; its own window since 0.8.80) |
| **Settings** | opens the **Settings** window: the network ports of the motors, the lidar address, the sensor pages, the units and the color theme ([Settings and Network Ports](40_settings.md)) |
| **Help** | this help |
| **Close** | shuts A2 RCM Shaker down in order: every motor is brought to a stop and de-energized first |

The footer of the menu shows the A2 RCM Shaker version (and, when A2 RCM Shaker is running from a git checkout, the commit it is at).

## 4. The status panel

The bottom right of the launch frame holds a small panel, in a strip of its own under the picture so it never covers a robot at any window size. **It stays in view while the Test, Settings or Help window is open**: the default size and **Fit** keep the window above the strip, a window you drag lower is drawn under the panel, so the cycle counts keep moving and the E-STOP button can always be pressed. It shows the state of the bus, the cycle count, **wkc miss** (lost or late frames), the cycle time, the motor's position, the E-STOP state and a red **E-STOP** button. It is live whichever page of the launch screen you are on, so you can leave the application window and still see the bus. While the application window is open the same readouts are on its banner, bottom left, and its own E-STOP button is in its top row.

**E-STOP** quick-stops every motor and turns every drive off. It is available from the launch screen and from the application window. After an E-STOP the drives stay off until you enable them again.

## 5. The application window

Every window has the same top: the banner (the logo, **A2 RCM Shaker** followed by the name of the window - Test, Monitor, Settings or Help - and the running figure), and under it a row with the E-STOP state and the red **E-STOP** button. In the Configure, Test and Analyze windows that row is the application's own top row, which also has Mode and Units; the Help and Simulator windows have a short one.

Every window carries the banner (logo, "A2 RCM Shaker <window>", the running figure) at half the height it once had, so the page under it gets the room.

**Test** opens the application in a window inside the frame. It opens with the full height of the frame, up and to the left of the status panel (the column at the right stays clear), so the page has its height - the Test page's Progress list, the Sensors page's live view - and the status panel (cycle counts, E-STOP) is never covered.

### Move, resize and fit

- **Move** the window by dragging its title bar.
- **Resize** it by dragging any edge or corner. The window always stays inside the frame and never gets smaller than its minimum size.
- The **square icon** in the title bar (or a double-click on the title bar) shrinks the window to three quarters of the frame, centered; click it again to fill the frame once more. When you resize the main window, a window that you have not moved follows it.
- The **bar icon** (minimize) takes the window down to an icon at the bottom left of the frame, named for the window - Test, Monitor, Help or Settings; click the icon to bring the window back as it was. With nothing left open the menu shows.
- The **house icon** returns to the launch screen. The application keeps running behind it: an open bus stays open, a running test keeps running, and the connection banner stays live.
- Pause the mouse over an icon and its name appears in the title bar.

## 6. Colors

### Settings and the color theme

**Settings** (launch menu) holds what belongs to the program on this computer: the motors' **network ports** and the lidar address, the **angle unit** (degrees or radians), the **length unit** (millimeters or inches) and the **color theme** (dark or light). A setting that differs from its default is shown in bold with "changed from default". Units apply at once; the default mode is used the next time A2 RCM Shaker starts; the theme applies after a restart (the **Restart now** button appears when you choose a different one, and asks first; it will not restart while a test runs or a drive is enabled). These are *not* parameters: a robot's gains, limits, home and hardware setup are parameters, live in Configure, and are saved with the robot's system configuration.

The **dark** theme matches the launch screen; the **light** theme is a bright version of the same design for daylight and print: white fields, cool gray pages, the same green accent, a light launch menu and top bar and a light banner. `AXONDRIVE_THEME=light python3 run_a2_rcm_shaker.py` overrides the setting for one run.

## 7. Starting options

| Command | Result |
|---|---|
| `python3 run_a2_rcm_shaker.py` | the launch screen, real EtherCAT interfaces |
| `python3 run_a2_rcm_shaker.py --direct` | skips the launch screen and opens the Test window at once |
| `AXONDRIVE_THEME=light python3 run_a2_rcm_shaker.py` | the light theme |

If the launch screen cannot start (a missing file, or Pillow not installed), A2 RCM Shaker opens without it and says why in the terminal and in the Status Log. See [Troubleshooting](30_troubleshooting.md).
