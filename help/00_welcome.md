# Welcome to A2 RCM Shaker Help

*A2 RCM Shaker 0.1.5, built from AxonDrive 0.8.121.*

## What A2 RCM Shaker is

A2 RCM Shaker runs one test on one fixture: the Apollo 2 torso shaker. Three Axon actuators - the hip rotary **MR_003** and the coupled linear pair **ML_001** and **ML_002** - shake the torso while two IMUs, the VectorNav **VN-100** and the IMU inside the **Livox Mid-360**, measure the g force. The test passes when each IMU sees at least the g force its limit asks for.

![The torso shaker fixture: the Apollo 2 torso on its base stand](../documentation/images/fixture.png)

The torso stands on a **base stand**: an aluminum frame on four casters with leveling feet, with weight plates on its rear rails to hold it down while the torso shakes. The stand is part of the test: the g force the IMUs see depends on the stand standing firm.

It is a part of AxonDrive, cut down to run on the NVIDIA Thor at the fixture: the **Test** page, the **Monitor**, **Settings** and this **Help**. Moves, tests and system configurations are written and changed in AxonDrive and brought over; nothing here edits them. There is no simulator in the program: it always talks to the real motors.

| It has | It does not have |
|---|---|
| Test: run the shaker test, see the result, open the report | Configure: connection, robots, motors, moves, limits, parameters, firmware pages |
| Monitor: the motors' and both IMUs' signals live | Analyze |
| Settings: network ports, lidar address, sensor pages, units, theme | the test and move editors |
| Sensor pages: VN-100, Livox IMU, Lidar | the built-in simulator (`--sim`) |

## How to use this help

- **Contents** (the list on the left) holds the books; open a book to see its chapters. Click a name to read it.
- **Search** (the box above the contents): type one or more words. Every word must appear in a topic for it to be listed, and parts of words match. Put a phrase in quotes.
- **Links** in the text jump to another topic. **Back** and **Forward** retrace your steps; **Home** returns to this page.
- **F1** anywhere opens the help at the page you are working on. **Ctrl+F** puts the cursor in the search box, **F3** and **Shift+F3** step through the highlighted words, and **Esc** clears the search.

## Where to start

| I want to | Read |
|---|---|
| run the shaker test and read the result | [Quick Start](20_quick_start.md) |
| tell the program which Ethernet port each motor is on | [Settings and Network Ports](40_settings.md) |
| install it on a Thor, or bring a changed test over from AxonDrive | [A2 RCM Shaker User Guide](A2_RCM_Shaker_User_Guide.md) |
| understand the launch screen, the connection state and the windows | [The Launch Screen and Windows](10_launch_screen.md) |
| fix something that is not working | [Troubleshooting](30_troubleshooting.md) |
| find a key or a mouse action | [Keyboard and Mouse](90_shortcuts.md) |
| see what this version contains and how to check it | [What's New and How to Test It](95_whats_new.md) |
