# Moorebot Scout – local tools

Cloud-free tools for the Moorebot Scout. The Moorebot login servers no longer work, but the robot
still runs its own ROS1 master on port 11311. These tools talk to it directly over your local Wi-Fi.

| Folder | What |
|---|---|
| `android/` | **Scout Control**, the Android tablet app (Kotlin, no extra libraries) |
| `pc-tester/` | `scout_tester.py`, a PC tool with a phone web page; Python standard library only |

## Scout Control (Android tablet)

**Phones and tablets:** tablets get a landscape layout and phones a portrait one with a bottom bar.

**Get the APK:** every push to `main` builds it on GitHub (Actions → *Build Android APK*) and creates a
release. On the tablet, open the repo's **Releases → latest**, download `ScoutControl-build-N.apk`,
and allow "install unknown apps" for your browser.

**Layouts:** tablets use landscape; phones work in portrait and landscape.

**Drive**
- Joystick with a dead-man timer: each command lasts 0.4 s, and the robot stops as soon as you let go,
  switch apps or lose the connection
- Slow / Normal / Fast speed and a big STOP button
- Live camera from the robot's JPEG topic (if it has one), Photo saves the current frame
- Status, battery and network delay; an orange chip shows when the robot drives itself (patrol or
  returning to the charger), and STOP cancels it
- **Night IR** (`/CoreNode/adjust_light`) and **Dock** (subscribing to `/CoreNode/backing_up`)
- **Wheel fix** for a weak or dead wheel: gyro heading hold (`/SensorNode/imu`) plus turn and side trim
- Camera AI toggles: **Robot AI** (the robot's own detector, `/CoreNode/obj`) and **Motion** (on-device example)

**Diagnose**
- Scan the Wi-Fi for the robot (port 11311) or type its IP
- Port check: SSH 22, ROS 11311, rosbridge 9090, HTTP, RTSP
- All nodes, topics and services; **Grab** shows one message as a value, a picture or hex
- **Copy report** copies everything to the clipboard, so you can paste it into a chat

Scout conventions (from Moorebot's open-source code): `linear.y` = forward, `linear.x` = sideways,
max about 0.47 m/s. The front distance sensor limits forward speed near obstacles.

## Adding camera AI features

Code lives in `android/app/src/main/java/hu/viktornagy/scout/vision/Vision.kt`.

- Every decoded camera frame goes to `VisionHub.submit()`. Enabled `VisionModule`s run on one background
  thread, and frames are dropped while a module is busy, so the live view never lags.
- A module returns `Detection`s (label, score, normalised box). They are drawn on the camera by
  `DetectionOverlay`, and each module gets an on/off chip on the camera.
- Detections that come from elsewhere (e.g. the robot's own detector) use `VisionHub.publishExternal()`.
- Behaviours such as follow-me: `vision.addListener { detections -> robotControl.drive(forward, turn) }`.
  `RobotControl` applies the wheel fix and the 0.4 s dead-man timer.
- To add an ML model (TensorFlow Lite, ML Kit), add the dependency in `app/build.gradle.kts`, implement
  `VisionModule`, and register it in `MainActivity.setupVision()`.

How it works: the app is itself a small ROS1 node. It uses XML-RPC to talk to the master, TCPROS to
read topics, and runs its own XML-RPC and TCPROS server so the robot can subscribe to `/cmd_vel`.
The tablet must be on the same Wi-Fi as the robot.

## PC tester

```
python pc-tester/scout_tester.py            # then open http://<PC-IP>:8000 on a phone
```
On Windows, click **Allow** at the firewall prompt (needed for the drive test).

## Troubleshooting

| Symptom | Meaning |
|---|---|
| 11311 closed | Wrong IP, robot asleep/off, or it's on a different network |
| "robot not listening" while driving | The robot didn't connect back to the tablet/PC (firewall, guest Wi-Fi isolation) |
| 22 open | SSH works (`ssh root@<IP>`, password reported by the community as `plt`; at your own risk) |
