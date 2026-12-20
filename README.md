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

**Drive**
- Joystick with a dead-man timer: each command lasts 0.4 s, and the robot stops as soon as you let go,
  switch apps or lose the connection
- Slow / Normal / Fast speed and a big STOP button
- Live camera from the robot's JPEG topic (if it has one), Photo saves the current frame
- Status, battery (if a battery topic exists) and network delay

**Diagnose**
- Scan the Wi-Fi for the robot (port 11311) or type its IP
- Port check: SSH 22, ROS 11311, rosbridge 9090, HTTP, RTSP
- All nodes, topics and services; **Grab** shows one message as a value, a picture or hex
- **Copy report** copies everything to the clipboard, so you can paste it into a chat

Not yet: H.264 video, recording, night vision and dock. These need the real topic and service names
from a Diagnose report.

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
