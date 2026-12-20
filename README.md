# Moorebot Scout – local tools

Cloud-free tools for the Moorebot Scout. The Moorebot login servers no longer work, but the robot
still runs its own ROS1 master on port 11311, which these tools talk to directly over your local network.

## Scout Tester (`scout_tester.py`)

A small Python program you run on a PC. You then open its page on your phone.

- Port check: SSH 22, ROS master 11311, rosbridge 9090, HTTP, RTSP
- Lists ROS nodes, topics (with message types) and services
- **Grab**: reads one message from any topic and shows the value or text, a picture if the message holds a JPEG, and a hex dump
- **Drive test**: hold-to-drive pad that publishes `geometry_msgs/Twist` (e.g. `/cmd_vel`). It sends zero
  velocity as soon as you let go, switch apps or lose the connection; each command lasts at most 0.4 s

### Run

Requires Python 3.8+ and nothing else (standard library only).

```
python scout_tester.py                 # web page on port 8000
python scout_tester.py --ip 192.168.1.50 --port 8000
```

It prints two addresses, one for this PC and one for your phone (`http://<PC-IP>:8000`). PC, phone and robot
must be on the same Wi-Fi. On Windows, click **Allow** at the firewall prompt (private networks). The robot
has to connect back to the PC for the drive test, so the firewall must not block Python.

Tip: open the page in Chrome on Android and use "Add to Home screen" to get an app-like shortcut.

### Why not a pure phone app / PWA?

A browser can't open the raw TCP connections ROS1 uses (XML-RPC with no CORS + TCPROS), and an HTTPS page
can't reach `http://192.168.x.x` at all. So the PC does the ROS communication and the phone shows the page.
A native Android app could talk to the robot directly. The same protocol code (`grab()`, `TwistPublisher`)
ports to Kotlin in a straightforward way.

### Troubleshooting

| Symptom | Meaning |
|---|---|
| 11311 closed | Wrong IP, robot asleep/off, or it's on a different network |
| ROS master connected but topics fail | Node addresses are rewritten to the robot IP; check that ports above 30000 aren't blocked |
| Drive: "no subscriber connected yet" | The robot couldn't connect back to the PC, usually because of the Windows firewall |
| 22 open | SSH works (`ssh root@<IP>`, password reported by the community as `plt`; at your own risk) |

Tested against a simulated ROS1 robot (master, publisher, Twist subscriber); not yet on real hardware.
