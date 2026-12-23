# Scout Control — a cloud-free app for the Moorebot Scout

The Moorebot login servers no longer work, so the official app can't sign in. But the Scout still
runs its own robot software (ROS1) locally, and **Scout Control** talks to it directly over your
Wi-Fi — no account, no cloud. Android phone or tablet.

> Community project, not affiliated with Moorebot. Use at your own risk.

| | |
|---|---|
| **App** | `android/` — Kotlin, no heavy dependencies |
| **PC helper** | `pc-tester/scout_tester.py` — a browser tool, Python standard library only |

---

## Features

**Drive**
- On-screen joystick with a 0.4 s dead-man timer (the robot stops the instant you let go, switch
  apps, or lose Wi-Fi), Slow/Normal/Fast speeds, big **STOP** that also cancels the robot's own moves
- Live camera, **Photo** (saves the current frame), **Night IR**, **Dock** (return to charger)
- **Follow** — follows a person, cat or dog using the robot's own detector (centres and keeps distance)
- **Look around** — rotates in place in steps, pausing to scan each heading
- **Voice** — tap to speak commands (Hungarian/English): *stop/állj, follow/kövess, maradj, dock/haza,
  fotó/photo, night/éjjel, look around/nézz körül*
- **Wheel fix** — gyro heading-hold + turn/side trim, to compensate a weak or dead wheel
- **Obstacle auto-stop** — forward motion cuts out near an obstacle (front distance sensor)

**Diagnose**
- Scan the Wi-Fi for the robot, or enter its IP; port check; full ROS node/topic/service list
- **Grab** any topic to see one message as a value, a picture, or hex
- **Onboard vision** — turn the robot's person/cat/dog detector on/off, with live boxes
- **Robot shell (SSH)** — run commands on the robot (model files, system info, logs) and copy the output
- **Home Wi-Fi** — move the robot from its hotspot onto your network
- **Scheduled patrols** — list and delete the robot's stored patrols (a cause of it driving by itself)
- **Self-test**, **Copy report**

Scout facts (from the robot's open-source code): drive is `linear.y` = forward, `linear.x` = sideways;
onboard detector classes are **person, cat, dog**; camera is 1080p30; SSH login is **`linaro` / `linaro`**.

---

## Install (Android)

1. On the device, open the **[Releases](../../releases)** page and download the newest
   `ScoutControl-build-N.apk`.
2. Tap the downloaded file. Android will warn about installing from an unknown source — allow it for
   your browser/files app (*Settings → Apps → Special access → Install unknown apps*), then install.
3. Open **Scout Control**. Grant microphone permission if you want voice commands (optional).

Updates install straight over the top (same signing key) — no need to uninstall.
Requires Android 8.0 or newer.

### First connection

**On your home Wi-Fi (recommended):** the robot must already be on your network. If it isn't, use
Wi-Fi Direct first (below) and the app's **Diagnose → Home Wi-Fi** to move it over.

1. Put the phone/tablet on the **same Wi-Fi** as the robot.
2. Open the app → **Diagnose** → **Scan network** (or type the robot's IP, e.g. `192.168.1.x`).
3. Tap **Run test**. When it says *Connected*, go to **Drive**.

**Via the robot's own hotspot (Wi-Fi Direct):** out of the box, or after a reset, the Scout makes a
Wi-Fi network called `robot_scout_XXXXXX`. Connect the device to it with password **`r0123456`**
(older units: `r0123456789`). Then in the app: **Scan network → Run test**. To put the robot on your
home network, use **Diagnose → Home Wi-Fi**: pick your network, enter the password, **Join**.

### Robot keeps driving by itself?

Two normal causes: a **low battery** (it returns to the charger) and **scheduled patrols**. Charge it,
and delete patrols in **Diagnose → Show scheduled patrols**. **STOP** cancels either.

---

## PC helper (optional)

```
python pc-tester/scout_tester.py            # then open http://<PC-IP>:8000 on a phone
```
On Windows click **Allow** at the firewall prompt (needed for the drive test).

---

## Troubleshooting

| Symptom | Meaning |
|---|---|
| Port 11311 closed | Wrong IP, robot asleep/off, or on a different network |
| Camera works but no detection boxes | Make sure **Robot detection** is on and the room is lit |
| "robot not listening" while driving | The robot couldn't connect back (firewall, or guest-Wi-Fi isolation) |
| SSH "Auth fail" | Use `linaro` / `linaro`; the root password is unknown on current firmware |
| Robot drifts when driving straight | Dead/weak wheel — use **Wheel fix** (heading-hold + trim) |

---

## Roadmap

Planned, not yet built:
- **Two-way audio** — listen to the robot's mic, then talk through its speaker (AAC 16 kHz)
- **Hand-gesture control** (MediaPipe) — control by showing a hand/gesture
- **AprilTags** — tags around a room for orientation, "go to tag N", and gyro drift correction
- **Room awareness** (lightweight, landmark-based — not full SLAM)
- **NAS recording** — save clips/snapshots to a NAS on motion or detection
- **Event log** with snapshots; **scheduled actions**
- **Rear-drive mode** — a modified MotorNode to drive straight on three good wheels (needs a rebuild
  and root; parked)

## Security note

**Installing the app needs no key or password** — just download the APK from Releases and install it.

For transparency: the release **signing key is committed in this repo** so GitHub builds are reproducible
and updates install over each other. For a sideloaded hobby app the practical risk is low, but it does
mean anyone could sign an APK with the same key. **Only install builds from this repo's official
[Releases](../../releases) page.** If you fork this project, replace the key in `android/scout-release.jks`
with your own (ideally stored as a GitHub Actions secret) so updates to your build can't be signed by anyone else.

The robot's SSH login (`linaro`/`linaro`) and Wi-Fi Direct password (`r0123456`) are factory defaults that
are already public knowledge — they are not secrets specific to you.

## How it works

The app is itself a small ROS1 node: XML-RPC to the master, TCPROS to read topics, and its own small
server so the robot can subscribe to `/cmd_vel`. Camera AI runs either on the robot (person/cat/dog) or
on the phone — see `android/app/src/main/java/hu/viktornagy/scout/vision/Vision.kt` to add a module.
