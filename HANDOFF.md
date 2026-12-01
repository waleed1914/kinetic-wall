# Kinetic Wall (single-panel prototype) – Handoff

**Last updated: 2026-12-02.** Read this first.

This repo is the **early single-panel test rig** for the kinetic wall: one ESP32 drives one tilting panel with
two servos and serves its own web UI over its own Wi-Fi hotspot. No Pi, no master, no ESP-NOW.

The **full 60-mechanism wall** (Raspberry Pi engine → master ESP32 → 60 node ESP32s over ESP-NOW) lives in the
separate **`climorph`** repo, which has its own, more detailed `HANDOFF.md`. Section 6 below gives the log and sync
checks for that system too.

---

## 1. Files

| Path | What |
|---|---|
| `CLIMORPH_Test/CLIMORPH_Test.ino` | ESP32 sketch: servo motion, Wi-Fi AP, HTTP API, built-in manual page at `/manual`. |
| `CLIMORPH_Test/web_assets.h` | Gzipped byte arrays served by the ESP32: `APP_HTML` (main UI at `/`), `THREE_JS`, `ORBIT_JS`. |
| `climorph-circle.html` | Standalone 3D UI demo (open in a browser, no hardware). **Not identical to the `APP_HTML` in `web_assets.h`** – see section 5. |

---

## 2. Hardware

| Item | Value |
|---|---|
| Board | ESP32 dev board (`esp32:esp32:esp32`) |
| Motor 1 – left/right | **GPIO 27** |
| Motor 2 – down/up | **GPIO 26** |
| Ready LED | GPIO 5 (on when the web server is up) |
| Motion LED | GPIO 18 (on while moving) |
| Servo pulse | 500–2500 µs, 50 Hz |
| Hard limits | 50–130° on both axes (`HARD_MIN_*` / `HARD_MAX_*`). Widen only after checking the mechanism moves freely. |

Power the servos from a separate supply and join all grounds.

> Note: pins here are the **opposite** of the full-wall nodes (nodes use GPIO 26 = left/right, 27 = up/down).

---

## 3. Build and flash

Needs Arduino IDE / arduino-cli with ESP32 core 3.x and the **ESP32Servo** library.

```
arduino-cli lib install ESP32Servo
arduino-cli compile --fqbn esp32:esp32:esp32 CLIMORPH_Test
arduino-cli upload  --fqbn esp32:esp32:esp32:UploadSpeed=115200 -p COMx CLIMORPH_Test
```

Use 115200 upload speed (921600 gave checksum errors on these boards). Find `COMx` in Device Manager (CP210x).

---

## 4. Using it

1. Power on. Panel moves to the saved centre immediately.
2. Join Wi-Fi **`Panel-Control`** (password set in `AP_PASSWORD` in the sketch – change it before deploying anywhere public).
3. Open **http://192.168.4.1** (3D UI) or **http://192.168.4.1/manual** (joystick, angles, circles).

Settings (endpoints, circle time, count) are saved in flash (`Preferences`, namespace `panel`) and survive a restart.

### HTTP API

| Method | Path | Params |
|---|---|---|
| GET | `/status` | – returns JSON: mode, motor1/motor2 angles, circles done, limits |
| POST | `/move` | `x`, `y` in −1..1 |
| POST | `/pose` | `x`, `y` in −1..1 – streaming target (used by the 3D UI); times out after 1.5 s |
| POST | `/circle/cw`, `/circle/ccw` | `count` 1–100, `seconds` 1–60 |
| POST | `/gesture` | `direction` = cw/ccw – continuous until `/stop` (needs `/keepalive` every < 3 s) |
| POST | `/speed` | `seconds` 1–60 |
| POST | `/settings` | `left, centre1, right, down, centre2, up, seconds, count` |
| POST | `/centre`, `/stop`, `/keepalive` | – |

---

## 5. Checking logs

### Serial log (ESP32)
```
arduino-cli monitor -p COMx -c baudrate=115200
```
What you should see:
- `Open http://192.168.4.1` – boot OK, AP and web server up (ready LED on).
- `Wi-Fi AP failed` – AP did not start; server is **not** running. Check the password is ≥ 8 characters.
- `CW: RIGHT -> DOWN -> LEFT -> UP` / `CCW: ...` – a circle command was received.

Nothing else is printed. For live state use `/status`.

### Live state over Wi-Fi
Connected to `Panel-Control`:
```
curl http://192.168.4.1/status
```
- `mode` = `Holding`, `Manual move`, `Clockwise`, `Climate live output`, or
  `Enabled - waiting for climate data` (the 3D UI stopped sending `/pose`).
- `motor1` / `motor2` are **commanded** angles, not measured.
- If the browser shows *"Disconnected — reconnect to Panel-Control Wi-Fi"*, the phone has left the AP or the ESP32 reset (check the serial log).

---

## 6. Checking sync

### a) Git (this repo ↔ GitHub)
```
git fetch
git status -sb            # "## main...origin/main" with nothing after it = in sync
git log origin/main..HEAD # local commits not pushed (should be empty)
git log HEAD..origin/main # remote commits not pulled (should be empty)
```
State on 2026-12-02: in sync, one commit (`424d758 Initial backup of kinitic wall`).

### b) UI file ↔ firmware (`climorph-circle.html` ↔ `web_assets.h`)
The ESP32 serves the gzipped `APP_HTML`, **not** the `.html` file. On 2026-12-02 they **differ**: the embedded UI
posts `/pose` to the ESP32, while the repo's `climorph-circle.html` is a demo-only version. Check with:

```
python - <<'EOF'
import re, gzip
s = open('CLIMORPH_Test/web_assets.h').read()
m = re.search(r'APP_HTML\[\] PROGMEM = \{(.*?)\};', s, re.S)
html = gzip.decompress(bytes(int(x) for x in m.group(1).split(',') if x.strip()))
open('embedded_app.html', 'wb').write(html)
print('in sync' if html == open('climorph-circle.html', 'rb').read() else 'DIFFERENT -> see embedded_app.html')
EOF
```

To rebuild `APP_HTML` after editing a UI file, gzip it and write the bytes back as a C array (keep `THREE_JS`
and `ORBIT_JS` unchanged), then re-flash.

### c) Full wall (`climorph` repo) – logs and sync
On the Pi (SSH, see the `climorph` handoff for the address and user):
```
systemctl status climorph         # service running?
journalctl -u climorph -f         # live controller log ("nodes online: ...")
journalctl -u climorph --since "1 hour ago"
curl localhost:8080/api/state     # link.alive = node ids currently online
```
- **Pi ↔ master link:** controller log reports bad/failed frames; healthy = `bad=0, fail=0`.
- **Master ↔ nodes:** every node sends `alive` every 2 s; a missing id in `link.alive` = that node is offline.
- **Node firmware version:** `python pi/nodecmd.py <id> show` – compare with `FW_VERSION` in `firmware/climorph_node/climorph_node.ino`.
- **Pi files ↔ repo:** `python pi/deploy.py` copies the UI and Python to the Pi and restarts the service.
- **Engine ↔ UI motion:** `pi/engine.py` must be kept in sync by hand with the motion code in `climorph-circle.html`.

---

## 7. Open points

- Decide whether `climorph-circle.html` here should be replaced with the embedded (`/pose`) version so the repo matches what is flashed.
- Change `AP_PASSWORD` from the default before using the rig outside the workshop.
- This prototype is superseded by the `climorph` node firmware for the real wall; keep it as a bench test tool.
