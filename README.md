# ESP32-S3 robot (Meccano MAX motors + IR sensor)

ESP-IDF 5.5 firmware and PC tools for driving Meccano MAX smart modules (two wheel motors,
IR distance sensor) from an ESP32-S3, plus a Wi-Fi dashboard for remote control.

| Folder | What it is |
|---|---|
| `max-robot/` | **Current firmware**: motors (GPIO17/18) + IR (GPIO15/16), balanced straight runs and spins, autonomous wander with IR obstacle avoidance and stall escape, Wi-Fi log/commands, OTA update |
| `max-ir-stream/` | IR streaming firmware and the **PC server + web dashboard** (`server/ir_server.py`, radar, robot controls, OTA host), hotspot / Wi-Fi setup tools |
| `max-balance/` | Wheel speed balancing experiments (sigma-delta bias, PI control, NVS learning) |
| `max-wheels-phase1/` | Phase 1 bench: motor bus protocol, two-wheel test tool, build/flash wrapper scripts |
| `max-wall-test/` | Step towards/away from a wall while logging IR |
| `max-wander/` | Early wander prototype |
| `max-ir-test/` | IR sensor protocol research (`IR_RESEARCH.md`) |
| `max-modules-test/` | Module discovery / command tests |

**Research notes, measurements and the v2 (ESP32-S3-CAM) design: see [RESEARCH.md](RESEARCH.md)** (Vietnamese).

**Setting up a new Windows PC: see [INSTALL.md](INSTALL.md)** (Vietnamese; ESP-IDF 5.5.2 installed on drive D:, not C:).

Quick start: build with ESP-IDF 5.5 (`idf.py -C max-robot build`), run
`python max-ir-stream/server/ir_server.py`, open `http://<pc-ip>:8080/`.
Wi-Fi credentials are stored in ESP32 NVS via `max-ir-stream/tools/set_wifi.py`; create your own
`max-ir-stream/hotspot_credentials.txt` (`ssid=...` / `password=...`), it is git-ignored.

Safety: commands `f b w q e` move the wheels. Test with the robot lifted or on a clear floor,
with a way to cut motor power.
