# Honda CBR150R Go-Kart — DAQ, 3D Digital Twin & HIL Telemetry

A hardware-in-the-loop (HIL) telemetry workstation, 3D Digital Twin, and microcontroller firmware suite for a custom tubular-frame **Honda CBR150R Go-Kart** (`149.4 cc` DOHC, 6-speed sequential `1-N-2-3-4-5-6`, rigid live rear axle, rear-only hydraulic brake disc).

![Pit Wall Default 3/4 View](screenshots/01_pitwall_default_3_4.png)

## Repository Contents

| Path | Description |
| :--- | :--- |
| `cbr150r_kart_digital_twin.html` | Self-contained Three.js 3D Digital Twin (`Assembled_Kart_DigitalTwin.glb` embedded), closed-loop Auto Lap simulator, MoTeC-style 30 Hz oscilloscope, G-G friction plot, CSV export, Web Serial (`115200` baud), and multi-monitor `BroadcastChannel` pop-outs |
| `uno_cbr150r_hil/uno_cbr150r_hil.ino` | **Phase 1A Arduino Uno HIL firmware** — dual-channel 20 kHz Timer2 DDS self-loopback (`D8 → D2 INT0` RPM, `D9 → D3 INT1` wheel speed), CBR150R 6-speed physics, fault injection (`SLIP`, `HEAT`, `LOCK`), and 28 Hz two-way NDJSON Web Serial |
| `esp32_cbr150r_server/esp32_cbr150r_server.ino` | **Standalone ESP32 Telemetry Server** — hosts a private Wi-Fi SoftAP (`CBR150R-PITWALL` @ `http://192.168.4.1/`) with live 20 Hz pit-wall UI and simultaneous 28 Hz USB Web Serial NDJSON stream (zero external router or internet required) |
| `CBR150R_GoKart_DAQ_DigitalTwin_Summary.md` | Full architecture, CAD rig audit, drivetrain/thermal equations, and telemetry protocol specification |
| `CBR150R_DAQ_Session_Log.md` | Detailed engineering log covering firmware, 3D rig/camera calibration, paddle-shift control design, and Coimbatore RF link architecture |
| `screenshots/` | Captured `1440×900` Pit Wall, Quad 3D Cam, Cockpit, Top, and X-Ray views |

## Gallery

| Quad 3D Synchronized Cameras | X-Ray Cutaway Mode |
| :---: | :---: |
| ![Quad 3D Cam](screenshots/02_pitwall_quad_3d.png) | ![X-Ray Mode](screenshots/06_3d_twin_xray.png) |

## Quick Start

### 1. Run the 3D Digital Twin Pit Wall
Open `cbr150r_kart_digital_twin.html` in Chrome or Edge (or serve locally):
```bash
python -m http.server 8765
```
Then open `http://localhost:8765/cbr150r_kart_digital_twin.html`.

### 2. Phase 1A Arduino Uno Loopback HIL
1. Wire two male-to-male jumpers on the Arduino Uno: **`D8 → D2`** (RPM) and **`D9 → D3`** (Wheel speed). *(Optional: `D4 → GND` to tap-cycle faults.)*
2. Flash `uno_cbr150r_hil/uno_cbr150r_hil.ino` via Arduino IDE (`Arduino Uno`).
3. Click **USB Uno** in the Pit Wall toolbar (`115200` baud Web Serial).

### 3. ESP32 Standalone Pit-Wall Server
1. Flash `esp32_cbr150r_server/esp32_cbr150r_server.ino` via Arduino IDE (uses only built-in `WiFi.h` and `WebServer.h`).
2. Connect your laptop to Wi-Fi **`CBR150R-PITWALL`** (password: `kart150r`) and visit `http://192.168.4.1/`, or connect via USB Serial in Chrome/Edge.

## Safety Rule — "Observer, Never Controller"
Physical safety circuits (kill switch, BOTS, PSS, brake light, starter) remain 100% hardwired and independent of DAQ hardware and wireless telemetry links.
