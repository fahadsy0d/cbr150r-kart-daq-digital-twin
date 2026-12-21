# Honda CBR150R Go-Kart DAQ & Digital Twin — Detailed Engineering Log

**Last Updated:** December 21, 2026  
**Workspace:** `c:\Dev\DAQ`

This document records everything designed, built, debugged, verified, and planned from start to finish across the Honda CBR150R Go-Kart DAQ, 3D Digital Twin, Paddle-Shift Controls, and On-Kart Telemetry Server work.

---

## 1. Project Baseline, Constraints & Current Workspace Files

### Vehicle & Safety Constraints
- **Powertrain:** Honda CBR150R (`149.4 cc` DOHC, liquid-cooled, 6-speed sequential `1-N-2-3-4-5-6`).
- **Physical Chassis:** Rigid tubular kart frame with **no suspension** (`UCF 206` rear pillow-block bearings; welded front stub axles) and a **rear-only hydraulic brake disc** (no front brakes).
- **Verified Drivetrain & Geometry Constants:**
  - Peak Power: `12.6 kW (17.1 PS) @ 10,500 rpm` | Peak Torque: `12.66 Nm @ 8,500 rpm`
  - Idle: `1,400 rpm` | Shift Target: `10,200 rpm` | Redline: `11,400 rpm`
  - Primary Reduction: `3.260` (`75/23`) | Final Drive: `3.00`
  - Gearbox Ratios: `[0, 3.083, 1.941, 1.500, 1.227, 1.041, 0.923]`
  - CAD Dimensions: Wheelbase $L = 1.197\text{ m}$, Front Track $t_f = 1.012\text{ m}$, Rear Track $t_r = 1.164\text{ m}$, Rear Tire Radius $r_{\text{tire}} = 0.146\text{ m}$, Total Mass $m = 150\text{ kg}$
  - Asymmetric G-G Envelope: `+0.88 g` acceleration, `-0.82 g` rear-only braking, `±1.35 g` lateral grip
- **Design & Safety Rules:**
  - **Matte Motorsport Telemetry UI:** Dark `#090a0c` / `#111317` surfaces, `1px` `#252a34` borders, tabular monospace readouts (MoTeC / ATLAS pit-wall style).
  - **"Observer, Never Controller":** Safety-critical hardware circuits (kill switch, BOTS, PSS, brake light, starter) remain 100% hardwired and independent of DAQ firmware.

### Workspace Inventory (`c:\Dev\DAQ`)
| File | Size | Role |
| :--- | :--- | :--- |
| `CBR150R_GoKart_DAQ_DigitalTwin_Summary.md` | 9,951 B | Project architecture summary, CAD audit, equations, and protocol spec |
| `cbr150r_kart_digital_twin.html` | 2,430,048 B | Self-contained Three.js 3D Digital Twin & multi-monitor pit-wall web app |
| `uno_cbr150r_hil/uno_cbr150r_hil.ino` | 21,451 B (595 lines) | Phase 1A Arduino Uno self-loopback HIL firmware (created) |
| `esp32_cbr150r_server/esp32_cbr150r_server.ino` | 17,549 B (376 lines) | Standalone ESP32 SoftAP + Web Serial telemetry server (created) |

---

## 2. Milestone 1 — Arduino Uno Phase 1A HIL Firmware (`uno_cbr150r_hil.ino`)

Created [uno_cbr150r_hil.ino](file:///c:/Dev/DAQ/uno_cbr150r_hil/uno_cbr150r_hil.ino) to run the full Hardware-in-the-Loop (HIL) telemetry pipeline on a single Arduino Uno (ATmega328P @ 16 MHz) using direct pin-to-pin loopback jumpers.

### Phase 1A Bench Wiring (No Breadboard or Voltage Dividers)
- **RPM Loopback:** `D8` (`PB0` output) $\rightarrow$ `D2` (`INT0` rising-edge input, `INPUT_PULLUP`, 1 PPR crank square wave `23.3–190.0 Hz`)
- **Wheel Speed Loopback:** `D9` (`PB1` output) $\rightarrow$ `D3` (`INT1` rising-edge input, `INPUT_PULLUP`, 4 PPR rear-axle Hall signal)
- **Optional Bench Fault Button:** `D4` (`INPUT_PULLUP`) $\rightarrow$ `GND` (debounced tap cycles `NONE → SLIP → HEAT → LOCK`; `D13` `LED_BUILTIN` lights when a fault is active)
- **Host Link:** Uno USB Serial $\leftrightarrow$ Chrome/Edge Web Serial @ `115200` baud (8N1)

### Firmware Architecture
1. **Dual-Channel 20 kHz DDS Square-Wave Generator (`TIMER2_COMPA_vect`):**
   - Configured Timer2 in CTC mode (`WGM21`, clk/8 prescaler, `OCR2A = 99` $\rightarrow$ `20,000 Hz` exact) so two independent 32-bit phase accumulators drive `D8` and `D9` simultaneously via `PORTB` without `tone()` single-pin conflicts or altering Timer0 (`millis()`/`micros()`).
2. **Interrupt Reciprocal Period DAQ (`isrRpmPulse`, `isrWhlPulse`):**
   - Measures real pulse periods via `micros()` with a `2500 µs` glitch filter and timeout detection (`250 ms` for RPM, `350 ms` for wheel speed).
   - Pulling either jumper wire off the board drops the corresponding reported `rpm` or `wrpm` channel to `0`, proving real physical interrupt capture.
3. **100 Hz CBR150R 6-Speed Physics & Track Loop:**
   - Piecewise-linear CBR150R torque curve (`7.50 Nm` at idle, `12.66 Nm @ 8,500 rpm`, `11.46 Nm @ 10,500 rpm` = `12.6 kW`), launch clutch slip below `3,600 rpm`, shift clutch pulses (`clt`), gear-speed rev caps, and asymmetric G-G clamping (`+0.88 g`, `-0.82 g`, `±1.35 g`).
   - 64-waypoint `TRACK_PROFILE` stored in `PROGMEM` (`128 bytes` Flash, `0 bytes` SRAM) with lookahead speed targeting for `MODE:AUTO`.
4. **28 Hz Two-Way NDJSON Web Serial Protocol:**
   - Uses fixed-point integer formatting (`fmtSignedDec1`, `fmtSignedDec2`) instead of AVR `snprintf("%f")` (unsupported by default in `avr-libc`) and a static `cmdBuf[64]` parser (zero dynamic `String` heap allocations).
   - **TX (`36 ms` / `28 Hz`):** `{"t":...,"rpm":...,"wrpm":...,"gear":...,"thr":...,"brk":...,"clt":...,"str":...,"ect":...,"gx":...,"gy":...,"flt":...}`
   - **RX Commands:** `MODE:AUTO`, `MODE:MAN`, `DRV:<thr>,<brk>,<str>,<gear>[,<clt>]`, `FLT:NONE|SLIP|HEAT|LOCK`, `LIM:<rpm>`, `RST`.

### Verification & Gap Notes
- **Compilation status:** Not compiled locally (`arduino-cli` and `avr-gcc` are not installed on this workstation).
- **Frontend note:** In [cbr150r_kart_digital_twin.html](file:///c:/Dev/DAQ/cbr150r_kart_digital_twin.html), the Web Serial reader parses `rpm`, `wrpm`, `gear`, `thr`, `brk`, `str`, `ect`, `gx`, `gy` and sends `MODE:*`, `FLT:*`, `LIM:*`, and `RST`, though it does not yet stream `DRV:` frames during Serial manual driving.

---

## 3. Milestone 2 — 3D Digital Twin Grounding, Steering & Camera Fixes (`cbr150r_kart_digital_twin.html`)

Audited the embedded `Assembled_Kart_DigitalTwin.glb` scene graph and inspected the live WebGL viewport over a temporary local HTTP server (`1280×800`).

### Root Causes Identified
1. **Kart Floating `+0.43 m` Above Grid:**
   - `THREE.Box3().setFromObject(model)` in Three.js r128 transforms each mesh's local AABB corners by `matrixWorld`. Because the `chassis` node has a `~102°` quaternion rotation, its transformed AABB corners dipped to `y = -0.43 m` even though the lowest actual vertex (`wheel_FL`) is at `y = +0.0564 m`. Subtracting `box.min.y` lifted the entire kart `+0.43 m` into mid-air, causing `Rotor`, `Engine`, `Cockpit`, and `3/4` cameras to aim beneath the chassis and clip the roll hoop/engine/steering wheel.
2. **Front-Left Steering Skew (`knuckle_L` / `wheel_FL`):**
   - In the GLB export, `knuckle_L` carried a `~12°` baked yaw offset (`wheel_FL` world spin axis `locY = [0.979, 0.046, -0.201]`) while `knuckle_R` / `wheel_FR` sat straight (`locY = [-1.000, -0.003, 0.015]`).
3. **Camera Framing & `Top` Tilt Clamp:**
   - `CAM_PRESETS` distances and targets clipped the roll hoop (`3/4`), front/rear bumpers (`Top`), and steering wheel (`Cockpit`), and `orbit.tPhi` clamped at `0.12 rad` (`6.9°` tilt in `Top` view).
4. **UI Overflow & Button State:**
   - The `#pane-3d` title (`3D Digital Twin — Assembled_Kart_DigitalTwin.glb`) overflowed the left column at `1280×800`, clipping `Pop Out ↗`, and toggling `Quad` left `.cam-btn` (`Top`) highlighted alongside `Quad`.

### Fixes Applied in [cbr150r_kart_digital_twin.html](file:///c:/Dev/DAQ/cbr150r_kart_digital_twin.html)
- **`bindRigFromModel` (lines 853–917):**
  - Added automatic yaw-offset zeroing on `knuckle_L` and `knuckle_R` using their child wheel's world spin axis (`Math.atan2(sx * localY.z, sx * localY.x)`) before saving `knuckleLInit` / `knuckleRInit`.
  - Replaced `THREE.Box3().setFromObject(model)` with a world-space vertex `minY` scan so all four tires rest flush at `y = 0.000 m`.
- **`orbit` & `CAM_PRESETS` (lines 708–746, 969–976):**
  - Lowered minimum `tPhi` clamp from `0.12` to `0.02 rad` for true top-down framing.
  - Updated presets and synced initial `orbit` immediately to `hero`:
    - `hero`: `pos: [2.15, 1.32, -2.35]`, `target: [0.0, 0.46, 0.05]`
    - `rotor`: `pos: [-0.58, 0.44, 1.58]`, `target: [0.02, 0.20, 0.70]`
    - `engine`: `pos: [1.32, 0.62, 0.12]`, `target: [0.34, 0.25, 0.30]`
    - `cockpit`: `pos: [0.0, 0.78, 0.38]`, `target: [0.0, 0.44, -0.35]`
    - `top`: `pos: [0.0, 4.15, 0.08]`, `target: [0.0, 0.25, 0.00]`
- **Header & Button State (lines 257–272, 645–679, 977–988):**
  - Shortened `#pane-3d-title` to `3D Digital Twin` with `min-w-0` / `truncate`, cleared `.cam-btn` active classes when entering `Quad`, and added a title reset back to `3D Digital Twin` in the `.cam-btn` click handler.

### Browser Verification
- Verified in headless browser (`1280×800`, cache-busted `?v=3`): `0` console errors, `0` failed network requests, tires grounded at `y = 0`, symmetric front wheels in `Top`, unclipped `Pop Out ↗`, no double-active `Top`+`Quad` state, and centered framing across `3/4`, `Rotor`, `Engine`, `Cockpit`, `Top`, and `Quad`.
- *(Note: The 1-line `.cam-btn` title reset back to `'3D Digital Twin'` at line 984 was added right after that browser check.)*

---

## 4. Milestone 3 — Motorsport Paddle-Shifting & Simulink/Stateflow Architecture

### Local MATLAB / Simulink Audit
- Inspected `C:\Program Files\MATLAB\R2026b`: only **MATLAB 26.2** and **MATLAB Copilot 26.2** are installed locally (`toolbox\simulink` and `toolbox\stateflow` contain only base stubs).
- Verified via user's `matlab.mathworks.com` (**MATLAB Online**) session that **Simulink** carries an **`Installed`** badge in their cloud product set (125 products), allowing immediate browser-based modeling without a local multi-GB download (or local install via Desktop MATLAB **Home → Add-Ons → Get Add-Ons** / MathWorks `R2026b` Installer).

### Industry Shift-Time Elimination Principles (CBR150R Sequential Dog-Box)
- **Upshifts (`+` Paddle, ~45–65 ms, Zero Clutch, Zero Throttle Lift):**
  - Closing the throttle butterfly is slow and depressurizes the intake manifold. Instead, the TCU leaves the throttle pinned 100% open and commands a brief **ignition/fuel cut** (`Ignition_Enable = 0`) while energizing the shift actuator (optionally with a `10–15 ms` mechanical **preload** before cutting spark).
  - Torque drops to `~0 Nm`, unloading the gearbox engagement dogs so the shift drum clicks into the next gear; a **Gear Position Sensor (GPS)** ends the spark cut the millisecond the next gear engages.
- **Downshifts (`-` Paddle) & Pedal Arbitration:**
  - Under braking (`Driver_Pedal == 0`), a brief **throttle blip** (or fast clutch kick) unloads negative engine-braking torque and matches RPM ($\text{RPM}_{\text{target}} = \text{RPM}_{\text{old}} \cdot \frac{R_{\text{new}}}{R_{\text{old}}}$), preventing rear-wheel lockup on the rear-brake-only kart.
  - **Pedal Conflict Solution:**
    - *Drive-by-Wire / Simulink Coordinator:* $\text{Throttle}_{\text{actual}} = \max(\text{Driver\_Pedal},\; \text{TCU\_Blip\_Cmd})$ (only enabled when `Driver_Pedal < 5%` and `Gear > 1`).
    - *Stock CBR150R Cable Throttle Options:* (a) slotted lost-motion cam / one-way blipper linkage (never pulls the pedal under the driver's foot), (b) intake air-bypass solenoid valve across the closed butterfly, or (c) fast clutch actuator pull on downshifts.
- **Both-Paddles Neutral Logic & Safety Interlocks:**
  - Holding **`Paddle_Up && Paddle_Dn` together** for `~300–500 ms` while `speed < 1.0 m/s` and `Gear == 1 || Gear == 2` triggers a clutch-assisted half-stroke shift into `N` (`1 - N - 2`).
  - **Over-rev guard:** Blocks downshifts if predicted $\text{RPM}_{\text{next}} > 11,400\text{ rpm}$.
  - **Watchdog timer:** Aborts actuator and restores spark after `~120 ms` if gear confirmation fails.

### Simulink + Stateflow Learning Blueprint
1. **`Plant` Subsystem (Simulink):** CBR150R torque lookup (`12.66 Nm @ 8,500 rpm`) $\times \text{Throttle}_{\text{actual}} \times \text{Ignition\_Enable}$, actuator lag + dog-unlock threshold $|T_{\text{eng}}| < T_{\text{unlock}}$, and longitudinal vehicle integration ($150\text{ kg}$, $r_{\text{tire}} = 0.146\text{ m}$).
2. **`TCU` Controller (Stateflow Chart):** `IDLE` $\rightarrow$ `PRELOAD` $\rightarrow$ `UPSHIFT_CUT` / `DOWNSHIFT_BLIP` / `NEUTRAL_HALF_STROKE` $\rightarrow$ `COOLDOWN`, verified by comparing 300 ms clutch shifts vs. 50 ms ignition-cut shifts in the Simulation Data Inspector.

---

## 5. Milestone 4 — On-Kart Server Architecture & Coimbatore Track RF Plan

Designed a track-proof telemetry pipeline modeled after F1 edge-to-pit-wall-to-HQ architecture, specifically engineered for circuits around Coimbatore where race-day 4G/5G towers saturate and pit-lane structures block 2.4 GHz signals:

1. **Tier 1 — Onboard Black Box (Zero Loss):** Primary `50–100 Hz` logging to **onboard microSD** first so no lap data is ever lost during RF dropouts.
2. **Tier 2 — Private Track-Side RF (`SX1262` LoRa @ `865–867 MHz` India ISM):**
   - Zero dependence on cell towers or track Wi-Fi (`1–3 km` LOS).
   - Pack the 12 telemetry channels into a **~22-byte binary struct** (`~12–15 ms` airtime at `SF7 / 500 kHz`) for `15–25 Hz` live telemetry; the pit-wall receiver unpacks it into NDJSON for `cbr150r_kart_digital_twin.html`.
3. **Tier 3 — Paddock Server & Pit-Wall HQ Relay:**
   - Kart Wi-Fi AP serves high-speed microSD CSV downloads in the paddock (`< 50 m`).
   - Any remote streaming to college/HQ runs from the stationary **pit-wall laptop** (dual-SIM cellular backup on an elevated mast), not from the moving kart.
4. **Hardware EMI & Antenna Rules:** Vertical external SMA whip on top of the rear roll hoop (`> 15–20 cm` from CBR150R ignition coil/HT lead), `5 kΩ` resistor spark-plug cap, and a `2–3 m` pit-wall mast to clear pit-lane barriers.

---

## 6. Milestone 5 — ESP32 Standalone Telemetry Server (`esp32_cbr150r_server.ino`)

Created [esp32_cbr150r_server.ino](file:///c:/Dev/DAQ/esp32_cbr150r_server/esp32_cbr150r_server.ino) using **only built-in ESP32 Arduino Core libraries** (`WiFi.h`, `WebServer.h`) for compatibility across ESP32 / ESP32-S3 / ESP32-C3 and Core v2.x/v3.x.

### Dual Transport Modes (Zero External Router or Internet)
1. **Standalone Wi-Fi SoftAP Server:**
   - Broadcasts private network `CBR150R-PITWALL` (WPA2-PSK: `kart150r`) at **`http://192.168.4.1/`**.
   - Serves an embedded matte-dark pit-wall dashboard (`INDEX_HTML` in `PROGMEM`) polling `/api/telemetry` at `20 Hz` and sending commands via `POST /api/cmd?c=...`.
2. **Zero-Wireless USB Serial Fallback:**
   - Simultaneously streams `28 Hz` NDJSON @ `115200` baud over USB Serial and accepts `MODE:*`, `DRV:*`, `FLT:*`, `LIM:*`, and `RST`, allowing direct use with [cbr150r_kart_digital_twin.html](file:///c:/Dev/DAQ/cbr150r_kart_digital_twin.html) (`USB Uno` Web Serial button) with laptop Wi-Fi turned off.

*(Note: Not compiled locally here since no ESP32 toolchain is installed on this workstation.)*

---

## 7. Open Engineering & Security Next Steps

1. **ESP32 Server Security Hardening (Immediate Next Step):**
   - Remove wildcard CORS (`Access-Control-Allow-Origin: *`) and add CSRF/origin checks.
   - Lock down `/api/cmd` behind session/HMAC token authentication or enforce strict **read-only Observer mode** over wireless links.
   - Strengthen WPA2 passphrase, cap AP `max_connection`, and add request rate-limiting so HTTP floods cannot starve the `100 Hz` sensor/SD loop.
2. **Bench & Hardware Verification:**
   - Flash [uno_cbr150r_hil.ino](file:///c:/Dev/DAQ/uno_cbr150r_hil/uno_cbr150r_hil.ino) with jumpers `D8 → D2` and `D9 → D3` and test Web Serial in Chrome/Edge.
   - Flash [esp32_cbr150r_server.ino](file:///c:/Dev/DAQ/esp32_cbr150r_server/esp32_cbr150r_server.ino), connect to `CBR150R-PITWALL`, and test `http://192.168.4.1/`.
3. **Remaining Digital Twin & Phase 2 Milestones:**
   - Phase 2 Driver Dash Pop-Out (`?view=dash`).
   - Additional telemetry channels (`vbat`, `bhp`, `fuel`, `bbar`) across firmware, HUD, CSV, and Lap Graph PNG.
   - CSV / SD-Card Track Log Replay (`Load Track CSV` overlay against `SIM_LAP`) and `DRV:` Web Serial streaming in Manual mode.
   - Phase 2 on-kart microSD primary logger + `SX1262` `865 MHz` binary LoRa bridge.
