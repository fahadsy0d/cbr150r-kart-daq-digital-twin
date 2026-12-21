# Honda CBR150R Go-Kart — DAQ & 3D Digital Twin Project Documentation

**Date:** December 10, 2026

**Powertrain:** Honda CBR150R (149cc DOHC, Liquid-Cooled, 6-Speed Sequential)

**Current Hardware:** Arduino Uno (Phase 1 HIL & Web Serial), ESP32 Dev Kit (Phase 2 Wireless DAQ), Jumper Wires, Complete 3D CAD Assembly

## 1. System Architecture & Development Strategy

Because the physical go-kart chassis is not yet fabricated, this project uses a **Hardware-in-the-Loop (HIL) Digital Twin** architecture that validates the full telemetry pipeline before mounting sensors on the real kart:

* **Phase 1A (Current — Uno-Only Web Serial HIL):** The Arduino Uno runs both the virtual CBR150R drivetrain simulator and hardware-interrupt DAQ using self-loopback jumper wires, streaming live JSON telemetry directly to the browser over USB via the **Web Serial API** (`115200` baud). No ESP32 or voltage dividers are required while the ESP32 is reserved for another project.

* **Phase 1B (Dual-Board Bench HIL):** Once the ESP32 is available, the Uno acts strictly as the virtual engine/sensor generator and wires into the ESP32 through 5V-to-3.3V resistor voltage dividers; the ESP32 streams the exact same JSON format over Wi-Fi WebSockets at 30–50 Hz.

* **Phase 2 (Real CBR150R Go-Kart & Pit Wall):** Unplug the Uno and connect real kart sensors (ignition/tach pickup, rear-axle Hall sensor, coolant thermistor, IMU, GPS) to the ESP32, adding a long-range RF or cellular link to the pit-wall laptop.

## 2. Verified 3D CAD & Blender Digital Twin Rig

The SolidWorks CAD library (from the Google Drive `Ren` folder) was assembled, decimated, rigged in Blender, and exported as **`Assembled_Kart_DigitalTwin.glb`**.

### Model Audit Results

| Metric | Verified Value | 
| ----- | ----- | 
| **File Size** | 2.60 MB (1.68 MB gzip-compressed) | 
| **Total Triangle Count** | 89,496 triangles (under 100k target for 60 FPS WebGL) | 
| **Scene Graph** | 16 named nodes, 16 meshes, 8 PBR materials, 0 leftover animations | 
| **Rear Tire Radius (**$r_{\text{tire}}$**)** | `0.146 m` (measured from `wheel_RL` / `wheel_RR` bounding box) | 
| **Wheelbase** | `1.196 m` (front knuckles at `z = -0.486 m`, rear axle at `z = +0.710 m`) | 

### Rigged Node Hierarchy & Motion Binding

| Node Name(s) | Parenting / Role | Local Motion Axis & Twin Behavior | 
| ----- | ----- | ----- | 
| `wheel_FL`, `wheel_FR` | Children of `knuckle_L` and `knuckle_R` | Spin around **local Y axis** from live wheel RPM | 
| `wheel_RL`, `wheel_RR`, `rear_axle` | Independent rear drivetrain nodes | Spin around **local Y axis** in lockstep with rear axle speed | 
| `brake_rotor` | Separate mesh (`Brake_Rotor_Thermal` material) | Spins around **local Y axis** + drives orange-to-red thermal glow shader | 
| `knuckle_L`, `knuckle_R` | Front steering pivots (`z = -0.486 m`) | Yaw around **world Y axis** (kingpin axis) carrying front wheels | 
| `steering_wheel` | Cockpit steering input | Rotates around **local Z axis** proportional to steering angle | 
| `engine_block` | Lightweight CBR150R outer shell | Drives coolant overheat emissive glow map above 92 °C | 
| `chassis`, `seat`, `fuel_tank` | Static structural & body group | Supports one-click **X-Ray / Cutaway** opacity mode (14% alpha) | 

### Chassis Dynamics Note (No Suspension)

Like real racing go-karts, this kart intentionally has **no springs or dampers**—a solid rear axle mounts through `UCF 206` pillow-block bearings and front stub axles weld directly to the frame. Cornering relies on front caster/kingpin geometry twisting the tubular chassis to unload the inside rear wheel, while low-pressure tires (\~10–15 psi) and frame flex provide damping.

## 3. Interactive 3D Digital Twin Frontend (`cbr150r_kart_digital_twin.html`)

A self-contained, single-file Three.js pit-wall web application was built with `Assembled_Kart_DigitalTwin.glb` embedded directly inside (gzip-compressed and decoded via native `DecompressionStream`).

### Implemented Capabilities

* **Zero-Dependency 3D Engine:** Built-in GLB 2.0 binary parser and damped OrbitControls running on Three.js r128, plus a **Load .GLB** file picker for hot-swapping updated CAD exports.

* **Live 3D Articulation & Shaders:** Real-time wheel spin, front knuckle steering, steering wheel rotation, dynamic G-force pitch/roll, dynamic rear brake rotor thermal glow (with a coupled Three.js `PointLight`), engine overheat pulse glow, scrolling ground grid, 5 camera presets (`3/4 Hero`, `Rear Rotor`, `CBR150R`, `Cockpit`, `Top`), and **X-Ray** mode.

* **Operating Modes:** **Auto Lap** (18-second simulated track cycle with acceleration, hairpin braking, and corners), **Manual Drive** (`WASD` + `Q/E` sequential shifting or on-screen sliders), and **Connect Uno** (Web Serial API at `115200` baud in Chrome/Edge).

* **Pit-Wall Telemetry & Diagnostics:** 15-LED RPM shift-light bar, big gear/speed/rotor-temp HUD, live 30 Hz rolling trace canvas (RPM, Throttle, Brake, Rotor °C), live G-G friction circle with fading trail, real-time anomaly alert banners (Clutch/Chain Slip, Rear Lockup, Coolant Overheat, Brake Fade, Pit Limiter), Web Audio procedural CBR150R exhaust synthesizer, and telemetry **Record / CSV Export**.

## 4. Hardware Wiring & Two-Way Serial Protocol

### Phase 1A: Arduino Uno Self-Loopback Wiring (No Voltage Dividers Needed)

| Connection | From Pin (Output) | To Pin (Input) | Electrical Role | 
| ----- | ----- | ----- | ----- | 
| **RPM Loopback** | `D8` | `D2` (`INT0`) | CBR150R crank square-wave pulses (23–190 Hz) timed via interrupt | 
| **Wheel Speed Loopback** | `D9` | `D3` (`INT1`) | Rear-axle Hall pulses (4 pulses/rev) timed via interrupt | 
| **Physical Fault Trigger** *(optional)* | `D4` (`INPUT_PULLUP`) | `GND` | Tap to `GND` to inject a live fault from the bench | 
| **Host Link** | Uno USB Port | Laptop USB Port | Two-way **Web Serial** at `115200` baud (8N1) | 

### Phase 1B: Future Uno-to-ESP32 Wiring (5V → 3.3V Protection)

Every Uno-to-ESP32 signal wire (`RPM Pulse` `D8 → GPIO 27`, `Wheel Pulse` `D9/D10 → GPIO 26`, and `UART TX → GPIO 16 RX2`) must pass through a resistor voltage divider ($R_1 = 1\text{ k}\Omega$ series, $R_2 = 2\text{ k}\Omega$ to `GND` for $3.33\text{ V}$; or $1.8\text{ k}\Omega + 3.3\text{ k}\Omega$ for $3.24\text{ V}$) with a shared `GND` wire.

### Telemetry JSON Packet (Uno/ESP32 → Browser, 25–30 Hz NDJSON)

```
{"t":14250,"rpm":8640,"wrpm":462,"gear":3,"thr":0.85,"brk":0.00,"str":-0.18,"ect":89.2,"gx":0.42,"gy":-0.78,"flt":0}

```

### Closed-Loop Commands (Browser → Uno, Newline-Terminated ASCII)

| Command | Example | Behavior | 
| ----- | ----- | ----- | 
| `MODE:AUTO` / `MODE:MAN` | `MODE:MAN` | Switches between auto race-lap sim and browser manual control | 
| `DRV:<thr>,<brk>,<str>,<gear>` | `DRV:0.9,0.0,-0.3,4` | Sends live driving inputs at 20 Hz in manual mode | 
| `FLT:NONE` / `SLIP` / `HEAT` / `LOCK` | `FLT:SLIP` | Injects or clears clutch slip, coolant overheat, or rear wheel lockup | 
| `LIM:<rpm>` | `LIM:6000` | Enables pit-lane rev limiter (`LIM:0` disables) | 
| `RST` | `RST` | Resets lap timer, clears faults, returns to idle (`1400` RPM) | 

## 5. Grounded CBR150R Drivetrain & Brake-Rotor Thermal Equations

### Honda CBR150R Transmission Ratios (Service Manual)

* **Primary Reduction (**$R_{\text{pri}}$**):** `3.260` ($75/23$)

* **6-Speed Gearbox (**$R_{\text{gear}}$**):** 1st `3.083` | 2nd `1.941` | 3rd `1.500` | 4th `1.227` | 5th `1.041` | 6th `0.923`

* **Kart Final Drive (**$R_{\text{final}}$**):** $N_{\text{rear}} / N_{\text{front}}$ (baseline `3.00`)

### Drivetrain, Speed & Slip Math

$$
\text{RPM}_{\text{wheel, exp}} = \frac{\text{RPM}_{\text{engine}}}{R_{\text{pri}} \cdot R_{\text{gear}} \cdot R_{\text{final}}}, \qquad v_{\text{m/s}} = \text{RPM}_{\text{wheel}} \cdot \frac{2\pi r_{\text{tire}}}{60}
$$

$$
f_{\text{eng}} = \frac{\text{RPM}_{\text{engine}}}{60} \cdot P_{\text{eng}}, \qquad \text{Slip \%} = \frac{\text{RPM}_{\text{wheel, exp}} - \text{RPM}_{\text{wheel, meas}}}{\text{RPM}_{\text{wheel, exp}}} \times 100
$$

*(Alert threshold:* $\text{Slip \%} > 8\%$ *under throttle flags **Clutch / Chain Slip**.)*

### Brake-Rotor Thermal Balance

$$
P_{\text{brake}} = \eta_{\text{rear}} \cdot (b \cdot m \cdot a_{\text{max}}) \cdot v_{\text{m/s}}
$$

$$
P_{\text{conv}} = \left(12 + 18\,v_{\text{m/s}}^{0.8}\right) A_{\text{rotor}} (T_{\text{rotor}} - T_{\text{amb}}), \qquad P_{\text{rad}} = \varepsilon \sigma A_{\text{rotor}} \left(T_{\text{rotor}}^4 - T_{\text{amb}}^4\right)
$$

$$
T_{\text{rotor}}(t + \Delta t) = T_{\text{rotor}}(t) + \frac{P_{\text{brake}} - P_{\text{conv}} - P_{\text{rad}}}{m_{\text{rotor}} \cdot c_p} \cdot \Delta t
$$

* **Thermal Glow Mapping:** $< 250^\circ\text{C}$ metallic steel; $250^\circ\text{C} \rightarrow 500^\circ\text{C}$ dark red to orange; $> 650^\circ\text{C}$ bright cherry red + **Brake Fade Warning**.

## 6. Long-Range Pit Wall Telemetry & Next Steps

| Link Option | Range | Rate | Hardware | Notes | 
| ----- | ----- | ----- | ----- | ----- | 
| **LoRa RF (`SX1262` 865 MHz / `SX1278` 433 MHz)** | 1–5 km | 5–15 Hz | 2× LoRa + Pit-Wall Uno | Best dedicated track link; no cell signal required | 
| **4G Hotspot + MQTT/WebSocket** | Unlimited (4G) | 30–50 Hz | Spare 4G phone on kart + ESP32 | Highest bandwidth; pairs well with cloud pit wall | 
| **2.4 GHz PA+LNA (`nRF24L01+` / ESP-NOW)** | 300–800 m LOS | 50–100 Hz | 2× PA+LNA + SMA antennas | Ultra-low latency for compact tracks/skidpads | 

**Planned Next Upgrades:**

1. Flash the Arduino Uno self-loopback firmware and test live two-way **Web Serial** telemetry in Chrome/Edge.

2. Add a live **F1 Track Map** widget (sector 1/2/3 splits + speed/braking heatmap) with `lat`/`lon` support for a 10 Hz `NEO-M8N` GPS module.

3. Add an onboard **microSD black-box logger** on the kart alongside the wireless pit-wall link when moving to Phase 2 hardware.