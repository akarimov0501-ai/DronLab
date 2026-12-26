# DronLab — 6-DOF Real-Physics UAV Flight Testbed & Propulsion Laboratory

Interactive browser-based 3D aerospace flight dynamics simulator and static dynamometer engine laboratory built with **Three.js** and **240 Hz RK4** rigid-body physics. Available in **Uzbek (`UZ`)**, **Russian (`RU`)**, and **English (`EN`)**.

## Aircraft

Pick one from the menu in the top bar. Each has its own mass, inertia, propulsion, battery or fuel, autopilot limits and 3D model.

| Type | Class | Mass | Size | Max. payload | What is special |
|---|---|---|---|---|---|
| Quadcopter | 450 mm, 4S | 1.45 kg | 0.70 m | 1.4 kg | Reference airframe, its motors can be designed in the engine lab |
| FPV Racer | 5-inch, 6S | 0.68 kg | 0.35 m | 0.28 kg | Thrust-to-weight above 8, 620°/s in `ACRO` |
| Hexacopter | 900 mm, 6S | 6.6 kg | 1.3 m | 2.8 kg | Stabilised 3-axis gimbal with cinema camera |
| Agri Drone | Octocopter, 12S | 26 kg | 2.6 m | 16 kg | Spray tank filled by the payload slider, survives a motor failure |
| MALE UAV | Turboprop | 48 kg | 6.4 m | 28 kg | Runway takeoff, retractable gear, long-range loiter |
| Flying Wing | Electric, tailless | 4.2 kg | 2.1 m | 0.98 kg | Elevons only, catapult launch, belly landing |
| VTOL | Quadplane | 14.5 kg | 3.4 m | 3.5 kg | Vertical takeoff, transition to wing-borne cruise, vertical landing on the pad |

To add a type, put its numbers in `src/physics/airframes.js`, write a model, and add one entry to `src/aircraft.js` plus its strings in `src/ui/i18n.js`.

## Features

### 1. Multirotors (quad, FPV, hexa, octo)
- **240 Hz RK4 Rigid-Body Physics:** Quaternion attitude (no gimbal lock), Newton-Euler dynamics, dynamic payload mass & Center-of-Gravity (CoG) parallel-axis inertia recalculation, gyroscopic precession.
- **Aerodynamics:** Multirotor Cheeseman–Bennett Ground Effect, Effective Translational Lift (ETL), dynamic $v_h$-scaled Vortex Ring State (VRS), ISA Standard Atmosphere ($\rho$ vs elevation & temperature), Dryden-like wind gusts & building wake turbulence.
- **Propulsion & Battery:** 4, 6 or 8 individual brushless motors with first-order lag, 4S–12S LiPo discharge & internal resistance voltage sag, thermal model, and live **Motor Fault Injection** (`100% / 50% / 0%`).
- **Cascaded PID Controller:** `HOVER`, `STABILIZE`, and `ACRO` modes with live PID gain tuning, simulated IMU/Baro sensor noise toggle, and automated step/waypoint test maneuvers.

### 2. Fixed Wing & VTOL (MALE UAV, flying wing, quadplane)
- **MQ-9-Class Aerodynamics:** 6.4 m high-aspect-ratio wing ($AR = 16.5$), airfoil Lift/Drag polars vs Angle of Attack (AoA), smooth post-stall drop-off (`>15°`), wing ground effect, momentum-power airspeed thrust lapse, pusher prop torque, and retractable tricycle landing gear with realistic asphalt rolling resistance ($\mu_r = 0.025$).
- **Autopilot & Flight Modes:** `AUTO` (autonomous runway takeoff roll, rotation, gear retraction, cruise, 90 m Loiter orbit, auto-land), `FBW-A` (stall-protected fly-by-wire), and `MANUAL`.
- **3D Model:** Lofted fuselage with SATCOM hump, under-chin EO/IR gimbal camera turret (`FPV` camera view), true airfoil wings with hinged Flaps & Ailerons, V-tail Ruddervators, ventral fin, folding tricycle gear, and a twisted 3-blade pusher propeller.

- **Flying Wing:** Rail catapult launch, electric power and energy model, spiral descent over the field before the final approach.
- **VTOL:** Lift rotors and wing act together in one force model, so transition is flown and not scripted; if airspeed is lost the rotors catch the aircraft. Modes: `AUTO`, `HOVER`, `FBW-A`.

### 3. 3D Propulsion & Engine Test Laboratory (`DVIGATEL LAB / ENGINE LAB`)
- **Indoor Dynamometer Test Cell:** Steel thrust stand with load-cell strain gauge, helical slipstream airflow particles, live thrust vector, thermal copper/exhaust glow, and 360° orbit inspection.
- **Two Bench Engines:**
  - **BLDC (Quadcopter):** Configure KV rating, winding resistance, LiPo cells (`3S–6S`), propeller diameter (`5"–15"`), pitch, and blade count (`2–4`) with real-time 3D prop rebuilding, efficiency ($\eta$), `g/W`, and tip Mach warnings.
  - **Turboprop (MALE UAV):** Configure shaft power (`5–45 kW`), propeller diameter, blade pitch angle, blade count, compression ratio, EGT, fuel flow, and SFC.
- **Automated `0 → 100%` Sweep, CSV Export & Apply to Flight:** Plot real dynamometer characteristic curves, export CSV reports, and push custom-engineered propulsion parameters directly onto the live aircraft.

### 4. Telemetry, Oscilloscope & Blackbox
- Live scrolling multi-channel **Oscilloscope** (`ALT`, `PID`, `RPM`, `V/A`), **50 Hz CSV Blackbox Flight Logger**, 3D flight trajectory trail, and 4 camera views (`CHASE`, `FPV`, `ORBIT`, `SPOTTER`).

### 5. Procedural 3D Models
No external assets: every shape is generated in code. `src/scene/shapes.js` holds the shared toolkit (lofted hulls, NACA airfoil surfaces, twisted propeller blades with real pitch), `parts.js` the rotors, propellers and hinged surfaces shared by the newer aircraft; they are used by `quadModel.js`, `multirotorModels.js`, `fixedWingModel.js`, `wingModels.js`, `engineLabScene.js` and `airfield.js`.

### 6. Missions
Ten missions, each in the aircraft built for the job. Finishing gives one star, beating the time (or landing accuracy) limits gives two or three; best results are kept in the browser.

| Mission | Aircraft | Task |
| :--- | :--- | :--- |
| First flight | Quadcopter | Take off, fly through points, hover, land |
| Building inspection | Quadcopter | Photograph four sides of a building at different heights |
| FPV race | FPV racer | Two laps through the six hoops in order |
| Film shoot | Hexacopter | Hold steady in the wind at three camera points |
| Search and rescue | Hexacopter | Find three people (new places every time) by signal strength |
| Crop spraying | Agri octocopter | Spray 95% of a field; the tank empties and the drone gets lighter |
| Reconnaissance | MALE UAV | Circle over three camps |
| Engine-out landing | MALE UAV | Glide to the runway and stop by the mark |
| Mapping | Flying wing | Photograph 90% of an area in strips |
| Delivery | VTOL | Drop cargo on a pad 400 m away and return |

Wind, cargo and air conditions are fixed per mission, so results compare. Missions are plain data in `src/missions/missions.js`; step types live in `src/missions/missionRunner.js`.

### 7. AI Pilot (experimental)
Give a multirotor orders in plain words ("find the tallest building and fly up to it"). Google's **Gemini Robotics-ER 2** (`gemini-robotics-er-2-preview`) looks at photos from the onboard camera and picks one of five tools: `takeoff`, `fly_to`, `look`, `measure_point`, `land`. The flight controller does the flying; `src/ai/flightTools.js` refuses paths through buildings, impossible altitudes and roof landings. Moving a stick or pressing Stop takes control back.

It needs your own [Gemini API key](https://aistudio.google.com/apikey), entered in the panel. The key is stored only in your browser and sent only to Google; usage is billed to your account. `npm run test:ai` checks the tools and the model loop with scripted replies, without calling the model.

### 8. Phones & Tablets
On touch devices and small windows the side panels become sheets opened from the bottom dock (`Telemetry` / `Setup` / `Chart`), a one-line readout stays on top, and two thumb sticks fly the aircraft. Portrait and landscape both work; the camera re-centres in whatever part of the screen is free, and rendering resolution steps down automatically on slower GPUs.

## Quick Start

```bash
npm install
npm run dev
```

Open **http://localhost:5173** in your browser.

## Physics Verification Suite

Run the automated 32-point first-principles physics audit (ISA atmosphere, RK4 vs analytical drag ODE, momentum theory Figure of Merit, lift/drag orthogonality, stall, runway takeoff, a full flight of every aircraft type, and energy balance $P \equiv \tau \cdot \omega$):

```bash
node tests/physicsAudit.mjs
```

`npm run test:missions` flies every mission headless through the pilot's own inputs, in several winds, to prove that each can be completed.

## Controls

| Key | Multirotors, VTOL in `HOVER` | Fixed wing, VTOL in cruise |
|---|---|---|
| `W` / `S` | Forward / Backward | Pitch Down / Pitch Up |
| `A` / `D` | Strafe Left / Right | Roll Bank Left / Right |
| `Space` / `Shift` | Altitude Up / Down | Throttle / Airspeed |
| `Q` / `E` | Yaw Left / Right | Rudder Left / Right |
| `1` / `2` / `3` | `HOVER` / `STABILIZE` / `ACRO` | `AUTO` / `FBW-A` / `MANUAL` (VTOL: `AUTO` / `HOVER` / `FBW-A`) |
| `C` | Cycle Camera (`CHASE` / `FPV` / `ORBIT` / `SPOTTER`) | Same |
| `T` / `L` / `R` | Auto-Takeoff / Auto-Land / Reset | Same |
| `V` / `M` | Toggle Force Vectors / Audio | Same |

**Touch:** left stick = throttle / altitude (↕) and yaw / rudder (↔), right stick = pitch (↕) and roll (↔). Takeoff, landing and camera buttons sit between the sticks; modes, reset, sound, full screen and language are in the ☰ menu.

To try it on a phone in the same Wi-Fi network, run `npm run dev` and open the `Network:` address it prints.
