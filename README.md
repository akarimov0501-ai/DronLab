# DronLab — 6-DOF Real-Physics UAV Flight Testbed & Propulsion Laboratory

Interactive browser-based 3D aerospace flight dynamics simulator and static dynamometer engine laboratory built with **Three.js** and **240 Hz RK4** rigid-body physics. Available in **Uzbek (`UZ`)**, **Russian (`RU`)**, and **English (`EN`)**.

## Features

### 1. Quadcopter 6-DOF Testbed (`KVADRO / QUAD`)
- **240 Hz RK4 Rigid-Body Physics:** Quaternion attitude (no gimbal lock), Newton-Euler dynamics, dynamic payload mass & Center-of-Gravity (CoG) parallel-axis inertia recalculation, gyroscopic precession.
- **Aerodynamics:** Multirotor Cheeseman–Bennett Ground Effect, Effective Translational Lift (ETL), dynamic $v_h$-scaled Vortex Ring State (VRS), ISA Standard Atmosphere ($\rho$ vs elevation & temperature), Dryden-like wind gusts & building wake turbulence.
- **Propulsion & Battery:** 4 individual brushless motors with first-order lag, 4S LiPo discharge & internal resistance voltage sag, thermal model, and live **Motor Fault Injection** (`100% / 50% / 0%`).
- **Cascaded PID Controller:** `HOVER`, `STABILIZE`, and `ACRO` modes with live PID gain tuning, simulated IMU/Baro sensor noise toggle, and automated step/waypoint test maneuvers.

### 2. Fixed-Wing MALE UAV (`MALE UAV`)
- **MQ-9-Class Aerodynamics:** 6.4 m high-aspect-ratio wing ($AR = 16.5$), airfoil Lift/Drag polars vs Angle of Attack (AoA), smooth post-stall drop-off (`>15°`), wing ground effect, momentum-power airspeed thrust lapse, pusher prop torque, and retractable tricycle landing gear with realistic asphalt rolling resistance ($\mu_r = 0.025$).
- **Autopilot & Flight Modes:** `AUTO` (autonomous runway takeoff roll, rotation, gear retraction, cruise, 90 m Loiter orbit, auto-land), `FBW-A` (stall-protected fly-by-wire), and `MANUAL`.
- **3D Model:** Lofted fuselage with SATCOM hump, under-chin EO/IR gimbal camera turret (`FPV` camera view), true airfoil wings with hinged Flaps & Ailerons, V-tail Ruddervators, ventral fin, folding tricycle gear, and a twisted 3-blade pusher propeller.

### 3. 3D Propulsion & Engine Test Laboratory (`DVIGATEL LAB / ENGINE LAB`)
- **Indoor Dynamometer Test Cell:** Steel thrust stand with load-cell strain gauge, helical slipstream airflow particles, live thrust vector, thermal copper/exhaust glow, and 360° orbit inspection.
- **Two Bench Engines:**
  - **BLDC (Quadcopter):** Configure KV rating, winding resistance, LiPo cells (`3S–6S`), propeller diameter (`5"–15"`), pitch, and blade count (`2–4`) with real-time 3D prop rebuilding, efficiency ($\eta$), `g/W`, and tip Mach warnings.
  - **Turboprop (MALE UAV):** Configure shaft power (`5–45 kW`), propeller diameter, blade pitch angle, blade count, compression ratio, EGT, fuel flow, and SFC.
- **Automated `0 → 100%` Sweep, CSV Export & Apply to Flight:** Plot real dynamometer characteristic curves, export CSV reports, and push custom-engineered propulsion parameters directly onto the live aircraft.

### 4. Telemetry, Oscilloscope & Blackbox
- Live scrolling multi-channel **Oscilloscope** (`ALT`, `PID`, `RPM`, `V/A`), **50 Hz CSV Blackbox Flight Logger**, 3D flight trajectory trail, and 4 camera views (`CHASE`, `FPV`, `ORBIT`, `SPOTTER`).

### 5. Procedural 3D Models
No external assets: every shape is generated in code. `src/scene/shapes.js` holds the shared toolkit (lofted hulls, NACA airfoil surfaces, twisted propeller blades with real pitch), used by `quadModel.js`, `fixedWingModel.js`, `engineLabScene.js` and `airfield.js`.

### 6. Phones & Tablets
On touch devices and small windows the side panels become sheets opened from the bottom dock (`Telemetry` / `Setup` / `Chart`), a one-line readout stays on top, and two thumb sticks fly the aircraft. Portrait and landscape both work; the camera re-centres in whatever part of the screen is free, and rendering resolution steps down automatically on slower GPUs.

## Quick Start

```bash
npm install
npm run dev
```

Open **http://localhost:5173** in your browser.

## Physics Verification Suite

Run the automated 19-point first-principles physics audit (ISA atmosphere, RK4 vs analytical drag ODE, momentum theory Figure of Merit, lift/drag orthogonality, stall, runway takeoff, and energy balance $P \equiv \tau \cdot \omega$):

```bash
node tests/physicsAudit.mjs
```

## Controls

| Key | Quadcopter | Fixed-Wing MALE UAV |
|---|---|---|
| `W` / `S` | Forward / Backward | Pitch Down / Pitch Up |
| `A` / `D` | Strafe Left / Right | Roll Bank Left / Right |
| `Space` / `Shift` | Altitude Up / Down | Throttle / Airspeed |
| `Q` / `E` | Yaw Left / Right | Rudder Left / Right |
| `1` / `2` / `3` | `HOVER` / `STABILIZE` / `ACRO` | `AUTO` / `FBW-A` / `MANUAL` |
| `C` | Cycle Camera (`CHASE` / `FPV` / `ORBIT` / `SPOTTER`) | Same |
| `T` / `L` / `R` | Auto-Takeoff / Auto-Land / Reset | Same |
| `V` / `M` | Toggle Force Vectors / Audio | Same |

**Touch:** left stick = throttle / altitude (↕) and yaw / rudder (↔), right stick = pitch (↕) and roll (↔). Takeoff, landing and camera buttons sit between the sticks; modes, reset, sound, full screen and language are in the ☰ menu.

To try it on a phone in the same Wi-Fi network, run `npm run dev` and open the `Network:` address it prints.
