import { DronePhysics, DRONE_SPECS } from '../src/physics/dronePhysics.js';
import { FlightController } from '../src/physics/flightController.js';
import { FixedWingPhysics, FIXED_WING_SPECS } from '../src/physics/fixedWingPhysics.js';
import { FixedWingController } from '../src/physics/fixedWingController.js';
import { VtolPhysics } from '../src/physics/vtolPhysics.js';
import { VtolController } from '../src/physics/vtolController.js';
import { FPV_SPECS, HEXA_SPECS, OCTO_SPECS, WING_SPECS } from '../src/physics/airframes.js';
import { EngineLabPhysics } from '../src/physics/engineLabPhysics.js';

let passed = 0;
let failed = 0;

function check(name, cond, detail) {
  if (cond) {
    console.log(`  [PASS] ${name} -> ${detail}`);
    passed++;
  } else {
    console.error(`  [FAIL] ${name} -> ${detail}`);
    failed++;
  }
}

console.log('===================================================================');
console.log('  REAL-WORLD AEROSPACE PHYSICS AUDIT SUITE (6-DOF & PROPULSION)');
console.log('===================================================================\n');

const DT = 1 / 240;

// 1. ISA Standard Atmosphere
{
  const d = new DronePhysics();
  d.fieldElevationM = 0;
  d.ambientTempC = 15.0;
  const rhoSL = d.computeAirDensity(0);
  d.fieldElevationM = 3000;
  d.ambientTempC = -4.5; // ISA standard temp at 3000m = 15 - 6.5*3 = -4.5 C
  const rho3k = d.computeAirDensity(0);
  check('ISA Sea-Level Density (0m, 15°C)', Math.abs(rhoSL - 1.225) < 0.002, `rho = ${rhoSL.toFixed(4)} kg/m³ (ref: 1.2250)`);
  check('ISA 3000m Density (-4.5°C)', Math.abs(rho3k - 0.909) < 0.01, `rho = ${rho3k.toFixed(4)} kg/m³ (ref: 0.9093)`);
}

// 2. Free-fall Gravity & RK4 Accuracy vs Exact Analytical Quadratic-Drag ODE Solution
{
  const d = new DronePhysics();
  d.windSpeed = 0;
  d.fieldElevationM = 0;
  d.ambientTempC = 15.0;
  d.position.set(0, 60, 0);
  d.velocity.set(0, 0, 0);
  d.armed = false;
  for (let i = 0; i < 240; i++) d.step(DT, [0, 0, 0, 0]); // 1.0 second
  const g = DRONE_SPECS.gravity;
  const k = 0.5 * 1.225 * DRONE_SPECS.cdAreaY;
  const vt = Math.sqrt((d.totalMass * g) / k);
  const exactDrop = ((vt * vt) / g) * Math.log(Math.cosh((g * 1.0) / vt));
  const exactVy = -vt * Math.tanh((g * 1.0) / vt);
  const drop = 60 - d.position.y;
  check('Free-fall RK4 vs Exact Analytical ODE (1.0s)',
    Math.abs(drop - exactDrop) < 0.02 && Math.abs(d.velocity.y - exactVy) < 0.04,
    `drop=${drop.toFixed(4)}m (exact ${exactDrop.toFixed(4)}m), vy=${d.velocity.y.toFixed(3)}m/s (exact ${exactVy.toFixed(3)}m/s)`);
}

// 3. Quadcopter Hover Equilibrium & Actuator-Disk Power
{
  const d = new DronePhysics();
  const c = new FlightController();
  d.windSpeed = 0;
  d.sensorNoiseEnabled = false;
  d.fieldElevationM = 0;
  d.ambientTempC = 15;
  c.triggerTakeoff(0);
  for (let i = 0; i < 240 * 8; i++) {
    const cmds = c.update(d, { pitch: 0, roll: 0, yaw: 0, throttle: 0 }, DT);
    d.step(DT, cmds);
  }
  const alt = d.position.y - DRONE_SPECS.skidHeight;
  const totalT = d.motorThrust.reduce((a, b) => a + b, 0);
  const weight = d.totalMass * DRONE_SPECS.gravity;
  const estFlightMin = (DRONE_SPECS.batteryCapacityAh * 0.85 / d.batteryCurrent) * 60;
  check('Quad Hover Equilibrium (Thrust == Weight)', Math.abs(totalT - weight) < 0.25 && Math.abs(alt - 4.0) < 0.15,
    `alt = ${alt.toFixed(2)}m, T = ${totalT.toFixed(2)}N vs W = ${weight.toFixed(2)}N`);
  check('Quad Realistic Hover Power & Endurance', d.batteryPowerW > 140 && d.batteryPowerW < 210 && estFlightMin > 16 && estFlightMin < 32,
    `P = ${d.batteryPowerW.toFixed(1)}W (${d.batteryCurrent.toFixed(1)}A), est endurance = ${estFlightMin.toFixed(1)} min`);
}

// 4. Quadcopter Rigid-Body Axis Sign Verification
{
  const testTorque = (cmds) => {
    const d = new DronePhysics();
    d.windSpeed = 0;
    d.position.set(0, 20, 0);
    d.motorOmega = cmds.map((u) => u * 800);
    d.step(DT, cmds);
    return d.angularVelocity.clone();
  };
  // Front motors (0, 2) > Rear (1, 3) -> Pitch UP (+omega.x)
  const wPitch = testTorque([0.9, 0.5, 0.9, 0.5]);
  // Left motors (1, 2) > Right (0, 3) -> Roll RIGHT (-omega.z)
  const wRoll = testTorque([0.5, 0.9, 0.9, 0.5]);
  // CW motors (2, 3) > CCW (0, 1) -> Yaw LEFT (+omega.y)
  const wYaw = testTorque([0.5, 0.5, 0.9, 0.9]);
  check('Quad Pitch-Up Torque Sign (Front > Rear)', wPitch.x > 0.05 && Math.abs(wPitch.z) < 1e-4, `wx = ${wPitch.x.toFixed(4)}`);
  check('Quad Roll-Right Torque Sign (Left > Right)', wRoll.z < -0.05 && Math.abs(wRoll.x) < 1e-4, `wz = ${wRoll.z.toFixed(4)}`);
  check('Quad Yaw-Left Reaction Torque Sign (CW > CCW)', wYaw.y > 0.005, `wy = ${wYaw.y.toFixed(4)}`);
}

// 5. Quadcopter Ground Effect & VRS Physics
{
  const d = new DronePhysics();
  const geLow = d.computeGroundEffect(0.05);
  const geHigh = d.computeGroundEffect(5.0);
  check('Cheeseman-Bennett Ground Effect', geLow > 1.08 && geLow < 1.39 && Math.abs(geHigh - 1.0) < 0.005,
    `GE(0.05m) = ${geLow.toFixed(3)}x, GE(5m) = ${geHigh.toFixed(4)}x`);

  const vrsDesc = d.computeInflowEffects({ x: 0, y: -4.0, z: 0 }, 10, 1.225, 0);
  const vrsFwd = d.computeInflowEffects({ x: 0, y: -4.0, z: -4.5 }, 10, 1.225, 0);
  check('Vortex Ring State (VRS) & Forward Recovery', vrsDesc.vrs > 0.7 && vrsFwd.vrs < 0.05,
    `VRS(vertical -4m/s) = ${(vrsDesc.vrs * 100).toFixed(0)}%, VRS(fwd 4.5m/s) = ${(vrsFwd.vrs * 100).toFixed(0)}%`);
}

// 6. Quadcopter CoG Offset Asymmetric Motor Trim
{
  const d = new DronePhysics();
  const c = new FlightController();
  d.windSpeed = 0;
  d.sensorNoiseEnabled = false;
  d.setPayload(0.4, 0, -0.03); // 3cm nose-heavy!
  c.triggerTakeoff(0);
  for (let i = 0; i < 240 * 7; i++) {
    const cmds = c.update(d, { pitch: 0, roll: 0, yaw: 0, throttle: 0 }, DT);
    d.step(DT, cmds);
  }
  const frontAvg = (d.motorThrust[0] + d.motorThrust[2]) / 2;
  const rearAvg = (d.motorThrust[1] + d.motorThrust[3]) / 2;
  check('Quad Nose-Heavy CoG Requires Higher Front Thrust', frontAvg > rearAvg + 0.6,
    `Front = ${frontAvg.toFixed(2)}N, Rear = ${rearAvg.toFixed(2)}N`);
}

// 7. Fixed-Wing Lift/Drag Orthogonality & Positive Vertical Drag at +AoA
{
  const p = new FixedWingPhysics();
  p.reset(true);
  p.windSpeed = 0;
  // Set velocity with +10 deg AoA (moving forward -Z and downward -Y in body frame)
  const aoa = (10 * Math.PI) / 180;
  p.velocity.set(0, -25 * Math.sin(aoa), -25 * Math.cos(aoa));
  const deriv = p.evaluateDerivatives(p.position, p.velocity, p.quaternion, p.angularVelocity, 0);
  const dot = deriv.meta.fLiftWorld.dot(deriv.meta.fDragWorld);
  const dragUp = deriv.meta.fDragWorld.y;
  check('Fixed-Wing Lift ⊥ Drag & Vertical Drag Opposes Descent', Math.abs(dot) < 1e-4 && dragUp > 1.0,
    `Lift·Drag = ${dot.toFixed(6)}, F_drag_y = +${dragUp.toFixed(2)} N`);
}

// 8. Fixed-Wing Level Cruise Trim & Aerodynamic L/D
{
  const p = new FixedWingPhysics();
  const c = new FixedWingController();
  p.windSpeed = 0;
  p.sensorNoiseEnabled = false;
  p.reset(true);
  c.mode = 'HOVER';
  c.loiterActive = false;
  c.targetAltitude = 30;
  c.targetAirspeed = 28;
  for (let i = 0; i < 240 * 10; i++) {
    const cmds = c.update(p, { pitch: 0, roll: 0, yaw: 0, throttle: 0 }, DT);
    p.step(DT, cmds);
  }
  const alt = p.position.y - FIXED_WING_SPECS.gearHeight;
  const weight = p.totalMass * FIXED_WING_SPECS.gravity;
  check('Fixed-Wing Cruise Stability & L/D Ratio',
    Math.abs(alt - 30) < 1.5 && Math.abs(p.airspeed - 28) < 1.5 && p.liftToDrag > 11 && p.liftToDrag < 18,
    `alt=${alt.toFixed(1)}m, TAS=${p.airspeed.toFixed(1)}m/s, Lift=${p.liftN.toFixed(0)}N (W=${weight.toFixed(0)}N), AoA=${p.aoaDeg.toFixed(2)}°, L/D=${p.liftToDrag.toFixed(1)}:1`);
}

// 9. Fixed-Wing Aerodynamic Stall Verification
{
  const p = new FixedWingPhysics();
  p.windSpeed = 0;
  p.reset(true);
  p.position.y = 80;
  p.velocity.set(0, 0, -18);
  let stalled = false;
  let peakAoA = 0;
  for (let i = 0; i < 240 * 3; i++) {
    p.step(DT, { throttle: 0, aileron: 0, elevator: 1.0, rudder: 0, flaps: 0 });
    if (p.aoaDeg > peakAoA) peakAoA = p.aoaDeg;
    if (p.isStalling) stalled = true;
  }
  check('Fixed-Wing High-AoA Stall Triggers Realistically', stalled && peakAoA > 15,
    `stalled = ${stalled}, peak AoA = ${peakAoA.toFixed(1)}°`);
}

// 10. Fixed-Wing Full Runway Takeoff Roll & Gear Retraction
{
  const p = new FixedWingPhysics();
  const c = new FixedWingController();
  p.windSpeed = 2.0;
  p.sensorNoiseEnabled = false;
  p.reset(false);
  c.triggerTakeoff(0);
  for (let i = 0; i < 240 * 12.5; i++) {
    const cmds = c.update(p, { pitch: 0, roll: 0, yaw: 0, throttle: 0 }, DT);
    p.step(DT, cmds);
  }
  const alt = p.position.y - FIXED_WING_SPECS.gearHeight;
  check('Fixed-Wing Runway Takeoff, Climbout & Gear Retraction',
    !p.crashed && alt > 18 && p.airspeed > 22 && p.gearDeployed < 0.1,
    `alt=${alt.toFixed(1)}m, TAS=${p.airspeed.toFixed(1)}m/s, gear=${p.gearDeployed.toFixed(2)}`);
}

// 11. Engine Lab BLDC Conservation of Energy (FM <= 0.82) & Realistic Efficiency
{
  const lab = new EngineLabPhysics();
  lab.elevationM = 0;
  lab.ambientTempC = 15;
  lab.throttleCmd = 0.75;
  for (let i = 0; i < 240 * 3; i++) lab.step(DT);

  const diamM = lab.bldc.propDiamIn * 0.0254;
  const area = Math.PI * (diamM / 2) * (diamM / 2);
  const pIdeal = Math.sqrt(Math.pow(lab.thrustN, 3) / (2 * lab.airDensity * area));
  const fm = pIdeal / lab.shaftPowerW;

  check('Lab BLDC Momentum Theory (FM <= 0.82) & Motor Efficiency',
    fm > 0.5 && fm <= 0.83 && lab.efficiencyPct > 65 && lab.efficiencyPct < 90 && lab.gramsPerWatt > 4.0 && lab.gramsPerWatt < 12.0,
    `T=${lab.thrustN.toFixed(2)}N, RPM=${Math.round(lab.rpm)}, P_elec=${lab.elecPowerW.toFixed(0)}W, FM=${fm.toFixed(3)}, eff=${lab.efficiencyPct.toFixed(1)}%, ${lab.gramsPerWatt.toFixed(2)} g/W`);
}

// 12. Engine Lab Turboprop (10 kW MALE UAV Parity & Energy Conservation)
{
  const lab = new EngineLabPhysics();
  lab.setEngineType('TURBOPROP');
  lab.elevationM = 0;
  lab.ambientTempC = 15;
  lab.throttleCmd = 1.0;
  for (let i = 0; i < 240 * 5; i++) lab.step(DT);

  const area = Math.PI * (lab.turboprop.propDiamM / 2) ** 2;
  const pIdeal = Math.sqrt(Math.pow(lab.thrustN, 3) / (2 * lab.airDensity * area));
  const fm = pIdeal / lab.shaftPowerW;
  const pErr = Math.abs(lab.shaftPowerW - lab.torqueNm * lab.omega);

  check('Lab Turboprop (10kW MALE) Thrust Parity, P=τ·ω & Momentum Limit',
    fm > 0.45 && fm <= 0.83 && pErr < 1e-6 && lab.thrustN > 200 && lab.thrustN < 340 && lab.tempC > 650 && lab.tempC < 820,
    `T=${lab.thrustN.toFixed(1)}N, P=${(lab.shaftPowerW / 1000).toFixed(2)}kW, RPM=${Math.round(lab.rpm)}, FM=${fm.toFixed(3)}, |P-τω|=${pErr.toExponential(1)}, EGT=${lab.tempC.toFixed(0)}°C`);
}

// 12b. Lab -> flight export must work for both engine types (regression: speedOfSound ReferenceError)
{
  const lab = new EngineLabPhysics();
  const q = lab.exportFlightParameters();
  lab.setEngineType('TURBOPROP');
  const f = lab.exportFlightParameters();
  check('Lab Apply-to-Flight Export (BLDC & Turboprop)',
    q.type === 'QUADCOPTER' && q.kT > 0 && q.kQ > 0 && q.propRadius > 0.1 &&
      f.type === 'FIXED_WING' && f.maxStaticThrustN >= 120 && f.maxPropRPM > 0,
    `quad kT=${q.kT.toExponential(2)}, wMax=${q.maxOmegaNom.toFixed(0)} rad/s; MALE T=${f.maxStaticThrustN.toFixed(0)}N`);
}

// 13. Fixed-Wing Building Obstacle Collision Detection
{
  const p = new FixedWingPhysics();
  p.reset(true);
  p.setObstacles([{ type: 'box', x: 0, z: 0, w: 10, d: 10, h: 20 }]);
  p.position.set(0, 10, 0);
  p.step(DT, { throttle: 0.4, aileron: 0, elevator: 0, rudder: 0, flaps: 0 });
  check('Fixed-Wing Building Collision Detection', p.crashed === true, `crashed = ${p.crashed}`);
}

const NO_STICKS = { pitch: 0, roll: 0, yaw: 0, throttle: 0 };
const DEG = 180 / Math.PI;
/** Closed-loop flight; returns the largest roll/pitch angle seen, in degrees. */
function fly(aircraft, controller, seconds, sticks = {}) {
  let maxTilt = 0;
  for (let i = 0; i < seconds * 240; i++) {
    aircraft.step(DT, controller.update(aircraft, { ...NO_STICKS, ...sticks }, DT));
    const e = aircraft.getEulerAngles();
    maxTilt = Math.max(maxTilt, Math.abs(e.pitch), Math.abs(e.roll));
  }
  return maxTilt * DEG;
}

// 14. Every multirotor airframe: hover balance, momentum theory, stick directions, full payload, landing
for (const [name, spec] of [['FPV', FPV_SPECS], ['Hexacopter', HEXA_SPECS], ['Agri Octocopter', OCTO_SPECS]]) {
  const d = new DronePhysics(spec);
  const c = new FlightController(spec);
  const lift = () => d.motorThrust.reduce((a, b) => a + b, 0) / (d.totalMass * spec.gravity);
  c.triggerTakeoff(0);
  fly(d, c, 12);
  let meanLift = 0;
  let meanPower = 0;
  for (let i = 0; i < 480; i++) {
    fly(d, c, DT);
    meanLift += lift() / 480;
    meanPower += d.batteryPowerW / 480;
  }
  const area = spec.rotors.length * Math.PI * spec.propRadius ** 2;
  const ideal = Math.sqrt((d.totalMass * spec.gravity) ** 3 / (2 * d.airDensity * area));
  const minutes = (spec.batteryCapacityAh * spec.batteryNominalV * 0.85 * 60) / meanPower;
  check(`${name} Hover: T = W, Power Above Ideal, Realistic Endurance`,
    Math.abs(meanLift - 1) < 0.03 && ideal / meanPower > 0.3 && ideal / meanPower < 0.8 && minutes > 5 && minutes < 35,
    `T/W=${meanLift.toFixed(3)}, P=${meanPower.toFixed(0)}W (ideal ${ideal.toFixed(0)}W), ${minutes.toFixed(1)} min`);

  const z0 = d.position.z;
  fly(d, c, 3, { pitch: 1 });
  const forward = z0 - d.position.z;
  fly(d, c, 4);
  const x0 = d.position.x;
  fly(d, c, 3, { roll: 1 });
  const right = d.position.x - x0;
  fly(d, c, 4);
  d.setPayload(1.4, 0, 0);
  const tilt = fly(d, c, 8);
  const alt = d.position.y - spec.skidHeight;
  c.triggerLand();
  fly(d, c, 25);
  check(`${name} Stick Directions, Full Payload Hover & Landing`,
    forward > 3 && right > 3 && tilt < 12 && Math.abs(alt - 4) < 1.2 && d.isGrounded && !d.crashed,
    `fwd ${forward.toFixed(1)}m, right ${right.toFixed(1)}m, +${d.payloadMass.toFixed(2)}kg at ${alt.toFixed(1)}m, landed=${d.isGrounded}`);
}

// 15. Octocopter keeps flying with one motor dead (the reason such machines have eight)
{
  const d = new DronePhysics(OCTO_SPECS);
  const c = new FlightController(OCTO_SPECS);
  c.triggerTakeoff(0);
  fly(d, c, 8);
  d.motorHealth[0] = 0;
  const tilt = fly(d, c, 10);
  check('Octocopter Survives Single Motor Failure', !d.crashed && !d.isGrounded && tilt < 20, `alt ${d.position.y.toFixed(1)}m, max tilt ${tilt.toFixed(1)}°`);
}

// 16. Flying wing: catapult launch, cruise, belly landing, relaunch
{
  const p = new FixedWingPhysics(WING_SPECS);
  const c = new FixedWingController(WING_SPECS);
  p.reset(false);
  c.triggerTakeoff(0);
  while (p.railTravel !== null && p.simTime < 3) fly(p, c, DT);
  const { accel, length } = WING_SPECS.catapult;
  const vRail = p.velocity.length();
  check('Flying Wing Catapult Exit Speed (v = √2as)', Math.abs(vRail - Math.sqrt(2 * accel * length)) < 2.5,
    `v=${vRail.toFixed(1)} m/s, rail alone ${Math.sqrt(2 * accel * length).toFixed(1)} m/s`);
  fly(p, c, 40);
  const cruise = `alt ${p.position.y.toFixed(1)}m, V=${p.airspeed.toFixed(1)} m/s, L/D=${p.liftToDrag.toFixed(1)}, ${p.powerW.toFixed(0)}W`;
  check('Flying Wing Cruise', Math.abs(p.position.y - 30) < 5 && Math.abs(p.airspeed - 18) < 3 && p.liftToDrag > 7 && p.liftToDrag < 18, cruise);
  c.triggerLand();
  fly(p, c, 45);
  const landed = p.isGrounded && !p.crashed;
  const at = p.position.clone();
  fly(p, c, 5);
  const stays = p.position.distanceTo(at) < 0.5;
  p.prepareTakeoff();
  c.triggerTakeoff(0);
  fly(p, c, 15);
  check('Flying Wing Belly Landing, Stays Put, Relaunch', landed && stays && p.position.y > 15 && !p.crashed,
    `landed=${landed}, parked=${stays}, relaunch alt ${p.position.y.toFixed(1)}m`);
}

// 17. Quadplane: vertical takeoff -> transition -> wing-borne cruise -> vertical landing on the pad
for (const [wind, payload] of [[2.5, 0], [10, 1.4]]) {
  const p = new VtolPhysics();
  const c = new VtolController();
  p.windSpeed = wind;
  p.setPayload(payload, 0, 0);
  p.reset(false);
  const start = p.position.clone();
  c.triggerTakeoff(0);
  while (p.position.y < 10 && p.simTime < 15) fly(p, c, DT);
  const drift = Math.hypot(p.position.x - start.x, p.position.z - start.z);
  const phases = new Set();
  let lowest = Infinity;
  for (let i = 0; i < 40 * 240; i++) {
    fly(p, c, DT);
    phases.add(c.phase);
    if (p.simTime > 12) lowest = Math.min(lowest, p.position.y);
  }
  const cruising = c.phase === 'CRUISE' && Math.max(...p.motorOmega) < 1 && p.liftN > 0.8 * p.totalMass * 9.8;
  c.triggerLand();
  fly(p, c, 110);
  const miss = Math.hypot(p.position.x, p.position.z);
  check(`VTOL Full Mission (wind ${wind} m/s, +${p.payloadMass.toFixed(1)} kg)`,
    drift < 4 && phases.has('TRANSITION') && cruising && lowest > 18 && p.isGrounded && !p.crashed && miss < 3,
    `drift ${drift.toFixed(1)}m, lowest ${lowest.toFixed(1)}m, cruise on wing=${cruising}, pad miss ${miss.toFixed(1)}m`);
}

// 18. A landed MALE UAV idles instead of taxiing off, and returns to the runway for the next takeoff
{
  const p = new FixedWingPhysics();
  const c = new FixedWingController();
  p.reset(true);
  c.triggerLand();
  fly(p, c, 60);
  const at = p.position.clone();
  fly(p, c, 10);
  const stays = p.isGrounded && p.position.distanceTo(at) < 2 && p.throttleActual < 0.02;
  p.prepareTakeoff();
  c.triggerTakeoff(0);
  fly(p, c, 15);
  check('MALE UAV Parks After Landing & Takes Off Again', stays && p.position.y > 10 && !p.crashed, `parked=${stays}, alt ${p.position.y.toFixed(1)}m`);
}

console.log('\n===================================================================');
console.log(`  AUDIT SUMMARY: ${passed} PASSED, ${failed} FAILED`);
console.log('===================================================================');
if (failed > 0) process.exit(1);
