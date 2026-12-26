import * as THREE from 'three';

/**
 * High-Fidelity 6-DOF Quadcopter Flight Dynamics Engine (Testbed Grade)
 * Includes:
 *  - RK4 240Hz Rigid Body Dynamics (Quaternion attitude, Newton-Euler)
 *  - Dynamic Payload Mass & Center-of-Gravity (CoG) Shift -> real asymmetric torque & inertia recalculation
 *  - Individual Motor Fault Injection (0%..100% health per motor)
 *  - Cheeseman-Bennett Ground Effect (GE)
 *  - Effective Translational Lift (ETL) & Blade Flapping Pitch-Up
 *  - Vortex Ring State (VRS / Settling with Power) thrust loss + turbulent buffeting
 *  - ISA Standard Atmosphere (elevation + ambient temperature -> real air density rho)
 *  - Building Wind-Wake Turbulence Shadow
 *  - Realistic 4S LiPo Discharge Curve + Internal Resistance Voltage Sag + Thermal Model
 *  - Simulated IMU / Barometer / GPS Sensor Model with configurable Gaussian noise
 */

export const DRONE_SPECS = {
  baseMass: 1.45,              // kg (empty airframe + 4S battery)
  gravity: 9.80665,            // m/s^2
  armLength: 0.225,            // m (450mm wheelbase)
  propRadius: 0.127,           // m (10-inch propeller)
  rotorHeightOffset: 0.085,    // m above landing skids
  skidHeight: 0.095,           // m from CoM to bottom of landing skids
  // Base diagonal inertia tensor (kg*m^2)
  baseIxx: 0.021,              // Pitch inertia
  baseIyy: 0.036,              // Yaw inertia
  baseIzz: 0.021,              // Roll inertia
  rotorInertia: 6.5e-5,        // Single rotor + bell moment of inertia (kg*m^2)
  // Motor & Propeller aerodynamic constants (calibrated to 10x4.5" 3-blade prop, FM ~ 0.67)
  maxOmegaNom: 1120,           // rad/s at nominal 15.2V (~10,700 RPM)
  kT: 7.05e-6,                 // Thrust coeff: N / (rad/s)^2 (~8.84 N max/motor)
  kQ: 8.05e-8,                 // Torque coeff: N*m / (rad/s)^2 (kQ/kT = 0.0114m, ~170W hover)
  motorTau: 0.034,             // First-order ESC + brushless lag (s)
  // Aerodynamic drag (body-frame Cd * Area, m^2 — realistic 450mm carbon X-frame)
  cdAreaX: 0.044,
  cdAreaY: 0.078,
  cdAreaZ: 0.044,
  inducedDragCoeff: 0.14,      // Rotor H-force / blade flapping linear drag (N*s/m)
  bladeFlapPitchCoeff: 0.0042, // Realistic pitch-up flapping moment at high forward speed
  rotDragX: 0.009,
  rotDragY: 0.014,
  rotDragZ: 0.009,
  // Battery (4S LiPo 4500mAh)
  batteryCapacityAh: 4.5,
  batteryNominalV: 15.2,
  batteryInternalR: 0.038,     // Ohms
  avionicsCurrentA: 0.85,
  // Thermal model
  motorThermalCap: 18.0,       // J/K per motor
  motorWindingR: 0.11,         // Ohms effective per motor
};

const D = DRONE_SPECS.armLength / Math.SQRT2;

// [x, z, spinDir (+1 = CW -> +Y reaction torque, -1 = CCW -> -Y reaction torque)]
export const MOTOR_CONFIG = [
  { id: 0, name: 'M1 (FR)', x: +D, z: -D, spin: -1 }, // Front-Right, CCW
  { id: 1, name: 'M2 (RL)', x: -D, z: +D, spin: -1 }, // Rear-Left, CCW
  { id: 2, name: 'M3 (FL)', x: -D, z: -D, spin: +1 }, // Front-Left, CW
  { id: 3, name: 'M4 (RR)', x: +D, z: +D, spin: +1 }, // Rear-Right, CW
];

function gaussianRand() {
  // Fast Box-Muller approximation (sum of 3 uniforms, zero mean, ~1 std)
  return (Math.random() + Math.random() + Math.random() - 1.5) * 1.1547;
}

export class DronePhysics {
  constructor() {
    this.position = new THREE.Vector3(0, DRONE_SPECS.skidHeight, 0);
    this.velocity = new THREE.Vector3(0, 0, 0);
    this.quaternion = new THREE.Quaternion(0, 0, 0, 1);
    this.angularVelocity = new THREE.Vector3(0, 0, 0); // Body frame (rad/s)

    // Testbed configurable parameters
    this.payloadMass = 0.0;      // kg (0.0 .. 1.4 kg)
    this.cogOffsetX = 0.0;       // m (-0.04 .. +0.04 m)
    this.cogOffsetZ = 0.0;       // m (-0.04 .. +0.04 m)
    this.motorHealth = [1, 1, 1, 1]; // 0..1 efficiency per motor (Fault injection!)

    // Atmospheric environment (ISA model)
    this.fieldElevationM = 450;  // Tashkent ~450m elevation default!
    this.ambientTempC = 22.0;    // °C
    this.windSpeed = 2.5;        // m/s
    this.windDirDeg = 45;        // deg (0 = blowing toward -Z North)
    this.turbulence = 0.35;      // 0..1
    this.gustPulseTimer = 0;     // Temporary wind-gust impulse test
    this.gustPulsePeak = 0;
    this.sensorNoiseEnabled = true;

    // Derived mass & inertia
    this.totalMass = DRONE_SPECS.baseMass;
    this.Ixx = DRONE_SPECS.baseIxx;
    this.Iyy = DRONE_SPECS.baseIyy;
    this.Izz = DRONE_SPECS.baseIzz;
    this.recomputeMassProperties();

    // 4 individual motors
    this.motorOmega = [0, 0, 0, 0];
    this.motorCmdNorm = [0, 0, 0, 0];
    this.motorThrust = [0, 0, 0, 0];
    this.motorTempC = [22, 22, 22, 22];

    // Battery state
    this.batterySoc = 1.0;
    this.batteryVoltage = 16.8;
    this.batteryOcv = 16.8;
    this.batteryCurrent = DRONE_SPECS.avionicsCurrentA;
    this.batteryPowerW = 14.0;
    this.mahUsed = 0;

    // Telemetry / Aerodynamic diagnostics
    this.simTime = 0;
    this.groundEffectFactor = 1.0;
    this.etlFactor = 1.0;
    this.vrsIntensity = 0.0;     // 0..1 Vortex Ring State severity
    this.inBuildingWake = false;
    this.airDensity = 1.16;
    this.currentWindVec = new THREE.Vector3();
    this.lastDragForce = new THREE.Vector3();
    this.lastTotalThrustVec = new THREE.Vector3();
    this.lastAccelWorld = new THREE.Vector3();
    this.isGrounded = true;
    this.crashed = false;
    this.armed = true;

    // Simulated noisy sensor readings (fed to Flight Controller when sensorNoiseEnabled)
    this.sensors = {
      altitude: 0,
      velocity: new THREE.Vector3(),
      angularVelocity: new THREE.Vector3(),
      pitch: 0,
      roll: 0,
      yaw: 0,
      gyroBias: new THREE.Vector3(0.003, -0.002, 0.0025),
    };

    // Static obstacles (buildings) for collision & wind wake
    this.obstacles = [];
  }

  recomputeMassProperties() {
    this.totalMass = DRONE_SPECS.baseMass + this.payloadMass;
    // Parallel-axis theorem including CoG shift for both airframe & slung payload
    const cogR2 = this.cogOffsetX * this.cogOffsetX + this.cogOffsetZ * this.cogOffsetZ;
    this.Ixx =
      DRONE_SPECS.baseIxx +
      DRONE_SPECS.baseMass * this.cogOffsetZ * this.cogOffsetZ +
      this.payloadMass * (0.005 + this.cogOffsetZ * this.cogOffsetZ);
    this.Iyy =
      DRONE_SPECS.baseIyy +
      DRONE_SPECS.baseMass * cogR2 +
      this.payloadMass * (0.004 + cogR2);
    this.Izz =
      DRONE_SPECS.baseIzz +
      DRONE_SPECS.baseMass * this.cogOffsetX * this.cogOffsetX +
      this.payloadMass * (0.005 + this.cogOffsetX * this.cogOffsetX);
  }

  setPayload(massKg, cogX = this.cogOffsetX, cogZ = this.cogOffsetZ) {
    this.payloadMass = Math.max(0, Math.min(1.5, massKg));
    this.cogOffsetX = Math.max(-0.045, Math.min(0.045, cogX));
    this.cogOffsetZ = Math.max(-0.045, Math.min(0.045, cogZ));
    this.recomputeMassProperties();
  }

  triggerGustPulse(peakSpeed = 12.0, duration = 2.6) {
    this.gustPulsePeak = peakSpeed;
    this.gustPulseTimer = duration;
  }

  reset(x = 0, z = 0, recharge = false) {
    this.position.set(x, DRONE_SPECS.skidHeight, z);
    this.velocity.set(0, 0, 0);
    this.quaternion.set(0, 0, 0, 1);
    this.angularVelocity.set(0, 0, 0);
    this.motorOmega = [0, 0, 0, 0];
    this.motorCmdNorm = [0, 0, 0, 0];
    this.motorThrust = [0, 0, 0, 0];
    this.vrsIntensity = 0;
    this.isGrounded = true;
    this.crashed = false;
    this.armed = true;
    if (recharge) {
      this.rechargeBattery();
    }
  }

  rechargeBattery() {
    this.batterySoc = 1.0;
    this.mahUsed = 0;
    this.batteryOcv = 16.8;
    this.batteryVoltage = 16.8;
    for (let i = 0; i < 4; i++) {
      this.motorTempC[i] = this.ambientTempC;
    }
  }

  setObstacles(obstacles) {
    this.obstacles = obstacles;
  }

  /**
   * ISA Standard Atmosphere density calculation: rho = P / (R_specific * T_kelvin)
   */
  computeAirDensity(aglAltitude) {
    const hTotal = Math.max(0, this.fieldElevationM + aglAltitude);
    const tempK = Math.max(220, this.ambientTempC + 273.15 - 0.0065 * aglAltitude);
    const pressurePa = 101325 * Math.pow(1 - (2.25577e-5 * hTotal), 5.25588);
    return pressurePa / (287.058 * tempK);
  }

  computeBatteryOCV(soc) {
    const s = Math.max(0, Math.min(1, soc));
    if (s > 0.85) {
      return 16.0 + ((s - 0.85) / 0.15) * 0.8;
    } else if (s > 0.15) {
      return 14.4 + ((s - 0.15) / 0.7) * 1.6;
    } else {
      return 13.0 + (s / 0.15) * 1.4;
    }
  }

  /**
   * Wind field with atmospheric boundary layer, gusts, gust-pulse injection, and building wake turbulence
   */
  computeWind(pos, t, outVec) {
    const rad = (this.windDirDeg * Math.PI) / 180;
    const dirX = Math.sin(rad);
    const dirZ = -Math.cos(rad);

    // Extra gust pulse from automated disturbance test
    let pulseExtra = 0;
    if (this.gustPulseTimer > 0) {
      pulseExtra = this.gustPulsePeak * Math.sin(Math.min(1, this.gustPulseTimer / 2.6) * Math.PI);
    }

    const baseSpd = this.windSpeed + pulseExtra;
    if (baseSpd <= 0.01) {
      outVec.set(0, 0, 0);
      this.inBuildingWake = false;
      return outVec;
    }

    const heightScale = Math.min(1.0, 0.45 + 0.55 * Math.pow(Math.max(0.1, pos.y) / 8.0, 0.25));

    // Check if drone is downwind inside a building's turbulent wake zone
    let wakeMult = 1.0;
    let wakeTurb = 0.0;
    this.inBuildingWake = false;
    for (let i = 0; i < this.obstacles.length; i++) {
      const b = this.obstacles[i];
      if (b.type !== 'box' || pos.y > b.h + 2.0) continue;
      const rx = pos.x - b.x;
      const rz = pos.z - b.z;
      const alongWind = rx * dirX + rz * dirZ;
      const crossWind = Math.abs(-rx * dirZ + rz * dirX);
      const halfSpan = Math.max(b.w, b.d) * 0.65;
      if (alongWind > 0 && alongWind < 22 && crossWind < halfSpan + 1.5) {
        this.inBuildingWake = true;
        wakeMult = 0.55; // Reduced mean flow in wake shadow
        wakeTurb = 0.85 * (1 - alongWind / 22); // Strong chaotic vortices!
        break;
      }
    }

    const effTurb = this.turbulence + wakeTurb;
    const gust =
      1.0 +
      effTurb *
        (0.32 * Math.sin(t * 0.73 + pos.x * 0.08) +
          0.22 * Math.sin(t * 1.61 + pos.z * 0.11 + 1.4) +
          0.16 * Math.cos(t * 4.2 - pos.y * 0.2));

    const speed = Math.max(0, baseSpd * heightScale * wakeMult * gust);
    const crossGust =
      baseSpd * effTurb * 0.22 * Math.sin(t * 1.35 + pos.x * 0.08 - pos.z * 0.08);
    const vertGust =
      baseSpd * effTurb * (0.09 + wakeTurb * 0.25) * Math.sin(t * 2.4 + pos.x * 0.12);

    outVec.set(
      dirX * speed - dirZ * crossGust,
      vertGust,
      dirZ * speed + dirX * crossGust
    );
    return outVec;
  }

  /**
   * Multirotor Cheeseman-Bennett Ground Effect multiplier
   * Uses empirically validated 4-rotor mutual ground-cushion scaling (R / (2.6 * h_eff))
   */
  computeGroundEffect(altitude) {
    const hEff = Math.max(0.08, altitude + DRONE_SPECS.rotorHeightOffset);
    const ratio = DRONE_SPECS.propRadius / (2.6 * hEff);
    const denom = 1.0 - ratio * ratio;
    if (denom <= 0.05) return 1.38;
    return Math.min(1.38, Math.max(1.0, 1.0 / denom));
  }

  /**
   * Effective Translational Lift (ETL) & Vortex Ring State (VRS)
   * VRS envelope scales dynamically with actuator-disk induced hover velocity v_h = sqrt(T / (2*rho*A))
   */
  computeInflowEffects(vRelWorld, altitude, rho, t) {
    const vHoriz = Math.hypot(vRelWorld.x, vRelWorld.z);
    const vVert = vRelWorld.y; // negative when descending

    // Actuator-disk induced hover velocity per rotor (m/s)
    const discArea = Math.PI * DRONE_SPECS.propRadius * DRONE_SPECS.propRadius;
    const hoverThrustPerRotor = (this.totalMass * DRONE_SPECS.gravity) / 4.0;
    const vh = Math.sqrt(hoverThrustPerRotor / Math.max(0.01, 2.0 * rho * discArea));

    // 1. Effective Translational Lift (ETL): up to +14% lift efficiency as forward airspeed rises vs v_h
    const etl = 1.0 + 0.14 * (1 - Math.exp(-vHoriz / Math.max(2.0, 0.8 * vh)));

    // 2. Vortex Ring State (Settling with Power):
    // Real VRS occurs when descending at 0.35*vh .. 1.35*vh (peak ~0.75*vh) with low horizontal speed (< 0.6*vh)
    let vrs = 0.0;
    const vrsMin = -0.35 * vh;
    const vrsPeak = -0.75 * vh;
    const vrsWidth = 0.32 * vh;
    const horizLimit = 0.6 * vh;
    if (vVert < vrsMin && vHoriz < horizLimit && altitude > 1.0) {
      const descentMatch = Math.exp(-Math.pow((vVert - vrsPeak) / vrsWidth, 2));
      const horizFade = Math.max(0, 1 - vHoriz / horizLimit);
      vrs = Math.min(1.0, descentMatch * horizFade);
    }

    // VRS causes up to 26% unsteady thrust drop + chaotic buffeting torque
    const vrsThrustMult = 1.0 - vrs * (0.22 + 0.06 * Math.sin(t * 17.3));
    return { etl, vrs, thrustMult: etl * vrsThrustMult };
  }

  evaluateDerivatives(pos, vel, quat, omega, motorOmega, dtWindTime) {
    const m = this.totalMass;
    const altitude = Math.max(0, pos.y - DRONE_SPECS.skidHeight);

    const rho = this.computeAirDensity(altitude);
    const rhoRatio = rho / 1.225;
    const ge = this.computeGroundEffect(altitude);

    const wind = this.computeWind(pos, dtWindTime, new THREE.Vector3());
    const vRelWorld = vel.clone().sub(wind);
    const qInv = quat.clone().invert();
    const vRelBody = vRelWorld.clone().applyQuaternion(qInv);

    const inflow = this.computeInflowEffects(vRelWorld, altitude, rho, dtWindTime);

    let totalThrust = 0;
    let tauX = 0;
    let tauY = 0;
    let tauZ = 0;
    let netRotorSpin = 0;

    for (let i = 0; i < 4; i++) {
      const w = motorOmega[i];
      const w2 = w * w;
      const health = this.motorHealth[i];
      const Ti = DRONE_SPECS.kT * rhoRatio * ge * inflow.thrustMult * health * w2;
      const Qi = DRONE_SPECS.kQ * rhoRatio * health * w2;

      totalThrust += Ti;
      const cfg = MOTOR_CONFIG[i];
      // Lever arms relative to shifted Center of Gravity!
      const rx = cfg.x - this.cogOffsetX;
      const rz = cfg.z - this.cogOffsetZ;
      tauX += -rz * Ti;
      tauZ += rx * Ti;
      tauY += cfg.spin * Qi;
      netRotorSpin += cfg.spin * w;
    }

    // Transform body thrust to world frame
    const fThrustWorld = new THREE.Vector3(0, totalThrust, 0).applyQuaternion(quat);

    // Quadratic parasitic drag + linear rotor induced H-force drag in body frame
    const halfRho = 0.5 * rho;
    const fDragBody = new THREE.Vector3(
      -halfRho * DRONE_SPECS.cdAreaX * Math.abs(vRelBody.x) * vRelBody.x -
        DRONE_SPECS.inducedDragCoeff * vRelBody.x,
      -halfRho * DRONE_SPECS.cdAreaY * Math.abs(vRelBody.y) * vRelBody.y,
      -halfRho * DRONE_SPECS.cdAreaZ * Math.abs(vRelBody.z) * vRelBody.z -
        DRONE_SPECS.inducedDragCoeff * vRelBody.z
    );
    const fDragWorld = fDragBody.applyQuaternion(quat);

    const accel = new THREE.Vector3(
      (fThrustWorld.x + fDragWorld.x) / m,
      (fThrustWorld.y + fDragWorld.y) / m - DRONE_SPECS.gravity,
      (fThrustWorld.z + fDragWorld.z) / m
    );

    // Gyroscopic precession torque: tau_gyro = -omega x H_r, where H_r = (0, -J_r * sum(spin_i * w_i), 0)
    // => tau_gyro = (-J_r * netRotorSpin * omega.z, 0, +J_r * netRotorSpin * omega.x)
    const gyroScale = DRONE_SPECS.rotorInertia * netRotorSpin;
    const tauGyroX = -gyroScale * omega.z;
    const tauGyroZ = gyroScale * omega.x;

    // Blade flapping pitch-up & roll-back moment proportional to horizontal airspeed
    const tauFlapX = -DRONE_SPECS.bladeFlapPitchCoeff * vRelBody.z * (totalThrust / 14.0);
    const tauFlapZ = DRONE_SPECS.bladeFlapPitchCoeff * vRelBody.x * (totalThrust / 14.0);

    // VRS turbulent aerodynamic buffeting torque
    const vrsBuffetX = inflow.vrs * 0.16 * Math.sin(dtWindTime * 19.7 + 0.5);
    const vrsBuffetZ = inflow.vrs * 0.16 * Math.cos(dtWindTime * 23.1);

    // Rotational aerodynamic damping
    const tauAeroX = -DRONE_SPECS.rotDragX * omega.x * (1 + Math.abs(omega.x));
    const tauAeroY = -DRONE_SPECS.rotDragY * omega.y * (1 + Math.abs(omega.y));
    const tauAeroZ = -DRONE_SPECS.rotDragZ * omega.z * (1 + Math.abs(omega.z));

    // Euler rotational dynamics
    const IwX = this.Ixx * omega.x;
    const IwY = this.Iyy * omega.y;
    const IwZ = this.Izz * omega.z;

    const corX = omega.y * IwZ - omega.z * IwY;
    const corY = omega.z * IwX - omega.x * IwZ;
    const corZ = omega.x * IwY - omega.y * IwX;

    const alpha = new THREE.Vector3(
      (tauX + tauGyroX + tauAeroX + tauFlapX + vrsBuffetX - corX) / this.Ixx,
      (tauY + tauAeroY - corY) / this.Iyy,
      (tauZ + tauGyroZ + tauAeroZ + tauFlapZ + vrsBuffetZ - corZ) / this.Izz
    );

    const qDot = new THREE.Quaternion(
      0.5 * (quat.w * omega.x + quat.y * omega.z - quat.z * omega.y),
      0.5 * (quat.w * omega.y - quat.x * omega.z + quat.z * omega.x),
      0.5 * (quat.w * omega.z + quat.x * omega.y - quat.y * omega.x),
      0.5 * (-quat.x * omega.x - quat.y * omega.y - quat.z * omega.z)
    );

    return {
      dPos: vel.clone(),
      dVel: accel,
      dQuat: qDot,
      dOmega: alpha,
      meta: {
        rho,
        ge,
        etl: inflow.etl,
        vrs: inflow.vrs,
        thrustMult: inflow.thrustMult,
        wind,
        fDragWorld,
        fThrustWorld,
      },
    };
  }

  step(dt, motorCmds) {
    this.simTime += dt;
    if (this.gustPulseTimer > 0) {
      this.gustPulseTimer = Math.max(0, this.gustPulseTimer - dt);
    }

    // 1. Battery & Motor dynamics
    const ocv = this.computeBatteryOCV(this.batterySoc);
    this.batteryOcv = ocv;

    const canSpin = this.armed && !this.crashed && this.batterySoc > 0.002;
    const voltageScale = Math.max(0.55, this.batteryVoltage / DRONE_SPECS.batteryNominalV);
    const maxOmegaCurrent = DRONE_SPECS.maxOmegaNom * voltageScale;

    let totalElecPowerW = 0;
    const airspeed = this.velocity.length();
    const rhoRatioPower = this.airDensity / 1.225;

    for (let i = 0; i < 4; i++) {
      const health = this.motorHealth[i];
      const cmd = canSpin && health > 0.01 ? Math.max(0, Math.min(1, motorCmds[i])) : 0;
      this.motorCmdNorm[i] = cmd;
      const targetOmega = cmd * maxOmegaCurrent * Math.sqrt(health);

      const alphaLag = Math.min(1.0, dt / DRONE_SPECS.motorTau);
      this.motorOmega[i] += (targetOmega - this.motorOmega[i]) * alphaLag;

      const w = this.motorOmega[i];
      // Mechanical shaft power scales with air density (rhoRatio) and rotor health: P = Q * omega
      const mechPower = DRONE_SPECS.kQ * rhoRatioPower * health * w * w * w;
      const elecPower = mechPower / 0.76 + (cmd > 0.02 ? 2.5 : 0);
      totalElecPowerW += elecPower;

      // Thermal update (ambient depends on ISA temperature!)
      const motorCurrent = elecPower / Math.max(12.0, this.batteryVoltage);
      const heatIn = motorCurrent * motorCurrent * DRONE_SPECS.motorWindingR;
      const coolCoeff = 0.22 + 0.00055 * w + 0.028 * airspeed;
      const heatOut = coolCoeff * (this.motorTempC[i] - this.ambientTempC);
      this.motorTempC[i] += ((heatIn - heatOut) / DRONE_SPECS.motorThermalCap) * dt;
    }

    const totalPower = totalElecPowerW + DRONE_SPECS.avionicsCurrentA * ocv;
    const estCurrent = totalPower / Math.max(11.5, this.batteryVoltage);
    this.batteryCurrent = estCurrent;
    this.batteryPowerW = totalPower;
    this.batteryVoltage = Math.max(11.5, ocv - estCurrent * DRONE_SPECS.batteryInternalR);

    const dAh = (estCurrent * dt) / 3600;
    this.mahUsed += dAh * 1000;
    this.batterySoc = Math.max(0, this.batterySoc - dAh / DRONE_SPECS.batteryCapacityAh);

    // 2. RK4 Integration
    const k1 = this.evaluateDerivatives(
      this.position,
      this.velocity,
      this.quaternion,
      this.angularVelocity,
      this.motorOmega,
      this.simTime
    );

    const p2 = this.position.clone().addScaledVector(k1.dPos, 0.5 * dt);
    const v2 = this.velocity.clone().addScaledVector(k1.dVel, 0.5 * dt);
    const q2 = new THREE.Quaternion(
      this.quaternion.x + k1.dQuat.x * 0.5 * dt,
      this.quaternion.y + k1.dQuat.y * 0.5 * dt,
      this.quaternion.z + k1.dQuat.z * 0.5 * dt,
      this.quaternion.w + k1.dQuat.w * 0.5 * dt
    ).normalize();
    const w2 = this.angularVelocity.clone().addScaledVector(k1.dOmega, 0.5 * dt);
    const k2 = this.evaluateDerivatives(p2, v2, q2, w2, this.motorOmega, this.simTime + 0.5 * dt);

    const p3 = this.position.clone().addScaledVector(k2.dPos, 0.5 * dt);
    const v3 = this.velocity.clone().addScaledVector(k2.dVel, 0.5 * dt);
    const q3 = new THREE.Quaternion(
      this.quaternion.x + k2.dQuat.x * 0.5 * dt,
      this.quaternion.y + k2.dQuat.y * 0.5 * dt,
      this.quaternion.z + k2.dQuat.z * 0.5 * dt,
      this.quaternion.w + k2.dQuat.w * 0.5 * dt
    ).normalize();
    const w3 = this.angularVelocity.clone().addScaledVector(k2.dOmega, 0.5 * dt);
    const k3 = this.evaluateDerivatives(p3, v3, q3, w3, this.motorOmega, this.simTime + 0.5 * dt);

    const p4 = this.position.clone().addScaledVector(k3.dPos, dt);
    const v4 = this.velocity.clone().addScaledVector(k3.dVel, dt);
    const q4 = new THREE.Quaternion(
      this.quaternion.x + k3.dQuat.x * dt,
      this.quaternion.y + k3.dQuat.y * dt,
      this.quaternion.z + k3.dQuat.z * dt,
      this.quaternion.w + k3.dQuat.w * dt
    ).normalize();
    const w4 = this.angularVelocity.clone().addScaledVector(k3.dOmega, dt);
    const k4 = this.evaluateDerivatives(p4, v4, q4, w4, this.motorOmega, this.simTime + dt);

    const dt6 = dt / 6.0;
    this.position.x += dt6 * (k1.dPos.x + 2 * k2.dPos.x + 2 * k3.dPos.x + k4.dPos.x);
    this.position.y += dt6 * (k1.dPos.y + 2 * k2.dPos.y + 2 * k3.dPos.y + k4.dPos.y);
    this.position.z += dt6 * (k1.dPos.z + 2 * k2.dPos.z + 2 * k3.dPos.z + k4.dPos.z);

    this.velocity.x += dt6 * (k1.dVel.x + 2 * k2.dVel.x + 2 * k3.dVel.x + k4.dVel.x);
    this.velocity.y += dt6 * (k1.dVel.y + 2 * k2.dVel.y + 2 * k3.dVel.y + k4.dVel.y);
    this.velocity.z += dt6 * (k1.dVel.z + 2 * k2.dVel.z + 2 * k3.dVel.z + k4.dVel.z);

    this.quaternion.x += dt6 * (k1.dQuat.x + 2 * k2.dQuat.x + 2 * k3.dQuat.x + k4.dQuat.x);
    this.quaternion.y += dt6 * (k1.dQuat.y + 2 * k2.dQuat.y + 2 * k3.dQuat.y + k4.dQuat.y);
    this.quaternion.z += dt6 * (k1.dQuat.z + 2 * k2.dQuat.z + 2 * k3.dQuat.z + k4.dQuat.z);
    this.quaternion.w += dt6 * (k1.dQuat.w + 2 * k2.dQuat.w + 2 * k3.dQuat.w + k4.dQuat.w);
    this.quaternion.normalize();

    this.angularVelocity.x += dt6 * (k1.dOmega.x + 2 * k2.dOmega.x + 2 * k3.dOmega.x + k4.dOmega.x);
    this.angularVelocity.y += dt6 * (k1.dOmega.y + 2 * k2.dOmega.y + 2 * k3.dOmega.y + k4.dOmega.y);
    this.angularVelocity.z += dt6 * (k1.dOmega.z + 2 * k2.dOmega.z + 2 * k3.dOmega.z + k4.dOmega.z);

    // Save telemetry meta
    this.airDensity = k1.meta.rho;
    this.groundEffectFactor = k1.meta.ge;
    this.etlFactor = k1.meta.etl;
    this.vrsIntensity = k1.meta.vrs;
    this.currentWindVec.copy(k1.meta.wind);
    this.lastDragForce.copy(k1.meta.fDragWorld);
    this.lastTotalThrustVec.copy(k1.meta.fThrustWorld);
    this.lastAccelWorld.copy(k1.dVel);

    const rhoRatio = this.airDensity / 1.225;
    for (let i = 0; i < 4; i++) {
      const w = this.motorOmega[i];
      this.motorThrust[i] =
        DRONE_SPECS.kT * rhoRatio * this.groundEffectFactor * k1.meta.thrustMult * this.motorHealth[i] * w * w;
    }

    // 3. Collisions
    this.resolveCollisions(dt);

    // 4. Update simulated IMU / Baro / GPS sensors
    this.updateSensors();
  }

  updateSensors() {
    const trueAlt = Math.max(0, this.position.y - DRONE_SPECS.skidHeight);
    const trueAngles = this.getEulerAngles();

    if (!this.sensorNoiseEnabled) {
      this.sensors.altitude = trueAlt;
      this.sensors.velocity.copy(this.velocity);
      this.sensors.angularVelocity.copy(this.angularVelocity);
      this.sensors.pitch = trueAngles.pitch;
      this.sensors.roll = trueAngles.roll;
      this.sensors.yaw = trueAngles.yaw;
      return;
    }

    // Realistic MEMS IMU + Barometer + Optical/GPS fused noise levels
    const vib = 0.5 + 0.5 * (this.motorOmega[0] / DRONE_SPECS.maxOmegaNom);
    this.sensors.altitude = Math.max(0, trueAlt + gaussianRand() * 0.035);
    this.sensors.velocity.set(
      this.velocity.x + gaussianRand() * 0.025,
      this.velocity.y + gaussianRand() * 0.03,
      this.velocity.z + gaussianRand() * 0.025
    );
    this.sensors.angularVelocity.set(
      this.angularVelocity.x + this.sensors.gyroBias.x + gaussianRand() * 0.008 * vib,
      this.angularVelocity.y + this.sensors.gyroBias.y + gaussianRand() * 0.008 * vib,
      this.angularVelocity.z + this.sensors.gyroBias.z + gaussianRand() * 0.008 * vib
    );
    this.sensors.pitch = trueAngles.pitch + gaussianRand() * 0.0025;
    this.sensors.roll = trueAngles.roll + gaussianRand() * 0.0025;
    this.sensors.yaw = trueAngles.yaw + gaussianRand() * 0.003;
  }

  resolveCollisions(dt) {
    const minY = DRONE_SPECS.skidHeight;
    const upWorld = new THREE.Vector3(0, 1, 0).applyQuaternion(this.quaternion);

    if (this.position.y <= minY) {
      const impactSpeed = -this.velocity.y;
      const isTiltedBadly = upWorld.y < 0.35;

      if (impactSpeed > 7.5 || (isTiltedBadly && this.velocity.length() > 2.2)) {
        this.crashed = true;
      }

      this.position.y = minY;
      if (this.velocity.y < 0) {
        this.velocity.y = impactSpeed > 1.2 ? impactSpeed * 0.14 : 0;
      }

      const friction = Math.exp(-8.5 * dt);
      this.velocity.x *= friction;
      this.velocity.z *= friction;

      if (!this.crashed) {
        const euler = new THREE.Euler().setFromQuaternion(this.quaternion, 'YXZ');
        euler.x *= Math.exp(-10 * dt);
        euler.z *= Math.exp(-10 * dt);
        this.quaternion.setFromEuler(euler);
        this.angularVelocity.multiplyScalar(Math.exp(-12 * dt));
      } else {
        this.angularVelocity.multiplyScalar(Math.exp(-5 * dt));
      }
      this.isGrounded = true;
    } else {
      this.isGrounded = false;
    }

    const droneRadius = 0.32;
    for (let i = 0; i < this.obstacles.length; i++) {
      const obs = this.obstacles[i];
      if (obs.type === 'box') {
        const minX = obs.x - obs.w / 2 - droneRadius;
        const maxX = obs.x + obs.w / 2 + droneRadius;
        const minZ = obs.z - obs.d / 2 - droneRadius;
        const maxZ = obs.z + obs.d / 2 + droneRadius;
        const maxY = obs.h + droneRadius * 0.6;

        if (
          this.position.x > minX &&
          this.position.x < maxX &&
          this.position.z > minZ &&
          this.position.z < maxZ &&
          this.position.y < maxY
        ) {
          const dx1 = this.position.x - minX;
          const dx2 = maxX - this.position.x;
          const dz1 = this.position.z - minZ;
          const dz2 = maxZ - this.position.z;
          const dyTop = maxY - this.position.y;

          const minPen = Math.min(dx1, dx2, dz1, dz2, dyTop);
          const speed = this.velocity.length();

          if (minPen === dyTop && this.velocity.y <= 1.0) {
            this.position.y = maxY;
            if (this.velocity.y < 0) this.velocity.y = 0;
            this.velocity.x *= Math.exp(-8 * dt);
            this.velocity.z *= Math.exp(-8 * dt);
            this.isGrounded = true;
          } else {
            if (speed > 7.0) this.crashed = true;
            if (minPen === dx1) {
              this.position.x = minX;
              this.velocity.x = -Math.abs(this.velocity.x) * 0.35;
            } else if (minPen === dx2) {
              this.position.x = maxX;
              this.velocity.x = Math.abs(this.velocity.x) * 0.35;
            } else if (minPen === dz1) {
              this.position.z = minZ;
              this.velocity.z = -Math.abs(this.velocity.z) * 0.35;
            } else {
              this.position.z = maxZ;
              this.velocity.z = Math.abs(this.velocity.z) * 0.35;
            }
          }
        }
      }
    }

    const maxRange = 220;
    if (Math.abs(this.position.x) > maxRange) {
      this.position.x = Math.sign(this.position.x) * maxRange;
      this.velocity.x *= -0.3;
    }
    if (Math.abs(this.position.z) > maxRange) {
      this.position.z = Math.sign(this.position.z) * maxRange;
      this.velocity.z *= -0.3;
    }
    if (this.position.y > 160) {
      this.position.y = 160;
      if (this.velocity.y > 0) this.velocity.y = 0;
    }
  }

  getEulerAngles() {
    const euler = new THREE.Euler().setFromQuaternion(this.quaternion, 'YXZ');
    return {
      yaw: euler.y,
      pitch: euler.x,
      roll: -euler.z,
    };
  }
}
