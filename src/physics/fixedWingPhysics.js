import * as THREE from 'three';

/**
 * High-Fidelity 6-DOF Fixed-Wing UAV Aerodynamics Engine (MALE UAV by default)
 * Models an MQ-9-class high-aspect-ratio long-endurance pusher-propeller UAV
 * scaled cleanly for the UAV Proving Ground (6.4m wingspan, 48kg base mass).
 *
 * Coordinate System (Three.js Right-Handed Y-Up):
 *   +X: Right wing (starboard)
 *   +Y: Up
 *   -Z: Nose (forward)
 *
 * Physics features:
 *  - RK4 240Hz 6-DOF rigid body integration (quaternion attitude, Newton-Euler)
 *  - Realistic airfoil Lift/Drag polars vs Angle of Attack (AoA) with Stall drop-off
 *  - Induced drag with Wing Ground Effect near runway
 *  - Static longitudinal/lateral/directional stability (Cm_alpha, Cl_beta, Cn_beta)
 *  - Dynamic pressure (0.5 * rho * V^2) scaling on control surfaces (Ailerons, V-Tail Ruddervators)
 *  - Pusher turboprop thrust with airspeed lapse, spool lag, and prop torque
 *  - ISA atmosphere density, wind gusts, building wake turbulence, payload & CoG shift
 *  - Tricycle landing gear with ground roll friction, lateral tire grip, and nosewheel steering
 */

export const FIXED_WING_SPECS = {
  baseMass: 48.0,            // kg
  gravity: 9.80665,          // m/s^2
  wingspan: 6.4,             // m (high aspect ratio MALE wing)
  wingArea: 2.48,            // m^2 (AR = 16.5!)
  meanChord: 0.39,           // m
  gearHeight: 0.56,          // m from CoM to bottom of landing gear tires
  // Base inertia tensor (kg*m^2)
  baseIxx: 16.0,             // Pitch
  baseIyy: 32.0,             // Yaw
  baseIzz: 24.0,             // Roll (wide wingspan -> higher roll inertia)
  // Airfoil aerodynamics (high-efficiency MALE wing)
  cL0: 0.28,                 // Zero-AoA camber lift
  cLAlpha: 5.35,             // Lift slope (per rad)
  stallAngleRad: (15.0 * Math.PI) / 180,
  cD0: 0.028,                // Clean parasitic drag
  oswaldE: 0.85,             // High-aspect-ratio Oswald efficiency
  // Stability derivatives
  cM0: 0.015,                // Trim pitching moment
  cMAlpha: -0.95,            // Static longitudinal pitch stability
  cMq: -14.0,                // Pitch damping
  cLBeta: -0.14,             // Dihedral roll stability
  cLp: -0.62,                // Roll damping
  cNBeta: 0.16,              // V-tail + ventral fin weathercock stability
  cNr: -0.26,                // Yaw damping
  cYBeta: -0.45,             // Fuselage/tail sideforce
  // Control surface effectiveness
  cLDeltaA: 0.24,            // Aileron roll authority
  cMDeltaE: 0.92,            // Elevator pitch authority
  cNDeltaR: 0.16,            // Rudder yaw authority
  // Pusher Turboprop Propulsion
  maxStaticThrustN: 265.0,   // N (~0.56 TWR empty)
  maxPropRPM: 2400,          // Pusher prop RPM
  engineTau: 0.42,           // Turboprop spool lag (s)
  fuelCapacityKg: 14.0,      // Jet-A fuel load
  thrustLapseV: 42.0,        // Airspeed at which propeller thrust has halved (m/s)
  // Airframe-dependent settings that other fixed-wing types override (see airframes.js)
  energy: 'FUEL',            // 'FUEL' | 'BATTERY'
  retractableGear: true,
  gearDrag: 0.018,
  rollingFriction: 0.025,
  payloadScale: 20,          // kg per unit of the 0..1.4 payload slider
  catapult: null,            // { accel, length, angleDeg, height } for rail-launched types
  runwayZ: 78,               // parked position on the runway centreline
  // Autopilot numbers (m/s, m)
  vRotate: 18.0,
  vMin: 18.0,
  vCruise: 28.0,
  vMax: 44.0,
  vLand: 19.5,
  landPitchDeg: -4.5,
  patternAlt: 0,             // > 0: spiral down to this height before the final approach
  flare: { alt: 3.0, cutAlt: 2.2, pitchDeg: 5.5 },
  cruiseThrottle: 0.24,
  cruiseAltitude: 28.0,
  loiterRadius: 90.0,
  gain: { pitch: 1, roll: 1 }, // attitude-PID scale relative to the MALE airframe
};

function gaussianRand() {
  return (Math.random() + Math.random() + Math.random() - 1.5) * 1.1547;
}

export class FixedWingPhysics {
  /** @param {typeof FIXED_WING_SPECS} spec airframe description */
  constructor(spec = FIXED_WING_SPECS) {
    this.spec = spec;
    this.aspectRatio = (spec.wingspan * spec.wingspan) / spec.wingArea;
    this.railTravel = null; // metres travelled on the launch rail, null = not on the rail
    this.type = 'FIXED_WING';
    // Spawn on the Asphalt Runway (X = -15, Z = +55, facing North -Z)
    this.position = new THREE.Vector3(-15, this.spec.gearHeight, 55);
    this.velocity = new THREE.Vector3(0, 0, 0);
    this.quaternion = new THREE.Quaternion(0, 0, 0, 1);
    this.angularVelocity = new THREE.Vector3(0, 0, 0);

    // Control surface deflections [-1..+1] (smoothed by servo actuators)
    this.aileron = 0;   // +1 = roll right
    this.elevator = 0;  // +1 = pitch up
    this.rudder = 0;    // +1 = yaw right
    this.flaps = 0;     // 0..1
    this.throttleActual = 0; // 0..1 after engine spool lag
    this.propRPM = 0;
    this.engineHealth = 1.0; // 0..1 fault injection
    this.engineTempC = this.restTempC; // EGT or motor winding, °C

    // Fuel / Energy (0..1)
    this.fuelLevel = 1.0;
    this.fuelUsedKg = 0;
    this.fuelFlowKgh = 0;
    this.powerW = 0;             // Electrical power, battery types only
    this.energyUsedWh = 0;

    // Testbed configurable parameters
    this.payloadMass = 0.0;      // 0..25 kg (scaled from slider)
    this.cogOffsetX = 0.0;
    this.cogOffsetZ = 0.0;
    this.fieldElevationM = 450;
    this.ambientTempC = 22.0;
    this.windSpeed = 2.5;
    this.windDirDeg = 45;
    this.turbulence = 0.35;
    this.gustPulseTimer = 0;
    this.gustPulsePeak = 0;
    this.sensorNoiseEnabled = true;

    this.totalMass = this.spec.baseMass;
    this.Ixx = this.spec.baseIxx;
    this.Iyy = this.spec.baseIyy;
    this.Izz = this.spec.baseIzz;
    this.recomputeMassProperties();

    // Aerodynamic telemetry outputs
    this.simTime = 0;
    this.airDensity = 1.16;
    this.airspeed = 0;           // True Airspeed (m/s)
    this.aoaDeg = 0;             // Angle of attack (deg)
    this.sideslipDeg = 0;        // Sideslip beta (deg)
    this.liftN = 0;
    this.dragN = 0;
    this.thrustN = 0;
    this.liftToDrag = 0;
    this.groundEffectFactor = 1.0;
    this.isStalling = false;
    this.gearDeployed = 1.0;     // 1 = down, 0 = retracted
    this.inBuildingWake = false;
    this.currentWindVec = new THREE.Vector3();
    this.lastLiftVec = new THREE.Vector3();
    this.lastDragVec = new THREE.Vector3();
    this.lastThrustVec = new THREE.Vector3();
    this.isGrounded = true;
    this.crashed = false;
    this.armed = true;

    this.obstacles = [];

    this.sensors = {
      altitude: 0,
      airspeed: 0,
      velocity: new THREE.Vector3(),
      angularVelocity: new THREE.Vector3(),
      pitch: 0,
      roll: 0,
      yaw: 0,
      gyroBias: new THREE.Vector3(0.002, -0.0015, 0.002),
    };
  }

  /** A turboprop keeps turning at idle; an electric motor stops. */
  get idleRPM() {
    return this.spec.energy === 'BATTERY' ? 0 : 420;
  }

  get restTempC() {
    return this.spec.energy === 'BATTERY' ? (this.ambientTempC ?? 22) : 320;
  }

  /** Height of the CoM above the ground when parked. */
  get groundClearance() {
    return this.spec.gearHeight;
  }

  recomputeMassProperties() {
    this.totalMass = this.spec.baseMass + this.payloadMass;
    const mScale = this.totalMass / this.spec.baseMass;
    this.Ixx = this.spec.baseIxx * mScale;
    this.Iyy = this.spec.baseIyy * mScale;
    this.Izz = this.spec.baseIzz * mScale;
  }

  setPayload(massKg, cogX = this.cogOffsetX, cogZ = this.cogOffsetZ) {
    // Slider 0..1.4 is scaled to what the airframe can carry (28 kg for the MALE UAV)
    this.payloadMass = Math.max(0, Math.min(1.4, massKg)) * this.spec.payloadScale;
    this.cogOffsetX = cogX;
    this.cogOffsetZ = cogZ;
    this.recomputeMassProperties();
  }

  triggerGustPulse(peakSpeed = 12.0, duration = 2.8) {
    this.gustPulsePeak = peakSpeed;
    this.gustPulseTimer = duration;
  }

  /**
   * Reset on runway (ground) or airborne cruise launch!
   */
  reset(airborne = false) {
    this.crashed = false;
    this.armed = true;
    this.isStalling = false;
    this.aileron = 0;
    this.elevator = 0;
    this.rudder = 0;
    this.angularVelocity.set(0, 0, 0);
    this.quaternion.set(0, 0, 0, 1); // Heading North (-Z)

    this.railTravel = null;

    if (airborne) {
      // Start in smooth cruise over the proving ground
      this.position.set(-15, this.spec.cruiseAltitude - 2, 55);
      this.velocity.set(0, 0, -this.spec.vCruise);
      this.throttleActual = 0.42;
      this.propRPM = this.spec.maxPropRPM * 0.65;
      this.gearDeployed = this.spec.retractableGear ? 0.0 : 1.0;
      this.isGrounded = false;
    } else {
      // Aligned at the South threshold of the Asphalt Runway facing North (-Z)
      this.position.set(-15, this.spec.gearHeight, this.spec.runwayZ);
      this.velocity.set(0, 0, 0);
      this.throttleActual = 0.0;
      this.propRPM = this.idleRPM;
      this.gearDeployed = 1.0;
      this.isGrounded = true;
      if (this.spec.catapult) this.mountOnRail();
    }
  }

  /** A landed aircraft goes back to its catapult or, when it stopped off the runway, to the threshold. */
  prepareTakeoff() {
    if (!this.isGrounded || this.railTravel !== null || this.velocity.lengthSq() > 4) return;
    const onRunway = Math.abs(this.position.x + 15) < 4 && this.position.z > 20 && this.position.z < 90;
    if (this.spec.catapult || !onRunway) this.reset(false);
  }

  mountOnRail() {
    this.railTravel = 0;
    this.placeOnRail();
  }

  placeOnRail() {
    const { angleDeg, height } = this.spec.catapult;
    const a = (angleDeg * Math.PI) / 180;
    this.quaternion.setFromAxisAngle(new THREE.Vector3(1, 0, 0), a);
    this.position.set(
      -15,
      height + this.railTravel * Math.sin(a),
      this.spec.runwayZ - this.railTravel * Math.cos(a)
    );
  }

  /** Bungee catapult: the rail fixes the attitude, only the speed along it changes. */
  stepRail(dt) {
    const { accel, length } = this.spec.catapult;
    const speed = this.velocity.length();
    const a = speed > 0 || this.throttleActual > 0.6 ? accel : 0;
    this.railTravel += speed * dt + 0.5 * a * dt * dt;
    this.placeOnRail();
    this.velocity.set(0, 0, -(speed + a * dt)).applyQuaternion(this.quaternion);
    this.angularVelocity.set(0, 0, 0);
    if (this.railTravel >= length) this.railTravel = null;
  }

  refuel() {
    this.fuelLevel = 1.0;
    this.fuelUsedKg = 0;
    this.energyUsedWh = 0;
    this.engineHealth = 1.0;
    this.engineTempC = this.restTempC;
  }

  setObstacles(obstacles) {
    this.obstacles = obstacles;
  }

  computeAirDensity(aglAltitude) {
    const hTotal = Math.max(0, this.fieldElevationM + aglAltitude);
    const tempK = Math.max(220, this.ambientTempC + 273.15 - 0.0065 * aglAltitude);
    const pressurePa = 101325 * Math.pow(1 - 2.25577e-5 * hTotal, 5.25588);
    return pressurePa / (287.058 * tempK);
  }

  computeWind(pos, t, outVec) {
    const rad = (this.windDirDeg * Math.PI) / 180;
    const dirX = Math.sin(rad);
    const dirZ = -Math.cos(rad);

    let pulseExtra = 0;
    if (this.gustPulseTimer > 0) {
      pulseExtra = this.gustPulsePeak * Math.sin(Math.min(1, this.gustPulseTimer / 2.8) * Math.PI);
    }

    const baseSpd = this.windSpeed + pulseExtra;
    if (baseSpd <= 0.01) {
      outVec.set(0, 0, 0);
      this.inBuildingWake = false;
      return outVec;
    }

    const heightScale = Math.min(1.15, 0.55 + 0.5 * Math.pow(Math.max(0.2, pos.y) / 15.0, 0.2));

    // Check building wind-wake shadow turbulence when flying low downwind of structures
    let wakeMult = 1.0;
    let wakeTurb = 0.0;
    this.inBuildingWake = false;
    for (let i = 0; i < this.obstacles.length; i++) {
      const b = this.obstacles[i];
      if (b.type !== 'box' || pos.y > b.h + 3.0) continue;
      const rx = pos.x - b.x;
      const rz = pos.z - b.z;
      const alongWind = rx * dirX + rz * dirZ;
      const crossWind = Math.abs(-rx * dirZ + rz * dirX);
      const halfSpan = Math.max(b.w, b.d) * 0.65;
      if (alongWind > 0 && alongWind < 28 && crossWind < halfSpan + 2.5) {
        this.inBuildingWake = true;
        wakeMult = 0.58;
        wakeTurb = 0.75 * (1 - alongWind / 28);
        break;
      }
    }

    const effTurb = this.turbulence + wakeTurb;
    const gust =
      1.0 +
      effTurb *
        (0.28 * Math.sin(t * 0.65 + pos.x * 0.04) +
          0.18 * Math.sin(t * 1.45 + pos.z * 0.05 + 1.2));

    const speed = Math.max(0, baseSpd * heightScale * wakeMult * gust);
    const crossGust = baseSpd * effTurb * 0.16 * Math.sin(t * 1.1 + pos.x * 0.04);
    const vertGust = baseSpd * effTurb * (0.08 + wakeTurb * 0.2) * Math.sin(t * 1.7 + pos.z * 0.05);

    outVec.set(dirX * speed - dirZ * crossGust, vertGust, dirZ * speed + dirX * crossGust);
    return outVec;
  }

  /**
   * Airfoil Lift & Drag Polars with realistic Stall and Ground Effect
   */
  computeAeroCoefficients(alpha, alt) {
    const absA = Math.abs(alpha);
    const stallA = this.spec.stallAngleRad;
    const flapLift = this.flaps * 0.42;
    const flapDrag = this.flaps * 0.035;

    // Linear wing lift before stall
    const cLLinear = this.spec.cL0 + this.spec.cLAlpha * alpha + flapLift;
    // Post-stall flat-plate approximation: 1.05 * sin(2*alpha)
    const cLPost = 1.05 * Math.sin(2 * alpha);

    // Smooth sigmoid blend across stall angle (~15 deg)
    const blend = 1 / (1 + Math.exp(-(absA - stallA) / 0.045));
    const cL = cLLinear * (1 - blend) + cLPost * blend;

    // Wing Ground Effect reduces induced drag when altitude < wingspan
    const hOverB = Math.max(0.06, alt / this.spec.wingspan);
    const geDragReduction =
      hOverB < 1.0 ? (16 * hOverB * hOverB) / (1 + 16 * hOverB * hOverB) : 1.0;

    const cDInduced = ((cL * cL) / (Math.PI * this.spec.oswaldE * this.aspectRatio)) * geDragReduction;
    const cDStall = blend * (0.95 * Math.sin(alpha) * Math.sin(alpha));
    const gearDrag = this.gearDeployed * this.spec.gearDrag;
    const cD = this.spec.cD0 + cDInduced + cDStall + flapDrag + gearDrag;

    return {
      cL,
      cD,
      stallFactor: blend,
      geBonus: 1 / Math.max(0.65, geDragReduction),
    };
  }

  evaluateDerivatives(pos, vel, quat, omega, dtTime) {
    const m = this.totalMass;
    const alt = Math.max(0, pos.y - this.spec.gearHeight);
    const rho = this.computeAirDensity(alt);
    const rhoRatio = rho / 1.225;

    const wind = this.computeWind(pos, dtTime, new THREE.Vector3());
    const vRelWorld = vel.clone().sub(wind);
    const qInv = quat.clone().invert();
    const vBody = vRelWorld.clone().applyQuaternion(qInv);

    // Forward speed is -vBody.z
    const vFwd = -vBody.z;
    const vAir = vBody.length();
    const qDyn = 0.5 * rho * vAir * vAir;

    // Angle of attack (alpha > 0 when air hits underside of wing, i.e., vBody.y < 0)
    const alpha = vAir > 1.5 ? Math.atan2(-vBody.y, Math.max(1.0, vFwd)) : 0;
    // Sideslip angle (beta > 0 when moving right into wind, vBody.x > 0)
    const beta = vAir > 1.5 ? Math.atan2(vBody.x, Math.max(1.0, vFwd)) : 0;

    const aero = this.computeAeroCoefficients(alpha, alt);
    const S = this.spec.wingArea;
    const b = this.spec.wingspan;
    const cBar = this.spec.meanChord;

    // Lift (perpendicular to relative wind in X-Z symmetry plane) and Drag (opposing vBody)
    const liftMag = qDyn * S * aero.cL;
    const dragMag = qDyn * S * aero.cD;
    const sideMag = qDyn * S * this.spec.cYBeta * beta;

    // Convert Lift (perpendicular to airflow) & Drag (strictly opposing vBody) into body frame!
    // Oncoming airflow unit vector in Y-Z plane: (0, +sinA, +cosA)
    // Lift unit vector (90 deg upward from airflow): (0, +cosA, -sinA)
    const cosA = Math.cos(alpha);
    const sinA = Math.sin(alpha);
    const dragX = vAir > 0.2 ? (-vBody.x / vAir) * dragMag : 0;
    const dragY = dragMag * sinA;
    const dragZ = dragMag * cosA;

    const fAeroBody = new THREE.Vector3(
      sideMag + dragX,
      liftMag * cosA + dragY,
      dragZ - liftMag * sinA
    );

    // Pusher Turboprop Thrust along -Z (forward) with realistic momentum-power airspeed lapse
    const canRun = this.armed && !this.crashed && this.fuelLevel > 0.001;
    const lapse = 1.0 / (1.0 + Math.max(0, vFwd) / this.spec.thrustLapseV);
    const thrustMag = canRun
      ? this.spec.maxStaticThrustN * rhoRatio * lapse * this.engineHealth * this.throttleActual
      : 0;
    const fThrustBody = new THREE.Vector3(0, 0, -thrustMag);

    const fLiftWorld = new THREE.Vector3(0, liftMag * cosA, -liftMag * sinA).applyQuaternion(quat);
    const fDragWorld = new THREE.Vector3(dragX, dragY, dragZ).applyQuaternion(quat);
    const fThrustWorld = fThrustBody.clone().applyQuaternion(quat);

    const fTotalWorld = fAeroBody.clone().add(fThrustBody).applyQuaternion(quat);
    const accel = new THREE.Vector3(
      fTotalWorld.x / m,
      fTotalWorld.y / m - this.spec.gravity,
      fTotalWorld.z / m
    );

    // --- AERODYNAMIC MOMENTS (Body Frame) ---
    // Dimensionless angular rates (p = -omega.z roll right, q = omega.x pitch up, r = -omega.y yaw right)
    const vSafe = Math.max(6.0, vAir);
    const pHat = (-omega.z * b) / (2 * vSafe);
    const qHat = (omega.x * cBar) / (2 * vSafe);
    const rHat = (-omega.y * b) / (2 * vSafe);

    // CoG Z shift directly alters longitudinal pitch stability! (+cogOffsetZ = tail-heavy = destabilizing)
    const cogPitchMoment = this.cogOffsetZ * liftMag;
    const cogRollMoment = -this.cogOffsetX * liftMag;

    // Stall nose-drop restoring moment (safe aerospace wing design pitches nose down slightly at stall)
    const stallNoseDrop = aero.stallFactor > 0.25 ? -0.45 * aero.stallFactor : 0;

    // Pitch moment (+tauX = nose UP)
    const cM =
      this.spec.cM0 +
      this.spec.cMAlpha * alpha +
      this.spec.cMq * qHat +
      this.spec.cMDeltaE * this.elevator +
      stallNoseDrop;
    const tauX = qDyn * S * cBar * cM + cogPitchMoment;

    // Roll moment (aviation +Cl = roll RIGHT -> in Three.js roll RIGHT is -tauZ!)
    const cRoll =
      this.spec.cLBeta * beta +
      this.spec.cLp * pHat +
      this.spec.cLDeltaA * this.aileron;
    // Slight wing-drop buffeting during deep stall + realistic pusher prop reaction roll torque
    const stallRollBuffet =
      aero.stallFactor > 0.35 ? 0.08 * aero.stallFactor * Math.sin(dtTime * 9.5) : 0;
    const propReactionTorque = 0.018 * thrustMag; // Subtle counter-rotation roll torque from rear pusher prop
    const tauZ = -(qDyn * S * b * (cRoll + stallRollBuffet)) + cogRollMoment + propReactionTorque;

    // Yaw moment (aviation +Cn = yaw RIGHT -> in Three.js yaw RIGHT is -tauY!)
    const cYaw =
      this.spec.cNBeta * beta +
      this.spec.cNr * rHat +
      this.spec.cNDeltaR * this.rudder;
    const tauY = -(qDyn * S * b * cYaw);

    // Add gentle aerodynamic damping at near-zero airspeed (ground stability)
    const dampX = -0.05 * this.spec.baseIxx * omega.x;
    const dampY = -0.0375 * this.spec.baseIyy * omega.y;
    const dampZ = (-1 / 24) * this.spec.baseIzz * omega.z;

    const IwX = this.Ixx * omega.x;
    const IwY = this.Iyy * omega.y;
    const IwZ = this.Izz * omega.z;

    const corX = omega.y * IwZ - omega.z * IwY;
    const corY = omega.z * IwX - omega.x * IwZ;
    const corZ = omega.x * IwY - omega.y * IwX;

    const alphaDot = new THREE.Vector3(
      (tauX + dampX - corX) / this.Ixx,
      (tauY + dampY - corY) / this.Iyy,
      (tauZ + dampZ - corZ) / this.Izz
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
      dOmega: alphaDot,
      meta: {
        rho,
        vAir,
        alpha,
        beta,
        liftMag,
        dragMag,
        thrustMag,
        stallFactor: aero.stallFactor,
        geBonus: aero.geBonus,
        wind,
        fLiftWorld,
        fDragWorld,
        fThrustWorld,
      },
    };
  }

  /**
   * @param {number} dt
   * @param {object} cmd - { throttle: [0..1], aileron: [-1..1], elevator: [-1..1], rudder: [-1..1], flaps: [0..1] }
   */
  step(dt, cmd) {
    this.simTime += dt;
    if (this.gustPulseTimer > 0) {
      this.gustPulseTimer = Math.max(0, this.gustPulseTimer - dt);
    }

    // Servo actuator & turboprop spool dynamics
    const servoRate = Math.min(1.0, dt * 16);
    this.aileron += (Math.max(-1, Math.min(1, cmd.aileron)) - this.aileron) * servoRate;
    this.elevator += (Math.max(-1, Math.min(1, cmd.elevator)) - this.elevator) * servoRate;
    this.rudder += (Math.max(-1, Math.min(1, cmd.rudder)) - this.rudder) * servoRate;
    this.flaps += (Math.max(0, Math.min(1, cmd.flaps ?? 0)) - this.flaps) * Math.min(1, dt * 3);

    const canRun = this.armed && !this.crashed && this.fuelLevel > 0.001 && this.engineHealth > 0.05;
    const tgtThr = canRun ? Math.max(0, Math.min(1, cmd.throttle)) : 0;
    const engLag = Math.min(1.0, dt / this.spec.engineTau);
    this.throttleActual += (tgtThr - this.throttleActual) * engLag;

    // Pusher propeller RPM & Turboprop EGT temperature
    const targetRPM = canRun
      ? (this.idleRPM + this.throttleActual * (this.spec.maxPropRPM - this.idleRPM)) * Math.sqrt(this.engineHealth)
      : 0;
    this.propRPM += (targetRPM - this.propRPM) * Math.min(1, dt * 4.5);

    const targetEgt = !canRun
      ? this.ambientTempC
      : this.spec.energy === 'BATTERY'
        ? this.ambientTempC + 6 + this.throttleActual * 48 // brushless motor
        : 310 + this.throttleActual * 440;
    this.engineTempC += (targetEgt - this.engineTempC) * Math.min(1, dt * 0.6);

    this.consumeEnergy(dt, canRun);

    // Retractable landing gear logic (auto retracts > 7m AGL, deploys < 6m AGL)
    const aglPre = Math.max(0, this.position.y - this.spec.gearHeight);
    const tgtGear = this.spec.retractableGear && aglPre > 7.5 && this.airspeed > 18 ? 0.0 : 1.0;
    this.gearDeployed += (tgtGear - this.gearDeployed) * Math.min(1, dt * 1.4);

    const onRail = this.railTravel !== null;

    // RK4 Integration
    const k1 = this.evaluateDerivatives(
      this.position,
      this.velocity,
      this.quaternion,
      this.angularVelocity,
      this.simTime
    );

    if (onRail) {
      this.stepRail(dt);
      this.recordTelemetry(k1.meta);
      this.isGrounded = true;
      this.isStalling = false;
      this.updateSensors();
      return;
    }

    const p2 = this.position.clone().addScaledVector(k1.dPos, 0.5 * dt);
    const v2 = this.velocity.clone().addScaledVector(k1.dVel, 0.5 * dt);
    const q2 = new THREE.Quaternion(
      this.quaternion.x + k1.dQuat.x * 0.5 * dt,
      this.quaternion.y + k1.dQuat.y * 0.5 * dt,
      this.quaternion.z + k1.dQuat.z * 0.5 * dt,
      this.quaternion.w + k1.dQuat.w * 0.5 * dt
    ).normalize();
    const w2 = this.angularVelocity.clone().addScaledVector(k1.dOmega, 0.5 * dt);
    const k2 = this.evaluateDerivatives(p2, v2, q2, w2, this.simTime + 0.5 * dt);

    const p3 = this.position.clone().addScaledVector(k2.dPos, 0.5 * dt);
    const v3 = this.velocity.clone().addScaledVector(k2.dVel, 0.5 * dt);
    const q3 = new THREE.Quaternion(
      this.quaternion.x + k2.dQuat.x * 0.5 * dt,
      this.quaternion.y + k2.dQuat.y * 0.5 * dt,
      this.quaternion.z + k2.dQuat.z * 0.5 * dt,
      this.quaternion.w + k2.dQuat.w * 0.5 * dt
    ).normalize();
    const w3 = this.angularVelocity.clone().addScaledVector(k2.dOmega, 0.5 * dt);
    const k3 = this.evaluateDerivatives(p3, v3, q3, w3, this.simTime + 0.5 * dt);

    const p4 = this.position.clone().addScaledVector(k3.dPos, dt);
    const v4 = this.velocity.clone().addScaledVector(k3.dVel, dt);
    const q4 = new THREE.Quaternion(
      this.quaternion.x + k3.dQuat.x * dt,
      this.quaternion.y + k3.dQuat.y * dt,
      this.quaternion.z + k3.dQuat.z * dt,
      this.quaternion.w + k3.dQuat.w * dt
    ).normalize();
    const w4 = this.angularVelocity.clone().addScaledVector(k3.dOmega, dt);
    const k4 = this.evaluateDerivatives(p4, v4, q4, w4, this.simTime + dt);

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

    this.recordTelemetry(k1.meta);
    this.resolveGroundAndObstacles(dt);
    this.updateSensors();
  }

  /** Fuel burn, or electrical power from actuator-disc theory for battery types. */
  consumeEnergy(dt, canRun) {
    if (this.spec.energy === 'BATTERY') {
      this.powerW = canRun ? 14 + this.propellerPowerW(this.thrustN, this.airspeed) : 0;
      const dWh = (this.powerW * dt) / 3600;
      this.energyUsedWh += dWh;
      this.fuelLevel = Math.max(0, this.fuelLevel - dWh / this.spec.batteryWh);
      return;
    }
    // kg/hr -> kg per dt
    this.fuelFlowKgh = canRun ? 0.6 + this.throttleActual * 4.8 : 0;
    const dFuel = (this.fuelFlowKgh / 3600) * dt;
    this.fuelUsedKg += dFuel;
    this.fuelLevel = Math.max(0, this.fuelLevel - dFuel / this.spec.fuelCapacityKg);
  }

  /** P = T (V + v_i) / eta with v_i from momentum theory in axial flight. */
  propellerPowerW(thrust, airspeed, radius = this.spec.propRadius, eta = 0.65) {
    if (thrust <= 0) return 0;
    const area = Math.PI * radius * radius;
    const half = airspeed / 2;
    const vi = Math.sqrt(half * half + thrust / (2 * this.airDensity * area)) - half;
    return (thrust * (airspeed + vi)) / eta;
  }

  recordTelemetry(meta) {
    this.airDensity = meta.rho;
    this.airspeed = meta.vAir;
    this.aoaDeg = (meta.alpha * 180) / Math.PI;
    this.sideslipDeg = (meta.beta * 180) / Math.PI;
    this.liftN = meta.liftMag;
    this.dragN = meta.dragMag;
    this.thrustN = meta.thrustMag;
    this.liftToDrag = this.dragN > 0.5 ? this.liftN / this.dragN : 0;
    this.groundEffectFactor = meta.geBonus;
    this.isStalling = !this.isGrounded && this.airspeed > 5 && meta.stallFactor > 0.32;
    this.currentWindVec.copy(meta.wind);
    this.lastLiftVec.copy(meta.fLiftWorld);
    this.lastDragVec.copy(meta.fDragWorld);
    this.lastThrustVec.copy(meta.fThrustWorld);
  }

  resolveGroundAndObstacles(dt) {
    const minY = this.spec.gearHeight;
    const upWorld = new THREE.Vector3(0, 1, 0).applyQuaternion(this.quaternion);

    if (this.position.y <= minY) {
      const impactVy = -this.velocity.y;
      if (impactVy > 6.5 || upWorld.y < 0.45) {
        this.crashed = true;
      }

      this.position.y = minY;
      if (this.velocity.y < 0) {
        this.velocity.y = impactVy > 1.5 ? impactVy * 0.12 : 0;
      }

      // Tricycle landing gear tire physics in aircraft yaw frame
      const euler = new THREE.Euler().setFromQuaternion(this.quaternion, 'YXZ');
      const cosY = Math.cos(euler.y);
      const sinY = Math.sin(euler.y);
      // Forward vector (-sinY, -cosY), Right vector (cosY, -sinY)
      let vFwd = -this.velocity.x * sinY - this.velocity.z * cosY;
      let vRight = this.velocity.x * cosY - this.velocity.z * sinY;

      // Realistic tire rolling resistance proportional to wheel normal load N = max(0, mg - Lift)
      // Asphalt rolling coeff mu_r = 0.025 while rolling, mu_brake = 0.35 when throttle idle!
      const normalLoadN = Math.max(0, this.totalMass * this.spec.gravity - this.liftN);
      const muRoll = this.throttleActual < 0.05 ? 0.35 : this.spec.rollingFriction;
      const decel = (muRoll * normalLoadN) / this.totalMass;
      if (Math.abs(vFwd) > decel * dt) {
        vFwd -= Math.sign(vFwd) * decel * dt;
      } else {
        vFwd = 0;
      }
      // Strong lateral tire grip prevents crosswind sideways skidding on runway
      vRight *= Math.exp(-16.0 * dt);

      this.velocity.x = -vFwd * sinY + vRight * cosY;
      this.velocity.z = -vFwd * cosY - vRight * sinY;

      // Nosewheel steering on runway when rolling
      if (!this.crashed && Math.abs(vFwd) > 0.5) {
        euler.y -= this.rudder * Math.min(1.4, Math.abs(vFwd) * 0.08) * dt;
      }

      // Level wings on ground, allow smooth nose rotation pitch-up up to +14 deg during takeoff!
      if (!this.crashed) {
        euler.z *= Math.exp(-14 * dt);
        if (euler.x < -0.02) euler.x *= Math.exp(-14 * dt);
        if (euler.x > 0.25) euler.x = 0.25;
        this.quaternion.setFromEuler(euler);
        this.angularVelocity.z *= Math.exp(-14 * dt);
        this.angularVelocity.y *= Math.exp(-10 * dt);
      }

      this.isGrounded = true;
    } else {
      this.isGrounded = false;
    }

    // Building / Hangar obstacle collisions
    const halfWingCollision = this.spec.wingspan / 4;
    for (let i = 0; i < this.obstacles.length; i++) {
      const obs = this.obstacles[i];
      if (obs.type !== 'box') continue;
      const minX = obs.x - obs.w / 2 - halfWingCollision;
      const maxX = obs.x + obs.w / 2 + halfWingCollision;
      const minZ = obs.z - obs.d / 2 - halfWingCollision;
      const maxZ = obs.z + obs.d / 2 + halfWingCollision;
      const maxY = obs.h + 0.6;
      if (
        this.position.x > minX &&
        this.position.x < maxX &&
        this.position.z > minZ &&
        this.position.z < maxZ &&
        this.position.y < maxY
      ) {
        this.crashed = true;
        this.velocity.multiplyScalar(0.15);
        break;
      }
    }

    // Soft airspace boundary (±650m for sweeping fixed-wing flights!)
    const maxR = 650;
    if (Math.abs(this.position.x) > maxR) {
      this.position.x = Math.sign(this.position.x) * maxR;
      this.velocity.x *= -0.5;
    }
    if (Math.abs(this.position.z) > maxR) {
      this.position.z = Math.sign(this.position.z) * maxR;
      this.velocity.z *= -0.5;
    }
    if (this.position.y > 320) {
      this.position.y = 320;
      if (this.velocity.y > 0) this.velocity.y = 0;
    }
  }

  updateSensors() {
    const trueAlt = Math.max(0, this.position.y - this.spec.gearHeight);
    const trueAngles = this.getEulerAngles();

    if (!this.sensorNoiseEnabled) {
      this.sensors.altitude = trueAlt;
      this.sensors.airspeed = this.airspeed;
      this.sensors.velocity.copy(this.velocity);
      this.sensors.angularVelocity.copy(this.angularVelocity);
      this.sensors.pitch = trueAngles.pitch;
      this.sensors.roll = trueAngles.roll;
      this.sensors.yaw = trueAngles.yaw;
      return;
    }

    this.sensors.altitude = Math.max(0, trueAlt + gaussianRand() * 0.06);
    this.sensors.airspeed = Math.max(0, this.airspeed + gaussianRand() * 0.08);
    this.sensors.velocity.set(
      this.velocity.x + gaussianRand() * 0.04,
      this.velocity.y + gaussianRand() * 0.04,
      this.velocity.z + gaussianRand() * 0.04
    );
    this.sensors.angularVelocity.set(
      this.angularVelocity.x + this.sensors.gyroBias.x + gaussianRand() * 0.006,
      this.angularVelocity.y + this.sensors.gyroBias.y + gaussianRand() * 0.006,
      this.angularVelocity.z + this.sensors.gyroBias.z + gaussianRand() * 0.006
    );
    this.sensors.pitch = trueAngles.pitch + gaussianRand() * 0.002;
    this.sensors.roll = trueAngles.roll + gaussianRand() * 0.002;
    this.sensors.yaw = trueAngles.yaw + gaussianRand() * 0.003;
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
