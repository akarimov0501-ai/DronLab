import * as THREE from 'three';
import { FIXED_WING_SPECS } from './fixedWingPhysics.js';

/**
 * Fixed-Wing MALE UAV Autopilot & Fly-By-Wire Controller
 * Modes:
 *  - HOVER (AUTO / CRUISE): Auto-takeoff roll, Altitude + Airspeed Hold, Reconnaissance Loiter Orbit
 *  - STABILIZE (FBW-A): Bank/Pitch angle limited fly-by-wire with auto-leveling & stall guard
 *  - ACRO (MANUAL): Direct control surface actuation (Ailerons, V-Tail, Throttle)
 */

export class PID {
  constructor(kp, ki, kd, iLimit = 0.5, outLimit = 1.0) {
    this.kp = kp;
    this.ki = ki;
    this.kd = kd;
    this.iLimit = iLimit;
    this.outLimit = outLimit;
    this.integral = 0;
    this.prevError = 0;
  }

  reset() {
    this.integral = 0;
    this.prevError = 0;
  }

  update(error, dt) {
    this.integral += error * dt;
    this.integral = Math.max(-this.iLimit, Math.min(this.iLimit, this.integral));
    const deriv = dt > 0 ? (error - this.prevError) / dt : 0;
    this.prevError = error;
    const out = this.kp * error + this.ki * this.integral + this.kd * deriv;
    return Math.max(-this.outLimit, Math.min(this.outLimit, out));
  }
}

export class FixedWingController {
  constructor(spec = FIXED_WING_SPECS) {
    this.spec = spec;
    this.mode = 'HOVER'; // 'HOVER' (AUTO) | 'STABILIZE' (FBW-A) | 'ACRO' (MANUAL)
    this.targetAltitude = 30.0;
    this.targetAirspeed = spec.vCruise;
    this.manualThrottle = 0.45;
    this.autoTakeoff = false;
    this.parked = false; // landed in AUTO: stay put
    this.autoLand = false;
    this.loiterActive = false;
    this.loiterRadius = spec.loiterRadius;
    this.loiterCenter = new THREE.Vector3(0, 30, -20);

    // PIDs
    this.pitchPID = new PID(0, 0, 0, 0.35, 1.0);
    this.rollPID = new PID(0, 0, 0, 0.3, 1.0);
    this.yawDamperKp = 0.45;
    this.altToPitchKp = 0.045; // rad per meter altitude error
    this.speedPID = new PID(0.08, 0.025, 0.01, 0.4, 1.0);

    this.resetDefaultPID();

    // Telemetry setpoints for Oscilloscope
    this.targetPitchDeg = 0;
    this.targetRollDeg = 0;
    this.activeTest = null; // null | 'STEP_ALT' | 'STEP_ROLL' | 'SQUARE' (Loiter Orbit)
    this.testTimer = 0;
    this.testBaseAlt = 30;
    this.activeWaypoint = null;
  }

  setPIDGains({ rateKp, rateKi, rateKd, angleKp }) {
    if (rateKp !== undefined) {
      const s = rateKp / 0.18;
      this.pitchPID.kp = 2.4 * s * this.spec.gain.pitch;
      this.rollPID.kp = 2.2 * s * this.spec.gain.roll;
    }
    if (rateKi !== undefined) {
      const s = rateKi / 0.06;
      this.pitchPID.ki = 0.35 * s * this.spec.gain.pitch;
      this.rollPID.ki = 0.2 * s * this.spec.gain.roll;
    }
    if (rateKd !== undefined) {
      const s = rateKd / 0.0045;
      this.pitchPID.kd = 0.25 * s * this.spec.gain.pitch;
      this.rollPID.kd = 0.22 * s * this.spec.gain.roll;
    }
    if (angleKp !== undefined) {
      this.altToPitchKp = 0.045 * (angleKp / 5.2);
    }
  }

  resetDefaultPID() {
    this.setPIDGains({ rateKp: 0.18, rateKi: 0.06, rateKd: 0.0045, angleKp: 5.2 });
  }

  setMode(mode) {
    if (this.mode !== mode) {
      this.mode = mode;
      this.stopTest();
      this.resetIntegrators();
    }
  }

  resetIntegrators() {
    this.pitchPID.reset();
    this.rollPID.reset();
    this.speedPID.reset();
  }

  triggerTakeoff(currentAlt) {
    this.parked = false;
    this.mode = 'HOVER';
    this.stopTest();
    this.autoLand = false;
    this.autoTakeoff = true;
    this.loiterActive = true;
    this.targetAltitude = Math.max(currentAlt + 15, 32.0);
    this.targetAirspeed = this.spec.vCruise + 1;
    this.manualThrottle = 0.65;
    this.resetIntegrators();
  }

  triggerLand() {
    this.mode = 'HOVER';
    this.stopTest();
    this.autoTakeoff = false;
    this.loiterActive = false;
    this.autoLand = true;
    this.onFinal = false;
  }

  startTest(testName, plane) {
    this.mode = 'HOVER';
    this.autoLand = false;
    this.activeTest = testName;
    this.testTimer = 0;
    this.parked = false;

    // If sitting on ground, launch airborne so test maneuver starts immediately
    if (plane.isGrounded && plane.airspeed < this.spec.vMin - 2) {
      plane.reset(true);
    }

    const curAlt = Math.max(20, plane.position.y - this.spec.gearHeight);
    this.testBaseAlt = curAlt;

    if (testName === 'STEP_ALT') {
      this.loiterActive = true;
      this.targetAltitude = curAlt + 15.0;
    } else if (testName === 'STEP_ROLL') {
      this.loiterActive = false;
      this.targetAltitude = curAlt;
    } else if (testName === 'SQUARE') {
      // Autonomous circular reconnaissance loiter orbit over proving ground
      this.loiterActive = true;
      this.targetAltitude = Math.max(28, curAlt);
      this.loiterCenter.set(0, this.targetAltitude, -15);
    }
  }

  /** Circles down over the field first when the airframe asks for it; false = on final approach. */
  _descendInPattern(alt, dt) {
    const { patternAlt } = this.spec;
    if (!patternAlt || this.onFinal) return false;
    if (alt < patternAlt) {
      this.onFinal = true;
      this.loiterActive = false;
      return false;
    }
    this.loiterActive = true;
    this.targetAirspeed = this.spec.vCruise - 1;
    this.targetAltitude = Math.min(alt, Math.max(patternAlt - 3, this.targetAltitude - 2.2 * dt));
    return true;
  }

  stopTest() {
    this.activeTest = null;
    this.activeWaypoint = null;
    this.testTimer = 0;
  }

  /**
   * @param {import('./fixedWingPhysics.js').FixedWingPhysics} plane
   * @param {object} input - { pitch: W(+1)/S(-1), roll: D(+1)/A(-1), yaw: E(+1)/Q(-1), throttle: Space(+1)/Shift(-1) }
   * @param {number} dt
   * @param {string} mode control law to run; the VTOL maps its own modes onto these
   */
  update(plane, input, dt, mode = this.mode) {
    if (!plane.armed || plane.crashed) {
      this.stopTest();
      this.resetIntegrators();
      return { throttle: 0, aileron: 0, elevator: 0, rudder: 0, flaps: 0 };
    }

    // Cancel active test on manual stick override
    if (this.activeTest && (Math.abs(input.pitch) > 0.2 || Math.abs(input.roll) > 0.2)) {
      this.stopTest();
      this.loiterActive = false;
    }

    const alt = plane.sensors.altitude;
    const airspeed = plane.sensors.airspeed;
    const pitch = plane.sensors.pitch;
    const roll = plane.sensors.roll;
    const yaw = plane.sensors.yaw;
    const omega = plane.sensors.angularVelocity;

    // Manual throttle accumulation for STABILIZE / ACRO
    if (Math.abs(input.throttle) > 0.05) {
      this.manualThrottle = Math.max(0, Math.min(1, this.manualThrottle + input.throttle * 0.55 * dt));
    }

    let throttle = this.manualThrottle;
    let aileron = 0;
    let elevator = 0;
    let rudder = 0;
    let flaps = 0;
    let targetPitch = 0;
    let targetRoll = 0;

    if (mode === 'HOVER' && this.parked) {
      // Engine idle until the next takeoff command or a push on the throttle
      throttle = 0;
      if (input.throttle > 0.3) this.parked = false;
    } else if (mode === 'HOVER') {
      // --- AUTO / CRUISE / LOITER MODE ---
      if (this.autoTakeoff && alt < 12.0) {
        // Runway takeoff roll -> rotate at vRotate -> climb at +11.5 deg
        throttle = 0.98;
        flaps = 0.4;
        targetRoll = 0;
        if (airspeed < this.spec.vRotate) {
          targetPitch = (1.5 * Math.PI) / 180;
          // Actively track runway centerline (X = -15, heading North 0 rad)
          const xErr = plane.position.x - (-15.0);
          const desiredHdg = Math.max(-0.18, Math.min(0.18, xErr * 0.06));
          const yawErr = Math.atan2(Math.sin(desiredHdg - yaw), Math.cos(desiredHdg - yaw));
          rudder = Math.max(-0.7, Math.min(0.7, -yawErr * 2.2));
        } else {
          targetPitch = (11.5 * Math.PI) / 180; // Smooth rotation & climbout!
          const yawErr = Math.atan2(Math.sin(0 - yaw), Math.cos(0 - yaw));
          rudder = Math.max(-0.4, Math.min(0.4, -yawErr * 1.2));
        }
        if (alt > 11.5) {
          this.autoTakeoff = false;
        }
      } else if (this.autoLand && !this._descendInPattern(alt, dt)) {
        // Auto-approach & landing flare
        const { flare } = this.spec;
        flaps = 0.8;
        this.targetAirspeed = this.spec.vLand;
        const speedAdj = this.speedPID.update(this.targetAirspeed - airspeed, dt);
        throttle = alt < flare.cutAlt ? 0.0 : Math.max(0.05, Math.min(0.6, this.spec.cruiseThrottle + 0.02 + speedAdj));
        targetPitch = alt < flare.alt ? (flare.pitchDeg * Math.PI) / 180 : (this.spec.landPitchDeg * Math.PI) / 180;
        targetRoll = 0;
        if (plane.isGrounded && (airspeed < 4.0 || plane.velocity.lengthSq() < 0.1)) {
          this.autoLand = false;
          this.parked = true;
          throttle = 0;
        }
      } else {
        // Airborne Cruise / Loiter / Automated Test Maneuvers
        if (Math.abs(input.throttle) > 0.05) {
          this.targetAirspeed = Math.max(
            this.spec.vMin,
            Math.min(this.spec.vMax, this.targetAirspeed + input.throttle * 12 * dt)
          );
        }

        // Automated Test State Machine
        let overrideRoll = null;
        if (this.activeTest) {
          this.testTimer += dt;
          if (this.activeTest === 'STEP_ALT') {
            if (this.testTimer > 7.5 && this.testTimer <= 15.0) {
              this.targetAltitude = this.testBaseAlt;
            } else if (this.testTimer > 15.0) {
              this.stopTest();
            }
          } else if (this.activeTest === 'STEP_ROLL') {
            if (this.testTimer < 2.5) {
              overrideRoll = (25 * Math.PI) / 180;
            } else if (this.testTimer < 5.0) {
              overrideRoll = (-25 * Math.PI) / 180;
            } else if (this.testTimer < 7.0) {
              overrideRoll = 0;
            } else {
              this.stopTest();
            }
          }
        }

        // Manual pilot pitch adjusts target altitude smoothly (S = climb / nose up, W = descend)
        if (Math.abs(input.pitch) > 0.08) {
          this.targetAltitude = Math.max(8, Math.min(240, this.targetAltitude - input.pitch * 12 * dt));
        }

        // Target Roll: Manual stick > Step Test > Autonomous Circular Loiter Orbit!
        if (Math.abs(input.roll) > 0.08) {
          this.loiterActive = false;
          targetRoll = input.roll * ((42 * Math.PI) / 180);
        } else if (overrideRoll !== null) {
          targetRoll = overrideRoll;
        } else if (this.loiterActive && !plane.isGrounded) {
          // Orbit guidance (L1-style circular loiter around proving ground center!)
          const dx = plane.position.x - this.loiterCenter.x;
          const dz = plane.position.z - this.loiterCenter.z;
          const dist = Math.max(1.0, Math.hypot(dx, dz));
          const radialAng = Math.atan2(dx, dz);
          // Desired tangent angle (CCW orbit) + radial correction toward loiterRadius
          const radialErr = dist - this.loiterRadius;
          const leadAngle = Math.atan2(radialErr, 45.0);
          const targetX = this.loiterCenter.x + Math.sin(radialAng - 0.35) * this.loiterRadius;
          const targetZ = this.loiterCenter.z + Math.cos(radialAng - 0.35) * this.loiterRadius;
          this.activeWaypoint = new THREE.Vector3(targetX, this.targetAltitude, targetZ);

          // Desired heading toward tangent lookahead point (Three.js heading: -Z is 0, -X is +pi/2)
          const toX = targetX - plane.position.x;
          const toZ = targetZ - plane.position.z;
          const desiredYaw = Math.atan2(-toX, -toZ);
          let yawErr = desiredYaw - yaw;
          while (yawErr > Math.PI) yawErr -= 2 * Math.PI;
          while (yawErr < -Math.PI) yawErr += 2 * Math.PI;

          // Negative yawErr = need to turn RIGHT (+roll)
          targetRoll = Math.max(
            (-32 * Math.PI) / 180,
            Math.min((32 * Math.PI) / 180, -yawErr * 1.15 + leadAngle * 0.1)
          );
        } else {
          targetRoll = 0;
          this.activeWaypoint = null;
        }

        // Altitude Hold -> Target Pitch (+bank lift compensation)
        const altErr = this.targetAltitude - alt;
        const bankPitchComp = Math.abs(Math.sin(roll)) * 0.08;
        targetPitch = Math.max(
          (-14 * Math.PI) / 180,
          Math.min((14 * Math.PI) / 180, altErr * this.altToPitchKp + 0.025 + bankPitchComp)
        );

        // Stall protection: if airspeed drops near stall, force nose level/down and add power
        if (airspeed < this.spec.vMin && !plane.isGrounded) {
          targetPitch = Math.min(targetPitch, (1.5 * Math.PI) / 180);
        }

        // Autothrottle for target airspeed + climb energy feedforward
        const spdAdj = this.speedPID.update(this.targetAirspeed - airspeed, dt);
        const climbFF = Math.max(-0.15, Math.min(0.38, targetPitch * 1.4));
        throttle = Math.max(0.06, Math.min(1.0, this.spec.cruiseThrottle + spdAdj + climbFF));
      }

      // Inner attitude PIDs -> Control surfaces
      elevator = this.pitchPID.update(targetPitch - pitch, dt);
      aileron = this.rollPID.update(targetRoll - roll, dt);
      // Coordinated turn rudder + yaw damper
      if (!plane.isGrounded) {
        rudder = Math.max(
          -0.6,
          Math.min(0.6, Math.sin(roll) * 0.28 + omega.y * this.yawDamperKp + input.yaw * 0.6)
        );
      }
    } else if (mode === 'STABILIZE') {
      // --- FLY-BY-WIRE ANGLE MODE (FBW-A) ---
      // S (-1) pulls nose UP (+pitch), W (+1) pushes nose DOWN (-pitch)
      targetPitch = -input.pitch * ((24 * Math.PI) / 180);
      targetRoll = input.roll * ((48 * Math.PI) / 180);

      // Automatic stall protection
      if (airspeed < this.spec.vMin - 0.5 && !plane.isGrounded) {
        targetPitch = Math.min(targetPitch, 0.02);
      }

      elevator = this.pitchPID.update(targetPitch - pitch, dt);
      aileron = this.rollPID.update(targetRoll - roll, dt);
      rudder = Math.max(-1, Math.min(1, input.yaw * 0.8 + omega.y * 0.35));
      throttle = this.manualThrottle;
    } else {
      // --- MANUAL / ACRO MODE ---
      elevator = -input.pitch; // S = pull up, W = push down
      aileron = input.roll;
      rudder = input.yaw;
      throttle = this.manualThrottle;
      targetPitch = pitch;
      targetRoll = roll;
    }

    this.targetPitchDeg = (targetPitch * 180) / Math.PI;
    this.targetRollDeg = (targetRoll * 180) / Math.PI;

    return { throttle, aileron, elevator, rudder, flaps };
  }
}
