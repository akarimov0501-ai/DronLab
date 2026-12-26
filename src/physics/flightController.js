import * as THREE from 'three';
import { DRONE_SPECS } from './dronePhysics.js';

/**
 * Cascaded PID Flight Controller with Live Tuning & Automated Testbench Maneuvers
 * Reads from simulated IMU/Baro/GPS sensors (drone.sensors)
 */

export class PID {
  constructor(kp, ki, kd, iLimit = 1.0, outLimit = 1.0) {
    this.kp = kp;
    this.ki = ki;
    this.kd = kd;
    this.iLimit = iLimit;
    this.outLimit = outLimit;
    this.integral = 0;
    this.prevError = 0;
    this.dFiltered = 0;
  }

  reset() {
    this.integral = 0;
    this.prevError = 0;
    this.dFiltered = 0;
  }

  update(error, dt) {
    this.integral += error * dt;
    if (this.integral > this.iLimit) this.integral = this.iLimit;
    if (this.integral < -this.iLimit) this.integral = -this.iLimit;

    const rawD = dt > 0 ? (error - this.prevError) / dt : 0;
    this.dFiltered += (rawD - this.dFiltered) * Math.min(1.0, dt * 35);
    this.prevError = error;

    const out = this.kp * error + this.ki * this.integral + this.kd * this.dFiltered;
    return Math.max(-this.outLimit, Math.min(this.outLimit, out));
  }
}

/** Hover throttle (rotor speed fraction) of the empty aircraft in typical air. */
export function hoverThrottleOf(spec) {
  if (spec.hoverThrottle) return spec.hoverThrottle;
  const perRotor = (spec.baseMass * spec.gravity) / spec.rotors.length;
  return Math.sqrt(perRotor / (spec.kT * 0.95)) / spec.maxOmegaNom;
}

/**
 * How strongly each axis accelerates per unit of mixer command, from geometry and inertia.
 * Dividing the reference quad's figure by it lets one set of PID gains fly every airframe.
 */
function axisAuthority(spec) {
  const dT = (2 * spec.baseMass * spec.gravity) / spec.rotors.length / hoverThrottleOf(spec);
  const mix = buildMixer(spec.rotors);
  const sum = (f) => spec.rotors.reduce((a, r, i) => a + f(r, mix[i]), 0);
  return {
    pitch: (dT * sum((r, m) => -r.z * m.pitch)) / spec.baseIxx,
    roll: (dT * sum((r, m) => r.x * m.roll)) / spec.baseIzz,
    yaw: (dT * (spec.kQ / spec.kT) * spec.rotors.length) / spec.baseIyy,
  };
}

/** Per-rotor weights of the pitch-up / roll-left / yaw-left commands for any rotor layout. */
export function buildMixer(rotors) {
  const maxX = Math.max(...rotors.map((r) => Math.abs(r.x)));
  const maxZ = Math.max(...rotors.map((r) => Math.abs(r.z)));
  return rotors.map((r) => ({ pitch: -r.z / maxZ, roll: r.x / maxX, yaw: r.spin }));
}

// Captured once: the engine lab can later change the quadcopter's motor constants
const REFERENCE_AUTHORITY = axisAuthority(DRONE_SPECS);

/** Rate loop + mixer shared by the multirotors and the lift rotors of the VTOL. */
export class RateLoop {
  constructor(spec) {
    this.mixer = buildMixer(spec.rotors);
    const ref = REFERENCE_AUTHORITY;
    const own = axisAuthority(spec);
    // Bigger rotors spool more slowly, so the loop has to be proportionally calmer
    this.response = Math.min(1.35, DRONE_SPECS.motorTau / spec.motorTau);
    this.scale = {
      pitch: (ref.pitch / own.pitch) * this.response,
      roll: (ref.roll / own.roll) * this.response,
      yaw: (ref.yaw / own.yaw) * this.response,
    };
    this.pitch = new PID(0, 0, 0, 0.42, 0.6);
    this.roll = new PID(0, 0, 0, 0.42, 0.6);
    this.yaw = new PID(0, 0, 0, 0.35, 0.55);
    this.setGains({ rateKp: 0.18, rateKi: 0.06, rateKd: 0.0045 });
    this._apply(this.yaw, this.scale.yaw, { rateKp: 0.32, rateKi: 0.08, rateKd: 0.002 });
  }

  /** Gains are given for the reference quadcopter and rescaled to this airframe. */
  setGains(gains) {
    this._apply(this.pitch, this.scale.pitch, gains);
    this._apply(this.roll, this.scale.roll, gains);
  }

  _apply(pid, scale, { rateKp, rateKi, rateKd }) {
    if (rateKp !== undefined) pid.kp = rateKp * scale;
    if (rateKi !== undefined) pid.ki = rateKi * scale * this.response;
    if (rateKd !== undefined) pid.kd = (rateKd * scale) / this.response;
  }

  reset() {
    this.pitch.reset();
    this.roll.reset();
    this.yaw.reset();
  }

  /** @returns {number[]} rotor commands 0..1 */
  update(throttle, target, omega, dt, minIdle = 0.08) {
    const p = this.pitch.update(target.x - omega.x, dt);
    const r = this.roll.update(target.z - omega.z, dt);
    const y = this.yaw.update(target.y - omega.y, dt);
    const cmds = this.mixer.map((m) => throttle + p * m.pitch + r * m.roll + y * m.yaw);

    // Airmode desaturation: shift all rotors together so attitude authority survives
    const over = Math.max(...cmds) - 1;
    if (over > 0) cmds.forEach((_, i) => (cmds[i] -= over));
    const under = minIdle - Math.min(...cmds);
    if (under > 0) cmds.forEach((_, i) => (cmds[i] += under));
    return cmds.map((c) => Math.max(0, Math.min(1, c)));
  }
}

export class FlightController {
  constructor(spec = DRONE_SPECS) {
    this.spec = spec;
    this.mode = 'HOVER'; // 'HOVER' | 'STABILIZE' | 'ACRO'
    this.targetAltitude = 3.5;
    this.autoTakeoff = false;
    this.autoLand = false;

    // Live-tunable PIDs
    this.rateLoop = new RateLoop(spec);
    this.angleScale = this.rateLoop.response;
    this.angleKp = 5.2 * this.angleScale;

    this.altPID = new PID(1.6, 0.06, 0.22, 0.55, 6.0);

    // Base hover throttle feedforward for the empty aircraft
    this.baseHoverThrottleNorm = hoverThrottleOf(spec);
    const lift = this.baseHoverThrottleNorm / DRONE_SPECS.hoverThrottle;
    this.vzPID = new PID(0.14 * lift, 0.11 * lift, 0.008 * lift, 0.48, 0.55);

    // Exposed setpoints for real-time oscilloscope & blackbox telemetry
    this.lastThrottle = 0;
    this.targetPitchDeg = 0;
    this.targetRollDeg = 0;

    // Automated Test Maneuver State Machine
    this.activeTest = null; // null | 'STEP_ALT' | 'STEP_ROLL' | 'SQUARE' | 'GOTO'
    this.goalYaw = null; // rad, held while GOTO is active
    this.testTimer = 0;
    this.testBaseAlt = 4.0;
    this.waypoints = [];
    this.waypointIdx = 0;
    this.activeWaypoint = null;
  }

  setPIDGains({ rateKp, rateKi, rateKd, angleKp, altKp }) {
    this.rateLoop.setGains({ rateKp, rateKi, rateKd });
    if (angleKp !== undefined) {
      this.angleKp = angleKp * this.angleScale;
    }
    if (altKp !== undefined) {
      this.altPID.kp = altKp;
    }
  }

  resetDefaultPID() {
    this.setPIDGains({
      rateKp: 0.18,
      rateKi: 0.06,
      rateKd: 0.0045,
      angleKp: 5.2,
      altKp: 1.6,
    });
  }

  setMode(mode) {
    if (this.mode !== mode) {
      this.mode = mode;
      this.stopTest();
      this.resetIntegrators();
    }
  }

  resetIntegrators() {
    this.rateLoop.reset();
    this.altPID.reset();
    this.vzPID.reset();
  }

  triggerTakeoff(currentAlt) {
    this.mode = 'HOVER';
    this.stopTest();
    this.autoLand = false;
    this.autoTakeoff = true;
    this.targetAltitude = Math.max(currentAlt + 2.5, 4.0);
    this.resetIntegrators();
  }

  triggerLand() {
    this.mode = 'HOVER';
    this.stopTest();
    this.autoTakeoff = false;
    this.autoLand = true;
    this.landSpot = null;
  }

  startTest(testName, drone) {
    this.mode = 'HOVER';
    this.autoLand = false;
    this.autoTakeoff = false;
    this.activeTest = testName;
    this.testTimer = 0;

    const currentAlt = Math.max(3.5, drone.position.y - this.spec.skidHeight);
    this.testBaseAlt = currentAlt;

    if (testName === 'STEP_ALT') {
      this.targetAltitude = currentAlt + 4.0;
    } else if (testName === 'STEP_ROLL') {
      this.targetAltitude = Math.max(4.5, currentAlt);
    } else if (testName === 'SQUARE') {
      const h = Math.max(4.5, currentAlt);
      this.targetAltitude = h;
      this.waypoints = [
        new THREE.Vector3(0, h, -12),
        new THREE.Vector3(12, h, -12),
        new THREE.Vector3(12, h, 0),
        new THREE.Vector3(0, h, 0),
      ];
      this.waypointIdx = 0;
      this.activeWaypoint = this.waypoints[0];
    }
  }

  /** Flies to a point (altitude above ground, yaw in rad) and holds it until another command or a stick input. */
  goTo(x, z, altitude, yaw) {
    this.mode = 'HOVER';
    this.autoLand = false;
    this.autoTakeoff = false;
    this.activeTest = 'GOTO';
    this.testTimer = 0;
    this.targetAltitude = altitude;
    this.goalYaw = yaw;
    this.activeWaypoint = new THREE.Vector3(x, altitude + this.spec.skidHeight, z);
  }

  /** Stops whatever is being flown automatically and hovers here (or stays parked). */
  holdPosition(drone) {
    this.stopTest();
    this.autoTakeoff = false;
    this.autoLand = false;
    this.targetAltitude = drone.isGrounded ? 0 : Math.max(0, drone.position.y - this.spec.skidHeight);
  }

  motorsOff() {
    return new Array(this.spec.rotors.length).fill(0);
  }

  stopTest() {
    this.activeTest = null;
    this.activeWaypoint = null;
    this.goalYaw = null;
    this.testTimer = 0;
  }

  /** [pitch, roll] in rad that fly toward a point (dx, dz) metres away and stop there. */
  _tiltToward(dx, dz, vel, yaw, brake) {
    const dist = Math.hypot(dx, dz);
    const cosY = Math.cos(yaw);
    const sinY = Math.sin(yaw);
    // Desired world horizontal velocity (capped at 4.2 m/s)
    const desSpeed = Math.min(4.2, dist * 0.9);
    const errVx = (dist > 0.05 ? (dx / dist) * desSpeed : 0) - vel.x;
    const errVz = (dist > 0.05 ? (dz / dist) * desSpeed : 0) - vel.z;
    // Rotate velocity error into yaw-aligned body frame
    const errFwd = -errVx * sinY - errVz * cosY;
    const errRight = errVx * cosY - errVz * sinY;
    return [Math.max(-0.34, Math.min(0.34, -errFwd * brake)), Math.max(-0.34, Math.min(0.34, errRight * brake))];
  }

  update(drone, input, dt) {
    if (!drone.armed || drone.crashed) {
      this.stopTest();
      this.resetIntegrators();
      this.lastThrottle = 0;
      return this.motorsOff();
    }

    // Cancel automated test if pilot moves sticks manually
    if (
      this.activeTest &&
      (Math.abs(input.pitch) > 0.15 ||
        Math.abs(input.roll) > 0.15 ||
        Math.abs(input.throttle) > 0.15 ||
        (this.goalYaw !== null && Math.abs(input.yaw) > 0.15))
    ) {
      this.stopTest();
    }

    // Read simulated sensors (noisy or clean based on toggle)
    const altitude = drone.sensors.altitude;
    const vel = drone.sensors.velocity;
    const omega = drone.sensors.angularVelocity;
    const pitch = drone.sensors.pitch;
    const roll = drone.sensors.roll;
    const yaw = drone.sensors.yaw;

    // Voltage compensation feedforward
    const voltComp =
      this.spec.batteryNominalV / Math.max(12.2 * drone.packScale, drone.batteryVoltage);
    // Rotor speed for hover grows with the square root of the carried weight
    const loadComp = Math.sqrt(drone.totalMass / this.spec.baseMass);
    const baseHover = this.baseHoverThrottleNorm * voltComp * loadComp;

    // Tilt compensation
    const upY = new THREE.Vector3(0, 1, 0).applyQuaternion(drone.quaternion).y;
    const tiltComp = 1.0 / Math.max(0.62, upY);

    let throttle = 0;
    let targetPitchRate = 0;
    let targetRollRate = 0;
    let targetYawRate = 0;
    let targetPitchAngle = 0;
    let targetRollAngle = 0;

    if (Math.abs(input.throttle) > 0.1) {
      this.autoTakeoff = false;
      this.autoLand = false;
    }

    if (this.mode === 'HOVER') {
      // --- AUTOMATED TEST MANEUVER OVERRIDES ---
      let autoPitchCmd = null;
      let autoRollCmd = null;
      const brake = 0.14 * Math.min(1, this.angleScale); // rad of tilt per m/s of velocity error

      if (this.activeTest) {
        this.testTimer += dt;
        if (this.activeTest === 'STEP_ALT') {
          if (this.testTimer > 4.5 && this.testTimer <= 9.0) {
            this.targetAltitude = this.testBaseAlt;
          } else if (this.testTimer > 9.0) {
            this.stopTest();
          }
        } else if (this.activeTest === 'STEP_ROLL') {
          if (this.testTimer < 1.8) {
            autoRollCmd = (18 * Math.PI) / 180; // +18 deg step
          } else if (this.testTimer < 3.6) {
            autoRollCmd = (-18 * Math.PI) / 180; // -18 deg return
          } else if (this.testTimer < 5.2) {
            autoRollCmd = 0;
          } else {
            this.stopTest();
          }
        } else if (this.activeTest === 'SQUARE' && this.activeWaypoint) {
          const dx = this.activeWaypoint.x - drone.position.x;
          const dz = this.activeWaypoint.z - drone.position.z;
          const dist = Math.hypot(dx, dz);

          if (dist < 0.85) {
            this.waypointIdx++;
            if (this.waypointIdx >= this.waypoints.length) {
              this.stopTest();
            } else {
              this.activeWaypoint = this.waypoints[this.waypointIdx];
            }
          }

          if (this.activeWaypoint) {
            [autoPitchCmd, autoRollCmd] = this._tiltToward(dx, dz, vel, yaw, brake);
          }
        } else if (this.activeTest === 'GOTO') {
          const { x, z } = this.activeWaypoint;
          [autoPitchCmd, autoRollCmd] = this._tiltToward(x - drone.position.x, z - drone.position.z, vel, yaw, brake);
        }
      }

      // Come straight down on the spot where Land was pressed instead of drifting with the wind
      if (this.autoLand) {
        if (Math.abs(input.pitch) >= 0.05 || Math.abs(input.roll) >= 0.05) {
          this.landSpot = null; // the pilot is moving it
        } else {
          // Aim where the braking will end
          this.landSpot ??= { x: drone.position.x + vel.x * 0.8, z: drone.position.z + vel.z * 0.8 };
          const { x, z } = this.landSpot;
          [autoPitchCmd, autoRollCmd] = this._tiltToward(x - drone.position.x, z - drone.position.z, vel, yaw, brake);
        }
      }

      // --- ALTITUDE HOLD / AUTO-LAND ---
      if (this.autoLand) {
        const descendRate = altitude > 1.2 ? -1.4 : -0.55;
        const vzErr = descendRate - vel.y;
        const vzAdj = this.vzPID.update(vzErr, dt);
        throttle = baseHover * tiltComp + vzAdj;
        this.targetAltitude = altitude;
        if (drone.isGrounded && altitude < 0.08 && Math.abs(vel.y) < 0.25) {
          this.autoLand = false;
          this.targetAltitude = 0;
          this.resetIntegrators();
          this.lastThrottle = 0;
          return this.motorsOff();
        }
      } else {
        if (Math.abs(input.throttle) > 0.02) {
          this.targetAltitude = Math.max(
            0,
            Math.min(120, this.targetAltitude + input.throttle * 6.5 * dt)
          );
        }

        if (drone.isGrounded && this.targetAltitude <= 0.05 && input.throttle <= 0) {
          this.resetIntegrators();
          this.lastThrottle = 0;
          return this.motorsOff();
        }

        if (this.autoTakeoff && Math.abs(this.targetAltitude - altitude) < 0.25) {
          this.autoTakeoff = false;
        }

        const altErr = this.targetAltitude - altitude;
        const targetVz = this.altPID.update(altErr, dt);
        const vzErr = targetVz - vel.y;
        const vzAdj = this.vzPID.update(vzErr, dt);
        throttle = baseHover * tiltComp + vzAdj;
      }

      // --- HORIZONTAL ATTITUDE & POSITION BRAKING ---
      const cosY = Math.cos(yaw);
      const sinY = Math.sin(yaw);
      const vForward = -vel.x * sinY - vel.z * cosY;
      const vRight = vel.x * cosY - vel.z * sinY;

      const maxTilt = (this.spec.hoverTiltDeg * Math.PI) / 180;
      targetPitchAngle = -input.pitch * maxTilt;
      targetRollAngle = input.roll * maxTilt;

      if (autoPitchCmd !== null) {
        targetPitchAngle = autoPitchCmd;
      } else if (Math.abs(input.pitch) < 0.05) {
        targetPitchAngle = Math.max(-0.34, Math.min(0.34, vForward * brake));
      }

      if (autoRollCmd !== null) {
        targetRollAngle = autoRollCmd;
      } else if (Math.abs(input.roll) < 0.05) {
        targetRollAngle = Math.max(-0.34, Math.min(0.34, -vRight * brake));
      }

      targetPitchRate = (targetPitchAngle - pitch) * this.angleKp;
      targetRollRate = -(targetRollAngle - roll) * this.angleKp;
      targetYawRate = -input.yaw * 2.4;
      if (this.goalYaw !== null) {
        const turn = Math.atan2(Math.sin(this.goalYaw - yaw), Math.cos(this.goalYaw - yaw));
        targetYawRate = Math.max(-1.2, Math.min(1.2, turn * 1.8));
      }
    } else if (this.mode === 'STABILIZE') {
      if (drone.isGrounded && input.throttle <= 0) {
        this.resetIntegrators();
        this.lastThrottle = 0;
        return this.motorsOff();
      }
      throttle = Math.max(0.08, Math.min(1.0, baseHover + input.throttle * 0.36));
      const maxTilt = (this.spec.stabilizeTiltDeg * Math.PI) / 180;
      targetPitchAngle = -input.pitch * maxTilt;
      targetRollAngle = input.roll * maxTilt;

      targetPitchRate = (targetPitchAngle - pitch) * this.angleKp;
      targetRollRate = -(targetRollAngle - roll) * this.angleKp;
      targetYawRate = -input.yaw * 2.8;
    } else {
      // ACRO
      if (drone.isGrounded && input.throttle <= 0) {
        this.resetIntegrators();
        this.lastThrottle = 0;
        return this.motorsOff();
      }
      throttle = Math.max(0.1, Math.min(1.0, baseHover + input.throttle * 0.38));
      const maxRate = (this.spec.acroRateDeg * Math.PI) / 180;
      targetPitchRate = -input.pitch * maxRate;
      targetRollRate = -input.roll * maxRate;
      targetYawRate = -input.yaw * ((240 * Math.PI) / 180);
    }

    this.targetPitchDeg = (targetPitchAngle * 180) / Math.PI;
    this.targetRollDeg = (targetRollAngle * 180) / Math.PI;

    this.lastThrottle = Math.max(0, Math.min(1, throttle));
    return this.rateLoop.update(
      throttle,
      { x: targetPitchRate, y: targetYawRate, z: targetRollRate },
      omega,
      dt
    );
  }
}
