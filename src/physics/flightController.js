import * as THREE from 'three';
import { DRONE_SPECS } from './dronePhysics.js';

/**
 * Cascaded PID Flight Controller with Live Tuning & Automated Testbench Maneuvers
 * Reads from simulated IMU/Baro/GPS sensors (drone.sensors)
 */

class PID {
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

export class FlightController {
  constructor() {
    this.mode = 'HOVER'; // 'HOVER' | 'STABILIZE' | 'ACRO'
    this.targetAltitude = 3.5;
    this.autoTakeoff = false;
    this.autoLand = false;

    // Live-tunable PIDs
    this.pitchRatePID = new PID(0.18, 0.06, 0.0045, 0.42, 0.6);
    this.rollRatePID = new PID(0.18, 0.06, 0.0045, 0.42, 0.6);
    this.yawRatePID = new PID(0.32, 0.08, 0.002, 0.35, 0.55);

    this.angleKp = 5.2;

    this.altPID = new PID(1.6, 0.06, 0.22, 0.55, 6.0);
    this.vzPID = new PID(0.14, 0.11, 0.008, 0.48, 0.55);

    // Base hover throttle feedforward for empty 1.45kg drone at sea level
    this.baseHoverThrottleNorm = 0.642;

    // Exposed setpoints for real-time oscilloscope & blackbox telemetry
    this.lastThrottle = 0;
    this.targetPitchDeg = 0;
    this.targetRollDeg = 0;

    // Automated Test Maneuver State Machine
    this.activeTest = null; // null | 'STEP_ALT' | 'STEP_ROLL' | 'SQUARE'
    this.testTimer = 0;
    this.testBaseAlt = 4.0;
    this.waypoints = [];
    this.waypointIdx = 0;
    this.activeWaypoint = null;
  }

  setPIDGains({ rateKp, rateKi, rateKd, angleKp, altKp }) {
    if (rateKp !== undefined) {
      this.pitchRatePID.kp = rateKp;
      this.rollRatePID.kp = rateKp;
    }
    if (rateKi !== undefined) {
      this.pitchRatePID.ki = rateKi;
      this.rollRatePID.ki = rateKi;
    }
    if (rateKd !== undefined) {
      this.pitchRatePID.kd = rateKd;
      this.rollRatePID.kd = rateKd;
    }
    if (angleKp !== undefined) {
      this.angleKp = angleKp;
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
    this.pitchRatePID.reset();
    this.rollRatePID.reset();
    this.yawRatePID.reset();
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
  }

  startTest(testName, drone) {
    this.mode = 'HOVER';
    this.autoLand = false;
    this.autoTakeoff = false;
    this.activeTest = testName;
    this.testTimer = 0;

    const currentAlt = Math.max(3.5, drone.position.y - DRONE_SPECS.skidHeight);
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

  stopTest() {
    this.activeTest = null;
    this.activeWaypoint = null;
    this.testTimer = 0;
  }

  update(drone, input, dt) {
    if (!drone.armed || drone.crashed) {
      this.stopTest();
      this.resetIntegrators();
      this.lastThrottle = 0;
      return [0, 0, 0, 0];
    }

    // Cancel automated test if pilot moves sticks manually
    if (
      this.activeTest &&
      (Math.abs(input.pitch) > 0.15 ||
        Math.abs(input.roll) > 0.15 ||
        Math.abs(input.throttle) > 0.15)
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
    const voltComp = DRONE_SPECS.batteryNominalV / Math.max(12.2, drone.batteryVoltage);
    const baseHover = this.baseHoverThrottleNorm * voltComp;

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
            const cosY = Math.cos(yaw);
            const sinY = Math.sin(yaw);
            // Desired world horizontal velocity toward waypoint (capped at 4.2 m/s)
            const desSpeed = Math.min(4.2, dist * 0.9);
            const desVx = dist > 0.05 ? (dx / dist) * desSpeed : 0;
            const desVz = dist > 0.05 ? (dz / dist) * desSpeed : 0;

            const errVx = desVx - vel.x;
            const errVz = desVz - vel.z;
            // Rotate velocity error into yaw-aligned body frame
            const errFwd = -errVx * sinY - errVz * cosY;
            const errRight = errVx * cosY - errVz * sinY;

            autoPitchCmd = Math.max(-0.34, Math.min(0.34, -errFwd * 0.14));
            autoRollCmd = Math.max(-0.34, Math.min(0.34, errRight * 0.14));
          }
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
          return [0, 0, 0, 0];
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
          return [0, 0, 0, 0];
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

      const maxTilt = (30 * Math.PI) / 180;
      targetPitchAngle = -input.pitch * maxTilt;
      targetRollAngle = input.roll * maxTilt;

      if (autoPitchCmd !== null) {
        targetPitchAngle = autoPitchCmd;
      } else if (Math.abs(input.pitch) < 0.05) {
        targetPitchAngle = Math.max(-0.34, Math.min(0.34, vForward * 0.14));
      }

      if (autoRollCmd !== null) {
        targetRollAngle = autoRollCmd;
      } else if (Math.abs(input.roll) < 0.05) {
        targetRollAngle = Math.max(-0.34, Math.min(0.34, -vRight * 0.14));
      }

      targetPitchRate = (targetPitchAngle - pitch) * this.angleKp;
      targetRollRate = -(targetRollAngle - roll) * this.angleKp;
      targetYawRate = -input.yaw * 2.4;
    } else if (this.mode === 'STABILIZE') {
      if (drone.isGrounded && input.throttle <= 0) {
        this.resetIntegrators();
        this.lastThrottle = 0;
        return [0, 0, 0, 0];
      }
      throttle = Math.max(0.08, Math.min(1.0, baseHover + input.throttle * 0.36));
      const maxTilt = (38 * Math.PI) / 180;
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
        return [0, 0, 0, 0];
      }
      throttle = Math.max(0.1, Math.min(1.0, baseHover + input.throttle * 0.38));
      const maxRate = (300 * Math.PI) / 180;
      targetPitchRate = -input.pitch * maxRate;
      targetRollRate = -input.roll * maxRate;
      targetYawRate = -input.yaw * ((240 * Math.PI) / 180);
    }

    this.targetPitchDeg = (targetPitchAngle * 180) / Math.PI;
    this.targetRollDeg = (targetRollAngle * 180) / Math.PI;

    // Inner Rate PID loop
    const pitchCmd = this.pitchRatePID.update(targetPitchRate - omega.x, dt);
    const rollCmd = this.rollRatePID.update(targetRollRate - omega.z, dt);
    const yawCmd = this.yawRatePID.update(targetYawRate - omega.y, dt);

    // X-Frame Motor Mixer
    let m0 = throttle + pitchCmd + rollCmd - yawCmd; // Front-Right (CCW)
    let m1 = throttle - pitchCmd - rollCmd - yawCmd; // Rear-Left   (CCW)
    let m2 = throttle + pitchCmd - rollCmd + yawCmd; // Front-Left  (CW)
    let m3 = throttle - pitchCmd + rollCmd + yawCmd; // Rear-Right  (CW)

    // Airmode desaturation
    const maxM = Math.max(m0, m1, m2, m3);
    if (maxM > 1.0) {
      const shift = maxM - 1.0;
      m0 -= shift;
      m1 -= shift;
      m2 -= shift;
      m3 -= shift;
    }
    const minIdle = 0.08;
    const minM = Math.min(m0, m1, m2, m3);
    if (minM < minIdle) {
      const shift = minIdle - minM;
      m0 += shift;
      m1 += shift;
      m2 += shift;
      m3 += shift;
    }

    this.lastThrottle = Math.max(0, Math.min(1, throttle));
    return [
      Math.max(0, Math.min(1, m0)),
      Math.max(0, Math.min(1, m1)),
      Math.max(0, Math.min(1, m2)),
      Math.max(0, Math.min(1, m3)),
    ];
  }
}
