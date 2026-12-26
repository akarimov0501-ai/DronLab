import * as THREE from 'three';
import { PID, RateLoop, hoverThrottleOf } from './flightController.js';
import { FixedWingController } from './fixedWingController.js';
import { VTOL_SPECS } from './airframes.js';

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const rad = (deg) => (deg * Math.PI) / 180;
const NO_INPUT = { pitch: 0, roll: 0, yaw: 0, throttle: 0 };

/**
 * Quadplane autopilot.
 *  - HOVER (AUTO): vertical takeoff -> transition -> loiter; landing brakes to a hover,
 *    flies to the pad and descends vertically
 *  - STABILIZE (HOVER): multirotor-style position hold flown with the sticks
 *  - ACRO (FBW-A): wing-borne angle mode; accelerates out of the hover by itself
 *
 * `phase` is what the aircraft is doing now: 'HOVER' | 'TRANSITION' | 'CRUISE'.
 */
export class VtolController extends FixedWingController {
  constructor(spec = VTOL_SPECS) {
    super(spec);
    // Describe the lift system the way RateLoop expects a multirotor
    const liftSpec = {
      ...spec,
      kT: spec.rotorMaxThrustN / spec.rotorMaxOmega ** 2,
      kQ: (spec.rotorMaxThrustN / spec.rotorMaxOmega ** 2) * spec.rotorTorqueRatio,
      maxOmegaNom: spec.rotorMaxOmega,
      hoverThrottle: 0,
    };
    this.rateLoop = new RateLoop(liftSpec);
    // The wing and tail weathervane in a crosswind with more torque than the rotors have in yaw.
    // Give way and let the nose turn into the wind; roll, pitch and lift matter more.
    this.rateLoop.yaw.outLimit = 0.1;
    this.rateLoop.yaw.iLimit = 0;
    this.hoverThrottle = hoverThrottleOf(liftSpec);
    this.climbPID = new PID(0.16, 0.09, 0.006, 0.8, 0.45);
    this.phase = 'HOVER';
    this.pad = new THREE.Vector3(0, 0, 0); // landing spot
    this.descending = false;
    this.hoverAltitude = 0;
  }

  setPIDGains(gains) {
    super.setPIDGains(gains);
    this.rateLoop?.setGains(gains);
  }

  resetIntegrators() {
    super.resetIntegrators();
    this.rateLoop?.reset();
    this.climbPID?.reset();
  }

  triggerTakeoff(currentAlt) {
    super.triggerTakeoff(currentAlt);
    this.targetAltitude = Math.max(currentAlt, this.spec.cruiseAltitude);
    this.targetAirspeed = this.spec.vCruise;
    this.hoverAltitude = currentAlt;
    this.descending = false;
  }

  triggerLand() {
    super.triggerLand();
    this.descending = false;
  }

  startTest(name, plane) {
    super.startTest(name, plane);
    this.autoTakeoff = false;
  }

  update(plane, input, dt) {
    if (!plane.armed || plane.crashed) {
      this.stopTest();
      this.resetIntegrators();
      return { throttle: 0, aileron: 0, elevator: 0, rudder: 0, flaps: 0, lift: [0, 0, 0, 0] };
    }

    const alt = plane.sensors.altitude;
    const speed = plane.sensors.airspeed;
    const { vMin } = this.spec;
    // Leave the hover only above the rooftops
    if (this.autoTakeoff && alt > this.spec.cruiseAltitude - 3) this.autoTakeoff = false;

    const auto = this.mode === 'HOVER';
    const parked = plane.isGrounded && !this.autoTakeoff;
    const wantHover = this.mode === 'STABILIZE' || (auto && (this.autoTakeoff || this.autoLand || parked));

    if (wantHover) return this._hover(plane, input, dt);

    // Taking off straight into FBW-A is not possible: climb on the rotors first
    if (alt < 6 && speed < vMin) {
      this.phase = 'HOVER';
      return this._hover(plane, { ...NO_INPUT, throttle: Math.max(0, input.throttle) }, dt);
    }
    return this._forward(plane, input, dt);
  }

  /** Wing-borne flight; below the transition speed the rotors carry the missing lift. */
  _forward(plane, input, dt) {
    const { vMin } = this.spec;
    const speed = plane.sensors.airspeed;
    const alt = plane.sensors.altitude;

    if (this.phase === 'HOVER') {
      this.transitionAlt = Math.max(alt, 12);
      if (this.mode === 'HOVER') this.targetAltitude = Math.max(this.targetAltitude, this.spec.cruiseAltitude);
    }
    if (this.phase !== 'CRUISE') this.phase = speed > vMin + 1.5 ? 'CRUISE' : 'TRANSITION';
    else if (speed < vMin - 2.5) {
      this.phase = 'TRANSITION'; // lost airspeed: the rotors catch the aircraft
      this.transitionAlt = alt;
    }

    const cmd = super.update(plane, input, dt, this.mode === 'ACRO' ? 'STABILIZE' : this.mode);
    this.hoverAltitude = alt; // where position hold takes over when the pilot switches to it
    if (this.phase === 'CRUISE') {
      this.climbPID.reset();
      this.rateLoop.reset();
      return { ...cmd, lift: [0, 0, 0, 0] };
    }

    this.targetPitchDeg = 2;
    this.targetRollDeg = 0;
    const lift = this._liftRotors(plane, dt, {
      pitch: rad(2),
      roll: 0,
      yawRate: 0,
      climb: clamp((this.transitionAlt - alt) * 0.8, -1.5, 1.5),
    });
    return {
      throttle: 1,
      flaps: 0,
      elevator: clamp((rad(2) - plane.sensors.pitch) * 2, -1, 1),
      aileron: clamp(-plane.sensors.roll * 1.6, -1, 1),
      rudder: 0,
      lift,
    };
  }

  /** Rotor-borne flight: velocity and height hold, braking out of cruise when needed. */
  _hover(plane, input, dt) {
    const { sensors } = plane;
    const alt = sensors.altitude;
    this.phase = 'HOVER';
    this.manualThrottle = this.spec.cruiseThrottle; // sane pusher setting for the next FBW-A entry

    const sinY = Math.sin(sensors.yaw);
    const cosY = Math.cos(sensors.yaw);
    const fwd = -sensors.velocity.x * sinY - sensors.velocity.z * cosY;
    const right = sensors.velocity.x * cosY - sensors.velocity.z * sinY;

    let wantFwd = input.pitch * 7;
    let wantRight = input.roll * 5;
    let yawRate = -input.yaw * 0.9;
    let climb;

    if (this.autoLand && plane.isGrounded) {
      this.autoLand = false;
      this.hoverAltitude = 0;
    }

    if (this.autoTakeoff) {
      climb = 3.5;
      this.hoverAltitude = alt;
    } else if (this.autoLand) {
      const dx = this.pad.x - plane.position.x;
      const dz = this.pad.z - plane.position.z;
      const dist = Math.hypot(dx, dz);
      const settled = Math.hypot(sensors.velocity.x, sensors.velocity.z) < 1.2;
      if (dist < 1.5 && settled) this.descending = true;
      const v = Math.min(8, dist * 0.35);
      const vx = dist > 0.05 ? (dx / dist) * v : 0;
      const vz = dist > 0.05 ? (dz / dist) * v : 0;
      wantFwd = -vx * sinY - vz * cosY;
      wantRight = vx * cosY - vz * sinY;
      if (dist > 8 && fwd < 10) {
        const err = Math.atan2(-dx, -dz) - sensors.yaw;
        yawRate = clamp(Math.atan2(Math.sin(err), Math.cos(err)) * 0.8, -0.5, 0.5);
      }
      // Stay above the rooftops until over the pad
      climb = this.descending ? (alt > 5 ? -1.8 : -0.6) : clamp((28 - alt) * 0.6, -1.5, 2);
      this.hoverAltitude = alt;
    } else {
      this.hoverAltitude = clamp(this.hoverAltitude + input.throttle * 3 * dt, 0, 120);
      climb = clamp((this.hoverAltitude - alt) * 0.9, -2, 3);
    }
    this.targetAltitude = this.hoverAltitude;

    const idle = { throttle: 0, aileron: 0, elevator: 0, rudder: 0, flaps: 0 };
    if (plane.isGrounded && !this.autoTakeoff && this.hoverAltitude <= 0.05 && input.throttle <= 0) {
      this.resetIntegrators();
      this.targetPitchDeg = 0;
      this.targetRollDeg = 0;
      return { ...idle, lift: [0, 0, 0, 0] };
    }

    // Tilt toward the wanted velocity; with the wing still flying keep the nose near level
    const maxTilt = rad(sensors.airspeed > 12 ? 7 : 13);
    const pitch = clamp((fwd - wantFwd) * 0.07, -maxTilt, maxTilt);
    const roll = clamp((wantRight - right) * 0.07, -maxTilt, maxTilt);
    this.targetPitchDeg = (pitch * 180) / Math.PI;
    this.targetRollDeg = (roll * 180) / Math.PI;

    return {
      ...idle,
      // Control surfaces help while there is still airflow over them
      elevator: clamp((pitch - sensors.pitch) * 2, -1, 1),
      aileron: clamp((roll - sensors.roll) * 1.6, -1, 1),
      lift: this._liftRotors(plane, dt, { pitch, roll, yawRate, climb }),
    };
  }

  _liftRotors(plane, dt, { pitch, roll, yawRate, climb }) {
    const { sensors } = plane;
    const weight = plane.totalMass * this.spec.gravity;
    // The wing already carries part of the weight at speed
    const share = clamp(1 - plane.lastLiftVec.y / weight, 0.04, 1.3);
    const load = plane.totalMass / this.spec.baseMass;
    const tilt = Math.max(0.8, Math.cos(sensors.pitch) * Math.cos(sensors.roll));
    const throttle =
      this.hoverThrottle * Math.sqrt((share * load) / tilt) +
      this.climbPID.update(climb - sensors.velocity.y, dt);
    const kp = 5.2 * this.rateLoop.response * 0.8;
    return this.rateLoop.update(
      clamp(throttle, 0, 0.95),
      {
        x: (pitch - sensors.pitch) * kp,
        y: yawRate,
        z: -(roll - sensors.roll) * kp,
      },
      sensors.angularVelocity,
      dt,
      0.05
    );
  }
}
