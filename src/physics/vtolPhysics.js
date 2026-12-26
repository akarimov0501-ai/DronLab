import * as THREE from 'three';
import { FixedWingPhysics } from './fixedWingPhysics.js';
import { VTOL_SPECS } from './airframes.js';

/**
 * Quadplane: the fixed-wing flight model plus four vertical lift rotors.
 * Both force systems are always active, so the transition between hover and
 * wing-borne flight comes out of the physics and is not a mode switch.
 */
export class VtolPhysics extends FixedWingPhysics {
  constructor(spec = VTOL_SPECS) {
    super(spec);
    this.type = 'VTOL';
    this.rotorCount = spec.rotors.length;
    this.motorOmega = new Array(this.rotorCount).fill(0);
    this.motorThrust = new Array(this.rotorCount).fill(0);
    this.motorTempC = new Array(this.rotorCount).fill(this.ambientTempC);
    this.motorHealth = new Array(this.rotorCount).fill(1);
  }

  reset(airborne = false) {
    super.reset(airborne);
    this.motorOmega?.fill(0);
    this.motorThrust?.fill(0);
  }

  prepareTakeoff() {} // needs no runway

  refuel() {
    super.refuel();
    this.motorTempC.fill(this.ambientTempC);
  }

  liftThrust(i, rho) {
    const w = this.motorOmega[i] / this.spec.rotorMaxOmega;
    return this.spec.rotorMaxThrustN * (rho / 1.225) * this.motorHealth[i] * w * w;
  }

  evaluateDerivatives(pos, vel, quat, omega, dtTime) {
    const d = super.evaluateDerivatives(pos, vel, quat, omega, dtTime);
    let lift = 0;
    let tauX = 0;
    let tauY = 0;
    let tauZ = 0;
    this.spec.rotors.forEach((r, i) => {
      const T = this.liftThrust(i, d.meta.rho);
      lift += T;
      tauX -= (r.z - this.cogOffsetZ) * T;
      tauZ += (r.x - this.cogOffsetX) * T;
      tauY += r.spin * this.spec.rotorTorqueRatio * T;
    });
    d.dVel.add(new THREE.Vector3(0, lift / this.totalMass, 0).applyQuaternion(quat));
    // Rotors at speed resist rotation about every axis (inflow damping)
    const damp = 0.02 * lift;
    d.dOmega.x += (tauX - damp * omega.x) / this.Ixx;
    d.dOmega.y += (tauY - damp * 0.4 * omega.y) / this.Iyy;
    d.dOmega.z += (tauZ - damp * omega.z) / this.Izz;
    return d;
  }

  /** @param {object} cmd fixed-wing command plus `lift`: one 0..1 speed command per lift rotor */
  step(dt, cmd) {
    const running = this.armed && !this.crashed && this.fuelLevel > 0.001;
    const lag = Math.min(1, dt / this.spec.motorTau);
    for (let i = 0; i < this.rotorCount; i++) {
      const target = running && this.motorHealth[i] > 0.01 ? (cmd.lift?.[i] ?? 0) : 0;
      this.motorOmega[i] += (Math.max(0, Math.min(1, target)) * this.spec.rotorMaxOmega - this.motorOmega[i]) * lag;
      this.motorThrust[i] = this.liftThrust(i, this.airDensity);
    }
    super.step(dt, cmd);
  }

  consumeEnergy(dt, canRun) {
    super.consumeEnergy(dt, canRun);
    let liftPower = 0;
    for (let i = 0; i < this.rotorCount; i++) {
      const p = this.propellerPowerW(this.motorThrust[i], 0, this.spec.rotorRadius, 0.55);
      liftPower += p;
      // ~8 % of the power stays in the windings; 90 J/K per motor
      const heat = 0.08 * p - (0.7 + 0.05 * this.airspeed) * (this.motorTempC[i] - this.ambientTempC);
      this.motorTempC[i] += (heat / 90) * dt;
    }
    this.powerW += liftPower;
    const dWh = (liftPower * dt) / 3600;
    this.energyUsedWh += dWh;
    this.fuelLevel = Math.max(0, this.fuelLevel - dWh / this.spec.batteryWh);
  }
}
