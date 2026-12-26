import { DronePhysics, DRONE_SPECS } from './physics/dronePhysics.js';
import { FlightController } from './physics/flightController.js';
import { FixedWingPhysics, FIXED_WING_SPECS } from './physics/fixedWingPhysics.js';
import { FixedWingController } from './physics/fixedWingController.js';
import { VtolPhysics } from './physics/vtolPhysics.js';
import { VtolController } from './physics/vtolController.js';
import { FPV_SPECS, HEXA_SPECS, OCTO_SPECS, VTOL_SPECS, WING_SPECS } from './physics/airframes.js';
import { createQuadModel } from './scene/quadModel.js';
import { createFixedWingModel } from './scene/fixedWingModel.js';
import { createFpvModel, createHexaModel, createOctoModel } from './scene/multirotorModels.js';
import { createFlyingWingModel, createVtolModel } from './scene/wingModels.js';

/**
 * Every flyable aircraft. Adding a type means adding one entry here (plus its
 * specs, model and three translated strings `name` / `about`).
 *
 * family: MULTI = multirotor, FIXED = fixed wing, VTOL = both
 * view:   camera offsets in metres in the aircraft's yaw frame; `size` scales arrows and dust
 * tone:   pitch of the synthesised rotor sound relative to the reference quadcopter
 */
const multi = (id, spec, createModel, view, tone) => ({
  id,
  family: 'MULTI',
  spec,
  view,
  tone,
  createModel,
  createPhysics: () => new DronePhysics(spec),
  createController: () => new FlightController(spec),
});
const fixed = (id, spec, createModel, view, tone, airborneStart) => ({
  id,
  family: 'FIXED',
  spec,
  view,
  tone,
  airborneStart,
  createModel,
  createPhysics: () => new FixedWingPhysics(spec),
  createController: () => new FixedWingController(spec),
});

export const AIRCRAFT = [
  multi('QUADCOPTER', DRONE_SPECS, createQuadModel, {
    chase: [0, 0.95, 2.2], look: [0, 0.18, -1.2], orbit: [0.85, 0.55, 0.95], fpv: [0, 0.014, -0.14], fpvTilt: 10, near: 0.04, size: 1,
  }, 1),
  multi('FPV', FPV_SPECS, createFpvModel, {
    chase: [0, 0.5, 1.05], look: [0, 0.1, -0.9], orbit: [0.42, 0.26, 0.46], fpv: [0, 0, -0.085], fpvTilt: 18, near: 0.02, size: 0.42,
  }, 2.1),
  multi('HEXA', HEXA_SPECS, createHexaModel, {
    chase: [0, 1.5, 3.7], look: [0, 0.15, -1.8], orbit: [1.7, 0.85, 1.9], fpv: [0, -0.14, -0.13], fpvTilt: -6, near: 0.04, size: 1.4,
  }, 0.72),
  multi('OCTO', OCTO_SPECS, createOctoModel, {
    chase: [0, 2.7, 6.4], look: [0, 0.1, -3], orbit: [3.1, 1.5, 3.3], fpv: [0, 0.05, -0.36], fpvTilt: -8, near: 0.08, size: 2.1,
  }, 0.5),
  fixed('FIXED_WING', FIXED_WING_SPECS, createFixedWingModel, {
    chase: [0, 2.5, 8.8], look: [0, 0.2, -3.5], orbit: [6.5, 3.2, 7.0], fpv: [0, -0.24, -1.75], fpvTilt: -4, near: 0.12, size: 1,
  }, 1, true),
  fixed('WING', WING_SPECS, createFlyingWingModel, {
    chase: [0, 0.95, 3.1], look: [0, 0.1, -1.6], orbit: [2.0, 1.0, 1.9], fpv: [0, 0.02, -0.53], fpvTilt: -3, near: 0.06, size: 0.42,
  }, 1.9, false),
  {
    ...fixed('VTOL', VTOL_SPECS, createVtolModel, {
      chase: [0, 1.7, 5.4], look: [0, 0.15, -2.4], orbit: [3.4, 1.7, 3.5], fpv: [0, -0.02, -0.96], fpvTilt: -4, near: 0.08, size: 0.65,
    }, 1.3, false),
    family: 'VTOL',
    createPhysics: () => new VtolPhysics(VTOL_SPECS),
    createController: () => new VtolController(VTOL_SPECS),
  },
];

export const aircraftById = (id) => AIRCRAFT.find((a) => a.id === id);

/** Headline numbers for the picker. */
export function aircraftFacts({ family, spec }) {
  if (family === 'MULTI') {
    const max = spec.kT * spec.maxOmegaNom ** 2 * spec.rotors.length;
    return {
      massKg: spec.baseMass,
      sizeM: 2 * (spec.armLength + spec.propRadius),
      payloadKg: 1.4 * spec.payloadScale,
      thrustRatio: max / (spec.baseMass * spec.gravity),
    };
  }
  return { massKg: spec.baseMass, sizeM: spec.wingspan, payloadKg: 1.4 * spec.payloadScale, cruiseMs: spec.vCruise };
}
