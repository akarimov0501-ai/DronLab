import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import { VTOL_SPECS, WING_SPECS } from '../physics/airframes.js';
import { airfoil, hull, place, rod } from './shapes.js';
import { adder, animateRotors, buildAxialProp, buildRotor, hingedSurface, lamp, palette, std, struts } from './parts.js';

/** Electric flying wing (with its launch rail) and VTOL quadplane. Nose = -Z, metres, origin = CoM. */

const V = (x, y, z) => new THREE.Vector3(x, y, z);
const UP = V(0, 1, 0);
const lerp = THREE.MathUtils.lerp;

// ---------------------------------------------------------------------
// 2.1 m flying wing
// ---------------------------------------------------------------------
export function createFlyingWingModel() {
  const spec = WING_SPECS;
  const root = new THREE.Group();
  const m = palette();
  const add = adder(root);
  const foam = std(0xe5e9ee, 0.6);
  const orange = std(0xf97316, 0.5);
  const grey = std(0x64748b, 0.55, 0.1);
  const half = spec.wingspan / 2;
  const HINGE = 0.76;

  const elevons = [1, -1].map((side) => {
    const station = (s) => {
      const f = s / half;
      return {
        le: V(side * s, lerp(-0.004, 0.03, f), lerp(-0.33, 0.21, f)),
        chord: V(0, 0, lerp(0.47, 0.235, f)),
        up: UP,
        thick: lerp(0.135, 0.095, f),
        camber: 0.012,
      };
    };
    const span = (a, b, opts) => airfoil([station(a), station(b)], opts);
    add([span(0.02, 0.3), span(0.3, 0.93, { to: HINGE - 0.012 }), span(0.93, half)], foam);
    // Coloured band for visibility from the ground, just proud of the skin
    const band = (s) => ({ ...station(s), thick: station(s).thick + 0.012 });
    add(airfoil([band(0.76), band(0.9)], { to: HINGE - 0.02 }), orange);

    // Winglet, blended outwards
    const tip = station(half);
    add(
      airfoil([
        { le: tip.le.clone().add(V(0, -0.012, 0.01)), chord: V(0, 0, 0.225), up: V(-side, 0, 0), thick: 0.1 },
        { le: tip.le.clone().add(V(side * 0.02, 0.09, 0.075)), chord: V(0, 0, 0.17), up: V(-side, 0, 0), thick: 0.09 },
        { le: tip.le.clone().add(V(side * 0.035, 0.2, 0.15)), chord: V(0, 0, 0.1), up: V(-side, 0, 0), thick: 0.09 },
      ]),
      orange
    );
    lamp(root, side > 0 ? 0x22ff7a : 0xff3b3b, 0.008, side * (half + 0.002), 0.03, 0.215);
    // Servo and pushrod
    add(place(new RoundedBoxGeometry(0.03, 0.01, 0.04, 2, 0.003), side * 0.56, 0.028, 0.12), m.plastic);
    return { side, deflect: hingedSurface(root, grey, station, 0.306, 0.924, HINGE) };
  });

  // Blended centre body
  add(
    hull(
      [
        [-0.47, 0.006, 0.006, 0.006, 0],
        [-0.45, 0.04, 0.03, 0.024, 0],
        [-0.38, 0.078, 0.062, 0.052, 0],
        [-0.25, 0.1, 0.085, 0.078, 0],
        [-0.08, 0.105, 0.088, 0.088, 0],
        [0.06, 0.086, 0.07, 0.074, 0.006],
        [0.14, 0.05, 0.045, 0.045, 0.02],
        [0.17, 0.032, 0.03, 0.03, 0.026],
      ],
      { rings: 48, seg: 40, power: 2.3 }
    ),
    foam
  );
  // Hatch, belly skid plate, camera window, pitot
  add(
    hull(
      [
        [-0.34, 0.03, 0.012, 0.004, 0.058],
        [-0.3, 0.058, 0.03, 0.004, 0.056],
        [-0.1, 0.066, 0.036, 0.004, 0.056],
        [-0.03, 0.04, 0.022, 0.004, 0.058],
      ],
      { rings: 22, seg: 28 }
    ),
    orange
  );
  add(place(new RoundedBoxGeometry(0.1, 0.008, 0.26, 3, 0.004), 0, -0.0845, -0.1), m.plastic);
  add(place(new THREE.CylinderGeometry(0.03, 0.03, 0.006, 32), 0, -0.0865, -0.17), m.lens);
  add(rod([0.05, 0.02, -0.4], [0.05, 0.02, -0.52], 0.0035, 0.0028, 10), m.alloy);
  add(rod([-0.03, 0.08, -0.02], [-0.034, 0.17, 0.02], 0.0022, 0.0014, 8), m.rubber);

  add(place(new THREE.CylinderGeometry(0.024, 0.024, 0.034, 28), 0, 0.026, 0.186, Math.PI / 2), m.alloy);
  const prop = buildAxialProp(root, m, { y: 0.026, z: 0.217, propR: spec.propRadius, chord: 0.027, pitch: 0.2, hub: 0.016 });

  // Launch rail at the runway threshold; it belongs to the field, not to the aircraft
  const rail = new THREE.Group();
  const { angleDeg, height, length } = spec.catapult;
  rail.position.set(-15, height, spec.runwayZ);
  rail.rotation.x = (angleDeg * Math.PI) / 180;
  const addRail = adder(rail);
  const steel = std(0x475569, 0.4, 0.7);
  const drop = -0.08; // rails run under the wing, the belly and propeller hang between them
  const front = -length - 0.25;
  addRail([-0.21, 0.21].map((x) => place(new RoundedBoxGeometry(0.03, 0.045, length + 0.75, 2, 0.006), x, drop, front / 2 + 0.125)), orange);
  // U-shaped frames: deep enough for the propeller to pass between the rails
  const frames = Array.from({ length: 6 }, (_, i) => 0.35 - i * (length / 5 + 0.05));
  addRail(
    frames.flatMap((z) => [
      place(new THREE.BoxGeometry(0.45, 0.025, 0.04), 0, drop - 0.1, z),
      ...[-0.21, 0.21].map((x) => place(new THREE.BoxGeometry(0.025, 0.1, 0.04), x, drop - 0.05, z)),
    ]),
    steel
  );
  // Legs reach the ground in the tilted frame of the rail
  const tan = Math.tan(rail.rotation.x);
  const ground = (z) => -height / Math.cos(rail.rotation.x) + z * tan;
  addRail(
    struts(
      [0.3, -1.6, front + 0.1].flatMap((z) => [-1, 1].map((s) => [[s * 0.21, drop, z], [s * 0.36, ground(z), z], 0.017])),
      12
    ),
    steel
  );
  addRail(place(new THREE.CylinderGeometry(0.05, 0.05, 0.16, 24), 0, drop - 0.1, front + 0.06, 0, 0, Math.PI / 2), m.rubber);

  return {
    root,
    fixture: rail,
    updateVisuals(p, dt) {
      prop.update(p.propRPM, spec.maxPropRPM, dt);
      // Elevon mix: up-elevator raises both trailing edges, right aileron raises the right one
      elevons.forEach(({ side, deflect }) => deflect(THREE.MathUtils.clamp(-p.elevator - side * p.aileron, -1, 1) * 0.42));
    },
  };
}

// ---------------------------------------------------------------------
// 3.4 m VTOL quadplane
// ---------------------------------------------------------------------
export function createVtolModel() {
  const spec = VTOL_SPECS;
  const root = new THREE.Group();
  const m = palette();
  const add = adder(root);
  const skinMat = std(0xdde3ea, 0.45, 0.05);
  const blue = std(0x1d4ed8, 0.42, 0.1);
  const grey = std(0x8996a6, 0.5, 0.1);
  const half = spec.wingspan / 2;
  const boomX = spec.rotors[0].x;
  const boomY = 0.075;
  const wingY = 0.125;
  const tailZ = 1.12;
  const HINGE = 0.74;

  // Fuselage
  add(
    hull(
      [
        [-0.86, 0.008, 0.008, 0.008, -0.03],
        [-0.83, 0.05, 0.042, 0.04, -0.03],
        [-0.7, 0.1, 0.095, 0.08, -0.02],
        [-0.45, 0.13, 0.135, 0.105, -0.01],
        [-0.1, 0.135, 0.14, 0.11, 0],
        [0.25, 0.115, 0.12, 0.09, 0.01],
        [0.48, 0.075, 0.08, 0.06, 0.03],
        [0.58, 0.05, 0.05, 0.045, 0.04],
      ],
      { rings: 60, seg: 44, power: 2.3 }
    ),
    skinMat
  );
  add(
    hull(
      [
        [-0.72, 0.03, 0.012, 0.004, 0.062],
        [-0.62, 0.078, 0.045, 0.004, 0.068],
        [-0.42, 0.09, 0.05, 0.004, 0.084],
        [-0.3, 0.06, 0.03, 0.004, 0.105],
      ],
      { rings: 26, seg: 30 }
    ),
    blue
  );
  // Nose sensor ball, pitot, antennas
  const ball = new THREE.Group();
  ball.position.set(0, -0.125, -0.56);
  root.add(ball);
  add([place(new THREE.CylinderGeometry(0.052, 0.052, 0.04, 30), 0, 0.03, 0), new THREE.SphereGeometry(0.047, 28, 20)], m.plastic, ball);
  add(place(new THREE.SphereGeometry(0.023, 20, 14).scale(1, 1, 0.4), 0, -0.006, -0.04), m.lens, ball);
  add(rod([0.05, 0, -0.78], [0.05, 0, -0.93], 0.0045, 0.0035, 10), m.alloy);
  add([[0.3, 0.12], [-0.22, 0.13]].map(([z, y]) => rod([0, y, z], [0, y + 0.13, z + 0.03], 0.004, 0.002, 8)), m.rubber);

  // Wing
  const ailerons = [1, -1].map((side) => {
    const station = (s) => {
      const f = Math.max(0, s - boomX) / (half - boomX); // constant chord to the boom, tapered outside
      const chord = lerp(0.345, 0.215, f);
      return {
        le: V(side * s, wingY + Math.max(0, s - boomX) * 0.05, 0.19 - chord),
        chord: V(0, 0, chord),
        up: UP,
        thick: lerp(0.14, 0.11, f),
        camber: 0.035,
      };
    };
    const span = (a, b, opts) => airfoil([station(a), station(b)], opts);
    add([span(0.001, boomX), span(boomX, 0.86), span(0.86, 1.58, { to: HINGE - 0.012 }), span(1.58, half)], skinMat);
    const tip = station(half);
    add(
      airfoil([
        { le: tip.le.clone(), chord: tip.chord.clone(), up: V(-side, 0, 0), thick: 0.09 },
        { le: tip.le.clone().add(V(side * 0.035, 0.13, 0.09)), chord: V(0, 0, 0.11), up: V(-side, 0, 0), thick: 0.09 },
      ]),
      blue
    );
    lamp(root, side > 0 ? 0x22ff7a : 0xff3b3b, 0.012, side * (half + 0.004), tip.le.y, tip.le.z + 0.03);
    return { side, deflect: hingedSurface(root, grey, station, 0.866, 1.574, HINGE) };
  });

  // Booms carrying the lift motors, the tail and the landing legs
  const foot = -spec.gearHeight + 0.012;
  [-1, 1].forEach((s) => {
    const x = s * boomX;
    add(rod([x, boomY, -0.86], [x, boomY, tailZ + 0.12], 0.0225, 0.019, 24), m.carbon);
    add(place(new THREE.SphereGeometry(0.0225, 20, 14).scale(1, 1, 2), x, boomY, -0.86), blue);
    add(
      hull(
        [
          [-0.26, 0.02, 0.02, 0.02, boomY + 0.01],
          [-0.16, 0.042, 0.055, 0.034, boomY + 0.01],
          [0.1, 0.042, 0.055, 0.034, boomY + 0.01],
          [0.28, 0.02, 0.02, 0.02, boomY + 0.01],
        ],
        { rings: 20, seg: 22 }
      ).translate(x, 0, 0),
      skinMat
    );
    add(
      spec.rotors.filter((r) => Math.sign(r.x) === s).map((r) => place(new RoundedBoxGeometry(0.07, 0.05, 0.1, 3, 0.014), x, boomY + 0.012, r.z)),
      m.plastic
    );
    add(
      struts([
        [[x, boomY - 0.01, -0.4], [x + s * 0.05, foot, -0.46], 0.012, 0.009],
        [[x, boomY - 0.01, 0.42], [x + s * 0.05, foot, 0.48], 0.012, 0.009],
        [[x + s * 0.05, foot, -0.56], [x + s * 0.05, foot, 0.58], 0.0095],
      ]),
      m.carbon
    );
    add([-0.52, 0.54].map((z) => rod([x + s * 0.05, foot, z - 0.035], [x + s * 0.05, foot, z + 0.035], 0.012, 0.012, 14)), m.rubber);
  });

  // Twin fins joined by a high tailplane
  const FIN_H = 0.34;
  const rudders = [1, -1].map((side) => {
    const station = (h) => {
      const chord = lerp(0.27, 0.185, h / FIN_H);
      return { le: V(side * boomX, boomY + h, tailZ + 0.12 - chord), chord: V(0, 0, chord), up: V(1, 0, 0), thick: 0.1 };
    };
    add([airfoil([station(-0.045), station(0.04)]), airfoil([station(0.04), station(0.3)], { to: 0.66 }), airfoil([station(0.3), station(FIN_H + 0.01)])], blue);
    return hingedSurface(root, grey, station, 0.045, 0.295, 0.68);
  });
  const stab = (x) => ({ le: V(x, boomY + FIN_H, tailZ - 0.055), chord: V(0, 0, 0.185), up: UP, thick: 0.1 });
  add([airfoil([stab(-boomX - 0.02), stab(boomX + 0.02)], { to: 0.64 }), airfoil([stab(-boomX - 0.02), stab(-boomX + 0.03)]), airfoil([stab(boomX - 0.03), stab(boomX + 0.02)])], skinMat);
  const elevator = hingedSurface(root, grey, stab, -boomX + 0.036, boomX - 0.036, 0.66);

  add(place(new THREE.CylinderGeometry(0.036, 0.042, 0.06, 30), 0, 0.042, 0.6, Math.PI / 2), m.alloy);
  const pusher = buildAxialProp(root, m, { y: 0.042, z: 0.65, propR: spec.propRadius, chord: 0.034, pitch: 0.26, hub: 0.022, tipColor: 0xfacc15 });

  const rotors = spec.rotors.map((cfg) =>
    buildRotor(root, m, cfg, {
      y: boomY + 0.036, r: 0.032, h: 0.036, propR: spec.rotorRadius, chord: 0.04, pitch: 0.15, blades: 2, color: 0x1f262e,
      tipColor: 0xf97316, discColor: 0x94a3b8,
    })
  );

  return {
    root,
    rotors,
    updateVisuals(p, dt) {
      animateRotors(rotors, p.motorOmega, spec.rotorMaxOmega, dt);
      // Stopped rotors park along the booms to cut drag, as on real quadplanes
      rotors.forEach((r, i) => {
        if (p.motorOmega[i] > 6) return;
        const a = r.spin.rotation.y; // blades lie on the boom axis at 0
        const err = a - Math.round(a / Math.PI) * Math.PI;
        r.spin.rotation.y -= err * Math.min(1, dt * 4);
      });
      pusher.update(p.propRPM, spec.maxPropRPM, dt);
      ailerons.forEach(({ side, deflect }) => deflect(-side * p.aileron * 0.42));
      elevator(-p.elevator * 0.42);
      // Fin suction side is +X, so a positive angle swings the trailing edge to -X; yaw right needs +X
      rudders.forEach((deflect) => deflect(-p.rudder * 0.42));
    },
  };
}
