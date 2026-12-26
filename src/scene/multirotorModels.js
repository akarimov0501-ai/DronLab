import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import { FPV_SPECS, HEXA_SPECS, OCTO_SPECS } from '../physics/airframes.js';
import { cable, hull, paint, place, rod, turned } from './shapes.js';
import { adder, animateRotors, buildRotor, lamp, palette, std, struts } from './parts.js';

/** FPV racer, camera hexacopter and agricultural octocopter. Nose = -Z, metres, origin = CoM. */

const box = (w, h, d, r, x = 0, y = 0, z = 0, rx = 0, ry = 0, rz = 0) =>
  place(new RoundedBoxGeometry(w, h, d, 3, r), x, y, z, rx, ry, rz);
const cyl = (r1, r2, h, seg = 28) => new THREE.CylinderGeometry(r1, r2, h, seg);

/** Group whose +X axis points from the hub to the rotor. */
function armFrame(root, cfg, y) {
  const arm = new THREE.Group();
  arm.rotation.y = -Math.atan2(cfg.z, cfg.x);
  arm.position.y = y;
  root.add(arm);
  return arm;
}

// ---------------------------------------------------------------------
// 5-inch FPV racer
// ---------------------------------------------------------------------
export function createFpvModel() {
  const spec = FPV_SPECS;
  const root = new THREE.Group();
  const m = palette();
  const add = adder(root);
  const pink = std(0xec4899, 0.42, 0.1);
  const lime = std(0xa3e635, 0.5);
  const pcb = std(0x111827, 0.5, 0.2);
  const deck = -spec.skidHeight + 0.0085;
  const len = spec.armLength;

  // Unibody carbon X: flat arms, bottom and top plates
  spec.rotors.forEach((cfg) => {
    const arm = armFrame(root, cfg, deck);
    add(
      [
        box(len - 0.012, 0.005, 0.0125, 0.0012, (len + 0.012) / 2, 0, 0),
        place(cyl(0.0145, 0.0145, 0.005), len, 0, 0),
      ],
      m.carbon,
      arm
    );
    add([place(cyl(0.009, 0.0065, 0.006, 20), len, -0.0055, 0)], pink, arm); // TPU foot
    add(
      [-0.003, 0, 0.003].map((z) => cable([[0.03, 0.003, z], [0.06, 0.0038, z], [0.092, 0.0036, z], [0.1, 0.006, z]], 0.0009, 10)),
      m.rubber,
      arm
    );
    lamp(arm, cfg.z < 0 ? 0x22ff7a : 0xff3b3b, 0.0032, len - 0.021, 0.0042, 0);
  });
  add([box(0.04, 0.0025, 0.13, 0.001, 0, deck - 0.0035, 0), box(0.034, 0.002, 0.128, 0.0009, 0, deck + 0.026, 0.002)], m.carbon);
  const posts = [-0.056, -0.024, 0.024, 0.056].flatMap((z) => [[-0.0145, z], [0.0145, z]]);
  add(posts.map(([x, z]) => rod([x, deck, z], [x, deck + 0.025, z], 0.0022, 0.0022, 8)), pink);
  // ESC + flight controller stack, video transmitter
  add([box(0.033, 0.0022, 0.033, 0.0006, 0, deck + 0.007, 0), box(0.029, 0.0018, 0.029, 0.0006, 0, deck + 0.015, 0), box(0.02, 0.006, 0.02, 0.001, 0, deck + 0.008, 0.04)], pcb);

  // Camera between TPU cheeks, tilted up for forward flight
  add([box(0.0035, 0.024, 0.02, 0.0012, 0.0115, deck + 0.013, -0.063), box(0.0035, 0.024, 0.02, 0.0012, -0.0115, deck + 0.013, -0.063)], pink);
  const cam = new THREE.Group();
  cam.position.set(0, deck + 0.013, -0.064);
  cam.rotation.x = 0.42;
  root.add(cam);
  add([box(0.019, 0.019, 0.016, 0.002), place(cyl(0.0065, 0.0072, 0.01, 24), 0, 0, -0.012, Math.PI / 2)], m.plastic, cam);
  add(place(new THREE.SphereGeometry(0.0055, 20, 12).scale(1, 1, 0.4), 0, 0, -0.017), m.lens, cam);

  // 6S pack strapped on top, XT60 pigtail
  const label = paint(256, 96, (ctx) => {
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(0, 0, 256, 96);
    ctx.fillStyle = '#ec4899';
    ctx.fillRect(0, 0, 256, 14);
    ctx.fillStyle = '#f8fafc';
    ctx.font = 'bold 40px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('6S 1300', 128, 66);
  });
  const by = deck + 0.047;
  add(box(0.037, 0.037, 0.078, 0.005, 0, by, 0.004), m.plastic);
  add(
    [
      place(new THREE.PlaneGeometry(0.05, 0.019), 0.0187, by, 0.004, 0, Math.PI / 2),
      place(new THREE.PlaneGeometry(0.05, 0.019), -0.0187, by, 0.004, 0, -Math.PI / 2),
      place(new THREE.PlaneGeometry(0.05, 0.026), 0, by + 0.0188, 0.004, -Math.PI / 2, 0, Math.PI / 2),
    ],
    std(0xffffff, 0.5, 0, { map: label })
  );
  add([-0.018, 0.026].map((z) => box(0.0395, 0.041, 0.011, 0.005, 0, by - 0.001, z)), lime);
  add(cable([[0.006, by, 0.043], [0.01, by - 0.004, 0.06], [0.012, by - 0.026, 0.066], [0.008, deck + 0.008, 0.052]], 0.0018), std(0xb91c1c, 0.6));
  add(cable([[-0.002, by, 0.043], [0.002, by - 0.004, 0.063], [0.004, by - 0.028, 0.068], [0.002, deck + 0.008, 0.052]], 0.0018), m.rubber);
  // Circular-polarised video antenna and receiver whiskers
  add(rod([0, deck + 0.02, 0.062], [0, deck + 0.066, 0.092], 0.0013, 0.0013, 8), m.rubber);
  add(place(turned([[0.0001, -0.007], [0.0075, -0.006], [0.0085, 0], [0.007, 0.0075], [0.0001, 0.009]], 24), 0, deck + 0.072, 0.096, 0.58), pink);
  add([-1, 1].map((s) => rod([s * 0.01, deck + 0.02, 0.064], [s * 0.034, deck + 0.05, 0.078], 0.0008, 0.0006, 6)), m.rubber);

  const payload = add(box(0.03, 0.012, 0.045, 0.003, 0, deck - 0.0005, -0.002), std(0xf59e0b, 0.45));
  payload.visible = false;

  const rotors = spec.rotors.map((cfg) =>
    buildRotor(root, m, cfg, {
      y: deck + 0.0025, r: 0.0138, h: 0.0185, propR: spec.propRadius, chord: 0.0165, pitch: 0.11, blades: 3,
      color: cfg.z < 0 ? 0xa3e635 : 0xec4899,
    })
  );
  return {
    root,
    rotors,
    updateVisuals(q, dt) {
      payload.visible = q.payloadMass > 0.01;
      animateRotors(rotors, q.motorOmega, spec.maxOmegaNom, dt);
    },
  };
}

// ---------------------------------------------------------------------
// 900 mm camera hexacopter
// ---------------------------------------------------------------------
export function createHexaModel() {
  const spec = HEXA_SPECS;
  const root = new THREE.Group();
  const m = palette();
  const add = adder(root);
  const red = std(0xdc2626, 0.4, 0.15);
  const dark = std(0x2b323a, 0.45, 0.25);
  const len = spec.armLength;

  // Hub: two hexagonal plates, moulded shell, twin batteries behind
  add([cyl(0.128, 0.128, 0.004, 6), cyl(0.128, 0.128, 0.004, 6).translate(0, 0.044, 0)], m.carbon);
  add(
    turned([[0.12, 0.046], [0.123, 0.052], [0.112, 0.078], [0.082, 0.1], [0.04, 0.111], [0.0001, 0.113]], 48),
    m.white
  );
  add(turned([[0.1245, 0.044], [0.1265, 0.048], [0.1245, 0.053]], 48), red);
  add([-1, 1].map((s) => box(0.062, 0.05, 0.15, 0.008, s * 0.036, 0.021, 0.055)), m.plastic);
  add([-1, 1].map((s) => box(0.05, 0.012, 0.004, 0.0015, s * 0.036, 0.028, 0.131)), std(0x22c55e, 0.4));

  // Twin GPS masts
  [-1, 1].forEach((s) => {
    add(rod([s * 0.055, 0.09, 0.05], [s * 0.075, 0.185, 0.07], 0.0035, 0.0035, 10), m.carbon);
    add(place(turned([[0.0001, -0.006], [0.028, -0.006], [0.031, 0], [0.024, 0.009], [0.0001, 0.012]], 32), s * 0.075, 0.19, 0.07), m.white);
  });

  spec.rotors.forEach((cfg) => {
    const front = cfg.z < -0.2;
    const arm = armFrame(root, cfg, 0.022);
    add([rod([0.1, 0, 0], [len, 0, 0], 0.0125, 0.0115, 20)], m.carbon, arm);
    add([box(0.05, 0.036, 0.036, 0.007, 0.135, 0, 0), place(cyl(0.0085, 0.0085, 0.044, 18), 0.147, 0, 0)], dark, arm); // folding joint
    add(place(cyl(0.029, 0.025, 0.02), len, 0.001, 0), m.plastic, arm);
    add(rod([0.22, 0, 0], [0.25, 0, 0], 0.0134, 0.0132, 20), front ? red : m.white, arm);
    lamp(arm, front ? 0x22ff7a : 0xff3b3b, 0.009, len, -0.0115, 0);
  });

  // Splayed landing gear
  const foot = -spec.skidHeight + 0.0085;
  [-1, 1].forEach((s) => {
    add(
      struts([
        [[s * 0.075, 0, 0], [s * 0.2, foot, 0], 0.0095, 0.008],
        [[s * 0.2, foot, -0.17], [s * 0.2, foot, 0.17], 0.0075],
      ]),
      m.carbon
    );
    add([-0.15, 0.15].map((z) => rod([s * 0.2, foot, z - 0.022], [s * 0.2, foot, z + 0.022], 0.0085, 0.0085, 14)), m.rubber);
    add([box(0.03, 0.026, 0.034, 0.006, s * 0.083, -0.014, 0), box(0.022, 0.022, 0.03, 0.005, s * 0.199, foot + 0.004, 0)], dark);
  });

  // Three-axis gimbal with a cinema camera
  const gimbal = new THREE.Group();
  gimbal.position.set(0, -0.028, -0.02);
  root.add(gimbal);
  add(
    [
      ...[[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([x, z]) => place(new THREE.SphereGeometry(0.0095, 14, 10), x * 0.034, 0.013, z * 0.034)),
    ],
    m.rubber,
    gimbal
  );
  add([box(0.086, 0.005, 0.086, 0.002), place(cyl(0.02, 0.022, 0.026), 0, -0.016, 0)], m.carbon, gimbal);
  const yaw = new THREE.Group();
  yaw.position.y = -0.03;
  gimbal.add(yaw);
  add(
    [
      ...struts([[[0, 0, 0], [0, -0.006, 0.075], 0.0075], [[0, -0.006, 0.075], [0, -0.075, 0.078], 0.0075]]),
      place(cyl(0.02, 0.02, 0.022), 0, -0.078, 0.07, Math.PI / 2),
      ...struts([[[0, -0.078, 0.058], [0.078, -0.078, 0.05], 0.0065], [[0.078, -0.078, 0.05], [0.078, -0.078, 0], 0.0065]]),
      place(cyl(0.018, 0.018, 0.02), 0.069, -0.078, 0, 0, 0, Math.PI / 2),
    ],
    dark,
    yaw
  );
  const camera = new THREE.Group();
  camera.position.set(0, -0.078, 0);
  yaw.add(camera);
  add([box(0.1, 0.07, 0.074, 0.008), box(0.034, 0.02, 0.05, 0.005, 0, 0.042, 0)], m.plastic, camera);
  add([place(cyl(0.031, 0.029, 0.055, 36), 0, 0, -0.06, Math.PI / 2), place(cyl(0.034, 0.034, 0.012, 36), 0, 0, -0.082, Math.PI / 2)], dark, camera);
  add(place(new THREE.TorusGeometry(0.0315, 0.0022, 8, 36), 0, 0, -0.07), red, camera);
  add(place(new THREE.SphereGeometry(0.029, 28, 16).scale(1, 1, 0.3), 0, 0, -0.085), m.lens, camera);

  const payload = new THREE.Group();
  payload.position.set(0, -0.02, 0.1);
  payload.visible = false;
  root.add(payload);
  add(box(0.14, 0.07, 0.1, 0.01, 0, -0.03, 0.03), std(0xf59e0b, 0.45, 0.05), payload);

  const rotors = spec.rotors.map((cfg) =>
    buildRotor(root, m, cfg, {
      y: 0.033, r: 0.025, h: 0.031, propR: spec.propRadius, chord: 0.036, pitch: 0.135, blades: 2, color: 0x1f262e,
      tipColor: 0xdc2626, discColor: 0x94a3b8,
    })
  );
  const e = new THREE.Euler();
  return {
    root,
    rotors,
    updateVisuals(q, dt) {
      // The gimbal holds the camera level while the airframe tilts
      e.setFromQuaternion(q.quaternion, 'YXZ');
      camera.rotation.set(THREE.MathUtils.clamp(-e.x, -0.7, 0.7) - 0.12, 0, THREE.MathUtils.clamp(-e.z, -0.6, 0.6));
      payload.visible = q.payloadMass > 0.02;
      payload.scale.setScalar(0.6 + (q.payloadMass / (1.4 * spec.payloadScale)) * 0.5);
      animateRotors(rotors, q.motorOmega, spec.maxOmegaNom, dt);
    },
  };
}

// ---------------------------------------------------------------------
// Agricultural octocopter with a 16-litre spray tank
// ---------------------------------------------------------------------
export function createOctoModel() {
  const spec = OCTO_SPECS;
  const root = new THREE.Group();
  const m = palette();
  const add = adder(root);
  const green = std(0x15803d, 0.42, 0.1);
  const yellow = std(0xfacc15, 0.45, 0.05);
  const dark = std(0x2b323a, 0.45, 0.25);
  const len = spec.armLength;
  const armY = 0.06;

  // Central frame ring + avionics canopy + battery in the rear bay
  add([cyl(0.27, 0.27, 0.008, 8).rotateY(Math.PI / 8).translate(0, armY - 0.03, 0), cyl(0.27, 0.27, 0.008, 8).rotateY(Math.PI / 8).translate(0, armY + 0.03, 0)], m.carbon);
  add(
    hull(
      [
        [-0.31, 0.03, 0.01, 0.01, 0.1],
        [-0.28, 0.13, 0.045, 0.02, 0.1],
        [-0.18, 0.18, 0.1, 0.02, 0.1],
        [0.0, 0.185, 0.12, 0.02, 0.1],
        [0.09, 0.17, 0.105, 0.02, 0.1],
        [0.12, 0.15, 0.08, 0.02, 0.1],
      ],
      { rings: 36, seg: 40, power: 2.8 }
    ),
    green
  );
  add(box(0.22, 0.13, 0.17, 0.012, 0, 0.155, 0.2), m.plastic);
  add([box(0.225, 0.02, 0.175, 0.006, 0, 0.19, 0.2), rod([-0.06, 0.235, 0.2], [0.06, 0.235, 0.2], 0.007, 0.007, 12), ...struts([[[-0.06, 0.235, 0.2], [-0.06, 0.21, 0.2], 0.007], [[0.06, 0.235, 0.2], [0.06, 0.21, 0.2], 0.007]])], yellow);
  // Forward obstacle radar and camera
  add(box(0.1, 0.05, 0.03, 0.008, 0, 0.045, -0.29), m.plastic);
  add(place(new THREE.SphereGeometry(0.014, 18, 12).scale(1, 1, 0.4), 0.025, 0.045, -0.306), m.lens);
  // RTK antennas
  add([-1, 1].map((s) => rod([s * 0.13, 0.16, 0.08], [s * 0.13, 0.33, 0.08], 0.006, 0.005, 10)), m.carbon);
  add([-1, 1].map((s) => place(turned([[0.0001, -0.01], [0.04, -0.01], [0.044, 0], [0.03, 0.016], [0.0001, 0.02]], 32), s * 0.13, 0.335, 0.08)), m.white);

  spec.rotors.forEach((cfg, i) => {
    const front = cfg.z < 0;
    const arm = armFrame(root, cfg, armY);
    add(rod([0.2, 0, 0], [len, 0, 0], 0.021, 0.019, 22), m.carbon, arm);
    add([box(0.09, 0.062, 0.062, 0.012, 0.27, 0, 0), place(cyl(0.014, 0.014, 0.078, 18), 0.295, 0, 0)], dark, arm);
    add(rod([0.6, 0, 0], [0.655, 0, 0], 0.0225, 0.022, 22), front ? yellow : m.white, arm);
    add(place(cyl(0.05, 0.043, 0.036), len, 0.002, 0), m.plastic, arm);
    lamp(arm, front ? 0x22ff7a : 0xff3b3b, 0.014, len, -0.02, 0);
    // Spray nozzles hang under every second motor
    if (i % 2 === 0) {
      add(rod([len, -0.018, 0], [len, -0.17, 0], 0.008, 0.008, 12), m.carbon, arm);
      add([place(cyl(0.024, 0.03, 0.05), len, -0.19, 0), place(cyl(0.034, 0.034, 0.006), len, -0.219, 0)], yellow, arm);
      add(cable([[0.2, -0.05, 0.02], [0.45, -0.034, 0.022], [0.8, -0.034, 0.02], [len - 0.01, -0.12, 0.012]], 0.005, 20), std(0x0ea5e9, 0.4), arm);
    }
  });

  // Tank: translucent shell with the liquid level following the payload slider
  const tankSections = (k) => [
    [-0.23, 0.05 * k, 0.03 * k, 0.03 * k, -0.17],
    [-0.21, 0.15 * k, 0.12 * k, 0.12 * k, -0.17],
    [-0.1, 0.19 * k, 0.155 * k, 0.16 * k, -0.17],
    [0.1, 0.19 * k, 0.155 * k, 0.16 * k, -0.17],
    [0.21, 0.15 * k, 0.12 * k, 0.12 * k, -0.17],
    [0.23, 0.05 * k, 0.03 * k, 0.03 * k, -0.17],
  ];
  const tank = add(
    hull(tankSections(1), { rings: 26, seg: 36, power: 3.2 }),
    new THREE.MeshPhysicalMaterial({ color: 0xf1f5f9, roughness: 0.25, transparent: true, opacity: 0.42, clearcoat: 0.6, depthWrite: false })
  );
  tank.renderOrder = 2;
  const level = new THREE.Plane(new THREE.Vector3(0, -1, 0), 0);
  const liquid = add(
    hull(tankSections(0.95), { rings: 26, seg: 36, power: 3.2 }),
    std(0x38bdf8, 0.2, 0, { clippingPlanes: [level], side: THREE.DoubleSide })
  );
  add([place(cyl(0.055, 0.055, 0.03, 32), 0, -0.02, -0.13), box(0.05, 0.05, 0.09, 0.01, 0, -0.345, 0)], dark);

  // Tubular landing frame
  const foot = -spec.skidHeight + 0.0165;
  [-1, 1].forEach((s) => {
    add(
      struts([
        [[s * 0.2, armY - 0.03, -0.17], [s * 0.36, foot, -0.24], 0.0145],
        [[s * 0.2, armY - 0.03, 0.17], [s * 0.36, foot, 0.24], 0.0145],
        [[s * 0.36, foot, -0.4], [s * 0.36, foot, 0.4], 0.0145],
        [[s * 0.285, -0.27, -0.206], [s * 0.285, -0.27, 0.206], 0.009],
      ]),
      m.carbon
    );
    add([-0.36, 0.36].map((z) => rod([s * 0.36, foot, z - 0.04], [s * 0.36, foot, z + 0.04], 0.0165, 0.0165, 16)), m.rubber);
  });
  add([-0.206, 0.206].map((z) => rod([-0.285, -0.27, z], [0.285, -0.27, z], 0.009, 0.009, 12)), m.carbon);

  const rotors = spec.rotors.map((cfg) =>
    buildRotor(root, m, cfg, {
      y: armY + 0.02, r: 0.046, h: 0.052, propR: spec.propRadius, chord: 0.072, pitch: 0.24, blades: 2, color: 0x1f262e,
      tipColor: 0xfacc15, discColor: 0x94a3b8,
    })
  );
  return {
    root,
    rotors,
    updateVisuals(q, dt) {
      const fill = q.payloadMass / (1.4 * spec.payloadScale);
      liquid.visible = fill > 0.02;
      // World-space clipping plane: the surface stays horizontal while the tank tilts
      level.constant = q.position.y - 0.33 + fill * 0.3;
      animateRotors(rotors, q.motorOmega, spec.maxOmegaNom, dt);
    },
  };
}
