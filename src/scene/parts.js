import * as THREE from 'three';
import { airfoil, blurDisc, place, propBlade, rod, setRotorBlur, solid, turned } from './shapes.js';

/** Building blocks shared by the newer aircraft models: materials, rotors, hinged surfaces. */

export const std = (color, roughness, metalness = 0, extra) =>
  new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra });

export function palette() {
  return {
    carbon: std(0x23282e, 0.36, 0.3),
    plastic: std(0x14181d, 0.55, 0.05),
    rubber: std(0x101214, 0.95),
    alloy: std(0xc2c9d1, 0.28, 0.9),
    copper: std(0xc8702a, 0.35, 0.85),
    white: new THREE.MeshPhysicalMaterial({
      color: 0xe8edf2,
      roughness: 0.34,
      clearcoat: 0.6,
      clearcoatRoughness: 0.25,
    }),
    lens: new THREE.MeshPhysicalMaterial({ color: 0x0b1a33, roughness: 0.04, metalness: 0.1, clearcoat: 1 }),
  };
}

export const adder = (root) => (geo, mat, parent = root) => {
  const m = solid(geo, mat);
  parent.add(m);
  return m;
};

export function lamp(parent, color, radius, x, y, z) {
  const m = new THREE.Mesh(new THREE.SphereGeometry(radius, 14, 10), new THREE.MeshBasicMaterial({ color }));
  m.position.set(x, y, z);
  parent.add(m);
  return m;
}

/**
 * Outrunner motor with propeller, axis +Y, standing on (cfg.x, y, cfg.z).
 * `r` is the bell radius, `h` the motor height; everything else scales with them.
 */
export function buildRotor(parent, mats, cfg, { y, r, h, propR, chord, pitch, blades = 2, color, tipColor = 0xf1f5f9, discColor = color, paddle = 0 }) {
  const motor = new THREE.Group();
  motor.position.set(cfg.x, y, cfg.z);
  parent.add(motor);
  const add = adder(motor);
  const coils = Array.from({ length: 12 }, (_, i) => {
    const a = (i / 12) * Math.PI * 2;
    return place(new THREE.BoxGeometry(r * 0.38, h * 0.5, r * 0.24), Math.cos(a) * r * 0.64, h * 0.4, Math.sin(a) * r * 0.64, 0, -a);
  });
  add(coils, mats.copper);
  add(place(new THREE.CylinderGeometry(r * 0.9, r * 0.96, h * 0.16, 28), 0, h * 0.08, 0), mats.alloy);

  const spin = new THREE.Group();
  motor.add(spin);
  const spokes = Array.from({ length: 6 }, (_, i) => {
    const a = (i / 6) * Math.PI * 2;
    return place(new THREE.BoxGeometry(r * 0.66, h * 0.1, r * 0.28), Math.cos(a) * r * 0.58, h * 0.9, Math.sin(a) * r * 0.58, 0, -a);
  });
  add(
    [
      turned([[r * 0.9, h * 0.22], [r, h * 0.22], [r, h * 0.86], [r * 0.93, h * 0.97], [r * 0.8, h * 0.97], [r * 0.9, h * 0.82], [r * 0.9, h * 0.22]], 36),
      place(new THREE.CylinderGeometry(r * 0.32, r * 0.4, h * 0.22, 20), 0, h * 0.93, 0),
      ...spokes,
    ],
    mats.alloy,
    spin
  );

  const prop = new THREE.Group();
  prop.position.y = h * 1.22;
  spin.add(prop);
  const bladeMat = std(color, 0.38, 0.05, { transparent: true });
  const tipMat = std(tipColor, 0.4, 0, { transparent: true });
  // Physics spin +1 is clockwise from above, i.e. rotation about -Y
  const g = propBlade({ radius: propR, root: r * 0.42, chord, pitch, hand: -cfg.spin, tipBand: 0.08, paddle });
  for (const [k, mat] of [['blade', bladeMat], ['tip', tipMat]]) {
    add(
      Array.from({ length: blades }, (_, b) => g[k].clone().rotateX(Math.PI / 2).rotateY((b * Math.PI * 2) / blades)),
      mat,
      prop
    );
  }
  add(new THREE.CylinderGeometry(r * 0.56, r * 0.56, h * 0.3, 24), mats.plastic, prop);
  add(
    turned([[r * 0.38, h * 0.12], [r * 0.38, h * 0.34], [r * 0.28, h * 0.5], [r * 0.12, h * 0.58], [0.0001, h * 0.6]], 24),
    mats.alloy,
    prop
  );
  const disc = blurDisc(propR, discColor);
  disc.rotation.x = -Math.PI / 2;
  disc.position.y = prop.position.y;
  motor.add(disc);
  return { cfg, motor, spin, prop, disc, mats: [bladeMat, tipMat] };
}

export function animateRotors(rotors, motorOmega, maxOmega, dt) {
  rotors.forEach((r, i) => {
    // The visible speed is capped, otherwise the blades alias against the frame rate
    r.spin.rotation.y -= r.cfg.spin * Math.min(motorOmega[i], 140) * dt;
    setRotorBlur(Math.min(1, motorOmega[i] / maxOmega), r.disc, r.mats);
  });
}

/** Pusher / tractor propeller on the Z axis, thrust toward -Z. */
export function buildAxialProp(parent, mats, { x = 0, y, z, propR, chord, pitch, blades = 2, hub, color = 0x232a33, tipColor = 0xf97316 }) {
  const prop = new THREE.Group();
  prop.position.set(x, y, z);
  parent.add(prop);
  const add = adder(prop);
  const bladeMat = std(color, 0.42, 0.15, { transparent: true });
  const tipMat = std(tipColor, 0.45, 0, { transparent: true });
  const g = propBlade({ radius: propR, root: hub * 0.8, chord, pitch, paddle: 0.3 });
  for (const [k, mat] of [['blade', bladeMat], ['tip', tipMat]]) {
    add(Array.from({ length: blades }, (_, b) => place(g[k].clone(), 0, 0, 0, 0, 0, (b * Math.PI * 2) / blades)), mat);
  }
  add(
    turned([[0.0001, -hub * 0.6], [hub, -hub * 0.6], [hub, hub * 0.3], [hub * 0.8, hub * 1.1], [hub * 0.4, hub * 1.7], [0.0001, hub * 1.9]], 32, 'z'),
    mats.alloy
  );
  const disc = blurDisc(propR, 0x9aa7b8);
  disc.position.set(x, y, z + 0.002);
  parent.add(disc);
  return {
    update(rpm, maxRpm, dt) {
      // Turns about -Z, matching the +Z reaction torque in the flight model
      prop.rotation.z -= Math.min((rpm * Math.PI) / 30, 95) * dt;
      setRotorBlur(Math.min(1, rpm / maxRpm), disc, [bladeMat, tipMat]);
    },
  };
}

/**
 * Control surface cut from the trailing part of a wing between stations a and b.
 * Returns deflect(angle): positive = trailing edge toward `down` side of the section.
 */
export function hingedSurface(parent, mat, station, a, b, hinge) {
  const at = (s) => {
    const st = station(s);
    return st.le.clone().addScaledVector(st.chord, hinge);
  };
  const h0 = at(a);
  const axis = at(b).sub(h0).normalize();
  const mid = station(a);
  // + angle must swing the trailing edge away from the suction side, whatever way the span runs
  if (axis.clone().cross(mid.chord).dot(mid.up) > 0) axis.negate();
  const pivot = new THREE.Group();
  pivot.position.copy(h0);
  parent.add(pivot);
  pivot.add(solid(airfoil([station(a), station(b)], { from: hinge, points: 5 }).translate(-h0.x, -h0.y, -h0.z), mat));
  return (angle) => pivot.quaternion.setFromAxisAngle(axis, angle);
}

/** Straight strut list helper: [[from, to, r1, r2?], ...] -> geometries. */
export const struts = (list, seg = 12) => list.map(([a, b, r1, r2 = r1]) => rod(a, b, r1, r2, seg));
