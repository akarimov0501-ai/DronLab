import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import { DRONE_SPECS, MOTOR_CONFIG } from '../physics/dronePhysics.js';
import { blurDisc, cable, hull, paint, place, propBlade, rod, setRotorBlur, solid, turned } from './shapes.js';

/**
 * 450 mm carbon X-frame research quadcopter (nose = -Z, front = blue, rear = orange).
 * Everything is modelled at real scale in metres; motor positions, propeller
 * radius and skid height come straight from the physics constants.
 */

// Propeller radius the blade meshes are modelled at; the lab can change the live value
const PROP_R = DRONE_SPECS.propRadius;

function carbonTexture() {
  return paint(
    64,
    64,
    (ctx) => {
      ctx.fillStyle = '#ffffff';
      ctx.fillRect(0, 0, 64, 64);
      ctx.fillStyle = 'rgba(0,0,0,0.42)';
      // 2x2 twill weave
      for (let y = 0; y < 8; y++) {
        for (let x = 0; x < 8; x++) {
          if ((x + y) % 4 < 2) ctx.fillRect(x * 8, y * 8, 8, 8);
        }
      }
    },
    { repeat: [28, 28] }
  );
}

/** Flat plate cut from an outline (x, z points) with optional round holes. */
function plate(outline, holes, thickness) {
  const shape = new THREE.Shape(outline.map(([x, z]) => new THREE.Vector2(x, z)));
  holes.forEach(([x, z, rx, rz = rx]) => {
    shape.holes.push(new THREE.Path().absellipse(x, z, rx, rz, 0, Math.PI * 2, true));
  });
  const geo = new THREE.ExtrudeGeometry(shape, {
    depth: thickness,
    bevelEnabled: true,
    bevelThickness: 0.0008,
    bevelSize: 0.0008,
    bevelSegments: 2,
    curveSegments: 18,
  });
  return geo.rotateX(Math.PI / 2).translate(0, thickness / 2, 0);
}

export function createQuadModel() {
  const root = new THREE.Group();
  const std = (color, roughness, metalness, extra) =>
    new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra });

  const carbonMat = std(0x3a4149, 0.38, 0.25, { map: carbonTexture() });
  const tubeMat = std(0x23282e, 0.34, 0.3);
  const plasticMat = std(0x14181d, 0.55, 0.05);
  const shellMat = new THREE.MeshPhysicalMaterial({
    color: 0xe8edf2,
    roughness: 0.32,
    metalness: 0,
    clearcoat: 0.7,
    clearcoatRoughness: 0.2,
  });
  const accentMat = std(0x0ea5e9, 0.35, 0.35);
  const alloyMat = std(0xc2c9d1, 0.28, 0.9);
  const copperMat = std(0xc8702a, 0.35, 0.85);
  const pcbMat = std(0x0b6b4a, 0.5, 0.1);
  const goldMat = std(0xe0b04a, 0.3, 0.9);
  const rubberMat = std(0x101214, 0.95, 0);
  const wireRed = std(0xb91c1c, 0.6, 0);
  const wireBlack = std(0x111315, 0.6, 0);
  const lensMat = new THREE.MeshPhysicalMaterial({
    color: 0x0b1a33,
    roughness: 0.04,
    metalness: 0.1,
    clearcoat: 1,
  });
  const add = (geo, mat, parent = root) => {
    const m = solid(geo, mat);
    parent.add(m);
    return m;
  };

  // ------------------------------------------------------------------
  // Centre frame: two carbon plates, standoffs, flight stack
  // ------------------------------------------------------------------
  const oct = (w, l, c) => [
    [-w + c, -l], [w - c, -l], [w, -l + c], [w, l - c], [w - c, l], [-w + c, l], [-w, l - c], [-w, -l + c],
  ];
  add(
    [
      plate(oct(0.07, 0.098, 0.03), [[0, 0.055, 0.018], [0, -0.055, 0.018], [0.045, 0, 0.011, 0.02], [-0.045, 0, 0.011, 0.02]], 0.0025).translate(0, -0.006, 0),
      plate(oct(0.062, 0.09, 0.028), [[0.043, 0, 0.009, 0.018], [-0.043, 0, 0.009, 0.018]], 0.0025).translate(0, 0.034, 0),
    ],
    carbonMat
  );
  const posts = [[0.052, 0.062], [-0.052, 0.062], [0.052, -0.062], [-0.052, -0.062]];
  add(posts.map(([x, z]) => rod([x, -0.006, z], [x, 0.034, z], 0.0036, 0.0036, 6)), accentMat);
  add(
    posts.flatMap(([x, z]) => [
      place(new THREE.CylinderGeometry(0.0034, 0.0034, 0.0028, 12), x, 0.0372, z),
      place(new THREE.CylinderGeometry(0.0034, 0.0034, 0.0028, 12), x, -0.0092, z),
    ]),
    alloyMat
  );
  add([place(new RoundedBoxGeometry(0.04, 0.0016, 0.04, 1, 0.0006), 0, 0.006, 0), place(new RoundedBoxGeometry(0.036, 0.0016, 0.036, 1, 0.0006), 0, 0.017, 0)], pcbMat);
  add(
    [
      place(new RoundedBoxGeometry(0.012, 0.003, 0.012, 1, 0.0006), 0, 0.0195, 0),
      place(new RoundedBoxGeometry(0.007, 0.0025, 0.007, 1, 0.0005), 0.011, 0.0193, 0.01),
      place(new RoundedBoxGeometry(0.02, 0.005, 0.008, 1, 0.001), 0, 0.0095, 0.014),
      ...[[0.015, 0.015], [-0.015, 0.015], [0.015, -0.015], [-0.015, -0.015]].map(([x, z]) =>
        rod([x, -0.005, z], [x, 0.02, z], 0.0016, 0.0016, 8)
      ),
    ],
    plasticMat
  );

  // ------------------------------------------------------------------
  // 4S LiPo with label, straps, leads and XT60 plug
  // ------------------------------------------------------------------
  const label = paint(256, 128, (ctx) => {
    ctx.fillStyle = '#1b2430';
    ctx.fillRect(0, 0, 256, 128);
    ctx.fillStyle = '#facc15';
    ctx.fillRect(0, 0, 256, 20);
    ctx.fillRect(0, 108, 256, 20);
    ctx.fillStyle = '#f8fafc';
    ctx.font = 'bold 38px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('4S 14.8V', 128, 62);
    ctx.font = '22px sans-serif';
    ctx.fillText('4500 mAh LiPo', 128, 92);
  });
  add(place(new RoundedBoxGeometry(0.046, 0.036, 0.132, 4, 0.006), 0, 0.0565, 0.014), plasticMat);
  const labelMat = std(0xffffff, 0.5, 0, { map: label });
  add(
    [
      place(new THREE.PlaneGeometry(0.076, 0.036), 0, 0.0747, 0.014, -Math.PI / 2, 0, Math.PI / 2),
      place(new THREE.PlaneGeometry(0.076, 0.026), 0.0232, 0.0565, 0.014, 0, Math.PI / 2),
      place(new THREE.PlaneGeometry(0.076, 0.026), -0.0232, 0.0565, 0.014, 0, -Math.PI / 2),
    ],
    labelMat
  );
  add([-0.036, 0.064].map((z) => place(new RoundedBoxGeometry(0.0495, 0.041, 0.014, 3, 0.006), 0, 0.0562, z)), accentMat);
  add(cable([[0.008, 0.06, 0.079], [0.012, 0.064, 0.1], [0.02, 0.04, 0.108], [0.016, 0.016, 0.094], [0.01, 0.012, 0.05]], 0.0022), wireRed);
  add(cable([[-0.004, 0.06, 0.079], [0.002, 0.064, 0.104], [0.012, 0.04, 0.114], [0.009, 0.014, 0.096], [0.002, 0.012, 0.05]], 0.0022), wireBlack);
  add(place(new RoundedBoxGeometry(0.016, 0.016, 0.009, 2, 0.002), 0.0155, 0.04, 0.111), goldMat);

  // ------------------------------------------------------------------
  // Nose canopy + stabilised camera, GPS mast, radio antennas
  // ------------------------------------------------------------------
  add(
    hull(
      [
        [-0.118, 0.012, 0.004, 0.003, 0.03],
        [-0.108, 0.03, 0.016, 0.01, 0.033],
        [-0.088, 0.041, 0.028, 0.013, 0.037],
        [-0.066, 0.042, 0.032, 0.0, 0.039],
        [-0.054, 0.036, 0.024, 0.0, 0.039],
      ],
      { rings: 22, seg: 30, power: 2.5 }
    ),
    shellMat
  );
  add(
    [
      place(new THREE.BoxGeometry(0.044, 0.003, 0.02), 0, 0.006, -0.104),
      place(new THREE.BoxGeometry(0.0025, 0.03, 0.016), 0.021, 0.013, -0.112),
      place(new THREE.BoxGeometry(0.0025, 0.03, 0.016), -0.021, 0.013, -0.112),
    ],
    carbonMat
  );
  add(
    [
      place(new RoundedBoxGeometry(0.032, 0.026, 0.024, 3, 0.005), 0, 0.014, -0.114),
      place(new THREE.CylinderGeometry(0.0105, 0.0115, 0.008, 28), 0, 0.014, -0.1285, Math.PI / 2),
    ],
    plasticMat
  );
  add(place(new THREE.SphereGeometry(0.0085, 24, 14).scale(1, 1, 0.35), 0, 0.014, -0.1325), lensMat);

  add(rod([0, 0.034, 0.082], [0, 0.112, 0.088], 0.0032, 0.0032, 12), tubeMat);
  add(
    turned([[0.001, -0.005], [0.022, -0.005], [0.0255, -0.002], [0.0255, 0.002], [0.021, 0.0065], [0.01, 0.0085], [0.001, 0.009]], 36).translate(0, 0.117, 0.088),
    shellMat
  );
  add(place(new THREE.ConeGeometry(0.004, 0.011, 3).scale(1, 1, 0.3), 0, 0.1262, 0.086, -Math.PI / 2), accentMat);
  add(
    [-1, 1].flatMap((s) => [
      rod([s * 0.034, 0.03, 0.09], [s * 0.062, 0.082, 0.128], 0.0017, 0.0013, 8),
      rod([s * 0.055, 0.069, 0.1185], [s * 0.062, 0.082, 0.128], 0.003, 0.003, 10),
    ]),
    rubberMat
  );

  // ------------------------------------------------------------------
  // Landing gear: splayed carbon legs on foam-tipped skids
  // ------------------------------------------------------------------
  const skidY = -DRONE_SPECS.skidHeight + 0.0065;
  [-1, 1].forEach((s) => {
    const x = s * 0.1;
    add(
      [
        rod([x, skidY, -0.105], [x, skidY, 0.105], 0.0045, 0.0045, 14),
        ...[-0.05, 0.05].map((z) => rod([s * 0.052, -0.006, z * 0.9], [x, skidY, z], 0.0042, 0.0036, 14)),
        rod([s * 0.0765, skidY * 0.55, -0.047], [s * 0.0765, skidY * 0.55, 0.047], 0.0028, 0.0028, 10),
      ],
      tubeMat
    );
    add([-0.092, 0.092].map((z) => rod([x, skidY, z - 0.02], [x, skidY, z + 0.02], 0.0068, 0.0068, 16)), rubberMat);
    add(
      [-0.05, 0.05].flatMap((z) => [
        place(new RoundedBoxGeometry(0.016, 0.011, 0.016, 2, 0.003), s * 0.053, -0.012, z * 0.9),
        place(new RoundedBoxGeometry(0.012, 0.012, 0.014, 2, 0.003), x, skidY + 0.002, z),
      ]),
      plasticMat
    );
  });

  // ------------------------------------------------------------------
  // Dynamic payload pod (scaled and shifted by the scene with mass / CoG)
  // ------------------------------------------------------------------
  const payload = new THREE.Group();
  payload.position.y = -0.042;
  payload.visible = false;
  root.add(payload);
  add(place(new RoundedBoxGeometry(0.09, 0.042, 0.11, 4, 0.007), 0, -0.004, 0), std(0xf59e0b, 0.45, 0.05), payload);
  add(
    [-0.032, 0.032].map((z) => place(new RoundedBoxGeometry(0.093, 0.046, 0.008, 2, 0.003), 0, -0.004, z)),
    plasticMat,
    payload
  );
  add([-0.022, 0.022].map((x) => rod([x, 0.034, 0], [x, 0.014, 0], 0.003, 0.003, 10)), alloyMat, payload);

  // ------------------------------------------------------------------
  // Arms, ESCs, motors, propellers, LEDs
  // ------------------------------------------------------------------
  const rotors = MOTOR_CONFIG.map((cfg) => {
    const front = cfg.z < 0;
    const len = DRONE_SPECS.armLength;
    // Arm frame: +X runs outward from the hub to the motor
    const arm = new THREE.Group();
    arm.rotation.y = -Math.atan2(cfg.z, cfg.x);
    arm.position.y = 0.014;
    root.add(arm);
    add(rod([0.045, 0, 0], [len, 0, 0], 0.0082, 0.0074, 20), tubeMat, arm);
    add(
      [
        place(new RoundedBoxGeometry(0.026, 0.024, 0.026, 3, 0.004), 0.066, 0, 0),
        place(new RoundedBoxGeometry(0.04, 0.007, 0.019, 3, 0.002), 0.126, -0.011, 0),
        place(new THREE.CylinderGeometry(0.0185, 0.0165, 0.013, 32), len, 0, 0),
      ],
      plasticMat,
      arm
    );
    add(rod([0.156, 0, 0], [0.164, 0, 0], 0.0088, 0.0088, 20), front ? accentMat : std(0xf97316, 0.4, 0.2), arm);
    add(
      [-0.004, 0, 0.004].map((z) =>
        cable([[0.146, -0.011, z], [0.175, -0.0125, z], [0.2, -0.01, z], [0.212, -0.002, z]], 0.0012, 12)
      ),
      wireBlack,
      arm
    );
    const led = new THREE.Mesh(
      new THREE.SphereGeometry(0.0085, 18, 12).scale(1, 0.6, 1),
      new THREE.MeshBasicMaterial({ color: front ? 0x22ff7a : 0xff3b3b })
    );
    led.position.set(len, -0.0075, 0);
    arm.add(led);

    // 2212-class outrunner: fixed stator, spinning slotted bell
    const motor = new THREE.Group();
    motor.position.set(cfg.x, 0.02, cfg.z);
    root.add(motor);
    const coils = [];
    for (let i = 0; i < 12; i++) {
      const a = (i / 12) * Math.PI * 2;
      coils.push(place(new THREE.BoxGeometry(0.0055, 0.009, 0.0033), Math.cos(a) * 0.0092, 0.0075, Math.sin(a) * 0.0092, 0, -a));
    }
    add(coils, copperMat, motor);
    add([place(new THREE.CylinderGeometry(0.0125, 0.0135, 0.004, 28), 0, 0.002, 0), rod([0, 0, 0], [0, 0.016, 0], 0.004, 0.004, 14)], alloyMat, motor);

    const spin = new THREE.Group();
    motor.add(spin);
    const spokes = [];
    for (let i = 0; i < 6; i++) {
      const a = (i / 6) * Math.PI * 2;
      spokes.push(place(new THREE.BoxGeometry(0.0095, 0.0022, 0.0042), Math.cos(a) * 0.0082, 0.0172, Math.sin(a) * 0.0082, 0, -a));
    }
    add(
      [
        turned([[0.0129, 0.0045], [0.0142, 0.0045], [0.0142, 0.0165], [0.0132, 0.0184], [0.0115, 0.0184], [0.0129, 0.0155], [0.0129, 0.0045]], 36),
        place(new THREE.CylinderGeometry(0.0046, 0.0056, 0.004, 20), 0, 0.0178, 0),
        ...spokes,
      ],
      alloyMat,
      spin
    );

    // Propeller; its own group so lab-designed diameters can rescale it live
    const prop = new THREE.Group();
    prop.position.y = 0.024;
    spin.add(prop);
    const bladeMat = std(front ? 0x2ea8e6 : 0xf97316, 0.36, 0.02, { transparent: true });
    const tipMat = std(0xf1f5f9, 0.4, 0, { transparent: true });
    const parts = { blade: [], tip: [] };
    // Physics spin +1 is clockwise from above, i.e. rotation about -Y
    const g = propBlade({ radius: PROP_R, root: 0.0065, chord: 0.0255, pitch: 0.114, hand: -cfg.spin, tipBand: 0.07 });
    for (let b = 0; b < 3; b++) {
      for (const k of ['blade', 'tip']) {
        parts[k].push(g[k].clone().rotateX(Math.PI / 2).rotateY((b * Math.PI * 2) / 3));
      }
    }
    add(parts.blade, bladeMat, prop);
    add(parts.tip, tipMat, prop);
    add(new THREE.CylinderGeometry(0.0082, 0.0082, 0.0075, 24), plasticMat, prop);
    add(
      turned([[0.0058, 0.003], [0.0058, 0.008], [0.0045, 0.0115], [0.002, 0.0138], [0.0001, 0.0142]], 24),
      alloyMat,
      prop
    );
    const disc = blurDisc(PROP_R, front ? 0x5cc4f5 : 0xfb9a55);
    disc.rotation.x = -Math.PI / 2;
    disc.position.y = 0.0245;
    motor.add(disc);

    return { cfg, motor, spin, prop, disc, mats: [bladeMat, tipMat] };
  });

  function updateVisuals(quad, dt) {
    payload.visible = quad.payloadMass > 0.02;
    if (payload.visible) {
      payload.scale.setScalar(0.7 + quad.payloadMass * 0.3);
      payload.position.set(quad.cogOffsetX, -0.042, quad.cogOffsetZ);
    }
    const k = DRONE_SPECS.propRadius / PROP_R;
    rotors.forEach((r, i) => {
      const omega = quad.motorOmega[i];
      r.spin.rotation.y -= r.cfg.spin * Math.min(omega, 140) * dt;
      r.prop.scale.set(k, 1, k);
      r.disc.scale.setScalar(k);
      setRotorBlur(Math.min(1, omega / DRONE_SPECS.maxOmegaNom), r.disc, r.mats);
    });
  }

  return { root, rotors, updateVisuals };
}
