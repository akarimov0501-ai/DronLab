import * as THREE from 'three';
import { FIXED_WING_SPECS } from '../physics/fixedWingPhysics.js';
import { airfoil, blurDisc, hull, paint, place, propBlade, rod, setRotorBlur, solid, turned } from './shapes.js';

/**
 * Procedural 3D model of an MQ-9-class MALE research UAV (nose = -Z, right wing = +X).
 *  - Lofted fuselage with SATCOM hump, chin sensor turret and dorsal intake
 *  - True airfoil wings: hinged flaps + ailerons cut from the same section
 *  - V-tail with mixed ruddervators, short ventral fin
 *  - Twisted 3-blade pusher propeller, folding tricycle gear
 */

const V = (x, y, z) => new THREE.Vector3(x, y, z);
const X_AXIS = V(1, 0, 0);

/** Light grey skin with thin panel lines; multiplied by the material colour. */
function panelTexture(cols, rows) {
  return paint(1024, 1024, (ctx, w, h) => {
    ctx.fillStyle = '#ffffff';
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = 'rgba(40,52,68,0.38)';
    ctx.lineWidth = 1.6;
    rows.forEach((v) => {
      ctx.beginPath();
      ctx.moveTo(0, h * (1 - v));
      ctx.lineTo(w, h * (1 - v));
      ctx.stroke();
    });
    cols.forEach((u) => {
      ctx.beginPath();
      ctx.moveTo(w * u, 0);
      ctx.lineTo(w * u, h);
      ctx.stroke();
    });
  });
}

export function createFixedWingModel() {
  const root = new THREE.Group();
  const std = (color, roughness, metalness, extra) =>
    new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra });

  const bodyMat = std(0xb9c2cc, 0.48, 0.12, {
    map: panelTexture([0.18, 0.32, 0.5, 0.68, 0.82], [0.14, 0.3, 0.44, 0.58, 0.7, 0.82, 0.92]),
  });
  const plainMat = std(0xb9c2cc, 0.48, 0.12);
  const wingMat = std(0xc3cbd4, 0.45, 0.12);
  const surfMat = std(0xa3afbc, 0.5, 0.12);
  const bellyMat = std(0x66717f, 0.55, 0.12);
  const darkMat = std(0x27303c, 0.45, 0.5);
  const holeMat = std(0x07090d, 0.95, 0);
  const chromeMat = std(0xd5dbe2, 0.24, 0.9);
  const lensMat = new THREE.MeshPhysicalMaterial({
    color: 0x0a1424,
    roughness: 0.05,
    metalness: 0.2,
    clearcoat: 1,
    clearcoatRoughness: 0.03,
  });
  const tireMat = std(0x15181c, 0.92, 0);
  const add = (geo, mat, parent = root) => {
    const m = solid(geo, mat);
    parent.add(m);
    return m;
  };

  // ------------------------------------------------------------------
  // 1. FUSELAGE
  // ------------------------------------------------------------------
  // [z, half width, top, bottom, centre y]
  add(
    hull(
      [
        [-1.95, 0.006, 0.006, 0.006, -0.03],
        [-1.9, 0.07, 0.07, 0.055, -0.03],
        [-1.76, 0.132, 0.165, 0.1, -0.02],
        [-1.52, 0.178, 0.262, 0.14, -0.01],
        [-1.22, 0.196, 0.3, 0.165, 0],
        [-0.92, 0.196, 0.265, 0.175, 0],
        [-0.58, 0.19, 0.2, 0.175, 0],
        [-0.1, 0.185, 0.175, 0.17, 0],
        [0.5, 0.178, 0.168, 0.162, 0],
        [1.05, 0.162, 0.16, 0.145, 0.01],
        [1.48, 0.132, 0.135, 0.115, 0.03],
        [1.74, 0.1, 0.1, 0.09, 0.05],
      ],
      { rings: 72, seg: 48 }
    ),
    bodyMat
  );

  // Engine tail ring + twin exhaust stubs
  add(
    [
      place(new THREE.CylinderGeometry(0.102, 0.106, 0.035, 36), 0, 0.055, 1.745, Math.PI / 2),
      rod([0.1, 0.1, 1.42], [0.17, 0.13, 1.6], 0.036, 0.032, 18),
      rod([-0.1, 0.1, 1.42], [-0.17, 0.13, 1.6], 0.036, 0.032, 18),
    ],
    darkMat
  );
  add(
    [
      rod([0.168, 0.129, 1.595], [0.1715, 0.1306, 1.6035], 0.026, 0.026, 18),
      rod([-0.168, 0.129, 1.595], [-0.1715, 0.1306, 1.6035], 0.026, 0.026, 18),
    ],
    holeMat
  );

  // Dorsal intake: lofted scoop with an open, dark mouth
  add(
    hull(
      [
        [0.7, 0.088, 0.062, 0.05, 0.215],
        [0.76, 0.098, 0.074, 0.08, 0.212],
        [1.0, 0.104, 0.076, 0.12, 0.2],
        [1.35, 0.084, 0.05, 0.12, 0.165],
        [1.62, 0.04, 0.012, 0.08, 0.12],
      ],
      { rings: 26, seg: 30, power: 2.6 }
    ),
    plainMat
  );
  add(
    hull(
      [
        [0.694, 0.074, 0.048, 0.036, 0.215],
        [0.72, 0.074, 0.048, 0.036, 0.215],
      ],
      { rings: 1, seg: 30, power: 2.6 }
    ),
    holeMat
  );

  // Belly fairing, antennas, pitot
  add(
    hull(
      [
        [-0.75, 0.02, 0.05, 0.02, -0.13],
        [-0.5, 0.12, 0.06, 0.055, -0.13],
        [0.1, 0.14, 0.06, 0.062, -0.13],
        [0.6, 0.1, 0.05, 0.045, -0.125],
        [0.85, 0.02, 0.04, 0.015, -0.12],
      ],
      { rings: 30, seg: 26 }
    ),
    bellyMat
  );
  const blade = (x, y, z, h, dir = 1) =>
    airfoil(
      [
        { le: V(x, y, z), chord: V(0, 0, 0.11), up: X_AXIS, thick: 0.14 },
        { le: V(x, y + dir * h, z + 0.06), chord: V(0, 0, 0.06), up: X_AXIS, thick: 0.14 },
      ],
      { points: 8 }
    );
  add([blade(0, 0.17, -0.42, 0.13), blade(0, 0.16, 0.2, 0.1), blade(0, -0.18, 0.36, 0.09, -1)], bellyMat);
  add(
    [
      rod([0.1, 0.09, -1.7], [0.1, 0.09, -2.0], 0.009, 0.006, 10),
      place(new THREE.SphereGeometry(0.05, 20, 14).scale(1, 0.5, 1.2), 0, 0.185, 0.0),
    ],
    chromeMat
  );

  // ------------------------------------------------------------------
  // Chin EO/IR sensor turret
  // ------------------------------------------------------------------
  const turret = new THREE.Group();
  turret.position.set(0, -0.225, -1.4);
  root.add(turret);
  add(place(new THREE.CylinderGeometry(0.118, 0.118, 0.1, 36), 0, 0.078, 0), bellyMat, turret);
  add(
    [
      new THREE.SphereGeometry(0.104, 32, 24),
      place(new THREE.TorusGeometry(0.104, 0.006, 8, 36), 0, 0, 0, Math.PI / 2),
      place(new THREE.CylinderGeometry(0.05, 0.056, 0.03, 28), 0.012, -0.012, -0.09, Math.PI / 2),
      place(new THREE.CylinderGeometry(0.023, 0.026, 0.03, 20), -0.056, 0.022, -0.08, Math.PI / 2, 0, 0.5),
    ],
    darkMat,
    turret
  );
  add(
    [
      place(new THREE.SphereGeometry(0.041, 24, 14).scale(1, 1, 0.32), 0.012, -0.012, -0.105),
      place(new THREE.SphereGeometry(0.018, 16, 10).scale(1, 1, 0.4), -0.06, 0.022, -0.094),
    ],
    lensMat,
    turret
  );

  // ------------------------------------------------------------------
  // 2. WINGS — straight trailing edge, tapered, 2.4 deg dihedral
  // ------------------------------------------------------------------
  const halfSpan = FIXED_WING_SPECS.wingspan / 2;
  const ROOT_LE = -0.235;
  const TIP_LE = 0.105;
  const TE = 0.325;
  const HINGE = 0.75; // control surfaces start at 75 % chord

  function buildWing(side) {
    const wing = new THREE.Group();
    wing.position.set(0, 0.05, -0.08);
    wing.rotation.z = side * 0.042;
    root.add(wing);

    const station = (s, shrink = 1) => {
      const f = s / halfSpan;
      const le = THREE.MathUtils.lerp(ROOT_LE, TIP_LE, f);
      const chord = (TE - le) * shrink;
      return {
        le: V(side * s, 0, TE - chord - (1 - shrink) * chord * 0.15),
        chord: V(0, 0, chord),
        up: V(0, 1, 0),
        thick: THREE.MathUtils.lerp(0.165, 0.12, f),
        camber: 0.03,
      };
    };
    const span = (a, b, opts) => airfoil([station(a), station(b)], opts);
    const flapFrom = 0.36;
    const split = 1.62;
    const ailTo = 2.94;
    add(
      [
        span(0.08, flapFrom),
        span(flapFrom, ailTo, { to: HINGE - 0.012 }),
        airfoil([
          station(ailTo),
          station(halfSpan - 0.09),
          station(halfSpan - 0.035, 0.9),
          station(halfSpan - 0.008, 0.68),
          station(halfSpan, 0.4),
        ]),
      ],
      wingMat,
      wing
    );

    // Hinged surface: geometry is moved so the hinge line passes through the pivot origin
    const surface = (a, b) => {
      const hinge = (s) => {
        const st = station(s);
        return st.le.addScaledVector(st.chord, HINGE).add(V(0, 0.012, 0));
      };
      const h0 = hinge(a);
      const axis = hinge(b).sub(h0).normalize();
      if (axis.x < 0) axis.negate(); // + angle = trailing edge down on both wings
      const pivot = new THREE.Group();
      pivot.position.copy(h0);
      add(span(a, b, { from: HINGE, points: 5 }).translate(-h0.x, -h0.y, -h0.z), surfMat, pivot);
      wing.add(pivot);
      return { pivot, axis };
    };
    const flap = surface(flapFrom + 0.008, split - 0.008);
    const aileron = surface(split + 0.008, ailTo - 0.008);

    // Flap-track fairings
    add(
      [0.62, 1.3, 1.95, 2.6].map((s) =>
        place(new THREE.CapsuleGeometry(0.013, 0.13, 6, 10), side * s, -0.026, 0.19, Math.PI / 2)
      ),
      surfMat,
      wing
    );

    // Wingtip navigation light (green right, red left) in a clear housing
    const nav = new THREE.Mesh(
      new THREE.SphereGeometry(0.018, 14, 10).scale(0.9, 0.7, 1.8),
      new THREE.MeshBasicMaterial({ color: side > 0 ? 0x22ff7a : 0xff3b3b })
    );
    nav.position.set(side * (halfSpan - 0.012), 0.004, 0.17);
    wing.add(nav);

    // Sensor pods hang from their own pylons so payload scaling keeps them attached
    const pods = [
      { x: 0.86, z: 0.03, r: 0.078, len: 1, drop: 0.2, mat: plainMat },
      { x: 1.42, z: 0.08, r: 0.05, len: 0.78, drop: 0.15, mat: chromeMat },
    ].map(({ x, z, r, len, drop, mat }) => {
      const pod = new THREE.Group();
      pod.position.set(side * x, -0.02, z);
      wing.add(pod);
      add(
        airfoil([
          { le: V(0, 0.01, -0.15), chord: V(0, 0, 0.32), up: X_AXIS, thick: 0.12 },
          { le: V(0, -drop + r * 0.6, -0.11), chord: V(0, 0, 0.27), up: X_AXIS, thick: 0.13 },
        ]),
        bellyMat,
        pod
      );
      const h = len / 2;
      add(
        hull(
          [
            [-h, 0.004, 0.004, 0.004, -drop],
            [-h * 0.88, r * 0.6, r * 0.6, r * 0.6, -drop],
            [-h * 0.6, r, r, r, -drop],
            [h * 0.4, r, r, r, -drop],
            [h * 0.85, r * 0.55, r * 0.55, r * 0.55, -drop],
            [h, r * 0.16, r * 0.16, r * 0.16, -drop],
          ],
          { rings: 34, seg: 24, power: 2 }
        ),
        mat,
        pod
      );
      add(
        [-1, 1].map((k) =>
          airfoil(
            [
              { le: V(0, -drop, h * 0.66), chord: V(0, 0, 0.12), up: V(0, 1, 0), thick: 0.1 },
              { le: V(k * r * 1.7, -drop, h * 0.66 + 0.06), chord: V(0, 0, 0.07), up: V(0, 1, 0), thick: 0.1 },
            ],
            { points: 6 }
          )
        ),
        bellyMat,
        pod
      );
      return pod;
    });

    return { side, flap, aileron, pods };
  }
  const wings = [buildWing(1), buildWing(-1)];

  // Wing-root fairing blends the wing into the fuselage
  add(
    hull(
      [
        [-0.46, 0.05, 0.02, 0.02, 0.05],
        [-0.3, 0.21, 0.052, 0.045, 0.052],
        [-0.05, 0.235, 0.06, 0.05, 0.056],
        [0.2, 0.215, 0.045, 0.04, 0.052],
        [0.46, 0.05, 0.015, 0.015, 0.045],
      ],
      { rings: 26, seg: 30, power: 2 }
    ),
    plainMat
  );

  // ------------------------------------------------------------------
  // 3. V-TAIL + VENTRAL FIN
  // ------------------------------------------------------------------
  const tails = [1, -1].map((side) => {
    const fin = new THREE.Group();
    fin.position.set(side * 0.06, 0.08, 1.2);
    fin.rotation.z = side * -0.66; // outward cant
    root.add(fin);
    const H = 1.06;
    const station = (y, shrink = 1) => {
      const f = y / H;
      const chord = THREE.MathUtils.lerp(0.46, 0.25, f) * shrink;
      return {
        le: V(0, y, THREE.MathUtils.lerp(0, 0.24, f) + (chord / shrink) * (1 - shrink) * 0.7),
        chord: V(0, 0, chord),
        up: X_AXIS,
        thick: 0.11,
      };
    };
    const HG = 0.68;
    add(
      [
        airfoil([station(0), station(0.14)]),
        airfoil([station(0.14), station(0.96)], { to: HG - 0.014 }),
        airfoil([station(0.96), station(H - 0.03), station(H - 0.006, 0.8), station(H, 0.5)]),
      ],
      wingMat,
      fin
    );
    // Dark tip band sits just proud of the skin
    const band = (y) => {
      const s = station(y);
      s.thick = 0.125;
      return s;
    };
    add(airfoil([band(0.84), band(0.9)], { to: HG - 0.014 }), bellyMat, fin);

    const hinge = (y) => {
      const s = station(y);
      return s.le.addScaledVector(s.chord, HG);
    };
    const h0 = hinge(0.15);
    const pivot = new THREE.Group();
    pivot.position.copy(h0);
    fin.add(pivot);
    add(
      airfoil([station(0.15), station(0.95)], { from: HG, points: 5 }).translate(-h0.x, -h0.y, -h0.z),
      surfMat,
      pivot
    );
    return { side, pivot, axis: hinge(0.95).sub(h0).normalize() };
  });

  // Ventral fin is kept short enough to clear the runway during rotation
  add(
    airfoil([
      { le: V(0, -0.08, 1.16), chord: V(0, 0, 0.4), up: X_AXIS, thick: 0.1 },
      { le: V(0, -0.3, 1.3), chord: V(0, 0, 0.24), up: X_AXIS, thick: 0.1 },
      { le: V(0, -0.325, 1.36), chord: V(0, 0, 0.15), up: X_AXIS, thick: 0.09 },
    ]),
    bellyMat
  );
  const strobe = new THREE.Mesh(
    new THREE.SphereGeometry(0.014, 12, 10),
    new THREE.MeshBasicMaterial({ color: 0xff2d2d })
  );
  strobe.position.set(0, 0.284, 1.0);
  root.add(strobe);

  // ------------------------------------------------------------------
  // 4. PUSHER PROPELLER
  // ------------------------------------------------------------------
  const PROP_R = 0.5; // 1.00 m propeller — the engine lab's default for this airframe
  const prop = new THREE.Group();
  prop.position.set(0, 0.055, 1.8);
  root.add(prop);
  add(
    turned(
      [
        [0.001, -0.035],
        [0.098, -0.035],
        [0.098, 0],
        [0.095, 0.08],
        [0.08, 0.17],
        [0.055, 0.24],
        [0.025, 0.285],
        [0.001, 0.3],
      ],
      40,
      'z'
    ),
    chromeMat,
    prop
  );
  const bladeMat = std(0x232a33, 0.42, 0.25, { transparent: true });
  const tipMat = std(0xf5c518, 0.45, 0, { transparent: true });
  const blades = [];
  const tips = [];
  const g = propBlade({ radius: PROP_R, root: 0.08, chord: 0.088, pitch: 0.77, paddle: 0.7 });
  for (let b = 0; b < 3; b++) {
    const a = (b * Math.PI * 2) / 3;
    blades.push(place(g.blade.clone(), 0, 0, 0.02, 0, 0, a));
    tips.push(place(g.tip.clone(), 0, 0, 0.02, 0, 0, a));
  }
  add(blades, bladeMat, prop);
  add(tips, tipMat, prop);
  const disc = blurDisc(PROP_R, 0x9aa7b8);
  disc.position.set(0, 0.055, 1.82);
  root.add(disc);

  // ------------------------------------------------------------------
  // 5. RETRACTABLE TRICYCLE GEAR — legs fold aft into the belly
  // ------------------------------------------------------------------
  const DOWN = new THREE.Quaternion();
  function buildLeg(hip, wheelX, r) {
    const leg = new THREE.Group();
    leg.position.set(...hip);
    root.add(leg);
    const axleY = -FIXED_WING_SPECS.gearHeight + r - hip[1]; // tyre touches the ground plane
    const wx = wheelX - hip[0];
    const s = Math.sign(wx);
    const end = [wx - s * 0.05, axleY, 0];
    const mid = [end[0] * 0.55, axleY * 0.55, 0];
    add([rod([0, 0.03, 0], mid, 0.024, 0.02, 14), rod([0, 0, 0.13], mid, 0.009, 0.009, 8)], plainMat, leg);

    const metal = [
      rod(mid, end, 0.013, 0.013, 14),
      place(new THREE.CylinderGeometry(r * 0.56, r * 0.56, 0.05, 24), wx, axleY, 0, 0, 0, Math.PI / 2),
    ];
    if (s) metal.push(rod(end, [wx, axleY, 0], 0.012, 0.012, 10));
    else {
      // Nose fork straddles the wheel
      metal.pop();
      metal.pop();
      metal.push(
        rod(mid, [0, axleY + r + 0.03, 0], 0.013, 0.013, 14),
        rod([-0.04, axleY + r + 0.03, 0], [0.04, axleY + r + 0.03, 0], 0.012, 0.012, 10),
        rod([-0.04, axleY + r + 0.03, 0], [-0.04, axleY, 0.012], 0.009, 0.009, 10),
        rod([0.04, axleY + r + 0.03, 0], [0.04, axleY, 0.012], 0.009, 0.009, 10),
        rod([-0.046, axleY, 0.006], [0.046, axleY, 0.006], 0.008, 0.008, 10),
        place(new THREE.CylinderGeometry(r * 0.56, r * 0.56, 0.04, 24), 0, axleY, 0, 0, 0, Math.PI / 2)
      );
    }
    add(metal, chromeMat, leg);
    const tube = r * 0.27;
    add(
      place(new THREE.TorusGeometry(r - tube, tube, 14, 32), wx, axleY, 0, 0, Math.PI / 2),
      tireMat,
      leg
    );
    const stowed = new THREE.Quaternion().setFromUnitVectors(
      V(wx, axleY, 0).normalize(),
      V(-s * 0.12, 0.1, 1).normalize()
    );
    return { leg, stowed };
  }
  const gear = [
    buildLeg([0, -0.12, -1.02], 0, 0.08),
    buildLeg([0.13, -0.11, 0.14], 0.5, 0.105),
    buildLeg([-0.13, -0.11, 0.14], -0.5, 0.105),
  ];

  // ------------------------------------------------------------------
  // PER-FRAME ANIMATION
  // ------------------------------------------------------------------
  function updateVisuals(plane, dt) {
    // Turns about -Z, matching the +Z reaction torque in the flight model
    const omega = (plane.propRPM * 2 * Math.PI) / 60;
    prop.rotation.z -= Math.min(omega, 95) * dt;
    setRotorBlur(Math.min(1, plane.propRPM / FIXED_WING_SPECS.maxPropRPM), disc, [bladeMat, tipMat]);

    // Roll right (+aileron): right trailing edge up, left trailing edge down
    wings.forEach(({ side, aileron, flap, pods }) => {
      aileron.pivot.quaternion.setFromAxisAngle(aileron.axis, -side * plane.aileron * 0.42);
      flap.pivot.quaternion.setFromAxisAngle(flap.axis, plane.flaps * 0.6);
      // Pods grow slightly with the carried payload mass
      const k = 0.92 + (plane.payloadMass / 28) * 0.32;
      pods.forEach((p) => p.scale.setScalar(k));
    });

    // Ruddervator mix: pitch-up raises both trailing edges, yaw-right swings both to +X
    tails.forEach(({ side, pivot, axis }) => {
      pivot.quaternion.setFromAxisAngle(axis, (-side * plane.elevator * 0.7 + plane.rudder * 0.6) * 0.45);
    });

    const g = THREE.MathUtils.smoothstep(plane.gearDeployed, 0.04, 0.96);
    gear.forEach(({ leg, stowed }) => {
      leg.visible = g > 0.01;
      leg.quaternion.slerpQuaternions(stowed, DOWN, g);
    });

    strobe.visible = plane.simTime % 1.2 < 0.12;
  }

  return { root, updateVisuals };
}
