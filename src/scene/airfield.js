import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import { paint, place, rod, solid } from './shapes.js';

/**
 * Static flight-test airfield: ground, runway, helipad, buildings, gates, trees.
 * Building footprints double as the collision / wind-wake boxes used by the
 * physics, so every building's visible walls match its obstacle entry.
 */

const std = (color, roughness, metalness, extra) =>
  new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra });

// Deterministic noise so the field looks the same on every load
function rng(seed) {
  let s = seed;
  return () => {
    s = (s * 16807) % 2147483647;
    return s / 2147483647;
  };
}

const GROUND_TILE = 16; // m

export function buildAirfield(scene) {
  const rand = rng(20261);
  const obstacles = [];
  const gates = [];
  const add = (geo, mat, opts, parent = scene) => {
    const m = solid(geo, mat, opts);
    parent.add(m);
    return m;
  };
  const FLAT = { cast: false };
  // Decals sit millimetres above each other: bias them in depth to avoid flicker from altitude
  const decal = (level) => ({ polygonOffset: true, polygonOffsetFactor: -level, polygonOffsetUnits: -level * 4 });

  const speckle = (ctx, w, h, n, colors, size) => {
    for (let i = 0; i < n; i++) {
      ctx.fillStyle = colors[i % colors.length];
      const s = size * (0.4 + rand());
      ctx.fillRect(rand() * w, rand() * h, s, s);
    }
  };

  // ------------------------------------------------------------------
  // 1. Turf (follows the camera in whole-tile steps, so it never ends)
  // ------------------------------------------------------------------
  const R = 1150;
  const turf = paint(
    1024,
    1024,
    (ctx, w, h) => {
      ctx.fillStyle = '#6b7f4f';
      ctx.fillRect(0, 0, w, h);
      // Patches are drawn wrapped so the tile repeats seamlessly
      for (let i = 0; i < 90; i++) {
        const x = rand() * w;
        const y = rand() * h;
        const r = 40 + rand() * 120;
        const c = ['92,112,66', '122,136,84', '104,120,70', '134,134,92'][i % 4];
        for (const ox of [-w, 0, w]) {
          for (const oy of [-h, 0, h]) {
            const g = ctx.createRadialGradient(x + ox, y + oy, 0, x + ox, y + oy, r);
            g.addColorStop(0, `rgba(${c},0.32)`);
            g.addColorStop(1, `rgba(${c},0)`);
            ctx.fillStyle = g;
            ctx.fillRect(x + ox - r, y + oy - r, 2 * r, 2 * r);
          }
        }
      }
      speckle(ctx, w, h, 26000, ['rgba(58,76,40,0.35)', 'rgba(150,160,100,0.28)', 'rgba(82,104,54,0.35)'], 4);
    },
    { repeat: [(2 * R) / GROUND_TILE, (2 * R) / GROUND_TILE], anisotropy: 16 }
  );
  const ground = add(new THREE.CircleGeometry(R, 72), std(0xffffff, 0.97, 0, { map: turf }), FLAT);
  ground.rotation.x = -Math.PI / 2;

  // ------------------------------------------------------------------
  // 2. Apron, runway, taxiway, helipad
  // ------------------------------------------------------------------
  const apronTex = paint(1024, 1024, (ctx, w, h) => {
    ctx.fillStyle = '#8d949b';
    ctx.fillRect(0, 0, w, h);
    for (let i = 0; i < 64; i++) {
      ctx.fillStyle = `rgba(${rand() > 0.5 ? '255,255,255' : '30,40,50'},${rand() * 0.07})`;
      ctx.fillRect((i % 8) * 128, Math.floor(i / 8) * 128, 128, 128);
    }
    speckle(ctx, w, h, 9000, ['rgba(40,48,58,0.14)', 'rgba(255,255,255,0.1)'], 3);
    ctx.strokeStyle = 'rgba(38,46,56,0.6)';
    ctx.lineWidth = 3;
    for (let p = 0; p <= 1024; p += 128) {
      ctx.strokeRect(p, 0, 0, h);
      ctx.strokeRect(0, p, w, 0);
    }
    ctx.strokeStyle = '#e3b008';
    ctx.lineWidth = 12;
    ctx.strokeRect(36, 36, w - 72, h - 72);
  });
  add(place(new THREE.BoxGeometry(16, 0.03, 16), 0, 0.005, 0), std(0xffffff, 0.88, 0, { map: apronTex, ...decal(2) }), FLAT);

  const asphalt = (ctx, w, h) => {
    ctx.fillStyle = '#3a3f45';
    ctx.fillRect(0, 0, w, h);
    speckle(ctx, w, h, (w * h) / 60, ['rgba(255,255,255,0.05)', 'rgba(0,0,0,0.12)', 'rgba(120,120,120,0.08)'], 3);
  };
  // 13 x 260 m runway painted at true proportions (1 m = 15.75 px lengthwise)
  const runwayTex = paint(
    512,
    4096,
    (ctx, w, h) => {
      asphalt(ctx, w, h);
      const m = h / 260;
      const mx = w / 13;
      // Tyre rubber in the touchdown zones
      [30, 230].forEach((z) => {
        for (let i = 0; i < 70; i++) {
          const zz = z + (rand() + rand() - 1) * 24;
          const xx = 6.5 + (rand() < 0.5 ? -0.5 : 0.5) + (rand() + rand() - 1) * 0.9;
          const len = 5 + rand() * 12;
          const g = ctx.createLinearGradient(0, (zz - len / 2) * m, 0, (zz + len / 2) * m);
          g.addColorStop(0, 'rgba(8,8,10,0)');
          g.addColorStop(0.5, 'rgba(8,8,10,0.2)');
          g.addColorStop(1, 'rgba(8,8,10,0)');
          ctx.fillStyle = g;
          ctx.fillRect((xx - 0.1) * mx, (zz - len / 2) * m, 0.2 * mx, len * m);
        }
      });
      ctx.fillStyle = '#e8ebee';
      ctx.fillRect(0.5 * mx, 0, 0.3 * mx, h);
      ctx.fillRect(12.2 * mx, 0, 0.3 * mx, h);
      for (let z = 26; z < 236; z += 9) ctx.fillRect(6.36 * mx, z * m, 0.28 * mx, 5 * m);
      for (const z of [2.5, 249.5]) {
        for (let k = 0; k < 8; k++) ctx.fillRect((1.35 + k * 1.35 + (k > 3 ? 0.15 : 0)) * mx, z * m, 0.7 * mx, 8 * m);
      }
      for (const z of [40, 212]) {
        ctx.fillRect(3.2 * mx, z * m, 1.1 * mx, 8 * m);
        ctx.fillRect(8.7 * mx, z * m, 1.1 * mx, 8 * m);
      }
      ctx.font = `bold ${3.4 * mx}px sans-serif`;
      ctx.textAlign = 'center';
      const number = (txt, z, rot) => {
        ctx.save();
        ctx.translate(w / 2, z * m);
        ctx.rotate(rot);
        ctx.scale(1, (m / mx) * 1.5);
        ctx.fillText(txt, 0, 0);
        ctx.restore();
      };
      number('18', 13.5, Math.PI);
      number('36', 246.5, 0);
    },
    { anisotropy: 16 }
  );
  add(place(new THREE.BoxGeometry(13, 0.03, 260), -15, 0.006, -20), std(0xffffff, 0.92, 0, { map: runwayTex, ...decal(4) }), FLAT);
  const taxiTex = paint(256, 256, (ctx, w, h) => {
    asphalt(ctx, w, h);
    ctx.fillStyle = '#e3b008';
    ctx.fillRect(0, h / 2 - 5, w, 10);
  });
  add(place(new THREE.BoxGeometry(5, 0.028, 5), -9, 0.005, 0), std(0xffffff, 0.92, 0, { map: taxiTex, ...decal(3) }), FLAT);

  const padTex = paint(1024, 1024, (ctx, w) => {
    asphalt(ctx, w, w);
    ctx.strokeStyle = '#e3b008';
    ctx.lineWidth = 34;
    ctx.beginPath();
    ctx.arc(512, 512, 424, 0, Math.PI * 2);
    ctx.stroke();
    ctx.fillStyle = '#eef1f4';
    ctx.fillRect(322, 254, 82, 516);
    ctx.fillRect(620, 254, 82, 516);
    ctx.fillRect(400, 470, 224, 84);
  });
  // Cylinder caps mirror their texture; a plain disc keeps the H upright
  add(new THREE.CylinderGeometry(3.1, 3.2, 0.04, 64).translate(0, 0.015, 0), std(0x4a5057, 0.9, 0), FLAT);
  add(place(new THREE.CircleGeometry(3.1, 64), 0, 0.0365, 0, -Math.PI / 2), std(0xffffff, 0.85, 0, { map: padTex, ...decal(5) }), FLAT);

  // Edge lights (runway white, pad amber)
  const lampBase = std(0x2a3038, 0.6, 0.3);
  const lamps = (points, color) => {
    const bases = new THREE.InstancedMesh(new THREE.CylinderGeometry(0.075, 0.1, 0.07, 14), lampBase, points.length);
    const domes = new THREE.InstancedMesh(
      new THREE.SphereGeometry(0.058, 14, 8, 0, Math.PI * 2, 0, Math.PI / 2),
      new THREE.MeshBasicMaterial({ color }),
      points.length
    );
    const m = new THREE.Matrix4();
    points.forEach(([x, z], i) => {
      bases.setMatrixAt(i, m.setPosition(x, 0.045, z));
      domes.setMatrixAt(i, m.setPosition(x, 0.08, z));
    });
    // The instances cover the whole field; default bounds are fine once computed
    bases.computeBoundingSphere();
    domes.computeBoundingSphere();
    scene.add(bases, domes);
  };
  const edge = [];
  for (let z = -149; z <= 109; z += 12.9) edge.push([-21.9, z], [-8.1, z]);
  lamps(edge, 0xfff6d8);
  lamps(Array.from({ length: 12 }, (_, i) => [Math.cos((i * Math.PI) / 6) * 3.45, Math.sin((i * Math.PI) / 6) * 3.45]), 0xffc53d);

  // Traffic cones: square base, tapered body, reflective band
  const cones = [[-7.4, -7.4], [7.4, -7.4], [-7.4, 7.4], [7.4, 7.4]];
  const coneR = (y) => 0.155 - y * 0.25;
  add(
    cones.flatMap(([x, z]) => [
      place(new RoundedBoxGeometry(0.4, 0.035, 0.4, 2, 0.012), x, 0.037, z),
      place(new THREE.CylinderGeometry(0.03, coneR(0), 0.5, 24), x, 0.3, z),
    ]),
    std(0xf0620e, 0.55, 0)
  );
  add(
    cones.map(([x, z]) => place(new THREE.CylinderGeometry(coneR(0.36) + 0.004, coneR(0.24) + 0.004, 0.12, 24, 1, true), x, 0.355, z)),
    std(0xf4f6f8, 0.35, 0)
  );

  // ------------------------------------------------------------------
  // 3. Windsock
  // ------------------------------------------------------------------
  const mastMat = std(0xdfe4ea, 0.4, 0.4);
  const WX = 6.8;
  const WZ = -5.8;
  add(
    [
      place(new THREE.CylinderGeometry(0.04, 0.07, 5.2, 18), WX, 2.6, WZ),
      place(new THREE.CylinderGeometry(0.22, 0.26, 0.1, 24), WX, 0.05, WZ),
      place(new THREE.SphereGeometry(0.06, 16, 12), WX, 5.24, WZ),
    ],
    mastMat
  );
  const windsockPivot = new THREE.Group();
  windsockPivot.position.set(WX, 5.1, WZ);
  scene.add(windsockPivot);
  // The sock swings from a hoop held clear of the mast, so it can hang without touching it
  const windsockCone = new THREE.Group();
  windsockCone.position.z = -0.36;
  windsockPivot.add(windsockCone);
  const stripes = paint(16, 320, (ctx) => {
    for (let s = 0; s < 5; s++) {
      ctx.fillStyle = s % 2 ? '#f4f6f8' : '#f0620e';
      ctx.fillRect(0, (4 - s) * 64, 16, 64);
    }
  });
  // Gently bulging fabric tube, mouth at the mast, pointing to -Z (wind direction 0)
  const sock = Array.from({ length: 21 }, (_, i) => {
    const t = i / 20;
    return new THREE.Vector2(0.28 - 0.16 * t + 0.012 * Math.sin(t * Math.PI * 5) ** 2, 0.08 + t * 1.85);
  });
  add(new THREE.LatheGeometry(sock, 28).rotateX(-Math.PI / 2), std(0xffffff, 0.8, 0, { map: stripes, side: THREE.DoubleSide }), {}, windsockCone);
  add(
    [
      new THREE.TorusGeometry(0.283, 0.012, 10, 36).translate(0, 0, -0.08),
      rod([-0.28, 0, -0.08], [0.28, 0, -0.08], 0.008),
      rod([0, 0, 0], [0, 0, -0.08], 0.014),
    ],
    mastMat,
    {},
    windsockCone
  );

  add(rod([0, 0, 0.05], [0, 0, -0.36], 0.018), mastMat, {}, windsockPivot);

  // ------------------------------------------------------------------
  // 4. Hangar — barrel roof inside its 16 x 12 x 7.5 m collision box
  // ------------------------------------------------------------------
  const HX = 22;
  const HZ = -18;
  obstacles.push({ type: 'box', x: HX, z: HZ, w: 16, d: 12, h: 7.5 });
  const EAVE = 4.7;
  const RISE = 7.5 - EAVE;
  // Footings reach below grade so wall shadows start right at the ground line
  const footing = (x, z, w, d) => place(new THREE.BoxGeometry(w, 0.75, d), x, -0.2, z);
  const footingMat = std(0x7d8389, 0.9, 0);
  add(footing(HX, HZ, 15.74, 12.04), footingMat);
  const arcR = (6 * 6 + RISE * RISE) / (2 * RISE);
  const roofY = (z) => EAVE + Math.sqrt(arcR * arcR - z * z) - (arcR - RISE);
  const profile = (grow) => {
    const pts = [];
    for (let i = 0; i <= 40; i++) {
      const z = 6 - (12 * i) / 40;
      pts.push(new THREE.Vector2(z, roofY(z) + grow));
    }
    return pts;
  };
  const body = new THREE.Shape([new THREE.Vector2(-6, 0), new THREE.Vector2(6, 0), ...profile(-0.12)]);
  // Extrude runs along +X after the turn; shape x becomes world -z (symmetric, so no visible flip)
  const extrudeX = (shape, len) => new THREE.ExtrudeGeometry(shape, { depth: len, bevelEnabled: false, curveSegments: 1 }).rotateY(Math.PI / 2);
  const corrugated = paint(
    64,
    64,
    (ctx) => {
      const g = ctx.createLinearGradient(0, 0, 64, 0);
      g.addColorStop(0, '#b9c0c7');
      g.addColorStop(0.35, '#ffffff');
      g.addColorStop(0.65, '#e9edf0');
      g.addColorStop(1, '#a3abb3');
      ctx.fillStyle = g;
      ctx.fillRect(0, 0, 64, 64);
    },
    { repeat: [2, 2] }
  );
  add(extrudeX(body, 15.7).translate(HX - 7.85, 0, HZ), std(0xaab4be, 0.6, 0.2, { map: corrugated }));
  const roofShape = new THREE.Shape([...profile(0), ...profile(-0.14).reverse()]);
  add(extrudeX(roofShape, 16).translate(HX - 8, 0, HZ), std(0x5d7891, 0.5, 0.35));
  const seams = [];
  for (let k = 0; k <= 8; k++) {
    seams.push(extrudeX(new THREE.Shape([...profile(0.05), ...profile(-0.02).reverse()]), 0.07).translate(HX - 8 + k * 1.991, 0, HZ));
  }
  add(seams, std(0x4b6379, 0.5, 0.35));

  const trim = std(0x36424f, 0.55, 0.3);
  const doorMat = std(0xd3d9df, 0.55, 0.25);
  const glassMat = std(0x16283a, 0.08, 0.6);
  const FX = HX - 7.86; // front face, toward the runway
  const leaves = [-3, -1, 1, 3];
  add(leaves.map((z, i) => place(new RoundedBoxGeometry(0.07, 4.3, 1.98, 2, 0.02), FX - 0.03 - (i % 2) * 0.05, 2.17, HZ + z)), doorMat);
  add(
    [
      ...leaves.flatMap((z, i) => [0.7, 1.5, 3.7].map((y) => place(new THREE.BoxGeometry(0.03, 0.05, 1.9), FX - 0.075 - (i % 2) * 0.05, y, HZ + z))),
      place(new THREE.BoxGeometry(0.22, 0.2, 8.5), FX - 0.05, 4.42, HZ),
      place(new THREE.BoxGeometry(0.2, 4.4, 0.16), FX - 0.05, 2.2, HZ - 4.12),
      place(new THREE.BoxGeometry(0.2, 4.4, 0.16), FX - 0.05, 2.2, HZ + 4.12),
      place(new THREE.BoxGeometry(0.06, 2.1, 0.95), FX - 0.02, 1.05, HZ + 5.2),
      ...[-6.05, 6.05].map((z) => place(new THREE.BoxGeometry(15.7, 0.35, 0.06), HX, 0.18, HZ + z * 0.996)),
    ],
    trim
  );
  add(leaves.map((z, i) => place(new THREE.BoxGeometry(0.03, 0.85, 1.55), FX - 0.07 - (i % 2) * 0.05, 2.75, HZ + z)), glassMat, FLAT);
  const sign = paint(512, 96, (ctx, w, h) => {
    ctx.fillStyle = '#21405c';
    ctx.fillRect(0, 0, w, h);
    ctx.fillStyle = '#f4f7fa';
    ctx.font = 'bold 60px sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('DRONLAB  UAV', w / 2, h / 2 + 3);
  });
  add(place(new THREE.PlaneGeometry(5.2, 0.98), FX - 0.05, 5.35, HZ, 0, -Math.PI / 2), std(0xffffff, 0.5, 0, { map: sign }), FLAT);

  // ------------------------------------------------------------------
  // 5. Control tower (5 x 5 x 13 m box) with flared glass cab and radar
  // ------------------------------------------------------------------
  const TX = 17;
  const TZ = -10;
  obstacles.push({ type: 'box', x: TX, z: TZ, w: 5, d: 5, h: 13 });
  const concrete = paint(256, 512, (ctx, w, h) => {
    ctx.fillStyle = '#d5d8da';
    ctx.fillRect(0, 0, w, h);
    speckle(ctx, w, h, 3000, ['rgba(70,78,88,0.08)', 'rgba(255,255,255,0.12)'], 4);
    ctx.strokeStyle = 'rgba(80,88,98,0.45)';
    ctx.lineWidth = 2;
    for (let y = 0; y <= h; y += 64) ctx.strokeRect(0, y, w, 0);
    ctx.strokeRect(w / 2, 0, 0, h);
  });
  const concreteMat = std(0xe4e4e0, 0.85, 0, { map: concrete });
  // Square frustum with vertical edges at the corners, sized by half-width
  const frustum = (top, bottom, h) =>
    new THREE.CylinderGeometry(top * Math.SQRT2, bottom * Math.SQRT2, h, 4, 1).toNonIndexed().rotateY(Math.PI / 4);
  const flat = (g) => (g.computeVertexNormals(), g);
  add(
    [
      place(new RoundedBoxGeometry(4.7, 9.6, 4.7, 2, 0.12), TX, 4.8, TZ),
      place(flat(frustum(2.5, 2.35, 0.7)), TX, 9.9, TZ),
      place(flat(frustum(2.5, 2.5, 0.25)), TX, 10.35, TZ),
    ],
    concreteMat
  );
  add(place(flat(frustum(2.5, 2.16, 1.9)), TX, 11.42, TZ), std(0x2b5674, 0.06, 0.55, { transparent: true, opacity: 0.82 }));
  add(footing(TX, TZ, 4.8, 4.8), footingMat);
  const mullions = [];
  for (let side = 0; side < 4; side++) {
    for (let k = 0; k <= 4; k++) {
      const u = k / 2 - 1;
      const g = rod([u * 2.17, 10.47, 2.17], [u * 2.5, 12.37, 2.5], 0.045, 0.045, 6);
      mullions.push(g.rotateY((side * Math.PI) / 2).translate(TX, 0, TZ));
    }
  }
  // Catwalk railing around the cab
  for (let side = 0; side < 4; side++) {
    const seg = [rod([-2.45, 11.1, 2.52], [2.45, 11.1, 2.52], 0.022, 0.022, 6), rod([-2.45, 10.8, 2.52], [2.45, 10.8, 2.52], 0.014, 0.014, 6)];
    for (let k = 0; k <= 5; k++) seg.push(rod([-2.45 + k * 0.98, 10.45, 2.52], [-2.45 + k * 0.98, 11.1, 2.52], 0.016, 0.016, 6));
    seg.forEach((g) => mullions.push(g.rotateY((side * Math.PI) / 2).translate(TX, 0, TZ)));
  }
  add(mullions, std(0xe9edf0, 0.45, 0.3));
  add(
    [
      place(new RoundedBoxGeometry(5.3, 0.4, 5.3, 2, 0.08), TX, 12.58, TZ),
      place(new THREE.BoxGeometry(1.4, 0.3, 1.4), TX, 12.92, TZ),
      place(new THREE.BoxGeometry(1.1, 2.2, 0.08), TX, 1.1, TZ + 2.36),
      place(new THREE.BoxGeometry(1.7, 0.12, 0.8), TX, 2.4, TZ + 2.6),
    ],
    trim
  );
  add(
    [2.2, 4.4, 6.6, 8.6].flatMap((y) => [
      place(new THREE.BoxGeometry(0.05, 0.9, 0.7), TX - 2.36, y, TZ + 0.9),
      ...(y > 3 ? [place(new THREE.BoxGeometry(0.7, 0.9, 0.05), TX, y, TZ + 2.36)] : []),
    ]),
    glassMat,
    FLAT
  );

  const radarDish = new THREE.Group();
  radarDish.position.set(TX, 13.4, TZ);
  scene.add(radarDish);
  // Truncated-paraboloid reflector with feed horn
  const dishGeo = new THREE.PlaneGeometry(2.8, 0.95, 24, 10);
  const dp = dishGeo.attributes.position;
  for (let i = 0; i < dp.count; i++) {
    const x = dp.getX(i);
    const y = dp.getY(i) * (1 - 0.32 * (x / 1.4) ** 2);
    dp.setXYZ(i, x, y, 0.24 * x * x + 0.24 * y * y);
  }
  dishGeo.computeVertexNormals();
  add(dishGeo.translate(0, 0.85, -0.25), std(0xe9edf0, 0.45, 0.3, { side: THREE.DoubleSide }), {}, radarDish);
  add(
    [
      place(new THREE.CylinderGeometry(0.17, 0.26, 0.5, 20), 0, -0.1, 0),
      place(new RoundedBoxGeometry(0.4, 0.3, 0.36, 2, 0.05), 0, 0.26, 0),
      rod([0, 0.35, 0], [0, 0.8, -0.24], 0.05),
      rod([0, 0.3, 0.1], [0, 0.8, 0.75], 0.025),
      place(new RoundedBoxGeometry(0.16, 0.12, 0.16, 2, 0.03), 0, 0.83, 0.76),
    ],
    trim,
    {},
    radarDish
  );

  // ------------------------------------------------------------------
  // 6. Wind-wake test buildings with real window grids
  // ------------------------------------------------------------------
  const FLOOR = 3.2;
  const BAY = 1.9;
  const facade = (wall) => ({
    map: paint(256, 384, (ctx, w, h) => {
      ctx.fillStyle = wall;
      ctx.fillRect(0, 0, w, h);
      ctx.fillStyle = 'rgba(0,0,0,0.16)';
      ctx.fillRect(0, h - 26, w, 26);
      ctx.fillStyle = '#e4e8ec';
      ctx.fillRect(38, 74, w - 76, h - 150);
      const g = ctx.createLinearGradient(0, 80, w, h - 80);
      g.addColorStop(0, '#5f87a5');
      g.addColorStop(0.45, '#2c4a63');
      g.addColorStop(1, '#1a2e40');
      ctx.fillStyle = g;
      ctx.fillRect(48, 84, w - 96, h - 170);
      ctx.fillStyle = '#e4e8ec';
      ctx.fillRect(w / 2 - 4, 84, 8, h - 170);
      ctx.fillStyle = 'rgba(0,0,0,0.28)';
      ctx.fillRect(38, h - 76, w - 76, 9);
    }),
    // Green = roughness: glass is smooth, plaster is matte
    roughnessMap: (() => {
      const t = paint(256, 384, (ctx, w, h) => {
        ctx.fillStyle = 'rgb(0,225,0)';
        ctx.fillRect(0, 0, w, h);
        ctx.fillStyle = 'rgb(0,28,0)';
        ctx.fillRect(48, 84, w - 96, h - 170);
      });
      t.colorSpace = THREE.NoColorSpace;
      return t;
    })(),
  });
  // One box with per-face UVs counted in window bays and floors
  const facadeBox = (w, h, d) => {
    const g = new THREE.BoxGeometry(w, h, d);
    const uv = g.attributes.uv;
    const floors = Math.max(1, Math.round(h / FLOOR));
    for (let i = 0; i < uv.count; i++) {
      const face = Math.floor(i / 4); // +x -x +y -y +z -z
      const width = face < 2 ? d : w;
      const roof = face === 2 || face === 3;
      uv.setXY(i, roof ? 0.02 : uv.getX(i) * Math.max(1, Math.round(width / BAY)), roof ? 0.98 : uv.getY(i) * floors);
    }
    return g;
  };
  const roofMat = std(0x7b8086, 0.92, 0);
  const metalMat = std(0xb8c0c8, 0.45, 0.6);
  [
    { x: -29, z: -26, w: 8, d: 8, h: 14, wall: '#c9b79c' },
    { x: -30, z: 12, w: 9, d: 8, h: 10, wall: '#b7c0c6' },
    { x: 25, z: 16, w: 7, d: 11, h: 16, wall: '#bf8d6f' },
    { x: 0, z: -50, w: 16, d: 8, h: 24, wall: '#aab6c2' },
  ].forEach(({ wall, ...b }) => {
    obstacles.push({ type: 'box', ...b });
    const tex = facade(wall);
    Object.values(tex).forEach((t) => (t.wrapS = t.wrapT = THREE.RepeatWrapping));
    const top = b.h - 0.55; // parapet reaches exactly the collision height
    add(place(facadeBox(b.w, top, b.d), b.x, top / 2, b.z), std(0xffffff, 1, 0, tex));
    const wallMat = std(new THREE.Color(wall), 0.85, 0);
    add(
      [
        place(new THREE.BoxGeometry(b.w + 0.1, 0.6, 0.25), b.x, b.h - 0.3, b.z - b.d / 2 + 0.08),
        place(new THREE.BoxGeometry(b.w + 0.1, 0.6, 0.25), b.x, b.h - 0.3, b.z + b.d / 2 - 0.08),
        place(new THREE.BoxGeometry(0.25, 0.6, b.d - 0.3), b.x - b.w / 2 + 0.08, b.h - 0.3, b.z),
        place(new THREE.BoxGeometry(0.25, 0.6, b.d - 0.3), b.x + b.w / 2 - 0.08, b.h - 0.3, b.z),
      ],
      wallMat
    );
    add(place(new THREE.BoxGeometry(b.w - 0.3, 0.05, b.d - 0.3), b.x, top + 0.02, b.z), roofMat, FLAT);
    add(footing(b.x, b.z, b.w + 0.08, b.d + 0.08), footingMat);
    // Entrance on the side facing the apron
    const s = b.x === 0 ? [0, 1] : [-Math.sign(b.x), 0];
    const ex = b.x + (s[0] * b.w) / 2;
    const ez = b.z + (s[1] * b.d) / 2;
    const slab = (along, y, out) => (s[0] ? new THREE.BoxGeometry(out, y, along) : new THREE.BoxGeometry(along, y, out));
    add([place(slab(2.6, 0.14, 1.5), ex + s[0] * 0.7, 2.62, ez + s[1] * 0.7), place(slab(2.3, 2.5, 0.08), ex, 1.25, ez)], trim);
    add(place(slab(1.9, 2.2, 0.1), ex, 1.12, ez), glassMat, FLAT);
    // Rooftop plant: HVAC units, fans, vent stacks
    add(
      [
        place(new RoundedBoxGeometry(1.7, 0.95, 1.3, 2, 0.05), b.x - b.w * 0.2, b.h - 0.02, b.z - b.d * 0.12),
        place(new RoundedBoxGeometry(1.3, 0.8, 1.3, 2, 0.05), b.x + b.w * 0.2, b.h - 0.1, b.z + b.d * 0.16),
        place(new THREE.CylinderGeometry(0.13, 0.13, 1.1, 14), b.x + b.w * 0.3, b.h, b.z - b.d * 0.28),
        place(new THREE.CylinderGeometry(0.13, 0.13, 1.1, 14), b.x + b.w * 0.3 - 0.5, b.h, b.z - b.d * 0.28),
      ],
      metalMat
    );
    add(
      [
        place(new THREE.CylinderGeometry(0.42, 0.42, 0.08, 24), b.x - b.w * 0.2, b.h + 0.48, b.z - b.d * 0.12),
        place(new THREE.CylinderGeometry(0.4, 0.4, 0.08, 24), b.x + b.w * 0.2, b.h + 0.33, b.z + b.d * 0.16),
      ],
      trim
    );
  });

  // ------------------------------------------------------------------
  // 7. 30 m altitude calibration mast (2.5 m per colour band)
  // ------------------------------------------------------------------
  const MX = 9.2;
  const MZ = -2.5;
  const bands = [[], []];
  for (let i = 0; i < 12; i++) bands[i % 2].push(place(new THREE.CylinderGeometry(0.14, 0.14, 2.5, 20), MX, 1.25 + i * 2.5, MZ));
  add([...bands[0], place(new THREE.CylinderGeometry(0.5, 0.55, 0.12, 28), MX, 0.06, MZ)], std(0xd92c2c, 0.5, 0.05));
  add(bands[1], std(0xf4f6f8, 0.5, 0.05));
  add(Array.from({ length: 11 }, (_, i) => place(new THREE.TorusGeometry(0.15, 0.02, 8, 28), MX, 2.5 * (i + 1), MZ, Math.PI / 2)), trim);
  const beacon = new THREE.Mesh(new THREE.SphereGeometry(0.16, 18, 12), new THREE.MeshBasicMaterial({ color: 0xff3b30 }));
  beacon.position.set(MX, 30.12, MZ);
  scene.add(beacon);

  // ------------------------------------------------------------------
  // 8. FPV gates: hoop with padded sleeves on a weighted stand
  // ------------------------------------------------------------------
  const gateMat = std(0x0ea5e9, 0.35, 0.1, { emissive: 0x0284c7, emissiveIntensity: 0.35 });
  const passMat = std(0x22c55e, 0.35, 0.1, { emissive: 0x16a34a, emissiveIntensity: 0.55 });
  const sleeveMat = std(0xf4f6f8, 0.6, 0);
  [
    { x: 0, y: 4.5, z: -14, rotY: 0 },
    { x: 9, y: 6.0, z: -26, rotY: -0.45 },
    { x: 14, y: 5.0, z: -2, rotY: -1.5 },
    { x: 10, y: 4.0, z: 12, rotY: -2.4 },
    { x: -10, y: 5.5, z: 9, rotY: 2.3 },
    { x: -12, y: 4.5, z: -9, rotY: 0.65 },
  ].forEach((g, id) => {
    const group = new THREE.Group();
    group.position.set(g.x, g.y, g.z);
    group.rotation.y = g.rotY;
    scene.add(group);
    const torus = add(new THREE.TorusGeometry(2.1, 0.12, 18, 72), gateMat, {}, group);
    add(
      Array.from({ length: 8 }, (_, i) => new THREE.TorusGeometry(2.1, 0.138, 16, 8, 0.2).rotateZ((i * Math.PI) / 4 + Math.PI / 8 - 0.1)),
      sleeveMat,
      {},
      group
    );
    add(
      [
        rod([0, -2.2, 0], [0, -g.y + 0.1, 0], 0.07, 0.085, 18),
        rod([0, -g.y + 0.75, 0], [0.62, -g.y + 0.1, 0], 0.03, 0.03, 10),
        rod([0, -g.y + 0.75, 0], [-0.62, -g.y + 0.1, 0], 0.03, 0.03, 10),
        place(new THREE.CylinderGeometry(0.13, 0.11, 0.22, 20), 0, -2.24, 0),
        place(new RoundedBoxGeometry(1.5, 0.1, 0.75, 2, 0.03), 0, -g.y + 0.07, 0),
      ],
      trim,
      {},
      group
    );
    gates.push({ id, position: new THREE.Vector3(g.x, g.y, g.z), radius: 2.0, torus, passed: false, cooldown: 0, passMat });
  });

  // ------------------------------------------------------------------
  // 9. Distant tree line (kept well outside the loiter circle; no collision)
  // ------------------------------------------------------------------
  const spots = [];
  while (spots.length < 420) {
    const a = rand() * Math.PI * 2;
    const r = 190 + rand() ** 1.6 * 430;
    const x = Math.cos(a) * r;
    const z = Math.sin(a) * r;
    if (Math.abs(x + 15) > 70) spots.push([x, z, 0.75 + rand() * 0.8, rand()]); // keep both approaches clear
  }
  const crown = new THREE.IcosahedronGeometry(1, 2);
  const cp = crown.attributes.position;
  for (let i = 0; i < cp.count; i++) {
    const v = new THREE.Vector3().fromBufferAttribute(cp, i);
    // Position-based noise keeps shared corners welded
    v.multiplyScalar(1 + 0.13 * Math.sin(v.x * 7 + v.y * 5) + 0.1 * Math.sin(v.z * 9 - v.y * 6));
    cp.setXYZ(i, v.x * 2.5, v.y * 2.9 + 5.4, v.z * 2.5);
  }
  crown.computeVertexNormals();
  const crowns = new THREE.InstancedMesh(crown, std(0xffffff, 0.95, 0), spots.length);
  const trunks = new THREE.InstancedMesh(new THREE.CylinderGeometry(0.16, 0.28, 3.4, 8).translate(0, 1.7, 0), std(0x6a5440, 0.95, 0), spots.length);
  const m4 = new THREE.Matrix4();
  const color = new THREE.Color();
  spots.forEach(([x, z, s, t], i) => {
    m4.makeRotationY(t * 6.28).scale(new THREE.Vector3(s, s * (0.9 + t * 0.35), s)).setPosition(x, 0, z);
    crowns.setMatrixAt(i, m4);
    trunks.setMatrixAt(i, m4);
    crowns.setColorAt(i, color.setHSL(0.23 + t * 0.07, 0.36, 0.2 + t * 0.09));
  });
  crowns.computeBoundingSphere();
  trunks.computeBoundingSphere();
  scene.add(crowns, trunks);

  return {
    obstacles,
    gates,
    radarDish,
    windsockPivot,
    windsockCone,
    /** Re-centres the turf under the camera in whole-tile steps (texture stays put). */
    followCamera(pos) {
      ground.position.x = Math.round(pos.x / GROUND_TILE) * GROUND_TILE;
      ground.position.z = Math.round(pos.z / GROUND_TILE) * GROUND_TILE;
    },
  };
}
