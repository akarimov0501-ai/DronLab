import * as THREE from 'three';
import { mergeGeometries, toCreasedNormals } from 'three/examples/jsm/utils/BufferGeometryUtils.js';

/**
 * Shared procedural-geometry toolkit used by every 3D model in the project:
 * lofted skins, NACA airfoil surfaces, twisted propeller blades and small
 * helpers for merging many parts into a few draw calls.
 */

const DEFAULT_CREASE = 0.6; // rad — edges sharper than this stay hard

/**
 * toCreasedNormals() welds vertices on a 1 cm grid, which would smear normals across
 * millimetre-sized parts — so weld at 1000x scale and shrink back afterwards.
 */
function creased(geo, angle) {
  geo.scale(1000, 1000, 1000);
  return toCreasedNormals(geo, angle).scale(0.001, 0.001, 0.001);
}

/**
 * Body of revolution around +Y (or +Z with axis = 'z') from [radius, height] pairs.
 * The outer contour must run toward increasing height for outward-facing sides.
 */
export function turned(profile, seg = 40, axis = 'y') {
  const geo = creased(
    new THREE.LatheGeometry(profile.map(([r, h]) => new THREE.Vector2(r, h)), seg),
    DEFAULT_CREASE
  );
  return axis === 'z' ? geo.rotateX(Math.PI / 2) : geo;
}

/** Bakes a rotation (XYZ Euler) followed by a translation into a geometry. */
export function place(geo, x = 0, y = 0, z = 0, rx = 0, ry = 0, rz = 0) {
  geo.applyMatrix4(
    new THREE.Matrix4()
      .makeRotationFromEuler(new THREE.Euler(rx, ry, rz))
      .setPosition(x, y, z)
  );
  return geo;
}

/** Cylinder running from point a to point b (arrays of 3 numbers). */
export function rod(a, b, r1, r2 = r1, seg = 10) {
  const va = new THREE.Vector3(...a);
  const dir = new THREE.Vector3(...b).sub(va);
  const len = dir.length();
  const geo = new THREE.CylinderGeometry(r2, r1, len, seg);
  geo.translate(0, len / 2, 0);
  geo.applyQuaternion(
    new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize())
  );
  geo.translate(va.x, va.y, va.z);
  return geo;
}

/** Smooth cable / hose through a list of points. */
export function cable(points, radius, seg = 24) {
  const curve = new THREE.CatmullRomCurve3(points.map((p) => new THREE.Vector3(...p)));
  return new THREE.TubeGeometry(curve, seg, radius, 8, false);
}

/** Merges parts sharing one material; source geometries are released. */
export function merge(geos) {
  const flat = geos.map((g) => {
    const n = g.index ? g.toNonIndexed() : g;
    for (const name of Object.keys(n.attributes)) {
      if (!['position', 'normal', 'uv'].includes(name)) n.deleteAttribute(name);
    }
    n.clearGroups();
    return n;
  });
  const out = mergeGeometries(flat);
  if (!out) throw new Error('merge(): incompatible geometries');
  return out;
}

export function solid(geo, material, { cast = true, receive = true } = {}) {
  const mesh = new THREE.Mesh(Array.isArray(geo) ? merge(geo) : geo, material);
  mesh.castShadow = cast;
  mesh.receiveShadow = receive;
  return mesh;
}

/** Releases GPU buffers and materials of everything below `obj`, then empties it. */
export function disposeChildren(obj) {
  obj.traverse((o) => {
    if (o === obj) return;
    o.geometry?.dispose();
    if (o.material) [].concat(o.material).forEach((m) => m.dispose());
  });
  obj.clear();
}

/**
 * Skins a closed surface over a list of rings (each an array of Vector3, equal
 * length, NOT repeating the first point). Rings must run counter-clockwise when
 * seen from the far end of the loft; pass flip = true when they do not.
 */
export function skin(rings, { flip = false, crease = DEFAULT_CREASE, caps = true } = {}) {
  const n = rings[0].length;
  const pos = [];
  const uv = [];
  const idx = [];
  rings.forEach((ring, i) => {
    for (let j = 0; j <= n; j++) {
      const p = ring[j % n];
      pos.push(p.x, p.y, p.z);
      uv.push(j / n, i / (rings.length - 1));
    }
  });
  const tri = (a, b, c) => (flip ? idx.push(a, c, b) : idx.push(a, b, c));
  const w = n + 1;
  for (let i = 0; i < rings.length - 1; i++) {
    for (let j = 0; j < n; j++) {
      const a = i * w + j;
      tri(a, a + 1, a + w);
      tri(a + 1, a + w + 1, a + w);
    }
  }
  if (caps) {
    [0, rings.length - 1].forEach((i) => {
      const c = rings[i].reduce((s, p) => s.add(p), new THREE.Vector3()).divideScalar(n);
      const ci = pos.length / 3;
      pos.push(c.x, c.y, c.z);
      uv.push(0.5, i ? 1 : 0);
      for (let j = 0; j < n; j++) {
        if (i) tri(ci, i * w + j, i * w + j + 1);
        else tri(ci, j + 1, j);
      }
    });
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  geo.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  geo.setIndex(idx);
  return creased(geo, crease);
}

/**
 * Lofted body along +Z. Sections: [z, halfWidth, topHeight, bottomHeight, centreY].
 * Sections are spline-interpolated so a handful of stations gives a smooth hull.
 */
export function hull(sections, { rings = 48, seg = 36, power = 2.15, crease } = {}) {
  const curves = [1, 2, 3, 4].map(
    (k) => new THREE.SplineCurve(sections.map((s) => new THREE.Vector2(s[0], s[k] ?? 0)))
  );
  const out = [];
  for (let i = 0; i <= rings; i++) {
    const t = i / rings;
    const [w, top, bot, cy] = curves.map((c) => c.getPoint(t));
    const ring = [];
    for (let j = 0; j < seg; j++) {
      const a = (j / seg) * Math.PI * 2 - Math.PI / 2; // seam on the belly
      const c = Math.cos(a);
      const s = Math.sin(a);
      const e = 2 / power;
      const h = s >= 0 ? top.y : bot.y;
      ring.push(
        new THREE.Vector3(
          Math.sign(c) * Math.abs(c) ** e * Math.max(0.001, w.y),
          cy.y + Math.sign(s) * Math.abs(s) ** e * Math.max(0.001, h),
          w.x
        )
      );
    }
    out.push(ring);
  }
  return skin(out, { crease });
}

/** NACA 4-digit style half-thickness & camber at chord fraction x. */
function naca(x, thick, camber) {
  const yt =
    5 *
    thick *
    (0.2969 * Math.sqrt(x) - 0.126 * x - 0.3516 * x * x + 0.2843 * x ** 3 - 0.1036 * x ** 4);
  const p = 0.4;
  const yc =
    x < p
      ? (camber / (p * p)) * (2 * p * x - x * x)
      : (camber / ((1 - p) * (1 - p))) * (1 - 2 * p + 2 * p * x - x * x);
  return [yc + yt + 0.0012, yc - yt - 0.0012];
}

/**
 * Airfoil surface through stations { le, chord, up, thick, camber }:
 *   le    Vector3 leading-edge point
 *   chord Vector3 from leading to trailing edge
 *   up    unit Vector3 toward the suction side
 * `from`/`to` keep only part of the chord, so a wing and its hinged control
 * surface can be cut from exactly the same section.
 */
export function airfoil(stations, { from = 0, to = 1, points = 14 } = {}) {
  const xs = [];
  for (let i = 0; i <= points; i++) {
    const f = i / points;
    // Cosine clustering near a real leading edge, linear on a cut-out piece
    xs.push(from + (to - from) * (from === 0 ? 1 - Math.cos((f * Math.PI) / 2) : f));
  }
  const rings = stations.map(({ le, chord, up, thick, camber = 0 }) => {
    const c = chord.length();
    const at = (x, side) =>
      le
        .clone()
        .addScaledVector(chord, x)
        .addScaledVector(up, naca(x, thick, camber)[side] * c);
    const upper = xs.map((x) => at(x, 0)).reverse();
    const lower = xs.map((x) => at(x, 1));
    return upper.concat(lower);
  });
  const a = stations[0];
  const b = stations[stations.length - 1];
  const span = b.le.clone().sub(a.le);
  const flip = span.dot(a.chord.clone().cross(a.up)) < 0;
  return skin(rings, { flip, crease: 0.75 });
}

/**
 * Twisted, tapered propeller blade. Rotor axis is Z, thrust points to -Z, the
 * blade extends along +Y and is meant to turn about -Z (hand = 1) or +Z (hand = -1).
 * `pitch` is the geometric advance per revolution, so twist follows
 * beta(r) = atan(pitch / 2*pi*r) exactly like a real constant-pitch propeller.
 * Returns separate geometries for the blade and its coloured tip band.
 */
export function propBlade({ radius, root, chord, pitch, hand = 1, thick = 0.13, tipBand = 0.1, paddle = 0 }) {
  const planform = new THREE.SplineCurve(
    [
      [0, 0.42],
      [0.15, 0.62],
      [0.36, 1.0],
      [0.6, 0.86 + paddle * 0.14],
      [0.85, 0.58 + paddle * 0.36],
      [0.96, 0.42 + paddle * 0.36],
      [1, 0.14 + paddle * 0.2],
    ].map(([x, y]) => new THREE.Vector2(x, y))
  );
  const station = (f) => {
    const r = root + (radius - root) * f;
    let w = 1;
    // planform is monotonic in x: bisect for the width at f
    let lo = 0;
    let hi = 1;
    for (let k = 0; k < 18; k++) {
      const mid = (lo + hi) / 2;
      const p = planform.getPoint(mid);
      w = p.y;
      if (p.x < f) lo = mid;
      else hi = mid;
    }
    const c = chord * w;
    const beta = Math.min(0.95, Math.atan(pitch / (2 * Math.PI * r)));
    const fwd = new THREE.Vector3(hand * Math.cos(beta), 0, -Math.sin(beta)); // toward leading edge
    const up = new THREE.Vector3(-hand * Math.sin(beta), 0, -Math.cos(beta)); // suction side
    return {
      le: new THREE.Vector3(0, r, 0).addScaledVector(fwd, c * 0.35),
      chord: fwd.clone().multiplyScalar(-c),
      up,
      thick: thick * (1.7 - 0.95 * f),
      camber: 0.045,
    };
  };
  const cut = 1 - tipBand;
  const range = (a, b, n) => Array.from({ length: n + 1 }, (_, i) => station(a + ((b - a) * i) / n));
  return {
    blade: airfoil(range(0, cut, 18), { points: 9 }),
    tip: airfoil(range(cut, 1, 6), { points: 9 }),
  };
}

/** sRGB canvas texture; `draw(ctx, w, h)` paints it. */
export function paint(w, h, draw, { repeat, anisotropy = 8 } = {}) {
  const canvas = document.createElement('canvas');
  canvas.width = w;
  canvas.height = h;
  draw(canvas.getContext('2d'), w, h);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = anisotropy;
  if (repeat) {
    tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(repeat[0], repeat[1]);
  }
  return tex;
}

/** Soft round sprite for point clouds (points are square without it). */
export const dotTexture = () =>
  paint(32, 32, (ctx) => {
    const g = ctx.createRadialGradient(16, 16, 0, 16, 16, 16);
    g.addColorStop(0, 'rgba(255,255,255,1)');
    g.addColorStop(0.45, 'rgba(255,255,255,0.8)');
    g.addColorStop(1, 'rgba(255,255,255,0)');
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, 32, 32);
  });

/** Spinning-propeller blur disc: faint streaked haze that is denser near the tips. */
let blurTexture = null;
export function blurDisc(radius, color) {
  blurTexture ??= paint(256, 256, (ctx) => {
    const g = ctx.createRadialGradient(128, 128, 0, 128, 128, 128);
    g.addColorStop(0, 'rgba(255,255,255,0)');
    g.addColorStop(0.12, 'rgba(255,255,255,0.75)');
    g.addColorStop(0.6, 'rgba(255,255,255,0.5)');
    g.addColorStop(0.9, 'rgba(255,255,255,0.65)');
    g.addColorStop(0.97, 'rgba(255,255,255,1)');
    g.addColorStop(1, 'rgba(255,255,255,0)');
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, 256, 256);
  });
  const mesh = new THREE.Mesh(
    new THREE.CircleGeometry(radius, 56),
    new THREE.MeshBasicMaterial({
      color,
      map: blurTexture,
      transparent: true,
      opacity: 0,
      side: THREE.DoubleSide,
      depthWrite: false,
    })
  );
  mesh.visible = false;
  return mesh;
}

/** Cross-fades solid blades into the blur disc. `norm` is rotor speed 0..1. */
export function setRotorBlur(norm, disc, materials) {
  const k = THREE.MathUtils.smoothstep(norm, 0.15, 0.6);
  disc.material.opacity = k * 0.34;
  disc.visible = k > 0.01;
  materials.forEach((m) => {
    m.opacity = 1 - 0.72 * k;
    m.depthWrite = k < 0.5;
  });
}
