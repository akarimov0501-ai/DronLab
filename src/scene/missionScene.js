import * as THREE from 'three';
import { dotTexture, disposeChildren, merge, paint, place, rod, solid } from './shapes.js';

/**
 * Everything a mission adds to the field: target markers, landing pads, crop
 * and survey cells, people to find. Built from the runner's steps when a
 * mission starts, thrown away when it ends.
 */

const NEXT = 0xffb020;
const LATER = 0x7dd3fc;
const DONE = 0x22c55e;

const glow = (color, opacity, extra) =>
  new THREE.MeshBasicMaterial({ color, transparent: true, opacity, depthWrite: false, fog: false, side: THREE.DoubleSide, ...extra });
const std = (color, roughness = 0.8, metalness = 0, extra) => new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra });
// Lies on the turf without flickering at a distance
const onGround = { polygonOffset: true, polygonOffsetFactor: -12, polygonOffsetUnits: -60 };

export class MissionScene {
  constructor(scene, gates) {
    this.gates = gates;
    this.root = new THREE.Group();
    scene.add(this.root);
    this.clock = 0;
    this.runner = null;
  }

  clear() {
    this.runner = null;
    this.root.traverse((o) => o.material?.map?.dispose());
    disposeChildren(this.root);
    this.gateMats?.forEach((m) => m.dispose());
    this.gateMats = null;
    this.gates.forEach((g) => {
      g.torus.material = g.passed ? g.passMat : g.gateMat;
    });
  }

  begin(runner) {
    this.clear();
    this.runner = runner;
    this.shownIndex = -1;
    if (runner.steps.some((s) => s.type === 'gate')) {
      this.gateMats = [
        std(NEXT, 0.4, 0, { emissive: NEXT, emissiveIntensity: 0.9 }),
        std(LATER, 0.4, 0, { emissive: 0x0ea5e9, emissiveIntensity: 0.25 }),
      ];
    }
    this.views = runner.steps.map((step) => {
      const group = new THREE.Group();
      this.root.add(group);
      return { step, group, ...this[`_${step.type}`]?.(step, group) };
    });
  }

  _add(parent, geo, mat, opts) {
    const mesh = solid(geo, mat, opts);
    parent.add(mesh);
    return mesh;
  }

  _mark(parent, geo, mat) {
    return this._add(parent, geo, mat, { cast: false, receive: false });
  }

  /** Column of light that shows a spot from far away. */
  _beam(parent, x, z, y0, height, mat, radius = 0.35) {
    return this._mark(parent, place(new THREE.CylinderGeometry(radius, radius, height, 20, 1, true), x, y0 + height / 2, z), mat);
  }

  // --- Points in the air ---------------------------------------------------

  _point(step, group) {
    const [x, y, z] = step.at;
    const line = glow(LATER, 0.85);
    const fill = glow(LATER, 0.1);
    const beam = glow(LATER, 0.22);
    const ball = new THREE.Group();
    ball.position.set(x, y, z);
    group.add(ball);
    this._mark(ball, new THREE.SphereGeometry(step.r, 32, 20), fill);
    const rings = this._mark(
      ball,
      [new THREE.TorusGeometry(step.r, 0.06, 10, 72), new THREE.TorusGeometry(step.r, 0.06, 10, 72).rotateY(Math.PI / 2)],
      line
    );
    this._beam(group, x, z, 0.05, y - step.r, beam, 0.12);
    this._mark(group, place(new THREE.RingGeometry(step.r - 0.18, step.r, 64).rotateX(-Math.PI / 2), x, 0.07, z), glow(LATER, 0.5, onGround));
    const mats = [line, fill, beam];
    return {
      update: (active, dt) => {
        mats.forEach((m) => m.color.setHex(active ? NEXT : LATER));
        fill.opacity = active ? 0.13 + 0.05 * Math.sin(this.clock * 4) : 0.06;
        line.opacity = active ? 0.95 : 0.4;
        beam.opacity = active ? 0.4 : 0.12;
        rings.rotation.y += dt * (active ? 1.1 : 0.2);
      },
    };
  }

  _reach(step, group) {
    return this._point(step, group);
  }

  _hover(step, group) {
    return this._point(step, group);
  }

  /** The point plus a sight cone toward the subject. */
  _photo(step, group) {
    const point = this._point(step, group);
    const from = new THREE.Vector3(...step.at);
    const to = new THREE.Vector3(step.look[0], step.at[1], step.look[1]);
    const len = Math.min(7, from.distanceTo(to) * 0.6);
    const mat = glow(NEXT, 0.16);
    const cone = this._mark(group, new THREE.ConeGeometry(len * 0.42, len, 4, 1, true).rotateY(Math.PI / 4).rotateX(Math.PI / 2).translate(0, 0, -len / 2), mat);
    cone.position.copy(from);
    cone.rotation.y = Math.atan2(from.x - to.x, from.z - to.z);
    return {
      update: (active, dt) => {
        point.update(active, dt);
        cone.visible = active;
        mat.color.setHex(step.held > 0 && !step.hint ? DONE : NEXT);
      },
    };
  }

  // --- Areas ---------------------------------------------------------------

  _orbit(step, group) {
    const wall = glow(LATER, 0.08);
    const line = glow(LATER, 0.8, onGround);
    this._mark(group, place(new THREE.CylinderGeometry(step.r, step.r, step.maxAlt, 96, 1, true), step.x, step.maxAlt / 2, step.z), wall);
    this._mark(group, place(new THREE.RingGeometry(step.r - 1.2, step.r, 128).rotateX(-Math.PI / 2), step.x, 0.3, step.z), line);
    const beam = glow(LATER, 0.35);
    this._beam(group, step.x, step.z, 6, 120, beam, 0.8);
    this._camp(group, step.x, step.z);
    return {
      update: (active) => {
        const color = active ? NEXT : LATER;
        [wall, line, beam].forEach((m) => m.color.setHex(color));
        wall.opacity = active ? 0.13 : 0.05;
        beam.opacity = active ? 0.5 : 0.18;
      },
      finish: () => {
        wall.visible = false;
        [line, beam].forEach((m) => m.color.setHex(DONE));
        beam.opacity = 0.15;
      },
    };
  }

  /** Something worth photographing: tents, containers and a radio mast. */
  _camp(group, x, z) {
    const camp = new THREE.Group();
    camp.position.set(x, 0, z);
    camp.rotation.y = x;
    group.add(camp);
    const tent = (tx, tz, r) => place(new THREE.CylinderGeometry(2.6, 2.6, 8, 3, 1).rotateZ(Math.PI / 2).rotateX(Math.PI / 6).scale(1, 0.95, 1.2), tx, 1.24, tz, 0, r);
    this._add(camp, [tent(-9, -5, 0.2), tent(-9, 4, -0.1), tent(-10, 13, 0.1)], std(0x8a8158, 0.95));
    this._add(camp, [place(new THREE.BoxGeometry(2.5, 2.6, 7), 6, 1.3, -7), place(new THREE.BoxGeometry(2.5, 2.6, 7), 10, 1.3, -6, 0, 0.2)], std(0xb4552d, 0.6, 0.2));
    this._add(camp, place(new THREE.BoxGeometry(2.5, 2.6, 7), 8, 1.3, 7, 0, 1.2), std(0x2f6f8f, 0.6, 0.2));
    this._add(camp, [rod([0, 0, 0], [0, 14, 0], 0.16, 0.1, 10), rod([0, 11, 0], [4, 0, 3], 0.03, 0.03, 6), rod([0, 11, 0], [-4, 0, 3], 0.03, 0.03, 6), rod([0, 11, 0], [0, 0, -5], 0.03, 0.03, 6)], std(0xd8dde2, 0.4, 0.6));
  }

  _cover(step, group) {
    const { cols, rows, cell } = step;
    const spray = step.kind === 'spray';
    const x0 = step.x - step.w / 2 + cell / 2;
    const z0 = step.z - step.d / 2 + cell / 2;
    const m4 = new THREE.Matrix4();
    const color = new THREE.Color();
    const scale = new THREE.Vector3();

    let crop = null;
    const PER = 48; // plants per cell
    if (spray) {
      const soil = paint(256, 256, (ctx, w, h) => {
        ctx.fillStyle = '#6d5638';
        ctx.fillRect(0, 0, w, h);
        for (let i = 0; i < 4; i++) {
          ctx.fillStyle = 'rgba(40,28,16,0.55)';
          ctx.fillRect((i + 0.62) * (w / 4), 0, w / 11, h);
        }
        for (let i = 0; i < 900; i++) {
          ctx.fillStyle = i % 2 ? 'rgba(255,240,210,0.09)' : 'rgba(20,12,4,0.14)';
          ctx.fillRect((i * 97) % w, (i * 61) % h, 3, 3);
        }
      }, { repeat: [step.w / 4, step.d / 4] });
      this._add(group, place(new THREE.PlaneGeometry(step.w + 2, step.d + 2).rotateX(-Math.PI / 2), step.x, 0.04, step.z), std(0xffffff, 1, 0, { map: soil, ...onGround }), { cast: false });

      const leaf = (a) => new THREE.ConeGeometry(0.17, 0.62, 4, 1, true).translate(0, 0.31, 0).rotateZ(0.5).rotateY(a);
      crop = new THREE.InstancedMesh(merge([leaf(0), leaf(2.1), leaf(4.2)]), std(0xffffff, 0.9, 0, { side: THREE.DoubleSide }), cols * rows * PER);
      crop.receiveShadow = true;
      let n = 0;
      for (let i = 0; i < cols * rows; i++) {
        for (let k = 0; k < PER; k++) {
          const px = x0 + (i % cols) * cell - cell / 2 + ((k % 4) + 0.35) * (cell / 4);
          const pz = z0 + Math.floor(i / cols) * cell - cell / 2 + (Math.floor(k / 4) + 0.5) * (cell / 12);
          const wild = ((n * 7919) % 97) / 97;
          m4.makeRotationY(wild * 6).scale(scale.set(1, 0.75 + wild * 0.6, 1)).setPosition(px, 0.05, pz + (wild - 0.5) * 0.12);
          crop.setMatrixAt(n, m4);
          crop.setColorAt(n++, color.setHSL(0.145 + wild * 0.02, 0.5, 0.36));
        }
      }
      crop.computeBoundingSphere();
      group.add(crop);
    }

    const size = cell * 0.92;
    const tiles = new THREE.InstancedMesh(
      new THREE.PlaneGeometry(size, size).rotateX(-Math.PI / 2),
      glow(0xffffff, spray ? 0.28 : 0.3, onGround),
      cols * rows
    );
    for (let i = 0; i < cols * rows; i++) {
      tiles.setMatrixAt(i, m4.makeTranslation(x0 + (i % cols) * cell, spray ? 0.75 : 0.35, z0 + Math.floor(i / cols) * cell));
      tiles.setColorAt(i, color.setHex(NEXT));
    }
    tiles.computeBoundingSphere();
    group.add(tiles);
    this._frame(group, step, spray ? 0.12 : 0.9);

    const mist = spray ? this._mist(group) : null;
    const shown = new Uint8Array(cols * rows);
    return {
      update: (active, dt, aircraft) => {
        let changed = false;
        step.cells.forEach((done, i) => {
          if (!done || shown[i]) return;
          shown[i] = 1;
          changed = true;
          tiles.setColorAt(i, color.setHex(DONE));
          for (let k = 0; crop && k < PER; k++) crop.setColorAt(i * PER + k, color.setHSL(0.29, 0.55, 0.24 + (k % 5) * 0.015));
        });
        if (changed) {
          tiles.instanceColor.needsUpdate = true;
          if (crop) crop.instanceColor.needsUpdate = true;
        }
        mist?.(active && step.working, dt, aircraft);
      },
      finish: () => mist?.(false, 0),
    };
  }

  /** Spray fan under the nozzles. */
  _mist(group) {
    const N = 260;
    const pos = new Float32Array(N * 3).fill(-50);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    const points = new THREE.Points(
      geo,
      new THREE.PointsMaterial({ map: dotTexture(), color: 0xe8f6ff, size: 0.26, transparent: true, opacity: 0.55, depthWrite: false })
    );
    points.frustumCulled = false;
    group.add(points);
    const drops = Array.from({ length: N }, () => ({ vx: 0, vz: 0, live: false }));
    let next = 0;
    let due = 0;
    return (on, dt, aircraft) => {
      due = on ? due + dt * 420 : 0;
      for (; due >= 1; due--) {
        const i = next++ % N;
        const side = Math.random() * 2 - 1;
        const { yaw } = aircraft.getEulerAngles();
        pos[i * 3] = aircraft.position.x + Math.cos(yaw) * side * 1.1;
        pos[i * 3 + 1] = aircraft.position.y - 0.25;
        pos[i * 3 + 2] = aircraft.position.z - Math.sin(yaw) * side * 1.1;
        drops[i].vx = aircraft.velocity.x * 0.35 + Math.cos(yaw) * side * 1.6 + (Math.random() - 0.5);
        drops[i].vz = aircraft.velocity.z * 0.35 - Math.sin(yaw) * side * 1.6 + (Math.random() - 0.5);
        drops[i].live = true;
      }
      drops.forEach((d, i) => {
        if (!d.live) return;
        pos[i * 3] += d.vx * dt;
        pos[i * 3 + 1] -= 4.2 * dt;
        pos[i * 3 + 2] += d.vz * dt;
        if (pos[i * 3 + 1] < 0.2) {
          d.live = false;
          pos[i * 3 + 1] = -50;
        }
      });
      geo.attributes.position.needsUpdate = true;
    };
  }

  /** Outline of a box on the ground. */
  _frame(group, { x, z, w, d }, t, mat = glow(0xffffff, 0.75, onGround)) {
    const bar = (bw, bd, bx, bz) => place(new THREE.PlaneGeometry(bw, bd).rotateX(-Math.PI / 2), x + bx, 0.4, z + bz);
    return this._mark(group, [bar(w + t, t, 0, -d / 2), bar(w + t, t, 0, d / 2), bar(t, d, -w / 2, 0), bar(t, d, w / 2, 0)], mat);
  }

  _find(step, group) {
    step.areas.forEach((a) => this._frame(group, a, 0.6, glow(NEXT, 0.8, onGround)));
    const views = step.people.map((p, i) => {
      const { person, arm } = this._person(i);
      person.position.set(p.x, 0, p.z);
      person.rotation.y = p.x * 3;
      group.add(person);
      const beam = this._beam(group, p.x, p.z, 0.05, 60, glow(DONE, 0.45), 0.5);
      const ring = this._mark(group, place(new THREE.RingGeometry(2, 2.35, 48).rotateX(-Math.PI / 2), p.x, 0.12, p.z), glow(DONE, 0.9, onGround));
      return { p, arm, beam, ring };
    });
    return {
      update: () =>
        views.forEach(({ p, arm, beam, ring }, i) => {
          beam.visible = p.found;
          ring.visible = p.found;
          arm.rotation.z = -0.35 + Math.sin(this.clock * 6 + i) * 0.45;
        }),
    };
  }

  _person(i) {
    const person = new THREE.Group();
    const vest = std([0xf97316, 0xe11d48, 0xeab308][i % 3], 0.8);
    const cloth = std(0x27364a, 0.9);
    const skin = std(0xd9a07a, 0.7);
    this._add(person, place(new THREE.CapsuleGeometry(0.2, 0.42, 8, 18).scale(1.15, 1, 0.8), 0, 1.14, 0), vest);
    this._add(person, [rod([-0.11, 0.86, 0], [-0.13, 0.06, 0], 0.095, 0.07, 14), rod([0.11, 0.86, 0], [0.13, 0.06, 0], 0.095, 0.07, 14)], cloth);
    this._add(person, [place(new THREE.SphereGeometry(0.125, 22, 16), 0, 1.66, 0), rod([-0.24, 1.38, 0], [-0.33, 0.86, 0.02], 0.058, 0.045, 12)], skin);
    this._add(person, place(new THREE.SphereGeometry(0.135, 20, 10, 0, Math.PI * 2, 0, 1.5), 0, 1.68, 0), cloth);
    const arm = new THREE.Group();
    arm.position.set(0.24, 1.38, 0);
    this._add(arm, rod([0, 0, 0], [0.1, 0.56, 0], 0.058, 0.045, 12), skin);
    person.add(arm);
    // Orange survival blanket: visible from the air
    this._add(person, place(new THREE.BoxGeometry(2, 0.03, 1.5), 1.6, 0.04, 0.4, 0, 0.4), std(0xff6a13, 0.5, 0.1));
    return { person, arm };
  }

  // --- Landing spots -------------------------------------------------------

  _land(step, group) {
    if (step.w) return this._strip(step, group);
    const { x, z, r } = step;
    if (step.pad) this._pad(group, x, z, r);
    const line = glow(LATER, 0.8, onGround);
    const ring = this._mark(group, new THREE.RingGeometry(r - 0.22, r, 72).rotateX(-Math.PI / 2), line);
    ring.position.set(x, 0.12, z);
    const beam = glow(NEXT, 0.42);
    this._beam(group, x, z, 0.1, step.pad ? 90 : 26, beam, step.pad ? 0.6 : 0.15);
    let parcel = null;
    if (step.unload) {
      parcel = new THREE.Group();
      parcel.position.set(x + 1.6, 0.1, z + 1.2);
      this._add(parcel, place(new THREE.BoxGeometry(0.6, 0.42, 0.46), 0, 0.21, 0), std(0xc29a63, 0.85));
      this._add(parcel, [place(new THREE.BoxGeometry(0.09, 0.43, 0.47), 0, 0.212, 0), place(new THREE.BoxGeometry(0.61, 0.43, 0.09), 0, 0.212, 0)], std(0xe23b3b, 0.6));
      parcel.visible = false;
      group.add(parcel);
    }
    return {
      update: (active) => {
        line.color.setHex(active ? NEXT : LATER);
        beam.visible = active;
        line.opacity = active ? 0.9 : 0.35;
        ring.scale.setScalar(active ? 1 - 0.12 * (0.5 + 0.5 * Math.sin(this.clock * 3)) : 1);
      },
      finish: () => {
        line.color.setHex(DONE);
        beam.visible = false;
        ring.scale.setScalar(1);
        if (parcel) parcel.visible = true;
      },
    };
  }

  _pad(group, x, z, r) {
    const tex = paint(512, 512, (ctx, w) => {
      const c = w / 2;
      ctx.fillStyle = '#4b535c';
      ctx.fillRect(0, 0, w, w);
      ctx.strokeStyle = '#f4f6f8';
      ctx.lineWidth = 16;
      ctx.beginPath();
      ctx.arc(c, c, c * 0.8, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillStyle = '#f4f6f8';
      ctx.font = `700 ${w * 0.62}px sans-serif`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('H', c, c * 1.05);
    });
    this._add(group, place(new THREE.CylinderGeometry(r + 1.2, r + 1.4, 0.05, 64), x, 0.03, z), std(0x3b424a, 0.9), { cast: false });
    this._add(group, place(new THREE.CircleGeometry(r + 1.2, 64).rotateX(-Math.PI / 2), x, 0.065, z), std(0xffffff, 0.85, 0, { map: tex, ...onGround }), { cast: false });
    this._mark(
      group,
      Array.from({ length: 12 }, (_, i) => place(new THREE.SphereGeometry(0.09, 12, 8), x + Math.cos((i * Math.PI) / 6) * (r + 1), 0.12, z + Math.sin((i * Math.PI) / 6) * (r + 1))),
      new THREE.MeshBasicMaterial({ color: 0xfff1b8 })
    );
  }

  /** Runway to land on, with the ideal stopping point. */
  _strip(step, group) {
    const line = glow(NEXT, 0.8, onGround);
    this._frame(group, { ...step, w: step.w * 0.45 }, 0.5, line);
    if (step.mark) {
      const [mx, mz] = step.mark;
      this._mark(
        group,
        [6, 3.6, 1.2].map((r) => place(new THREE.RingGeometry(r - 0.6, r, 64).rotateX(-Math.PI / 2), mx, 0.14, mz)),
        glow(NEXT, 0.9, onGround)
      );
      this._beam(group, mx, mz, 0.1, 50, glow(NEXT, 0.4), 0.5);
    }
    return { finish: () => line.color.setHex(DONE) };
  }

  // -------------------------------------------------------------------------

  update(aircraft, dt) {
    const { runner } = this;
    if (!runner) return;
    this.clock += dt;
    const { index } = runner;

    this.views.forEach((view, i) => {
      if (i < index) {
        if (view.over) return;
        view.over = true;
        // Areas and pads stay as a trace of the work, points in the air go
        if (view.finish) view.finish();
        else view.group.visible = view.step.type === 'find';
        if (view.step.type === 'find') view.update(false, dt, aircraft);
        return;
      }
      view.update?.(i === index, dt, aircraft);
      // Only the next point and the one after it: more would clutter the sky
      if (view.step.at) view.group.visible = i <= index + 1;
    });

    if (this.gateMats) {
      const [next, later] = this.gateMats;
      next.emissiveIntensity = 0.75 + 0.35 * Math.sin(this.clock * 6);
      if (index === this.shownIndex) return;
      this.shownIndex = index;
      const total = runner.steps.length;
      const pending = new Set(runner.steps.slice(index).map((s) => s.gate));
      this.gates.forEach((g, i) => {
        g.torus.material = index < total && runner.step.gate === i ? next : pending.has(i) ? later : g.passMat;
      });
    }
  }
}
