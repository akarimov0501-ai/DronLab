import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { fitCamera } from './viewport.js';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import { blurDisc, cable, disposeChildren, dotTexture, paint, place, propBlade, rod, setRotorBlur, solid, turned as latheBody } from './shapes.js';

const std = (color, roughness, metalness, extra) =>
  new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra });

const turned = (profile, seg = 48) => latheBody(profile, seg, 'z');

// World-space rotor plane of each engine (load cell at z = 0.16)
const ROTOR_Z = { BLDC: -0.36, TURBOPROP: -0.69 };

/**
 * 3D Aerospace Propulsion & Engine Test Laboratory (Static Thrust-Stand Dynamometer Cell)
 * Features:
 *  - Indoor test cell with epoxy floor, hazard stripes, acoustic foam wall & LED panels
 *  - Bolted I-beam thrust stand with an S-type load cell and glowing strain-gauge band
 *  - Live-rebuilding 3D BLDC motor + propeller (diameter, pitch, blade count, thermal copper glow)
 *  - Live-rebuilding 3D Turboprop gas-turbine + variable-pitch prop (incandescent EGT exhaust glow)
 *  - 320 animated helical slipstream airflow particles driven by real induced exhaust velocity
 *  - Live 3D Thrust force arrow + full 360° OrbitControls inspection
 */

// The bench article is magnified so a 10-inch prop is 0.68 m across on screen
const propVisualRadius = (lab) =>
  lab.engineType === 'BLDC'
    ? (lab.bldc.propDiamIn / 10.0) * 0.34
    : (lab.turboprop.propDiamM / 1.12) * 0.48;

export class EngineLabScene {
  constructor(renderer, container) {
    this.renderer = renderer;
    this.container = container;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x1a2331);
    this.scene.fog = new THREE.FogExp2(0x1a2331, 0.03);
    // Image-based lighting: without it every metal part renders almost black
    const pmrem = new THREE.PMREMGenerator(renderer);
    this.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.55;
    pmrem.dispose();

    this.camera = new THREE.PerspectiveCamera(
      48,
      container.clientWidth / container.clientHeight,
      0.04,
      80
    );
    this.camera.position.set(1.55, 1.35, 1.85);

    this.controls = new OrbitControls(this.camera, renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.07;
    this.controls.target.set(0, 0.92, 0);
    this.controls.minDistance = 0.55;
    this.controls.maxDistance = 6.5;
    this.controls.maxPolarAngle = Math.PI * 0.49;
    this.controls.enabled = false;

    this._setupLighting();
    this._buildLabCell();
    this._buildDynamometerStand();
    this._buildEngines();
    this._buildAirflowParticles();

    // Live Thrust Vector Arrow (along -Z forward thrust axis)
    this.thrustArrow = new THREE.ArrowHelper(
      new THREE.Vector3(0, 0, -1),
      new THREE.Vector3(0, 0.95, -0.25),
      0.6,
      0x22c55e,
      0.14,
      0.07
    );
    this.scene.add(this.thrustArrow);

    // Track last prop geometry signature to rebuild 3D blades only when sliders change
    this._lastPropSig = '';
    this.activeType = 'BLDC';
  }

  setEnabled(enabled) {
    this.controls.enabled = enabled;
    if (enabled) {
      this.controls.update();
    }
  }

  _setupLighting() {
    this.scene.add(new THREE.HemisphereLight(0xe6eefa, 0x2b3442, 0.5));

    const keyLight = new THREE.DirectionalLight(0xfff6ea, 2.1);
    keyLight.position.set(2.6, 5.2, 2.4);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(2048, 2048);
    keyLight.shadow.camera.near = 0.5;
    keyLight.shadow.camera.far = 14;
    const d = 2.4;
    keyLight.shadow.camera.left = -d;
    keyLight.shadow.camera.right = d;
    keyLight.shadow.camera.top = d;
    keyLight.shadow.camera.bottom = -d;
    keyLight.shadow.bias = -0.0003;
    keyLight.shadow.normalBias = 0.01;
    this.scene.add(keyLight);

    const rimLight = new THREE.PointLight(0x7cc8ff, 5, 9);
    rimLight.position.set(-2.4, 2.3, -2.4);
    this.scene.add(rimLight);

    // Thermal glow point light near engine core
    this.thermalLight = new THREE.PointLight(0xff5500, 0, 2.5);
    this.thermalLight.position.set(0, 0.95, 0.15);
    this.scene.add(this.thermalLight);
  }

  _add(geo, mat, parent = this.scene, opts) {
    const m = solid(geo, mat, opts);
    parent.add(m);
    return m;
  }

  _buildLabCell() {
    const floorTex = paint(
      512,
      512,
      (ctx) => {
        ctx.fillStyle = '#6b7683';
        ctx.fillRect(0, 0, 512, 512);
        for (let i = 0; i < 2600; i++) {
          ctx.fillStyle = i % 2 ? 'rgba(255,255,255,0.05)' : 'rgba(15,23,42,0.07)';
          ctx.fillRect(Math.random() * 512, Math.random() * 512, 2, 2);
        }
        ctx.strokeStyle = 'rgba(20,28,40,0.45)';
        ctx.lineWidth = 3;
        ctx.strokeRect(0, 0, 512, 512);
      },
      { repeat: [12, 12] }
    );
    const floor = this._add(new THREE.PlaneGeometry(18, 18), std(0xffffff, 0.42, 0, { map: floorTex }), this.scene, {
      cast: false,
    });
    floor.rotation.x = -Math.PI / 2;

    // Hazard frame: four mitre-free strips with an even stripe pitch
    const hazard = (len) =>
      paint(
        64,
        64,
        (ctx) => {
          ctx.fillStyle = '#eab308';
          ctx.fillRect(0, 0, 64, 64);
          ctx.fillStyle = '#14181f';
          for (const x of [-64, 0, 64]) {
            ctx.beginPath();
            ctx.moveTo(x + 32, 0);
            ctx.lineTo(x + 64, 0);
            ctx.lineTo(x + 32, 64);
            ctx.lineTo(x, 64);
            ctx.fill();
          }
        },
        { repeat: [len / 0.12, 1] }
      );
    const half = 1.15;
    [
      [0, -half, 2 * half + 0.1, 0],
      [0, half, 2 * half + 0.1, 0],
      [-half, 0, 2 * half - 0.1, Math.PI / 2],
      [half, 0, 2 * half - 0.1, Math.PI / 2],
    ].forEach(([x, z, len, ry]) => {
      const strip = this._add(new THREE.PlaneGeometry(len, 0.1), std(0xffffff, 0.6, 0, { map: hazard(len) }), this.scene, {
        cast: false,
      });
      strip.rotation.set(-Math.PI / 2, 0, ry);
      strip.position.set(x, 0.003, z);
    });

    // Walls: painted dado below, acoustic foam pyramids above
    const wallMat = std(0x55616f, 0.85, 0);
    const trimMat = std(0x2a3340, 0.6, 0.1);
    const foamMat = std(0x39434f, 0.95, 0);
    const foam = new THREE.ConeGeometry(0.17, 0.2, 4, 1, true).rotateY(Math.PI / 4).rotateX(Math.PI / 2);
    const wall = (length, place3d) => {
      const g = new THREE.Group();
      this._add(place(new THREE.BoxGeometry(length, 4.2, 0.2), 0, 2.1, -0.1), wallMat, g, { cast: false });
      this._add(
        [
          place(new THREE.BoxGeometry(length, 0.14, 0.04), 0, 0.07, 0.02),
          place(new THREE.BoxGeometry(length, 0.05, 0.05), 0, 0.98, 0.025),
        ],
        trimMat,
        g,
        { cast: false }
      );
      const cols = Math.floor(length / 0.24);
      const rows = 12;
      const inst = new THREE.InstancedMesh(foam, foamMat, cols * rows);
      const m = new THREE.Matrix4();
      for (let i = 0; i < cols * rows; i++) {
        m.setPosition(((i % cols) - (cols - 1) / 2) * 0.24, 1.14 + Math.floor(i / cols) * 0.24, 0.1);
        inst.setMatrixAt(i, m);
      }
      g.add(inst);
      place3d(g);
      this.scene.add(g);
    };
    wall(11, (g) => g.position.set(0, 0, -3.6));
    wall(9, (g) => {
      g.position.set(-4.2, 0, 0.8);
      g.rotation.y = Math.PI / 2;
    });

    // Suspended LED panels
    const ledMat = new THREE.MeshBasicMaterial({ color: 0xf4f9ff });
    [-1.7, 1.7].forEach((x) => {
      this._add(
        [
          place(new RoundedBoxGeometry(0.34, 0.06, 2.6, 2, 0.02), x, 3.25, -0.6),
          rod([x, 3.28, -1.6], [x, 4.4, -1.6], 0.008),
          rod([x, 3.28, 0.4], [x, 4.4, 0.4], 0.008),
        ],
        trimMat,
        this.scene,
        { cast: false }
      );
      const tube = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.01, 2.5), ledMat);
      tube.position.set(x, 3.216, -0.6);
      this.scene.add(tube);
    });

    // Wall-side cable tray with conduit
    this._add(
      [
        place(new THREE.BoxGeometry(0.3, 0.02, 3), -1.5, 0.012, -2.1),
        cable([[-0.98, 0.05, 0.2], [-1.25, 0.03, -0.1], [-1.48, 0.035, -0.7], [-1.5, 0.035, -2], [-1.5, 0.05, -3.5]], 0.018, 40),
        cable([[-0.98, 0.09, 0.26], [-1.32, 0.04, 0], [-1.55, 0.035, -0.7], [-1.56, 0.035, -2], [-1.56, 0.05, -3.5]], 0.014, 40),
      ],
      std(0x1c232c, 0.7, 0.1)
    );
  }

  _buildDynamometerStand() {
    const paintMat = std(0x2f6f9f, 0.42, 0.25);
    const steelMat = std(0x8b95a1, 0.38, 0.85);
    const alumMat = std(0xc6ced6, 0.3, 0.9);
    const boltMat = std(0xdde3e9, 0.25, 0.95);
    const darkMat = std(0x222a35, 0.5, 0.2);
    const bolt = (x, y, z, r = 0.014) => place(new THREE.CylinderGeometry(r, r, r * 1.1, 6), x, y, z);

    // Bed plate with T-slots, feet and anchor bolts
    this._add(place(new RoundedBoxGeometry(0.95, 0.05, 1.15, 3, 0.008), 0, 0.045, 0.15), steelMat);
    this._add(
      [-0.3, -0.1, 0.1, 0.3].map((x) => place(new THREE.BoxGeometry(0.018, 0.004, 1.13), x, 0.0695, 0.15)),
      darkMat
    );
    const corners = [[-0.42, -0.37], [0.42, -0.37], [-0.42, 0.67], [0.42, 0.67]];
    this._add(corners.map(([x, z]) => place(new THREE.CylinderGeometry(0.045, 0.055, 0.024, 24), x, 0.012, z)), darkMat);
    this._add(
      [
        ...corners.map(([x, z]) => bolt(x, 0.079, z, 0.02)),
        ...[-0.1, 0.1].flatMap((x) => [0.05, 0.31].map((z) => bolt(x, 0.1, z))),
      ],
      boltMat
    );

    // I-beam column with base/top flanges and welded gussets
    const gusset = new THREE.Shape([[0, 0], [0.24, 0], [0, 0.42]].map(([x, y]) => new THREE.Vector2(x, y)));
    const gussetGeo = () =>
      new THREE.ExtrudeGeometry(gusset, { depth: 0.018, bevelEnabled: true, bevelSize: 0.002, bevelThickness: 0.002, bevelSegments: 1 })
        .translate(0, 0, -0.009)
        .rotateY(-Math.PI / 2);
    this._add(
      [
        place(new RoundedBoxGeometry(0.28, 0.024, 0.34, 2, 0.004), 0, 0.082, 0.18),
        place(new THREE.BoxGeometry(0.15, 0.73, 0.018), 0, 0.455, 0.105),
        place(new THREE.BoxGeometry(0.15, 0.73, 0.018), 0, 0.455, 0.255),
        place(new THREE.BoxGeometry(0.018, 0.73, 0.15), 0, 0.455, 0.18),
        place(new RoundedBoxGeometry(0.19, 0.022, 0.22, 2, 0.004), 0, 0.829, 0.18),
        place(gussetGeo(), 0.05, 0.094, 0.264),
        place(gussetGeo(), -0.05, 0.094, 0.264),
      ],
      paintMat
    );
    this._add([-0.07, 0.07].flatMap((x) => [0.1, 0.26].map((z) => bolt(x, 0.847, z, 0.011))), boltMat);

    // Load-cell carriage (deflects slightly with thrust)
    this.loadCellGroup = new THREE.Group();
    this.loadCellGroup.position.set(0, 0.92, 0.16);
    this.scene.add(this.loadCellGroup);

    // Beam cell with the characteristic double-hole flexure
    const cell = new THREE.Shape();
    cell.moveTo(-0.23, -0.045);
    cell.lineTo(0.23, -0.045);
    cell.lineTo(0.23, 0.045);
    cell.lineTo(-0.23, 0.045);
    [-0.035, 0.035].forEach((x) => cell.holes.push(new THREE.Path().absarc(x, 0, 0.026, 0, Math.PI * 2, true)));
    cell.holes.push(new THREE.Path([[-0.02, -0.007], [-0.02, 0.007], [0.02, 0.007], [0.02, -0.007]].map(([x, y]) => new THREE.Vector2(x, y))));
    this._add(
      [
        place(
          new THREE.ExtrudeGeometry(cell, { depth: 0.084, bevelEnabled: true, bevelSize: 0.004, bevelThickness: 0.004, bevelSegments: 2, curveSegments: 24 })
            .translate(0, 0, -0.042)
            .rotateY(Math.PI / 2),
          0,
          0,
          -0.14
        ),
        place(new RoundedBoxGeometry(0.13, 0.036, 0.15, 2, 0.004), 0, -0.063, 0.02),
        // Mounting flange with hub
        turned([[0.001, -0.4], [0.105, -0.4], [0.112, -0.394], [0.112, -0.378], [0.105, -0.372], [0.062, -0.37], [0.05, -0.35], [0.001, -0.35]]),
      ],
      alumMat,
      this.loadCellGroup
    );
    this._add(
      Array.from({ length: 8 }, (_, i) => {
        const a = (i / 8) * Math.PI * 2 + Math.PI / 8;
        return place(new THREE.CylinderGeometry(0.0085, 0.0085, 0.012, 6), Math.cos(a) * 0.09, Math.sin(a) * 0.09, -0.368, Math.PI / 2);
      }),
      boltMat,
      this.loadCellGroup
    );

    // Strain-gauge indicator bands (colour reflects live load)
    this.strainMat = std(0x22c55e, 0.35, 0, { emissive: 0x16a34a, emissiveIntensity: 0.65 });
    this._add(
      [0.0505, -0.0505].map((y) => place(new RoundedBoxGeometry(0.07, 0.005, 0.11, 2, 0.002), 0, y, -0.14)),
      this.strainMat,
      this.loadCellGroup
    );
    this._add(
      cable([[0.04, 0.05, -0.1], [0.085, 0.045, -0.02], [0.095, -0.05, 0.05], [0.09, -0.3, 0.11], [0.085, -0.78, 0.13], [-0.1, -0.835, 0.34], [-0.42, -0.84, 0.26], [-0.6, -0.8, 0.2]], 0.007, 60),
      darkMat,
      this.loadCellGroup
    );

    // Power supply / data-acquisition unit
    const px = -0.8;
    const pz = 0.35;
    this._add(place(new RoundedBoxGeometry(0.42, 0.26, 0.36, 4, 0.018), px, 0.16, pz), std(0x39434f, 0.5, 0.2));
    this._add(
      [
        place(new RoundedBoxGeometry(0.39, 0.23, 0.012, 2, 0.005), px, 0.16, pz + 0.18),
        ...[-0.16, 0.16].flatMap((x) => [-0.13, 0.13].map((z) => place(new THREE.CylinderGeometry(0.02, 0.024, 0.03, 16), px + x, 0.015, pz + z))),
        ...Array.from({ length: 7 }, (_, i) => place(new THREE.BoxGeometry(0.004, 0.012, 0.22), px + 0.211, 0.09 + i * 0.022, pz)),
      ],
      darkMat
    );
    const screen = paint(256, 128, (ctx) => {
      ctx.fillStyle = '#04121f';
      ctx.fillRect(0, 0, 256, 128);
      ctx.strokeStyle = 'rgba(56,189,248,0.25)';
      for (let i = 0; i <= 256; i += 32) ctx.strokeRect(i, 0, 32, 128);
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 4;
      ctx.beginPath();
      for (let x = 0; x <= 256; x += 4) ctx.lineTo(x, 100 - 72 * (x / 256) ** 2 - Math.sin(x * 0.2) * 3);
      ctx.stroke();
      ctx.fillStyle = '#4ade80';
      ctx.font = 'bold 26px monospace';
      ctx.fillText('THRUST', 14, 34);
    });
    const psuScreen = new THREE.Mesh(new THREE.PlaneGeometry(0.2, 0.1), new THREE.MeshBasicMaterial({ map: screen }));
    psuScreen.position.set(px - 0.07, 0.195, pz + 0.1875);
    this.scene.add(psuScreen);
    this._add(
      [
        place(new THREE.CylinderGeometry(0.024, 0.027, 0.02, 28), px + 0.11, 0.21, pz + 0.195, Math.PI / 2),
        place(new THREE.CylinderGeometry(0.016, 0.018, 0.018, 24), px + 0.11, 0.145, pz + 0.194, Math.PI / 2),
        place(new THREE.TorusGeometry(0.05, 0.007, 10, 24, Math.PI), px, 0.288, pz, 0, Math.PI / 2),
      ],
      alumMat
    );
    const jack = (x, color) =>
      this._add(place(new THREE.CylinderGeometry(0.011, 0.013, 0.024, 18), px + x, 0.09, pz + 0.195, Math.PI / 2), std(color, 0.45, 0));
    jack(-0.12, 0xdc2626);
    jack(-0.07, 0x111418);
    jack(-0.02, 0xeab308);
  }

  _buildEngines() {
    const alloyMat = std(0xd0d7de, 0.26, 0.92);
    const bellMat = std(0x3a434e, 0.3, 0.85);
    const darkMat = std(0x1a2028, 0.5, 0.3);

    // ---------------------------------------------------------
    // 1. BLDC OUTRUNNER (magnified ~2.7x for inspection)
    // ---------------------------------------------------------
    this.bldcGroup = new THREE.Group();
    this.bldcGroup.position.set(0, 0, -0.44);
    this.loadCellGroup.add(this.bldcGroup);

    // Cross mount and bearing tube
    this._add(
      [
        turned([[0.001, 0.02], [0.064, 0.02], [0.07, 0.026], [0.07, 0.036], [0.064, 0.042], [0.001, 0.042]]),
        ...[0, 1, 2, 3].map((i) => {
          const a = Math.PI / 4 + (i * Math.PI) / 2;
          return rod([Math.cos(a) * 0.05, Math.sin(a) * 0.05, 0.034], [Math.cos(a) * 0.098, Math.sin(a) * 0.098, 0.04], 0.012, 0.01, 12);
        }),
        turned([[0.001, -0.06], [0.022, -0.06], [0.022, 0.03], [0.001, 0.03]], 24),
      ],
      alloyMat,
      this.bldcGroup
    );

    // 12-slot laminated stator with copper windings (glow with winding temperature)
    this.copperMat = std(0xd07a30, 0.34, 0.85, { emissive: 0x000000, emissiveIntensity: 0 });
    const N = 12;
    const teeth = [];
    const coils = [];
    for (let i = 0; i < N; i++) {
      const a = (i / N) * Math.PI * 2;
      const at = (r) => [Math.cos(a) * r, Math.sin(a) * r];
      const [tx, ty] = at(0.045);
      const [sx, sy] = at(0.0665);
      const [cx, cy] = at(0.046);
      teeth.push(place(new THREE.BoxGeometry(0.044, 0.009, 0.05), tx, ty, -0.012, 0, 0, a));
      teeth.push(place(new THREE.BoxGeometry(0.004, 0.029, 0.05), sx, sy, -0.012, 0, 0, a));
      coils.push(place(new RoundedBoxGeometry(0.032, 0.0185, 0.064, 3, 0.007), cx, cy, -0.012, 0, 0, a));
    }
    this._add(teeth, darkMat, this.bldcGroup);
    this._add(coils, this.copperMat, this.bldcGroup);

    // Three phase leads
    [0xdc2626, 0xeab308, 0x111418].forEach((color, i) => {
      const o = (i - 1) * 0.017;
      this._add(
        cable([[o, -0.055, 0.02], [o, -0.09, 0.05], [o * 1.2, -0.135, 0.12], [o * 1.2, -0.13, 0.3], [o * 1.1, -0.1, 0.44]], 0.0065, 36),
        std(color, 0.55, 0),
        this.bldcGroup
      );
    });

    // Rotor: slotted bell, 14 magnets, spokes, prop nut
    this.bldcRotorGroup = new THREE.Group();
    this.bldcGroup.add(this.bldcRotorGroup);
    const spokes = [];
    const magnets = [];
    for (let i = 0; i < 7; i++) {
      const a = (i / 7) * Math.PI * 2;
      spokes.push(place(new RoundedBoxGeometry(0.056, 0.02, 0.009, 2, 0.003), Math.cos(a) * 0.046, Math.sin(a) * 0.046, -0.055, 0, 0, a));
    }
    for (let i = 0; i < 14; i++) {
      const a = (i / 14) * Math.PI * 2;
      magnets.push(place(new THREE.BoxGeometry(0.004, 0.027, 0.044), Math.cos(a) * 0.0725, Math.sin(a) * 0.0725, -0.014, 0, 0, a));
    }
    this._add(
      [
        // Can wall (closed profile) with a knurled-looking step
        turned([[0.0755, 0.012], [0.0835, 0.012], [0.0855, 0.009], [0.0855, 0.0], [0.0835, -0.003], [0.0835, -0.042], [0.079, -0.058], [0.068, -0.061], [0.068, -0.051], [0.0755, -0.046], [0.0755, 0.012]].reverse(), 64),
        turned([[0.001, -0.066], [0.024, -0.066], [0.028, -0.062], [0.028, -0.048], [0.001, -0.048]], 32),
        ...spokes,
      ],
      bellMat,
      this.bldcRotorGroup
    );
    this._add(magnets, alloyMat, this.bldcRotorGroup);
    this._add(
      [
        turned([[0.0001, -0.152], [0.006, -0.149], [0.012, -0.14], [0.0155, -0.126], [0.0155, -0.112], [0.0001, -0.112]], 28),
        turned([[0.001, -0.112], [0.026, -0.112], [0.026, -0.107], [0.001, -0.107]], 6),
        turned([[0.001, -0.12], [0.0095, -0.12], [0.0095, -0.05], [0.001, -0.05]], 20),
      ],
      alloyMat,
      this.bldcRotorGroup
    );
    this.bldcPropContainer = new THREE.Group();
    this.bldcPropContainer.position.z = -0.09;
    this.bldcRotorGroup.add(this.bldcPropContainer);

    // ---------------------------------------------------------
    // 2. TURBOPROP GAS TURBINE
    // ---------------------------------------------------------
    this.turboGroup = new THREE.Group();
    this.turboGroup.position.set(0, 0, -0.52); // leaves the strain-gauge band visible
    this.turboGroup.visible = false;
    this.loadCellGroup.add(this.turboGroup);

    const caseMat = std(0xaeb7c0, 0.36, 0.8);
    const hotMat = std(0x8a7a6c, 0.42, 0.85);
    const lineMat = std(0xc9ced4, 0.25, 0.95);
    this.exhaustMat = std(0x7b6f68, 0.4, 0.85, { emissive: 0xff4500, emissiveIntensity: 0 });

    // Reduction gearbox -> turbine case -> intake plenum -> accessory gearbox (front to rear)
    this._add(
      [
        turned([[0.001, -0.262], [0.06, -0.262], [0.075, -0.25], [0.1, -0.2], [0.108, -0.17], [0.108, -0.15], [0.001, -0.15]]),
        turned([[0.001, 0.12], [0.128, 0.12], [0.14, 0.135], [0.14, 0.2], [0.128, 0.215], [0.001, 0.215]]),
        turned([[0.001, 0.215], [0.108, 0.215], [0.108, 0.29], [0.09, 0.31], [0.001, 0.31]]),
        ...[-0.15, 0.12, 0.215].map((z) => turned([[0.09, z - 0.007], [0.15, z - 0.007], [0.152, z], [0.15, z + 0.007], [0.09, z + 0.007]])),
      ],
      caseMat,
      this.turboGroup
    );
    this._add(
      turned([[0.001, -0.15], [0.112, -0.15], [0.128, -0.12], [0.134, -0.07], [0.13, -0.02], [0.12, 0.03], [0.116, 0.07], [0.124, 0.12], [0.001, 0.12]]),
      hotMat,
      this.turboGroup
    );
    // Flange bolts
    const bolts = [];
    [-0.15, 0.12, 0.215].forEach((z) => {
      for (let i = 0; i < 20; i++) {
        const a = (i / 20) * Math.PI * 2;
        bolts.push(place(new THREE.CylinderGeometry(0.0048, 0.0048, 0.022, 6), Math.cos(a) * 0.144, Math.sin(a) * 0.144, z, Math.PI / 2));
      }
    });
    this._add(bolts, alloyMat, this.turboGroup);

    // Intake screen around the plenum
    const mesh = [];
    for (let i = 0; i < 36; i++) {
      const a = (i / 36) * Math.PI * 2;
      mesh.push(rod([Math.cos(a) * 0.142, Math.sin(a) * 0.142, 0.137], [Math.cos(a) * 0.142, Math.sin(a) * 0.142, 0.198], 0.0018, 0.0018, 5));
    }
    [0.15, 0.167, 0.184].forEach((z) => mesh.push(place(new THREE.TorusGeometry(0.1425, 0.0016, 5, 60), 0, 0, z)));
    this._add(mesh, darkMat, this.turboGroup);

    // Fuel manifold ring, nozzles, igniter leads, oil lines
    const plumbing = [place(new THREE.TorusGeometry(0.152, 0.005, 10, 72), 0, 0, 0.0)];
    for (let i = 0; i < 12; i++) {
      const a = (i / 12) * Math.PI * 2;
      const c = Math.cos(a);
      const s = Math.sin(a);
      plumbing.push(rod([c * 0.152, s * 0.152, 0], [c * 0.118, s * 0.118, 0.012], 0.0055, 0.0075, 10));
    }
    plumbing.push(
      cable([[0.1, -0.115, 0.0], [0.115, -0.125, 0.08], [0.12, -0.12, 0.17], [0.09, -0.09, 0.25], [0.06, -0.06, 0.3]], 0.0055, 30),
      cable([[-0.1, -0.115, -0.0], [-0.12, -0.13, 0.08], [-0.125, -0.12, 0.17], [-0.09, -0.09, 0.26]], 0.0055, 30),
      cable([[0.07, 0.075, -0.18], [0.115, 0.12, -0.12], [0.12, 0.13, 0.05], [0.115, 0.115, 0.17], [0.08, 0.07, 0.27]], 0.0065, 34)
    );
    this._add(plumbing, lineMat, this.turboGroup);

    // Accessories on the rear gearbox: starter-generator, fuel control, oil filter
    this._add(
      [
        place(new THREE.CylinderGeometry(0.036, 0.036, 0.1, 28), 0, 0.085, 0.33, Math.PI / 2),
        place(new RoundedBoxGeometry(0.06, 0.05, 0.075, 3, 0.008), 0.075, 0.02, 0.33),
        place(new THREE.CylinderGeometry(0.022, 0.022, 0.07, 22), -0.075, 0.02, 0.33, Math.PI / 2),
      ],
      darkMat,
      this.turboGroup
    );

    // Twin exhaust stacks sweep up, out and aft (glow with EGT)
    const stack = (s) =>
      new THREE.TubeGeometry(
        new THREE.CatmullRomCurve3(
          [[s * 0.06, 0.05, -0.08], [s * 0.125, 0.1, -0.085], [s * 0.185, 0.16, -0.05], [s * 0.215, 0.195, 0.03]].map((p) => new THREE.Vector3(...p))
        ),
        24,
        0.046,
        26,
        false
      );
    this.exhaustMat.side = THREE.DoubleSide;
    this._add([stack(1), stack(-1)], this.exhaustMat, this.turboGroup);

    // Truss engine mount back to the load-cell flange plane
    this._add(
      [[1, 1], [1, -1], [-1, 1], [-1, -1]].flatMap(([sx, sy]) => [
        rod([sx * 0.105, sy * 0.1, 0.12], [sx * 0.07, sy * 0.055, -0.03], 0.008, 0.008, 10),
      ]),
      caseMat,
      this.turboGroup
    );

    // Spinner and variable-pitch hub
    this.turboRotorGroup = new THREE.Group();
    this.turboRotorGroup.position.z = -0.32;
    this.turboGroup.add(this.turboRotorGroup);
    this._add(
      turned([[0.0001, -0.215], [0.02, -0.207], [0.045, -0.18], [0.068, -0.135], [0.083, -0.075], [0.088, -0.02], [0.088, 0.04], [0.084, 0.046], [0.0001, 0.046]], 56),
      std(0xd8dee5, 0.2, 0.95),
      this.turboRotorGroup
    );
    this.turboPropContainer = new THREE.Group();
    this.turboPropContainer.position.z = -0.01;
    this.turboRotorGroup.add(this.turboPropContainer);
  }

  _rebuildPropeller(lab) {
    const isBldc = lab.engineType === 'BLDC';
    const sig = isBldc
      ? `B_${lab.bldc.propDiamIn}_${lab.bldc.propPitchIn}_${lab.bldc.blades}`
      : `T_${lab.turboprop.propDiamM}_${lab.turboprop.bladePitchDeg}_${lab.turboprop.blades}`;
    if (sig === this._lastPropSig) return;
    this._lastPropSig = sig;

    const container = isBldc ? this.bldcPropContainer : this.turboPropContainer;
    disposeChildren(container);

    const count = isBldc ? lab.bldc.blades : lab.turboprop.blades;
    const radius = propVisualRadius(lab);
    // Geometric advance per revolution at the displayed scale; twist follows from it
    const pitch = isBldc
      ? (lab.bldc.propPitchIn / lab.bldc.propDiamIn) * 2 * radius
      : 2 * Math.PI * 0.75 * radius * Math.tan((lab.turboprop.bladePitchDeg * Math.PI) / 180);

    const bladeMat = std(isBldc ? 0x2ea8e6 : 0x2a323c, 0.34, isBldc ? 0.02 : 0.25, { transparent: true });
    const tipMat = std(0xfacc15, 0.4, 0, { transparent: true });
    const blades = [];
    const tips = [];
    const g = propBlade({
      radius,
      root: isBldc ? 0.018 : 0.075,
      chord: isBldc ? 0.03 + radius * 0.105 : 0.03 + radius * 0.125,
      pitch,
      thick: isBldc ? 0.12 : 0.13,
      tipBand: 0.09,
      paddle: isBldc ? 0 : 0.8,
    });
    for (let i = 0; i < count; i++) {
      const a = (i * Math.PI * 2) / count;
      blades.push(g.blade.clone().rotateZ(a));
      tips.push(g.tip.clone().rotateZ(a));
      if (!isBldc) blades.push(rod([0, 0.06, 0], [0, 0.105, 0], 0.021, 0.017, 20).rotateZ(a));
    }
    this._add(blades, bladeMat, container);
    this._add(tips, tipMat, container);
    if (isBldc) this._add(turned([[0.001, -0.013], [0.029, -0.013], [0.031, -0.01], [0.031, 0.01], [0.029, 0.013], [0.001, 0.013]], 36), std(0x1f7fb5, 0.36, 0.02), container);

    this.propBlur = blurDisc(radius, isBldc ? 0x5cc4f5 : 0xaab6c6);
    container.add(this.propBlur);
    this.propMats = [bladeMat, tipMat];
  }

  _buildAirflowParticles() {
    const count = 320;
    this.flowData = [];
    const positions = new Float32Array(count * 3);

    for (let i = 0; i < count; i++) {
      const z = -1.2 + Math.random() * 3.6;
      const r = 0.08 + Math.random() * 0.42;
      const ang = Math.random() * Math.PI * 2;
      // lane = radial station inside the streamtube (sqrt -> uniform mass flow over the disc)
      this.flowData.push({ z, r, ang, lane: Math.sqrt(0.06 + Math.random() * 0.94) });
      positions[i * 3] = Math.cos(ang) * r;
      positions[i * 3 + 1] = 0.92 + Math.sin(ang) * r;
      positions[i * 3 + 2] = z;
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    this.flowMat = new THREE.PointsMaterial({
      color: 0x38bdf8,
      size: 0.03,
      map: dotTexture(),
      transparent: true,
      opacity: 0.55,
      depthWrite: false,
    });
    this.flowParticles = new THREE.Points(geo, this.flowMat);
    this.scene.add(this.flowParticles);
  }

  update(lab, dt) {
    const isBldc = lab.engineType === 'BLDC';
    this.bldcGroup.visible = isBldc;
    this.turboGroup.visible = !isBldc;

    this._rebuildPropeller(lab);

    // 1. Spin rotor & update blur disc
    const rotor = isBldc ? this.bldcRotorGroup : this.turboRotorGroup;
    rotor.rotation.z -= Math.min(lab.omega, 130) * dt;
    setRotorBlur(Math.min(1, lab.omega / (isBldc ? 900 : 220)), this.propBlur, this.propMats);

    // 2. Thermal glow on BLDC copper stator or Turboprop Inconel exhaust!
    if (isBldc) {
      const hotFrac = Math.max(0, Math.min(1, (lab.tempC - 55) / 60));
      this.copperMat.emissive.setRGB(hotFrac, hotFrac * 0.25, 0);
      this.copperMat.emissiveIntensity = hotFrac * 2.2;
      this.thermalLight.intensity = hotFrac * 1.4;
      this.thermalLight.position.set(0, 0.92, -0.2);
    } else {
      const hotFrac = Math.max(0, Math.min(1, (lab.tempC - 480) / 300));
      this.exhaustMat.emissiveIntensity = hotFrac * 1.1;
      this.thermalLight.intensity = hotFrac * 2.0;
      this.thermalLight.position.set(0, 1.14, -0.3);
    }

    // 3. Load-Cell Strain Gauge color & subtle beam flex under thrust
    const loadNorm = Math.min(1, lab.thrustN / (isBldc ? 18.0 : 320.0));
    this.strainMat.color.setHSL((1 - loadNorm) * 0.34, 0.85, 0.48);
    this.strainMat.emissive.setHSL((1 - loadNorm) * 0.34, 0.85, 0.32);
    // Subtle mechanical vibration & thrust deflection
    const vibAmp = loadNorm * 0.003;
    this.loadCellGroup.position.z = 0.16 - loadNorm * 0.015;
    this.loadCellGroup.position.x = (Math.random() - 0.5) * vibAmp;

    // 4. Thrust Force Arrow
    this.thrustArrow.visible = lab.thrustN > 0.25;
    if (this.thrustArrow.visible) {
      const len = 0.22 + loadNorm * 0.88;
      this.thrustArrow.position.set(0, 0.92, ROTOR_Z[lab.engineType] - (isBldc ? 0.07 : 0.24));
      this.thrustArrow.setLength(len, Math.min(0.16, len * 0.32), 0.07);
    }

    // 5. Helical Propwash Slipstream Airflow Particles
    const vExhaust = lab.exhaustVelMs;
    const pArr = this.flowParticles.geometry.attributes.position.array;
    const propR = propVisualRadius(lab);
    const propZ = ROTOR_Z[lab.engineType];

    this.flowMat.opacity = Math.min(0.75, 0.1 + vExhaust * 0.035);
    for (let i = 0; i < this.flowData.length; i++) {
      const p = this.flowData[i];
      const inWake = p.z > propZ;
      const speedZ = inWake ? Math.max(0.6, vExhaust * 0.22) : Math.max(0.25, vExhaust * 0.09);
      p.z += speedZ * dt;
      if (inWake) {
        // Swirl helically in the propwash & contract streamtube slightly (momentum theory!)
        p.ang += Math.min(8, vExhaust * 0.22) * dt;
        const target = propR * 0.78 * p.lane;
        p.r += (target - p.r) * Math.min(1, dt * 1.4);
      }
      if (p.z > 2.3) {
        p.z = propZ - 0.75 - Math.random() * 0.45;
        p.r = 0.06 + p.lane * propR * 1.15;
        p.ang = Math.random() * Math.PI * 2;
      }
      pArr[i * 3] = Math.cos(p.ang) * p.r;
      pArr[i * 3 + 1] = 0.92 + Math.sin(p.ang) * p.r;
      pArr[i * 3 + 2] = p.z;
    }
    this.flowParticles.geometry.attributes.position.needsUpdate = true;

    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  /** Refits the camera to the container; `insets` are the screen edges covered by UI. */
  layout(insets) {
    fitCamera(this.camera, this.container.clientWidth, this.container.clientHeight, {
      baseFov: 48,
      minHorizontalFov: 40,
      insets,
    });
  }
}
