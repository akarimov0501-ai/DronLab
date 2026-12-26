import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';

/**
 * 3D Aerospace Propulsion & Engine Test Laboratory (Static Thrust-Stand Dynamometer Cell)
 * Features:
 *  - Indoor test cell with epoxy floor, hazard stripes, acoustic walls & studio LED lighting
 *  - Heavy steel dynamometer thrust stand with glowing load-cell strain gauge
 *  - Live-rebuilding 3D BLDC motor + propeller (diameter, pitch, blade count, thermal copper glow)
 *  - Live-rebuilding 3D Turboprop gas-turbine + variable-pitch prop (incandescent EGT exhaust glow)
 *  - 320 animated helical slipstream airflow particles driven by real induced exhaust velocity
 *  - Live 3D Thrust force arrow + full 360° OrbitControls inspection
 */

export class EngineLabScene {
  constructor(renderer, container) {
    this.renderer = renderer;
    this.container = container;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0d1526);
    this.scene.fog = new THREE.FogExp2(0x0d1526, 0.045);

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
      this.onResize();
      this.controls.update();
    }
  }

  _setupLighting() {
    const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.9);
    this.scene.add(hemi);

    const keyLight = new THREE.DirectionalLight(0xffffff, 1.9);
    keyLight.position.set(3.5, 6.0, 4.0);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.width = 1024;
    keyLight.shadow.mapSize.height = 1024;
    keyLight.shadow.camera.near = 0.5;
    keyLight.shadow.camera.far = 16;
    const d = 3.5;
    keyLight.shadow.camera.left = -d;
    keyLight.shadow.camera.right = d;
    keyLight.shadow.camera.top = d;
    keyLight.shadow.camera.bottom = -d;
    this.scene.add(keyLight);

    const rimLight = new THREE.PointLight(0x38bdf8, 1.6, 10);
    rimLight.position.set(-2.5, 2.2, -2.2);
    this.scene.add(rimLight);

    // Thermal glow point light near engine core
    this.thermalLight = new THREE.PointLight(0xff5500, 0, 2.5);
    this.thermalLight.position.set(0, 0.95, 0.15);
    this.scene.add(this.thermalLight);
  }

  _buildLabCell() {
    // Epoxy lab floor with caution hazard perimeter
    const canvas = document.createElement('canvas');
    canvas.width = 512;
    canvas.height = 512;
    const ctx = canvas.getContext('2d');
    ctx.fillStyle = '#1e293b';
    ctx.fillRect(0, 0, 512, 512);
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
    ctx.lineWidth = 2;
    for (let i = 0; i <= 512; i += 64) {
      ctx.beginPath();
      ctx.moveTo(i, 0);
      ctx.lineTo(i, 512);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(0, i);
      ctx.lineTo(512, i);
      ctx.stroke();
    }
    const floorTex = new THREE.CanvasTexture(canvas);
    floorTex.wrapS = THREE.RepeatWrapping;
    floorTex.wrapT = THREE.RepeatWrapping;
    floorTex.repeat.set(6, 6);

    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(18, 18),
      new THREE.MeshStandardMaterial({ map: floorTex, roughness: 0.55, metalness: 0.15 })
    );
    floor.rotation.x = -Math.PI / 2;
    floor.receiveShadow = true;
    this.scene.add(floor);

    // Yellow/Black Hazard Caution Frame on floor around test stand
    const hazCanvas = document.createElement('canvas');
    hazCanvas.width = 256;
    hazCanvas.height = 32;
    const hctx = hazCanvas.getContext('2d');
    hctx.fillStyle = '#eab308';
    hctx.fillRect(0, 0, 256, 32);
    hctx.fillStyle = '#0f172a';
    for (let x = -32; x < 288; x += 32) {
      hctx.beginPath();
      hctx.moveTo(x, 0);
      hctx.lineTo(x + 16, 0);
      hctx.lineTo(x, 32);
      hctx.lineTo(x - 16, 32);
      hctx.closePath();
      hctx.fill();
    }
    const hazTex = new THREE.CanvasTexture(hazCanvas);
    hazTex.wrapS = THREE.RepeatWrapping;
    hazTex.repeat.set(4, 1);
    const hazMat = new THREE.MeshStandardMaterial({ map: hazTex, roughness: 0.6 });

    [
      [0, -1.1, 2.2, 0.12],
      [0, 1.1, 2.2, 0.12],
      [-1.1, 0, 0.12, 2.2],
      [1.1, 0, 0.12, 2.2],
    ].forEach(([x, z, w, d]) => {
      const strip = new THREE.Mesh(new THREE.BoxGeometry(w, 0.008, d), hazMat);
      strip.position.set(x, 0.004, z);
      this.scene.add(strip);
    });

    // Back acoustic test-cell wall & overhead LED strip
    const wallMat = new THREE.MeshStandardMaterial({ color: 0x162033, roughness: 0.85 });
    const backWall = new THREE.Mesh(new THREE.BoxGeometry(14, 5.5, 0.2), wallMat);
    backWall.position.set(0, 2.75, -4.5);
    this.scene.add(backWall);

    const ledStrip = new THREE.Mesh(
      new THREE.BoxGeometry(3.2, 0.06, 0.16),
      new THREE.MeshBasicMaterial({ color: 0xe0f2fe })
    );
    ledStrip.position.set(0, 3.3, 0);
    this.scene.add(ledStrip);
  }

  _buildDynamometerStand() {
    const steelMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.4, metalness: 0.75 });
    const alumMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.28, metalness: 0.85 });
    const darkMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.6, metalness: 0.3 });

    // Heavy bolted steel floor baseplate
    const base = new THREE.Mesh(new THREE.BoxGeometry(0.95, 0.05, 1.15), steelMat);
    base.position.set(0, 0.025, 0.15);
    base.castShadow = true;
    base.receiveShadow = true;
    this.scene.add(base);

    // Main vertical dynamometer column
    const col = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.86, 0.16), steelMat);
    col.position.set(0, 0.45, 0.18);
    col.castShadow = true;
    this.scene.add(col);

    // Diagonal gusset brace
    const brace = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.65, 0.08), steelMat);
    brace.position.set(0, 0.32, 0.42);
    brace.rotation.x = -0.62;
    brace.castShadow = true;
    this.scene.add(brace);

    // Horizontal Load-Cell Strain-Gauge Beam (flexes slightly with thrust!)
    this.loadCellGroup = new THREE.Group();
    this.loadCellGroup.position.set(0, 0.92, 0.16);

    const beam = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.09, 0.46), alumMat);
    beam.position.set(0, 0, -0.14);
    beam.castShadow = true;
    this.loadCellGroup.add(beam);

    // Strain-gauge sensor indicator ring (color reflects live load!)
    this.strainMat = new THREE.MeshStandardMaterial({
      color: 0x22c55e,
      emissive: 0x16a34a,
      emissiveIntensity: 0.65,
      roughness: 0.3,
    });
    const strainBand = new THREE.Mesh(new THREE.BoxGeometry(0.125, 0.105, 0.07), this.strainMat);
    strainBand.position.set(0, 0, -0.05);
    this.loadCellGroup.add(strainBand);

    // Front mounting firewall flange
    const flange = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.11, 0.03, 24), alumMat);
    flange.rotation.x = Math.PI / 2;
    flange.position.set(0, 0, -0.37);
    this.loadCellGroup.add(flange);

    this.scene.add(this.loadCellGroup);

    // Benchtop ESC & Power Supply unit on floor beside rig
    const psu = new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.24, 0.36), darkMat);
    psu.position.set(-0.78, 0.12, 0.35);
    psu.castShadow = true;
    this.scene.add(psu);

    const psuScreen = new THREE.Mesh(
      new THREE.PlaneGeometry(0.24, 0.1),
      new THREE.MeshBasicMaterial({ color: 0x0ea5e9 })
    );
    psuScreen.position.set(-0.78, 0.16, 0.532);
    this.scene.add(psuScreen);
  }

  _buildEngines() {
    // ---------------------------------------------------------
    // 1. BLDC BRUSHLESS MOTOR TEST ARTICLE (Scaled 2.8x for crisp lab inspection)
    // ---------------------------------------------------------
    this.bldcGroup = new THREE.Group();
    this.bldcGroup.position.set(0, 0, -0.44);
    this.loadCellGroup.add(this.bldcGroup);

    const bellMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.28, metalness: 0.85 });
    const silverMat = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.2, metalness: 0.9 });
    this.copperMat = new THREE.MeshStandardMaterial({
      color: 0xd97706,
      emissive: 0x000000,
      emissiveIntensity: 0,
      roughness: 0.32,
      metalness: 0.78,
    });

    // Visible inner copper stator windings (glows hot as winding temp climbs!)
    const stator = new THREE.Mesh(new THREE.CylinderGeometry(0.076, 0.076, 0.095, 24), this.copperMat);
    stator.rotation.x = Math.PI / 2;
    this.bldcGroup.add(stator);

    // Outer slotted brushless rotor bell (spins with prop!)
    this.bldcRotorGroup = new THREE.Group();
    const bellTop = new THREE.Mesh(new THREE.CylinderGeometry(0.088, 0.088, 0.035, 24), bellMat);
    bellTop.rotation.x = Math.PI / 2;
    bellTop.position.z = -0.045;
    bellTop.castShadow = true;
    this.bldcRotorGroup.add(bellTop);

    const bellRing = new THREE.Mesh(
      new THREE.CylinderGeometry(0.09, 0.09, 0.06, 24, 1, true),
      bellMat
    );
    bellRing.rotation.x = Math.PI / 2;
    bellRing.position.z = 0.0;
    this.bldcRotorGroup.add(bellRing);

    const shaftNut = new THREE.Mesh(new THREE.ConeGeometry(0.028, 0.065, 16), silverMat);
    shaftNut.rotation.x = -Math.PI / 2;
    shaftNut.position.z = -0.105;
    this.bldcRotorGroup.add(shaftNut);

    this.bldcPropContainer = new THREE.Group();
    this.bldcPropContainer.position.z = -0.075;
    this.bldcRotorGroup.add(this.bldcPropContainer);

    this.bldcGroup.add(this.bldcRotorGroup);

    // ---------------------------------------------------------
    // 2. MALE UAV TURBOPROP GAS-TURBINE TEST ARTICLE
    // ---------------------------------------------------------
    this.turboGroup = new THREE.Group();
    this.turboGroup.position.set(0, 0, -0.35);
    this.turboGroup.visible = false;
    this.loadCellGroup.add(this.turboGroup);

    const nacelleMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.38, metalness: 0.55 });
    const darkMetal = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.35, metalness: 0.8 });
    this.exhaustMat = new THREE.MeshStandardMaterial({
      color: 0x475569,
      emissive: 0xff4500,
      emissiveIntensity: 0.0,
      roughness: 0.35,
      metalness: 0.8,
    });

    // Gas-turbine main cylindrical body
    const core = new THREE.Mesh(new THREE.CylinderGeometry(0.145, 0.16, 0.62, 24), nacelleMat);
    core.rotation.x = Math.PI / 2;
    core.position.z = 0.05;
    core.castShadow = true;
    this.turboGroup.add(core);

    // Air intake cowling scoop on top
    const scoop = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.1, 0.28), darkMetal);
    scoop.position.set(0, 0.15, 0.04);
    this.turboGroup.add(scoop);

    // Hot Inconel Exhaust Nozzle (glows incandescent amber/orange at high EGT!)
    const exhaust = new THREE.Mesh(new THREE.CylinderGeometry(0.085, 0.11, 0.22, 20), this.exhaustMat);
    exhaust.rotation.x = Math.PI / 2;
    exhaust.position.z = 0.42;
    this.turboGroup.add(exhaust);

    // Spinning Turboprop Spinner & Variable-Pitch Blades
    this.turboRotorGroup = new THREE.Group();
    this.turboRotorGroup.position.z = -0.28;

    const spinner = new THREE.Mesh(new THREE.ConeGeometry(0.125, 0.28, 22), silverMat);
    spinner.rotation.x = -Math.PI / 2;
    spinner.position.z = -0.14;
    spinner.castShadow = true;
    this.turboRotorGroup.add(spinner);

    this.turboPropContainer = new THREE.Group();
    this.turboPropContainer.position.z = -0.02;
    this.turboRotorGroup.add(this.turboPropContainer);

    this.turboGroup.add(this.turboRotorGroup);
  }

  _rebuildPropeller(lab) {
    const isBldc = lab.engineType === 'BLDC';
    const sig = isBldc
      ? `B_${lab.bldc.propDiamIn}_${lab.bldc.propPitchIn}_${lab.bldc.blades}`
      : `T_${lab.turboprop.propDiamM}_${lab.turboprop.bladePitchDeg}_${lab.turboprop.blades}`;
    if (sig === this._lastPropSig) return;
    this._lastPropSig = sig;

    const container = isBldc ? this.bldcPropContainer : this.turboPropContainer;
    while (container.children.length > 0) {
      container.remove(container.children[0]);
    }

    const blades = isBldc ? lab.bldc.blades : lab.turboprop.blades;
    // Scale BLDC visually so 10-inch prop is ~0.68m diameter on screen; scale Turboprop 1.12m -> ~0.95m
    const radius = isBldc
      ? (lab.bldc.propDiamIn / 10.0) * 0.34
      : (lab.turboprop.propDiamM / 1.12) * 0.48;
    const pitchAngleRad = isBldc
      ? Math.atan((lab.bldc.propPitchIn / lab.bldc.propDiamIn) * 0.85)
      : (lab.turboprop.bladePitchDeg * Math.PI) / 180;

    const bladeMat = new THREE.MeshStandardMaterial({
      color: isBldc ? 0x0ea5e9 : 0x1e293b,
      roughness: 0.32,
      metalness: 0.35,
    });
    const tipMat = new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.35 });

    for (let i = 0; i < blades; i++) {
      const pivot = new THREE.Group();
      pivot.rotation.z = (i * Math.PI * 2) / blades;

      const chord = isBldc ? 0.048 : 0.072;
      const blade = new THREE.Mesh(new THREE.BoxGeometry(chord, radius, 0.01), bladeMat);
      blade.position.y = radius / 2;
      blade.rotation.y = pitchAngleRad;
      blade.castShadow = true;

      const tip = new THREE.Mesh(new THREE.BoxGeometry(chord * 0.92, 0.04, 0.012), tipMat);
      tip.position.y = radius - 0.02;
      tip.rotation.y = pitchAngleRad;

      pivot.add(blade, tip);
      container.add(pivot);
    }

    // Motion blur disc
    this.blurDiscMat = new THREE.MeshBasicMaterial({
      color: isBldc ? 0x38bdf8 : 0x94a3b8,
      transparent: true,
      opacity: 0.0,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const blur = new THREE.Mesh(new THREE.CircleGeometry(radius, 36), this.blurDiscMat);
    container.add(blur);
  }

  _buildAirflowParticles() {
    const count = 320;
    this.flowData = [];
    const positions = new Float32Array(count * 3);

    for (let i = 0; i < count; i++) {
      const z = -1.2 + Math.random() * 3.6;
      const r = 0.08 + Math.random() * 0.42;
      const ang = Math.random() * Math.PI * 2;
      this.flowData.push({ z, r, ang });
      positions[i * 3] = Math.cos(ang) * r;
      positions[i * 3 + 1] = 0.92 + Math.sin(ang) * r;
      positions[i * 3 + 2] = z;
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    this.flowMat = new THREE.PointsMaterial({
      color: 0x38bdf8,
      size: 0.032,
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
    if (this.blurDiscMat) {
      const maxRef = isBldc ? 900 : 220;
      const norm = Math.min(1, lab.omega / maxRef);
      this.blurDiscMat.opacity = norm > 0.18 ? (norm - 0.18) * 0.42 : 0;
    }

    // 2. Thermal glow on BLDC copper stator or Turboprop Inconel exhaust!
    if (isBldc) {
      const hotFrac = Math.max(0, Math.min(1, (lab.tempC - 55) / 60));
      this.copperMat.emissive.setRGB(hotFrac, hotFrac * 0.25, 0);
      this.copperMat.emissiveIntensity = hotFrac * 2.2;
      this.thermalLight.intensity = hotFrac * 1.4;
      this.thermalLight.position.set(0, 0.92, -0.35);
    } else {
      const hotFrac = Math.max(0, Math.min(1, (lab.tempC - 480) / 300));
      this.exhaustMat.emissiveIntensity = hotFrac * 2.4;
      this.thermalLight.intensity = hotFrac * 2.0;
      this.thermalLight.position.set(0, 0.92, 0.28);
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
      this.thrustArrow.position.set(0, 0.92, isBldc ? -0.58 : -0.82);
      this.thrustArrow.setLength(len, Math.min(0.16, len * 0.32), 0.07);
    }

    // 5. Helical Propwash Slipstream Airflow Particles
    const vExhaust = lab.exhaustVelMs;
    const pArr = this.flowParticles.geometry.attributes.position.array;
    const propR = isBldc
      ? (lab.bldc.propDiamIn / 10.0) * 0.35
      : (lab.turboprop.propDiamM / 1.12) * 0.48;
    const propZ = isBldc ? -0.52 : -0.65;

    this.flowMat.opacity = Math.min(0.75, 0.1 + vExhaust * 0.035);
    for (let i = 0; i < this.flowData.length; i++) {
      const p = this.flowData[i];
      const inWake = p.z > propZ;
      const speedZ = inWake ? Math.max(0.6, vExhaust * 0.22) : Math.max(0.25, vExhaust * 0.09);
      p.z += speedZ * dt;
      if (inWake) {
        // Swirl helically in the propwash & contract streamtube slightly (momentum theory!)
        p.ang += Math.min(8, vExhaust * 0.22) * dt;
        p.r += (propR * 0.78 - p.r) * Math.min(1, dt * 1.4);
      }
      if (p.z > 2.3) {
        p.z = propZ - 0.75 - Math.random() * 0.45;
        p.r = 0.06 + Math.random() * (propR * 1.15);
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

  onResize() {
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }
}
