import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { buildAirfield } from './airfield.js';
import { dotTexture } from './shapes.js';
import { fitCamera, renderQuality } from './viewport.js';

const FOG_COLOR = 0xbfd6ea;

const NO_FORCE = new THREE.Vector3();

const PHOTO = { w: 768, h: 576 }; // onboard photo, px

export class DroneScene {
  constructor(container, { touch = false } = {}) {
    this.quality = renderQuality(touch);
    this.container = container;
    this.models = new Map(); // aircraft id -> model, built the first time a type is flown
    this.craft = null; // entry from the AIRCRAFT catalogue
    this.cameraMode = 'CHASE'; // 'CHASE' | 'FPV' | 'ORBIT' | 'GROUND'
    this.showVectors = true;
    this.showTrail = true;

    // Renderer
    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(this.quality.pixelRatio);
    this.renderer.setSize(container.clientWidth, container.clientHeight);
    this.renderer.localClippingEnabled = true; // liquid level in the spray tank
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.06;
    container.appendChild(this.renderer.domElement);

    // Scene & Atmospheric Sky
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(FOG_COLOR);
    this.scene.fog = new THREE.FogExp2(FOG_COLOR, 0.0017);

    // Camera
    this.camera = new THREE.PerspectiveCamera(
      60,
      container.clientWidth / container.clientHeight,
      0.05,
      1600
    );
    this.camera.position.set(0, 2.2, 4.2);

    // OrbitControls (active only in ORBIT mode)
    this.orbitControls = new OrbitControls(this.camera, this.renderer.domElement);
    this.orbitControls.enableDamping = true;
    this.orbitControls.dampingFactor = 0.07;
    this.orbitControls.maxPolarAngle = Math.PI * 0.49;
    this.orbitControls.minDistance = 0.25;
    this.orbitControls.maxDistance = 60;
    this.orbitControls.enabled = false;

    this.chasePos = new THREE.Vector3(0, 2.2, 4.2);
    this.chaseLookAt = new THREE.Vector3(0, 0.5, 0);
    this.groundCamPos = new THREE.Vector3(-8.5, 2.1, 8.5);

    this._setupLighting();

    // Environment & Proving Ground
    this.gatesPassed = 0;
    this.airfield = buildAirfield(this.scene);
    this.obstacles = this.airfield.obstacles;
    this.gates = this.airfield.gates;
    this.freeGates = true; // false while a mission owns the hoops
    this.radarDish = this.airfield.radarDish;
    this.windsockPivot = this.airfield.windsockPivot;
    this.windsockCone = this.airfield.windsockCone;

    // Wind particles & Rotor Downwash dust
    this._buildWindParticles();
    this._buildDownwashParticles();

    // Fixed-Wing World-Frame Lift & Thrust Vector Arrows
    this.liftArrow = new THREE.ArrowHelper(
      new THREE.Vector3(0, 1, 0),
      new THREE.Vector3(),
      1,
      0x22c55e,
      0.35,
      0.18
    );
    this.fwThrustArrow = new THREE.ArrowHelper(
      new THREE.Vector3(0, 0, -1),
      new THREE.Vector3(),
      1,
      0x06b6d4,
      0.35,
      0.18
    );
    this.liftArrow.visible = false;
    this.fwThrustArrow.visible = false;
    this.scene.add(this.liftArrow);
    this.scene.add(this.fwThrustArrow);

    // 3D Flight Trajectory Trail
    this.maxTrailPoints = 500;
    this.trailPoints = [];
    this.trailTimer = 0;
    this._buildTrajectoryTrail();

    // Active Waypoint Beacon (for automated Square test)
    this._buildWaypointBeacon();

    // World-frame physics arrows (drag & wind)
    this.dragArrow = new THREE.ArrowHelper(
      new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(),
      1,
      0xff6b35,
      0.16,
      0.09
    );
    this.windArrow = new THREE.ArrowHelper(
      new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(),
      1,
      0x38bdf8,
      0.16,
      0.09
    );
    this.scene.add(this.dragArrow);
    this.scene.add(this.windArrow);

    // Altitude drop-line & ground target ring
    const dropGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3(0, 1, 0),
    ]);
    const dropMat = new THREE.LineDashedMaterial({
      color: 0x38bdf8,
      dashSize: 0.25,
      gapSize: 0.18,
      transparent: true,
      opacity: 0.55,
    });
    this.altDropLine = new THREE.Line(dropGeo, dropMat);
    this.altDropLine.computeLineDistances();
    this.scene.add(this.altDropLine);

    const ringGeo = new THREE.RingGeometry(0.24, 0.31, 32);
    ringGeo.rotateX(-Math.PI / 2);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.55,
      side: THREE.DoubleSide,
    });
    this.groundTargetRing = new THREE.Mesh(ringGeo, ringMat);
    this.groundTargetRing.position.y = 0.02;
    this.scene.add(this.groundTargetRing);
  }

  _setupLighting() {
    this.scene.add(new THREE.HemisphereLight(0xdcecff, 0x6b7458, 0.85));

    // The shadow frustum travels with the aircraft so shadows stay sharp anywhere on the field
    const sun = new THREE.DirectionalLight(0xfff2dc, 2.5);
    this.sunOffset = new THREE.Vector3(55, 82, 42);
    sun.position.copy(this.sunOffset);
    sun.castShadow = true;
    sun.shadow.mapSize.set(this.quality.shadowMap, this.quality.shadowMap);
    sun.shadow.camera.near = 5;
    sun.shadow.camera.far = 260;
    const d = 62;
    sun.shadow.camera.left = -d;
    sun.shadow.camera.right = d;
    sun.shadow.camera.top = d;
    sun.shadow.camera.bottom = -d;
    sun.shadow.bias = -0.0003;
    sun.shadow.normalBias = 0.02;
    this.scene.add(sun, sun.target);
    this.sun = sun;

    // Sky dome. Fog is applied after tone mapping, so the sky skips tone mapping too:
    // that keeps the horizon exactly FOG_COLOR and the ground fades into it without a seam
    const sunDir = this.sunOffset.clone().normalize();
    const skyMat = new THREE.ShaderMaterial({
      side: THREE.BackSide,
      depthWrite: false,
      toneMapped: false,
      uniforms: {
        zenith: { value: new THREE.Color(0x2f6fb8) },
        horizon: { value: new THREE.Color(FOG_COLOR) },
        sunDir: { value: sunDir },
      },
      vertexShader: `
        varying vec3 vDir;
        void main() {
          vDir = position;
          gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
        }`,
      fragmentShader: `
        uniform vec3 zenith, horizon, sunDir;
        varying vec3 vDir;
        void main() {
          vec3 d = normalize(vDir);
          float h = max(d.y, 0.0);
          vec3 c = mix(horizon, zenith, 1.0 - exp(-h * 3.2));
          float s = max(dot(d, sunDir), 0.0);
          c += vec3(1.0, 0.86, 0.62) * (pow(s, 24.0) * 0.18 + pow(s, 1800.0) * 6.0);
          gl_FragColor = vec4(c, 1.0);
          #include <colorspace_fragment>
        }`,
    });
    this.sky = new THREE.Mesh(new THREE.SphereGeometry(1200, 48, 24), skyMat);
    this.sky.frustumCulled = false;
    this.scene.add(this.sky);

    // Image-based light from the same sky + a grass-coloured floor; metals need it to look like metal
    const env = new THREE.Scene();
    const envSky = new THREE.Mesh(new THREE.SphereGeometry(50, 32, 16), skyMat);
    const envGround = new THREE.Mesh(
      new THREE.CircleGeometry(49, 32).rotateX(-Math.PI / 2).translate(0, -1.5, 0),
      new THREE.MeshBasicMaterial({ color: 0x6f7a5c })
    );
    env.add(envSky, envGround);
    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.scene.environment = pmrem.fromScene(env, 0.02).texture;
    this.scene.environmentIntensity = 0.75;
    pmrem.dispose();
    envSky.geometry.dispose();
    envGround.geometry.dispose();
    envGround.material.dispose();
  }

  _buildWindParticles() {
    const count = 280;
    const positions = new Float32Array(count * 3);
    for (let i = 0; i < count; i++) {
      positions[i * 3] = (Math.random() - 0.5) * 60;
      positions[i * 3 + 1] = 0.5 + Math.random() * 24;
      positions[i * 3 + 2] = (Math.random() - 0.5) * 60;
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    const mat = new THREE.PointsMaterial({
      color: 0xe0f2fe,
      size: 0.13,
      map: dotTexture(),
      depthWrite: false,
      transparent: true,
      opacity: 0.5,
    });
    this.windParticles = new THREE.Points(geo, mat);
    this.scene.add(this.windParticles);
  }

  _buildDownwashParticles() {
    const count = 64;
    this.downwashData = [];
    const positions = new Float32Array(count * 3);
    for (let i = 0; i < count; i++) {
      const ang = (i / count) * Math.PI * 2;
      const rad = 0.2 + Math.random() * 1.4;
      this.downwashData.push({ ang, rad, speed: 1.4 + Math.random() * 1.6 });
      positions[i * 3] = Math.cos(ang) * rad;
      positions[i * 3 + 1] = 0.06;
      positions[i * 3 + 2] = Math.sin(ang) * rad;
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    const mat = new THREE.PointsMaterial({
      color: 0xd6d3d1,
      size: 0.22,
      map: dotTexture(),
      transparent: true,
      opacity: 0.0,
      depthWrite: false,
    });
    this.downwashParticles = new THREE.Points(geo, mat);
    this.scene.add(this.downwashParticles);
  }

  _buildTrajectoryTrail() {
    const positions = new Float32Array(this.maxTrailPoints * 3);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geo.setDrawRange(0, 0);
    const mat = new THREE.LineBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.78,
    });
    this.trailLine = new THREE.Line(geo, mat);
    this.trailLine.frustumCulled = false;
    this.scene.add(this.trailLine);
  }

  clearTrail() {
    this.trailPoints.length = 0;
    this.trailLine.geometry.setDrawRange(0, 0);
  }

  _buildWaypointBeacon() {
    this.waypointMesh = new THREE.Group();
    const ring = new THREE.Mesh(
      new THREE.TorusGeometry(0.65, 0.06, 12, 32),
      new THREE.MeshBasicMaterial({ color: 0xfacc15 })
    );
    ring.rotation.x = Math.PI / 2;
    const core = new THREE.Mesh(
      new THREE.OctahedronGeometry(0.22),
      new THREE.MeshBasicMaterial({ color: 0xfef08a, wireframe: true })
    );
    this.waypointMesh.add(ring, core);
    this.waypointMesh.visible = false;
    this.scene.add(this.waypointMesh);
  }

  _buildModel(craft) {
    const model = craft.createModel();
    this.scene.add(model.root);
    if (model.fixture) this.scene.add(model.fixture);
    model.thrustArrows = (model.rotors ?? []).map(({ motor }) => {
      const arrow = new THREE.ArrowHelper(
        new THREE.Vector3(0, 1, 0),
        new THREE.Vector3(0, 0.04, 0),
        0.5,
        0x10b981,
        0.12,
        0.06
      );
      motor.add(arrow);
      return arrow;
    });
    return model;
  }

  /** @param craft entry from the AIRCRAFT catalogue */
  setAircraft(craft) {
    if (!this.models.has(craft.id)) this.models.set(craft.id, this._buildModel(craft));
    this.craft = craft;
    this.view = craft.view;
    this.model = this.models.get(craft.id);
    this.models.forEach((m) => {
      m.root.visible = m === this.model;
      if (m.fixture) m.fixture.visible = m === this.model;
    });
    this.weightN = craft.spec.baseMass * craft.spec.gravity;
    this.setShowVectors(this.showVectors);
    this.clearTrail();
    this.snapCamera = true;
    this.camera.near = this.view.near;
    this.camera.updateProjectionMatrix();
  }

  setCameraMode(mode) {
    this.cameraMode = mode;
    this.orbitControls.enabled = mode === 'ORBIT';
    this.snapCamera = true;
  }

  setShowVectors(show) {
    this.showVectors = show;
    this.dragArrow.visible = show;
    this.windArrow.visible = show;
    this.model?.thrustArrows.forEach((a) => (a.visible = false)); // update() turns the live ones on
    this.liftArrow.visible = false;
    this.fwThrustArrow.visible = false;
  }

  setShowTrail(show) {
    this.showTrail = show;
    this.trailLine.visible = show;
  }

  update(aircraft, controller, dt) {
    const { size } = this.view;
    const hasWing = this.craft.family !== 'MULTI';
    this.model.root.position.copy(aircraft.position);
    this.model.root.quaternion.copy(aircraft.quaternion);
    this.model.updateVisuals(aircraft, dt);

    // --- FORCE VECTORS: lengths are relative to the aircraft's weight, so every type reads alike ---
    const show = this.showVectors;
    const point = (arrow, vec, lift, length, minForce, head) => {
      const mag = vec.length();
      arrow.visible = show && mag > minForce;
      if (!arrow.visible) return;
      arrow.position.copy(aircraft.position);
      arrow.position.y += lift;
      arrow.setDirection(vec.clone().divideScalar(mag));
      const len = length(mag);
      arrow.setLength(len, Math.min(head[0], len * 0.35), head[1]);
    };
    const W = this.weightN;
    if (hasWing) {
      const k = (gain, max, min) => (mag) => Math.max(min, Math.min(max, (mag / W) * gain)) * size;
      const head = (a, b) => [a * size, b * size];
      point(this.liftArrow, aircraft.lastLiftVec, 0, k(2.82, 5, 0.4), W * 0.02, head(0.35, 0.16));
      // Points along the view axis of the onboard camera and would block it
      point(this.fwThrustArrow, this.cameraMode === 'FPV' ? NO_FORCE : aircraft.lastThrustVec, 0, k(7.06, 4.2, 0.4), W * 0.01, head(0.35, 0.16));
      point(this.dragArrow, aircraft.lastDragVec, 0, k(11.8, 4, 0.35), W * 0.01, head(0.3, 0.14));
      point(this.windArrow, aircraft.currentWindVec, 1.3 * size, (v) => Math.min(3.5, v * 0.25) * size, 0.2, head(0.25, 0.12));
    } else {
      point(this.dragArrow, aircraft.lastDragForce, 0, (n) => Math.min(2.2, (n / W) * 3.55) * size, W * 0.01, [0.18 * size, 0.08 * size]);
      point(this.windArrow, aircraft.currentWindVec, 0.38 * size, (v) => Math.min(2.4, v * 0.18) * size, 0.2, [0.18 * size, 0.08 * size]);
    }

    let rotorThrust = 0;
    this.model.thrustArrows.forEach((arrow, i) => {
      const share = (aircraft.motorThrust[i] * aircraft.rotorCount) / W;
      rotorThrust += aircraft.motorThrust[i];
      arrow.visible = show && share > 0.04;
      if (!arrow.visible) return;
      const rotorSize = hasWing ? 1.5 : size;
      const len = Math.max(0.15, share * 0.39) * rotorSize;
      arrow.setLength(len, Math.min(0.14 * rotorSize, len * 0.35), 0.06 * rotorSize);
      arrow.setColor(aircraft.motorHealth[i] < 0.8 ? 0xef4444 : 0x10b981);
    });

    // 4. Physical Windsock & Rotating Radar Dish
    if (this.radarDish) {
      this.radarDish.rotation.y += 0.9 * dt;
    }
    if (this.windsockPivot && this.windsockCone) {
      const targetYaw = -(aircraft.windDirDeg * Math.PI) / 180;
      this.windsockPivot.rotation.y = targetYaw;
      const wSpd = aircraft.currentWindVec.length();
      const droop = -1.32 * Math.exp(-wSpd / 4.2) - 0.05;
      const flutter = Math.min(0.14, wSpd * 0.015) * Math.sin(aircraft.simTime * (8 + wSpd));
      this.windsockCone.rotation.x = droop + flutter;
    }

    // 5. Altitude drop-line & ground ring
    const baseH = aircraft.groundClearance;
    const alt = Math.max(0, aircraft.position.y - baseH);
    this.groundTargetRing.position.set(aircraft.position.x, 0.025, aircraft.position.z);
    const ringScale = (hasWing ? 2.5 : 1) * size + Math.min(2.5, alt * 0.05);
    this.groundTargetRing.scale.set(ringScale, ringScale, ringScale);

    const dropPos = this.altDropLine.geometry.attributes.position;
    dropPos.setXYZ(0, aircraft.position.x, 0.025, aircraft.position.z);
    dropPos.setXYZ(1, aircraft.position.x, aircraft.position.y - baseH, aircraft.position.z);
    dropPos.needsUpdate = true;
    this.altDropLine.computeLineDistances();
    this.altDropLine.visible = alt > 0.5 && this.cameraMode !== 'FPV';

    // 6. Rotor downwash dust ring at low hover
    const wash = hasWing ? 1.7 : size;
    const washStrength = Math.max(0, 1 - alt / (2.8 * wash)) * Math.min(1, rotorThrust / W);
    this.downwashParticles.material.opacity = washStrength * 0.55;
    if (washStrength > 0.03) {
      const dwArr = this.downwashParticles.geometry.attributes.position.array;
      for (let i = 0; i < this.downwashData.length; i++) {
        const d = this.downwashData[i];
        d.rad += d.speed * (0.6 + washStrength * 1.4) * dt;
        d.ang += 1.2 * dt;
        if (d.rad > 2.4) d.rad = 0.18 + Math.random() * 0.25;
        dwArr[i * 3] = aircraft.position.x + Math.cos(d.ang) * d.rad * wash;
        dwArr[i * 3 + 1] = 0.04 + (d.rad / 2.4) * 0.18;
        dwArr[i * 3 + 2] = aircraft.position.z + Math.sin(d.ang) * d.rad * wash;
      }
      this.downwashParticles.geometry.attributes.position.needsUpdate = true;
    }

    // 7. Wind particles
    const pArr = this.windParticles.geometry.attributes.position.array;
    const wx = aircraft.currentWindVec.x;
    const wy = aircraft.currentWindVec.y;
    const wz = aircraft.currentWindVec.z;
    const cx = aircraft.position.x;
    const cz = aircraft.position.z;
    for (let i = 0; i < pArr.length; i += 3) {
      pArr[i] += wx * dt;
      pArr[i + 1] += wy * dt;
      pArr[i + 2] += wz * dt;
      if (pArr[i] - cx > 30) pArr[i] -= 60;
      if (pArr[i] - cx < -30) pArr[i] += 60;
      if (pArr[i + 2] - cz > 30) pArr[i + 2] -= 60;
      if (pArr[i + 2] - cz < -30) pArr[i + 2] += 60;
      if (pArr[i + 1] < 0.4) pArr[i + 1] = Math.max(22, aircraft.position.y + 12);
      if (pArr[i + 1] > Math.max(26, aircraft.position.y + 18)) pArr[i + 1] = Math.max(1.0, aircraft.position.y - 12);
    }
    this.windParticles.geometry.attributes.position.needsUpdate = true;
    this.windParticles.visible = aircraft.currentWindVec.length() > 0.25;

    // 8. 3D Trajectory Trail sampling
    this.trailTimer += dt;
    if (this.trailTimer >= 0.05) {
      this.trailTimer = 0;
      this.trailPoints.push(aircraft.position.clone());
      if (this.trailPoints.length > this.maxTrailPoints) {
        this.trailPoints.shift();
      }
      const tArr = this.trailLine.geometry.attributes.position.array;
      for (let i = 0; i < this.trailPoints.length; i++) {
        tArr[i * 3] = this.trailPoints[i].x;
        tArr[i * 3 + 1] = this.trailPoints[i].y;
        tArr[i * 3 + 2] = this.trailPoints[i].z;
      }
      this.trailLine.geometry.attributes.position.needsUpdate = true;
      this.trailLine.geometry.setDrawRange(0, this.trailPoints.length);
    }

    // 9. Active Waypoint Beacon
    if (controller.activeWaypoint?.distanceTo(aircraft.position) > 1.5) {
      this.waypointMesh.visible = true;
      this.waypointMesh.position.copy(controller.activeWaypoint);
      this.waypointMesh.rotation.y += 2.2 * dt;
    } else {
      this.waypointMesh.visible = false;
    }

    // 10. Free flight: count the hoops
    for (let i = 0; this.freeGates && i < this.gates.length; i++) {
      const g = this.gates[i];
      if (g.cooldown > 0) g.cooldown -= dt;
      if (aircraft.position.distanceTo(g.position) < g.radius + (hasWing ? 1.5 * size : 0) && g.cooldown <= 0) {
        g.cooldown = 3.0;
        if (!g.passed) {
          g.passed = true;
          this.gatesPassed++;
          g.torus.material = g.passMat;
        }
      }
    }

    // 11. Camera, camera-following sky/ground & shadow frustum, render
    this._updateCamera(aircraft, dt);
    this._followView(aircraft);
    this.renderer.render(this.scene, this.camera);
  }

  /**
   * Photo from a level gimbal camera under the aircraft, without the simulator's helper graphics.
   * @param tiltDeg 0 = horizon, -90 = straight down
   * @returns {string} base64 JPEG
   */
  capturePhoto(aircraft, tiltDeg) {
    const cam = (this.photoCamera ??= new THREE.PerspectiveCamera(60, PHOTO.w / PHOTO.h, 0.05, 1600));
    cam.position.copy(aircraft.position);
    cam.rotation.set(THREE.MathUtils.degToRad(tiltDeg), aircraft.getEulerAngles().yaw, 0, 'YXZ');
    cam.updateMatrixWorld();

    const hidden = this._helpers().filter((o) => o.visible);
    hidden.forEach((o) => (o.visible = false));
    this.sky.position.copy(cam.position);
    this.airfield.followCamera(cam.position);

    // Drawn into a corner of the visible canvas, copied out, then painted over in the same task
    const { renderer } = this;
    const { x: W, y: H } = renderer.getSize(new THREE.Vector2());
    const w = Math.min(W, (H * PHOTO.w) / PHOTO.h);
    const h = (w * PHOTO.h) / PHOTO.w;
    const px = renderer.getPixelRatio();
    renderer.setViewport(0, 0, w, h);
    renderer.setScissor(0, 0, w, h);
    renderer.setScissorTest(true);
    renderer.render(this.scene, cam);
    const photo = (this.photoCanvas ??= Object.assign(document.createElement('canvas'), { width: PHOTO.w, height: PHOTO.h }));
    const source = renderer.domElement;
    photo.getContext('2d').drawImage(source, 0, source.height - h * px, w * px, h * px, 0, 0, PHOTO.w, PHOTO.h);
    renderer.setScissorTest(false);
    renderer.setViewport(0, 0, W, H);

    hidden.forEach((o) => (o.visible = true));
    this._followView(aircraft);
    renderer.render(this.scene, this.camera);
    return photo.toDataURL('image/jpeg', 0.8).split(',')[1];
  }

  /**
   * What the last photo shows at a point: like a laser rangefinder on the gimbal.
   * @param u,v 0..1 from the left / top edge
   * @returns {{point: THREE.Vector3, distance: number}|null} null = sky
   */
  measurePhoto(u, v) {
    if (!this.photoCamera) return null;
    const ray = new THREE.Raycaster();
    ray.setFromCamera(new THREE.Vector2(u * 2 - 1, 1 - v * 2), this.photoCamera);
    const skip = new Set([this.sky, ...this._helpers()]);
    const solid = (o) => {
      for (; o; o = o.parent) if (!o.visible || skip.has(o)) return false;
      return true;
    };
    const hit = ray.intersectObjects(this.scene.children, true).find(({ object }) => object.isMesh && solid(object));
    return hit ? { point: hit.point, distance: hit.distance } : null;
  }

  /** Everything that exists for the pilot's view only, plus the aircraft carrying the camera. */
  _helpers() {
    return [
      this.model.root, this.dragArrow, this.windArrow, this.liftArrow, this.fwThrustArrow, this.trailLine,
      this.altDropLine, this.groundTargetRing, this.waypointMesh, this.windParticles, this.downwashParticles,
    ];
  }

  _followView(aircraft) {
    const cam = this.camera.position;
    this.sky.position.copy(cam);
    this.airfield.followCamera(cam);

    // Step the shadow frustum in whole metres so static shadow edges do not shimmer
    this.sun.target.position.set(
      Math.round(aircraft.position.x / 4) * 4,
      0,
      Math.round(aircraft.position.z / 4) * 4
    );
    this.sun.position.copy(this.sun.target.position).add(this.sunOffset);
  }

  _updateCamera(aircraft, dt) {
    const { view } = this;
    const snap = this.snapCamera;
    this.snapCamera = false;
    if (this.cameraMode === 'FPV') {
      const camOffset = new THREE.Vector3(...view.fpv).applyQuaternion(aircraft.quaternion);
      this.camera.position.copy(aircraft.position).add(camOffset);
      const fpvTilt = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), THREE.MathUtils.degToRad(view.fpvTilt));
      this.camera.quaternion.copy(aircraft.quaternion).multiply(fpvTilt);
    } else if (this.cameraMode === 'CHASE') {
      const euler = new THREE.Euler().setFromQuaternion(aircraft.quaternion, 'YXZ');
      const yawOnly = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), euler.y);
      const inYawFrame = (offset) => new THREE.Vector3(...offset).applyQuaternion(yawOnly).add(aircraft.position);

      const idealPos = inYawFrame(view.chase);
      idealPos.y = Math.max(Math.min(0.6, view.chase[1]), idealPos.y);
      this.chasePos.lerp(idealPos, snap ? 1 : 1 - Math.exp(-6.5 * dt));
      this.camera.position.copy(this.chasePos);

      this.chaseLookAt.lerp(inYawFrame(view.look), snap ? 1 : 1 - Math.exp(-10 * dt));
      this.camera.lookAt(this.chaseLookAt);
    } else if (this.cameraMode === 'GROUND') {
      this.camera.position.copy(this.groundCamPos);
      this.chaseLookAt.lerp(aircraft.position, snap ? 1 : 1 - Math.exp(-12 * dt));
      this.camera.lookAt(this.chaseLookAt);
    } else {
      if (snap) {
        this.orbitControls.target.copy(aircraft.position);
        this.camera.position.copy(aircraft.position).add(new THREE.Vector3(...view.orbit));
      }
      const delta = aircraft.position.clone().sub(this.orbitControls.target);
      this.orbitControls.target.copy(aircraft.position);
      this.camera.position.add(delta);
      this.orbitControls.update();
    }
  }

  /** Refits the camera to the container; `insets` are the screen edges covered by UI. */
  layout(insets) {
    fitCamera(this.camera, this.container.clientWidth, this.container.clientHeight, {
      baseFov: 60,
      minHorizontalFov: 46,
      insets,
    });
  }
}
