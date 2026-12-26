import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { DRONE_SPECS } from '../physics/dronePhysics.js';
import { FIXED_WING_SPECS } from '../physics/fixedWingPhysics.js';
import { createFixedWingModel } from './fixedWingModel.js';
import { createQuadModel } from './quadModel.js';
import { buildAirfield } from './airfield.js';
import { dotTexture } from './shapes.js';
import { fitCamera, renderQuality } from './viewport.js';

const FOG_COLOR = 0xbfd6ea;

export class DroneScene {
  constructor(container, { touch = false } = {}) {
    this.quality = renderQuality(touch);
    this.container = container;
    this.aircraftType = 'QUADCOPTER'; // 'QUADCOPTER' | 'FIXED_WING'
    this.cameraMode = 'CHASE'; // 'CHASE' | 'FPV' | 'ORBIT' | 'GROUND'
    this.showVectors = true;
    this.showTrail = true;

    // Renderer
    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(this.quality.pixelRatio);
    this.renderer.setSize(container.clientWidth, container.clientHeight);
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
    this.orbitControls.minDistance = 0.45;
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
    this.radarDish = this.airfield.radarDish;
    this.windsockPivot = this.airfield.windsockPivot;
    this.windsockCone = this.airfield.windsockCone;

    // Wind particles & Rotor Downwash dust
    this._buildWindParticles();
    this._buildDownwashParticles();

    // Quadcopter 3D model + per-motor thrust arrows
    this._buildDroneModel();

    // MQ-9-Class Fixed-Wing MALE UAV 3D Model
    this.fixedWing = createFixedWingModel();
    this.fixedWing.root.visible = false;
    this.scene.add(this.fixedWing.root);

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

  _buildDroneModel() {
    this.quad = createQuadModel();
    this.droneGroup = this.quad.root;
    this.scene.add(this.droneGroup);
    this.thrustArrows = this.quad.rotors.map(({ motor }) => {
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
  }

  setAircraftType(type) {
    this.aircraftType = type;
    const isFW = type === 'FIXED_WING';
    this.droneGroup.visible = !isFW;
    this.fixedWing.root.visible = isFW;
    this.liftArrow.visible = isFW && this.showVectors;
    this.fwThrustArrow.visible = isFW && this.showVectors;
    this.clearTrail();
    if (this.cameraMode === 'ORBIT') {
      const targetPos = isFW ? this.fixedWing.root.position : this.droneGroup.position;
      this.orbitControls.target.copy(targetPos);
      this.camera.position
        .copy(targetPos)
        .add(isFW ? new THREE.Vector3(6.5, 3.2, 7.0) : new THREE.Vector3(0.85, 0.55, 0.95));
      this.orbitControls.update();
    }
  }

  setCameraMode(mode) {
    this.cameraMode = mode;
    this.orbitControls.enabled = mode === 'ORBIT';
    if (mode === 'ORBIT') {
      const isFW = this.aircraftType === 'FIXED_WING';
      const targetPos = isFW ? this.fixedWing.root.position : this.droneGroup.position;
      this.orbitControls.target.copy(targetPos);
      this.camera.position
        .copy(targetPos)
        .add(isFW ? new THREE.Vector3(6.5, 3.2, 7.0) : new THREE.Vector3(0.85, 0.55, 0.95));
      this.orbitControls.update();
    }
  }

  setShowVectors(show) {
    this.showVectors = show;
    this.dragArrow.visible = show;
    this.windArrow.visible = show;
    this.thrustArrows.forEach((a) => (a.visible = show));
    this.liftArrow.visible = show && this.aircraftType === 'FIXED_WING';
    this.fwThrustArrow.visible = show && this.aircraftType === 'FIXED_WING';
  }

  setShowTrail(show) {
    this.showTrail = show;
    this.trailLine.visible = show;
  }

  update(aircraft, controller, dt) {
    const isFW = this.aircraftType === 'FIXED_WING';
    let totalThrust = 0;

    if (isFW) {
      // --- FIXED-WING MALE UAV VISUALS ---
      this.fixedWing.root.position.copy(aircraft.position);
      this.fixedWing.root.quaternion.copy(aircraft.quaternion);
      this.fixedWing.updateVisuals(aircraft, dt);
      totalThrust = aircraft.thrustN;

      // Fixed-Wing Aerodynamic Force Vectors (Lift, Thrust, Drag, Wind)
      if (this.showVectors) {
        const liftMag = aircraft.lastLiftVec.length();
        this.liftArrow.visible = liftMag > 10;
        if (this.liftArrow.visible) {
          this.liftArrow.position.copy(aircraft.position);
          this.liftArrow.setDirection(aircraft.lastLiftVec.clone().normalize());
          const lLen = Math.min(5.0, liftMag * 0.006);
          this.liftArrow.setLength(Math.max(0.4, lLen), 0.35, 0.16);
        }

        const tMag = aircraft.lastThrustVec.length();
        this.fwThrustArrow.visible = tMag > 5;
        if (this.fwThrustArrow.visible) {
          this.fwThrustArrow.position.copy(aircraft.position);
          this.fwThrustArrow.setDirection(aircraft.lastThrustVec.clone().normalize());
          const tLen = Math.min(4.2, tMag * 0.015);
          this.fwThrustArrow.setLength(Math.max(0.4, tLen), 0.35, 0.16);
        }

        const dragMag = aircraft.lastDragVec.length();
        this.dragArrow.visible = dragMag > 5;
        if (this.dragArrow.visible) {
          this.dragArrow.position.copy(aircraft.position);
          this.dragArrow.setDirection(aircraft.lastDragVec.clone().normalize());
          const dLen = Math.min(4.0, dragMag * 0.025);
          this.dragArrow.setLength(Math.max(0.35, dLen), 0.3, 0.14);
        }

        const windMag = aircraft.currentWindVec.length();
        this.windArrow.visible = windMag > 0.2;
        if (this.windArrow.visible) {
          this.windArrow.position.copy(aircraft.position).add(new THREE.Vector3(0, 1.3, 0));
          this.windArrow.setDirection(aircraft.currentWindVec.clone().normalize());
          const wLen = Math.min(3.5, windMag * 0.25);
          this.windArrow.setLength(wLen, 0.25, 0.12);
        }
      } else {
        this.liftArrow.visible = false;
        this.fwThrustArrow.visible = false;
        this.dragArrow.visible = false;
        this.windArrow.visible = false;
      }
    } else {
      // --- QUADCOPTER VISUALS ---
      this.liftArrow.visible = false;
      this.fwThrustArrow.visible = false;

      this.droneGroup.position.copy(aircraft.position);
      this.droneGroup.quaternion.copy(aircraft.quaternion);

      this.quad.updateVisuals(aircraft, dt);

      for (let i = 0; i < 4; i++) {
        const t = aircraft.motorThrust[i];
        totalThrust += t;
        const arrow = this.thrustArrows[i];
        arrow.visible = this.showVectors && t > 0.15;
        if (arrow.visible) {
          const len = Math.max(0.15, t * 0.11);
          arrow.setLength(len, Math.min(0.14, len * 0.35), 0.06);
          arrow.setColor(aircraft.motorHealth[i] < 0.8 ? 0xef4444 : 0x10b981);
        }
      }

      if (this.showVectors) {
        const dragMag = aircraft.lastDragForce.length();
        this.dragArrow.visible = dragMag > 0.15;
        if (this.dragArrow.visible) {
          this.dragArrow.position.copy(aircraft.position);
          this.dragArrow.setDirection(aircraft.lastDragForce.clone().normalize());
          const dLen = Math.min(2.2, dragMag * 0.25);
          this.dragArrow.setLength(dLen, Math.min(0.18, dLen * 0.35), 0.08);
        }

        const windMag = aircraft.currentWindVec.length();
        this.windArrow.visible = windMag > 0.2;
        if (this.windArrow.visible) {
          this.windArrow.position.copy(aircraft.position).add(new THREE.Vector3(0, 0.38, 0));
          this.windArrow.setDirection(aircraft.currentWindVec.clone().normalize());
          const wLen = Math.min(2.4, windMag * 0.18);
          this.windArrow.setLength(wLen, Math.min(0.18, wLen * 0.35), 0.08);
        }
      }
    }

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
    const baseH = isFW ? FIXED_WING_SPECS.gearHeight : DRONE_SPECS.skidHeight;
    const alt = Math.max(0, aircraft.position.y - baseH);
    this.groundTargetRing.position.set(aircraft.position.x, 0.025, aircraft.position.z);
    const ringScale = (isFW ? 2.5 : 1) + Math.min(2.5, alt * 0.05);
    this.groundTargetRing.scale.set(ringScale, ringScale, ringScale);

    const dropPos = this.altDropLine.geometry.attributes.position;
    dropPos.setXYZ(0, aircraft.position.x, 0.025, aircraft.position.z);
    dropPos.setXYZ(1, aircraft.position.x, aircraft.position.y - baseH, aircraft.position.z);
    dropPos.needsUpdate = true;
    this.altDropLine.computeLineDistances();
    this.altDropLine.visible = alt > 0.5 && this.cameraMode !== 'FPV';

    // 6. Rotor Downwash Ground Dust Ring (Quadcopter low hover)
    const washStrength = isFW ? 0 : Math.max(0, 1 - alt / 2.8) * Math.min(1, totalThrust / 14.0);
    this.downwashParticles.material.opacity = washStrength * 0.55;
    if (washStrength > 0.03) {
      const dwArr = this.downwashParticles.geometry.attributes.position.array;
      for (let i = 0; i < this.downwashData.length; i++) {
        const d = this.downwashData[i];
        d.rad += d.speed * (0.6 + washStrength * 1.4) * dt;
        d.ang += 1.2 * dt;
        if (d.rad > 2.4) d.rad = 0.18 + Math.random() * 0.25;
        dwArr[i * 3] = aircraft.position.x + Math.cos(d.ang) * d.rad;
        dwArr[i * 3 + 1] = 0.04 + (d.rad / 2.4) * 0.18;
        dwArr[i * 3 + 2] = aircraft.position.z + Math.sin(d.ang) * d.rad;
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
    if (controller.activeWaypoint) {
      this.waypointMesh.visible = true;
      this.waypointMesh.position.copy(controller.activeWaypoint);
      this.waypointMesh.rotation.y += 2.2 * dt;
    } else {
      this.waypointMesh.visible = false;
    }

    // 10. Check FPV Gates
    for (let i = 0; i < this.gates.length; i++) {
      const g = this.gates[i];
      if (g.cooldown > 0) g.cooldown -= dt;
      if (aircraft.position.distanceTo(g.position) < (isFW ? g.radius + 1.5 : g.radius) && g.cooldown <= 0) {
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

    // A larger near plane for the bigger aircraft buys depth precision on the runway markings
    const near = this.aircraftType === 'FIXED_WING' ? 0.12 : 0.04;
    if (this.camera.near !== near) {
      this.camera.near = near;
      this.camera.updateProjectionMatrix();
    }
  }

  _updateCamera(aircraft, dt) {
    const isFW = this.aircraftType === 'FIXED_WING';
    if (this.cameraMode === 'FPV') {
      // Quadcopter nose camera OR MALE UAV under-chin EO/IR Gimbal Turret view!
      const localOff = isFW ? new THREE.Vector3(0, -0.24, -1.75) : new THREE.Vector3(0, 0.014, -0.14);
      const camOffset = localOff.applyQuaternion(aircraft.quaternion);
      this.camera.position.copy(aircraft.position).add(camOffset);
      const tiltRad = isFW ? (-4 * Math.PI) / 180 : (10 * Math.PI) / 180;
      const fpvTilt = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), tiltRad);
      this.camera.quaternion.copy(aircraft.quaternion).multiply(fpvTilt);
    } else if (this.cameraMode === 'CHASE') {
      const euler = new THREE.Euler().setFromQuaternion(aircraft.quaternion, 'YXZ');
      const yawOnly = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), euler.y);

      const idealOffset = (isFW ? new THREE.Vector3(0, 2.5, 8.8) : new THREE.Vector3(0, 0.95, 2.2)).applyQuaternion(
        yawOnly
      );
      const idealPos = aircraft.position.clone().add(idealOffset);
      idealPos.y = Math.max(0.6, idealPos.y);

      const smooth = 1 - Math.exp(-6.5 * dt);
      this.chasePos.lerp(idealPos, smooth);
      this.camera.position.copy(this.chasePos);

      const lookOffset = (isFW ? new THREE.Vector3(0, 0.2, -3.5) : new THREE.Vector3(0, 0.18, -1.2)).applyQuaternion(
        yawOnly
      );
      const lookTarget = aircraft.position.clone().add(lookOffset);
      this.chaseLookAt.lerp(lookTarget, 1 - Math.exp(-10 * dt));
      this.camera.lookAt(this.chaseLookAt);
    } else if (this.cameraMode === 'GROUND') {
      this.camera.position.copy(this.groundCamPos);
      this.chaseLookAt.lerp(aircraft.position, 1 - Math.exp(-12 * dt));
      this.camera.lookAt(this.chaseLookAt);
    } else {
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
