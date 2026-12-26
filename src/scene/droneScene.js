import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { DRONE_SPECS, MOTOR_CONFIG } from '../physics/dronePhysics.js';
import { FIXED_WING_SPECS } from '../physics/fixedWingPhysics.js';
import { createFixedWingModel } from './fixedWingModel.js';

export class DroneScene {
  constructor(container) {
    this.container = container;
    this.aircraftType = 'QUADCOPTER'; // 'QUADCOPTER' | 'FIXED_WING'
    this.cameraMode = 'CHASE'; // 'CHASE' | 'FPV' | 'ORBIT' | 'GROUND'
    this.showVectors = true;
    this.showTrail = true;

    // Renderer
    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(container.clientWidth, container.clientHeight);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.06;
    container.appendChild(this.renderer.domElement);

    // Scene & Atmospheric Sky
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x9dc2e6);
    this.scene.fog = new THREE.FogExp2(0xa8c8e8, 0.0014);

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
    this.orbitControls.minDistance = 0.7;
    this.orbitControls.maxDistance = 60;
    this.orbitControls.enabled = false;

    this.chasePos = new THREE.Vector3(0, 2.2, 4.2);
    this.chaseLookAt = new THREE.Vector3(0, 0.5, 0);
    this.groundCamPos = new THREE.Vector3(-8.5, 2.1, 8.5);

    this._setupLighting();

    // Environment & Proving Ground
    this.obstacles = [];
    this.gates = [];
    this.gatesPassed = 0;
    this.radarDish = null;
    this.windsockPivot = null;
    this.windsockCone = null;
    this._buildProvingGround();

    // Wind particles & Rotor Downwash dust
    this._buildWindParticles();
    this._buildDownwashParticles();

    // Drone 3D mesh, Payload pod, & Rotor references
    this.propMeshes = [];
    this.blurDiscs = [];
    this.thrustArrows = [];
    this.payloadMesh = null;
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

    window.addEventListener('resize', () => this.onResize());
  }

  _setupLighting() {
    const hemi = new THREE.HemisphereLight(0xe0f2fe, 0x4b5563, 0.85);
    this.scene.add(hemi);

    const sun = new THREE.DirectionalLight(0xfffbeb, 1.95);
    sun.position.set(55, 82, 42);
    sun.castShadow = true;
    sun.shadow.mapSize.width = 2048;
    sun.shadow.mapSize.height = 2048;
    sun.shadow.camera.near = 5;
    sun.shadow.camera.far = 260;
    const d = 85;
    sun.shadow.camera.left = -d;
    sun.shadow.camera.right = d;
    sun.shadow.camera.top = d;
    sun.shadow.camera.bottom = -d;
    sun.shadow.bias = -0.0004;
    this.scene.add(sun);

    // Realistic atmospheric sky dome
    const skyGeo = new THREE.SphereGeometry(1200, 32, 18);
    const skyCanvas = document.createElement('canvas');
    skyCanvas.width = 16;
    skyCanvas.height = 256;
    const ctx = skyCanvas.getContext('2d');
    const grad = ctx.createLinearGradient(0, 0, 0, 256);
    grad.addColorStop(0.0, '#172554');
    grad.addColorStop(0.28, '#2563eb');
    grad.addColorStop(0.48, '#60a5fa');
    grad.addColorStop(0.62, '#bae6fd');
    grad.addColorStop(0.75, '#e2e8f0');
    grad.addColorStop(1.0, '#cbd5e1');
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, 16, 256);
    const skyTex = new THREE.CanvasTexture(skyCanvas);
    this.scene.add(
      new THREE.Mesh(
        skyGeo,
        new THREE.MeshBasicMaterial({ map: skyTex, side: THREE.BackSide, fog: false })
      )
    );
  }

  _buildProvingGround() {
    // 1. Airfield turf ground with subtle meter survey grid
    const gCanvas = document.createElement('canvas');
    gCanvas.width = 512;
    gCanvas.height = 512;
    const gctx = gCanvas.getContext('2d');
    gctx.fillStyle = '#475b3e';
    gctx.fillRect(0, 0, 512, 512);
    for (let i = 0; i < 1200; i++) {
      gctx.fillStyle =
        i % 3 === 0
          ? 'rgba(89, 108, 72, 0.35)'
          : i % 3 === 1
          ? 'rgba(60, 77, 50, 0.35)'
          : 'rgba(115, 108, 82, 0.16)';
      gctx.fillRect(Math.random() * 512, Math.random() * 512, 10 + Math.random() * 14, 10);
    }
    gctx.strokeStyle = 'rgba(255,255,255,0.08)';
    gctx.lineWidth = 1.5;
    for (let p = 0; p <= 512; p += 64) {
      gctx.beginPath();
      gctx.moveTo(p, 0);
      gctx.lineTo(p, 512);
      gctx.stroke();
      gctx.beginPath();
      gctx.moveTo(0, p);
      gctx.lineTo(512, p);
      gctx.stroke();
    }
    const groundTex = new THREE.CanvasTexture(gCanvas);
    groundTex.wrapS = THREE.RepeatWrapping;
    groundTex.wrapT = THREE.RepeatWrapping;
    groundTex.repeat.set(160, 160);
    groundTex.anisotropy = 8;

    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(1600, 1600),
      new THREE.MeshStandardMaterial({ map: groundTex, roughness: 0.94, metalness: 0.02 })
    );
    ground.rotation.x = -Math.PI / 2;
    ground.receiveShadow = true;
    this.scene.add(ground);

    // 2. Concrete Flight-Test Apron (18m x 18m around origin)
    const apronCanvas = document.createElement('canvas');
    apronCanvas.width = 512;
    apronCanvas.height = 512;
    const actx = apronCanvas.getContext('2d');
    actx.fillStyle = '#475569';
    actx.fillRect(0, 0, 512, 512);
    // Concrete expansion joints
    actx.strokeStyle = 'rgba(15, 23, 42, 0.35)';
    actx.lineWidth = 3;
    for (let p = 0; p <= 512; p += 128) {
      actx.beginPath();
      actx.moveTo(p, 0);
      actx.lineTo(p, 512);
      actx.stroke();
      actx.beginPath();
      actx.moveTo(0, p);
      actx.lineTo(512, p);
      actx.stroke();
    }
    // Yellow safety perimeter border
    actx.strokeStyle = '#eab308';
    actx.lineWidth = 10;
    actx.strokeRect(18, 18, 476, 476);
    const apronTex = new THREE.CanvasTexture(apronCanvas);
    apronTex.anisotropy = 8;

    const apron = new THREE.Mesh(
      new THREE.BoxGeometry(16, 0.03, 16),
      new THREE.MeshStandardMaterial({ map: apronTex, roughness: 0.85, metalness: 0.05 })
    );
    apron.position.set(0, 0.005, 0);
    apron.receiveShadow = true;
    this.scene.add(apron);

    // 3. Asphalt UAV Test Runway running North-South (X = -16, Z = -60..+40)
    const rwyCanvas = document.createElement('canvas');
    rwyCanvas.width = 256;
    rwyCanvas.height = 1024;
    const rctx = rwyCanvas.getContext('2d');
    rctx.fillStyle = '#1e293b';
    rctx.fillRect(0, 0, 256, 1024);
    // Edge stripes
    rctx.fillStyle = '#e2e8f0';
    rctx.fillRect(14, 0, 6, 1024);
    rctx.fillRect(236, 0, 6, 1024);
    // Dashed centerline
    for (let y = 80; y < 944; y += 64) {
      rctx.fillRect(123, y, 10, 34);
    }
    // Threshold piano keys
    for (let x = 32; x <= 204; x += 24) {
      rctx.fillRect(x, 18, 12, 46);
      rctx.fillRect(x, 960, 12, 46);
    }
    const rwyTex = new THREE.CanvasTexture(rwyCanvas);
    rwyTex.anisotropy = 8;

    const runway = new THREE.Mesh(
      new THREE.BoxGeometry(13, 0.03, 260),
      new THREE.MeshStandardMaterial({ map: rwyTex, roughness: 0.88 })
    );
    runway.position.set(-15, 0.006, -20);
    runway.receiveShadow = true;
    this.scene.add(runway);

    // Taxiway connector from Apron to Runway
    const taxi = new THREE.Mesh(
      new THREE.BoxGeometry(5, 0.028, 5),
      new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.88 })
    );
    taxi.position.set(-9, 0.005, 0);
    taxi.receiveShadow = true;
    this.scene.add(taxi);

    // 4. Precision Helipad 'H' at (0, 0, 0) + 4 Corner Beacon Lights
    const padCanvas = document.createElement('canvas');
    padCanvas.width = 512;
    padCanvas.height = 512;
    const pctx = padCanvas.getContext('2d');
    pctx.fillStyle = '#273449';
    pctx.fillRect(0, 0, 512, 512);
    pctx.strokeStyle = '#facc15';
    pctx.lineWidth = 20;
    pctx.beginPath();
    pctx.arc(256, 256, 212, 0, Math.PI * 2);
    pctx.stroke();
    pctx.fillStyle = '#f8fafc';
    pctx.fillRect(156, 122, 44, 268);
    pctx.fillRect(312, 122, 44, 268);
    pctx.fillRect(156, 232, 200, 48);

    const helipad = new THREE.Mesh(
      new THREE.CylinderGeometry(3.1, 3.25, 0.04, 48),
      new THREE.MeshStandardMaterial({ map: new THREE.CanvasTexture(padCanvas), roughness: 0.72 })
    );
    helipad.position.y = 0.015;
    helipad.receiveShadow = true;
    this.scene.add(helipad);

    // Illuminated perimeter pad lights & safety cones
    const coneMat = new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.5 });
    const beaconMat = new THREE.MeshBasicMaterial({ color: 0xfacc15 });
    [
      [-7.4, -7.4],
      [7.4, -7.4],
      [-7.4, 7.4],
      [7.4, 7.4],
    ].forEach(([cx, cz]) => {
      const cone = new THREE.Mesh(new THREE.ConeGeometry(0.18, 0.5, 12), coneMat);
      cone.position.set(cx, 0.26, cz);
      cone.castShadow = true;
      this.scene.add(cone);
    });
    for (let a = 0; a < 8; a++) {
      const ang = (a * Math.PI * 2) / 8;
      const b = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.1, 0.07, 10), beaconMat);
      b.position.set(Math.cos(ang) * 3.45, 0.04, Math.sin(ang) * 3.45);
      this.scene.add(b);
    }

    // 5. Physical Animated Windsock on Mast at (6.8, 0, -5.8)
    const mastMat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.4, metalness: 0.5 });
    const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.075, 5.2, 12), mastMat);
    mast.position.set(6.8, 2.6, -5.8);
    mast.castShadow = true;
    this.scene.add(mast);

    this.windsockPivot = new THREE.Group();
    this.windsockPivot.position.set(6.8, 5.1, -5.8);
    this.scene.add(this.windsockPivot);

    // Striped orange/white fabric texture
    const wsCanvas = document.createElement('canvas');
    wsCanvas.width = 64;
    wsCanvas.height = 256;
    const wctx = wsCanvas.getContext('2d');
    for (let s = 0; s < 5; s++) {
      wctx.fillStyle = s % 2 === 0 ? '#f97316' : '#f8fafc';
      wctx.fillRect(0, s * 51.2, 64, 52);
    }
    const wsGeo = new THREE.CylinderGeometry(0.11, 0.28, 1.85, 16, 1, true);
    wsGeo.translate(0, 0.925, 0);
    wsGeo.rotateX(-Math.PI / 2); // Point along -Z by default (matches windDirDeg=0!)
    const wsMat = new THREE.MeshStandardMaterial({
      map: new THREE.CanvasTexture(wsCanvas),
      side: THREE.DoubleSide,
      roughness: 0.75,
    });
    this.windsockCone = new THREE.Mesh(wsGeo, wsMat);
    this.windsockCone.castShadow = true;
    this.windsockPivot.add(this.windsockCone);

    // 6. UAV Flight-Test Hangar & Control Tower + Rotating Telemetry Radar
    const hangarMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.65, metalness: 0.25 });
    const hangar = new THREE.Mesh(new THREE.BoxGeometry(16, 7.5, 12), hangarMat);
    hangar.position.set(22, 3.75, -18);
    hangar.castShadow = true;
    hangar.receiveShadow = true;
    this.scene.add(hangar);
    this.obstacles.push({ type: 'box', x: 22, z: -18, w: 16, d: 12, h: 7.5 });

    // Hangar door detail
    const door = new THREE.Mesh(
      new THREE.BoxGeometry(0.2, 5.2, 8.5),
      new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.5, metalness: 0.4 })
    );
    door.position.set(13.95, 2.6, -18);
    this.scene.add(door);

    // Control Tower attached to Hangar
    const tower = new THREE.Mesh(new THREE.BoxGeometry(5, 13, 5), hangarMat);
    tower.position.set(17, 6.5, -10);
    tower.castShadow = true;
    tower.receiveShadow = true;
    this.scene.add(tower);
    this.obstacles.push({ type: 'box', x: 17, z: -10, w: 5, d: 5, h: 13 });

    // Glass observation deck
    const glass = new THREE.Mesh(
      new THREE.BoxGeometry(5.2, 2.2, 5.2),
      new THREE.MeshStandardMaterial({
        color: 0x38bdf8,
        roughness: 0.1,
        metalness: 0.85,
        opacity: 0.75,
        transparent: true,
      })
    );
    glass.position.set(17, 11.4, -10);
    this.scene.add(glass);

    // Rotating telemetry radar dish on top of control tower
    this.radarDish = new THREE.Group();
    this.radarDish.position.set(17, 13.8, -10);
    const dishBase = new THREE.Mesh(new THREE.CylinderGeometry(0.2, 0.35, 1.2, 10), mastMat);
    const dishBar = new THREE.Mesh(new THREE.BoxGeometry(2.4, 0.35, 0.25), mastMat);
    dishBar.position.y = 0.65;
    this.radarDish.add(dishBase, dishBar);
    this.scene.add(this.radarDish);

    // Additional wind-wake test buildings (blocks wind and creates real wake turbulence!)
    const extraBuildings = [
      { x: -29, z: -26, w: 8, d: 8, h: 14, color: 0x475569 },
      { x: -30, z: 12, w: 9, d: 8, h: 10, color: 0x64748b },
      { x: 25, z: 16, w: 7, d: 11, h: 16, color: 0x475569 },
      { x: 0, z: -50, w: 16, d: 8, h: 24, color: 0x1e293b },
    ];
    extraBuildings.forEach((b) => {
      const mesh = new THREE.Mesh(
        new THREE.BoxGeometry(b.w, b.h, b.d),
        new THREE.MeshStandardMaterial({ color: b.color, roughness: 0.7, metalness: 0.15 })
      );
      mesh.position.set(b.x, b.h / 2, b.z);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.scene.add(mesh);

      const roof = new THREE.Mesh(
        new THREE.BoxGeometry(b.w - 0.6, 0.06, b.d - 0.6),
        new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.85 })
      );
      roof.position.set(b.x, b.h + 0.03, b.z);
      roof.receiveShadow = true;
      this.scene.add(roof);

      this.obstacles.push({ type: 'box', ...b });
    });

    // 7. Vertical Altitude Calibration Mast (each color segment = 2.5m, total 30m!)
    const redMat = new THREE.MeshStandardMaterial({ color: 0xef4444, roughness: 0.5 });
    const whiteMat = new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.5 });
    for (let seg = 0; seg < 12; seg++) {
      const cyl = new THREE.Mesh(
        new THREE.CylinderGeometry(0.14, 0.14, 2.5, 12),
        seg % 2 === 0 ? redMat : whiteMat
      );
      cyl.position.set(9.2, 1.25 + seg * 2.5, -2.5);
      cyl.castShadow = true;
      this.scene.add(cyl);
    }

    // 8. FPV Precision Test Gates (6 glowing hoops)
    const gateDefs = [
      { x: 0, y: 4.5, z: -14, rotY: 0 },
      { x: 9, y: 6.0, z: -26, rotY: -0.45 },
      { x: 14, y: 5.0, z: -2, rotY: -1.5 },
      { x: 10, y: 4.0, z: 12, rotY: -2.4 },
      { x: -10, y: 5.5, z: 9, rotY: 2.3 },
      { x: -12, y: 4.5, z: -9, rotY: 0.65 },
    ];
    const gateMat = new THREE.MeshStandardMaterial({
      color: 0x0ea5e9,
      emissive: 0x0284c7,
      emissiveIntensity: 0.45,
      roughness: 0.35,
      metalness: 0.5,
    });
    const gatePassMat = new THREE.MeshStandardMaterial({
      color: 0x22c55e,
      emissive: 0x16a34a,
      emissiveIntensity: 0.65,
      roughness: 0.35,
      metalness: 0.5,
    });
    const poleMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.6 });

    gateDefs.forEach((g, idx) => {
      const group = new THREE.Group();
      group.position.set(g.x, g.y, g.z);
      group.rotation.y = g.rotY;

      const torus = new THREE.Mesh(new THREE.TorusGeometry(2.1, 0.14, 14, 40), gateMat.clone());
      torus.castShadow = true;
      group.add(torus);

      const poleH = g.y - 2.0;
      if (poleH > 0.2) {
        const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.1, poleH, 10), poleMat);
        pole.position.y = -2.0 - poleH / 2;
        pole.castShadow = true;
        group.add(pole);
      }

      this.scene.add(group);
      this.gates.push({
        id: idx,
        position: new THREE.Vector3(g.x, g.y, g.z),
        radius: 2.0,
        torus,
        passed: false,
        cooldown: 0,
        passMat: gatePassMat,
      });
    });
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
    this.droneGroup = new THREE.Group();
    this.scene.add(this.droneGroup);

    const carbonMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.35, metalness: 0.45 });
    const accentMat = new THREE.MeshStandardMaterial({ color: 0x0ea5e9, roughness: 0.3, metalness: 0.6 });
    const metalMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.25, metalness: 0.85 });
    const copperMat = new THREE.MeshStandardMaterial({ color: 0xd97706, roughness: 0.35, metalness: 0.8 });
    const batteryMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.55, metalness: 0.2 });

    const lowerPlate = new THREE.Mesh(new THREE.BoxGeometry(0.15, 0.012, 0.2), carbonMat);
    lowerPlate.castShadow = true;
    this.droneGroup.add(lowerPlate);

    const upperPlate = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.01, 0.19), carbonMat);
    upperPlate.position.y = 0.036;
    upperPlate.castShadow = true;
    this.droneGroup.add(upperPlate);

    // Flight Controller PCB + GPS Mast on top
    const fcBoard = new THREE.Mesh(
      new THREE.BoxGeometry(0.08, 0.016, 0.08),
      new THREE.MeshStandardMaterial({ color: 0x059669, roughness: 0.5 })
    );
    fcBoard.position.y = 0.018;
    this.droneGroup.add(fcBoard);

    // GPS Puck Antenna
    const gpsStem = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.06, 8), carbonMat);
    gpsStem.position.set(0, 0.068, -0.07);
    const gpsPuck = new THREE.Mesh(new THREE.CylinderGeometry(0.024, 0.024, 0.01, 16), carbonMat);
    gpsPuck.position.set(0, 0.1, -0.07);
    this.droneGroup.add(gpsStem, gpsPuck);

    // 4S LiPo Battery Pack
    const battery = new THREE.Mesh(new THREE.BoxGeometry(0.072, 0.044, 0.135), batteryMat);
    battery.position.set(0, 0.063, 0.015);
    battery.castShadow = true;
    this.droneGroup.add(battery);

    const strap = new THREE.Mesh(new THREE.BoxGeometry(0.078, 0.048, 0.025), accentMat);
    strap.position.set(0, 0.063, 0.015);
    this.droneGroup.add(strap);

    // Dynamic Underslung Payload Pod (scales & shifts with payloadMass and CoG!)
    this.payloadMesh = new THREE.Mesh(
      new THREE.BoxGeometry(0.095, 0.055, 0.11),
      new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.4, metalness: 0.35 })
    );
    this.payloadMesh.position.set(0, -0.042, 0);
    this.payloadMesh.castShadow = true;
    this.payloadMesh.visible = false;
    this.droneGroup.add(this.payloadMesh);

    // Front FPV Camera
    const camHousing = new THREE.Mesh(new THREE.BoxGeometry(0.042, 0.036, 0.036), carbonMat);
    camHousing.position.set(0, 0.024, -0.105);
    this.droneGroup.add(camHousing);

    const camLens = new THREE.Mesh(
      new THREE.CylinderGeometry(0.013, 0.015, 0.018, 16),
      new THREE.MeshStandardMaterial({ color: 0x020617, roughness: 0.1, metalness: 0.9 })
    );
    camLens.rotation.x = Math.PI / 2;
    camLens.position.set(0, 0.024, -0.126);
    this.droneGroup.add(camLens);

    // Landing skids
    [-0.085, 0.085].forEach((xPos) => {
      const rail = new THREE.Mesh(new THREE.CylinderGeometry(0.006, 0.006, 0.22, 8), carbonMat);
      rail.rotation.x = Math.PI / 2;
      rail.position.set(xPos, -DRONE_SPECS.skidHeight + 0.006, 0);
      rail.castShadow = true;
      this.droneGroup.add(rail);

      [-0.065, 0.065].forEach((zPos) => {
        const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.005, 0.005, 0.095, 8), carbonMat);
        leg.position.set(xPos * 0.82, -DRONE_SPECS.skidHeight / 2, zPos);
        leg.rotation.z = xPos > 0 ? 0.22 : -0.22;
        leg.castShadow = true;
        this.droneGroup.add(leg);
      });
    });

    // 4 Arms, Brushless Motors, Propellers, LEDs & Thrust Vectors
    const armLen = DRONE_SPECS.armLength;
    MOTOR_CONFIG.forEach((cfg) => {
      const angle = Math.atan2(cfg.z, cfg.x);
      const arm = new THREE.Mesh(new THREE.BoxGeometry(armLen, 0.014, 0.024), carbonMat);
      arm.position.set(cfg.x / 2, 0.005, cfg.z / 2);
      arm.rotation.y = -angle;
      arm.castShadow = true;
      this.droneGroup.add(arm);

      const motorGroup = new THREE.Group();
      motorGroup.position.set(cfg.x, 0.02, cfg.z);
      this.droneGroup.add(motorGroup);

      const stator = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 0.016, 16), copperMat);
      motorGroup.add(stator);

      const bell = new THREE.Mesh(new THREE.CylinderGeometry(0.023, 0.023, 0.022, 18), metalMat);
      bell.position.y = 0.012;
      bell.castShadow = true;
      motorGroup.add(bell);

      const isFront = cfg.z < 0;
      const led = new THREE.Mesh(
        new THREE.SphereGeometry(0.012, 10, 10),
        new THREE.MeshBasicMaterial({ color: isFront ? 0x22c55e : 0xef4444 })
      );
      led.position.y = -0.014;
      motorGroup.add(led);

      const propGroup = new THREE.Group();
      propGroup.position.y = 0.03;
      const propColor = isFront ? 0x38bdf8 : 0xf97316;
      const bladeMat = new THREE.MeshStandardMaterial({ color: propColor, roughness: 0.35, metalness: 0.2 });

      const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.01, 0.012, 0.014, 12), metalMat);
      propGroup.add(hub);

      const propR = DRONE_SPECS.propRadius;
      for (let b = 0; b < 3; b++) {
        const blade = new THREE.Mesh(new THREE.BoxGeometry(propR, 0.003, 0.022), bladeMat);
        const bAngle = (b * Math.PI * 2) / 3;
        blade.position.set(Math.cos(bAngle) * (propR / 2), 0, Math.sin(bAngle) * (propR / 2));
        blade.rotation.y = -bAngle;
        blade.rotation.x = cfg.spin * 0.22;
        propGroup.add(blade);
      }
      motorGroup.add(propGroup);
      this.propMeshes.push(propGroup);

      const blurDisc = new THREE.Mesh(
        new THREE.CircleGeometry(propR, 28),
        new THREE.MeshBasicMaterial({
          color: propColor,
          transparent: true,
          opacity: 0.0,
          side: THREE.DoubleSide,
          depthWrite: false,
        })
      );
      blurDisc.rotation.x = -Math.PI / 2;
      blurDisc.position.y = 0.031;
      motorGroup.add(blurDisc);
      this.blurDiscs.push(blurDisc);

      const tArrow = new THREE.ArrowHelper(
        new THREE.Vector3(0, 1, 0),
        new THREE.Vector3(0, 0.04, 0),
        0.5,
        0x10b981,
        0.12,
        0.06
      );
      motorGroup.add(tArrow);
      this.thrustArrows.push(tArrow);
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
        .add(isFW ? new THREE.Vector3(6.5, 3.2, 7.0) : new THREE.Vector3(1.6, 1.1, 1.8));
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
        .add(isFW ? new THREE.Vector3(6.5, 3.2, 7.0) : new THREE.Vector3(1.6, 1.1, 1.8));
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

      if (this.payloadMesh) {
        this.payloadMesh.visible = aircraft.payloadMass > 0.02;
        if (this.payloadMesh.visible) {
          const sc = 0.7 + aircraft.payloadMass * 0.45;
          this.payloadMesh.scale.set(sc, sc, sc);
          this.payloadMesh.position.set(aircraft.cogOffsetX * 1.8, -0.042, aircraft.cogOffsetZ * 1.8);
        }
      }

      for (let i = 0; i < 4; i++) {
        const omega = aircraft.motorOmega[i];
        const spin = MOTOR_CONFIG[i].spin;
        this.propMeshes[i].rotation.y += -spin * Math.min(omega, 140) * dt;
        const rpmRatio = Math.min(1, omega / DRONE_SPECS.maxOmegaNom);
        this.blurDiscs[i].material.opacity = rpmRatio > 0.18 ? (rpmRatio - 0.18) * 0.42 : 0;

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

    // 11. Camera & Render
    this._updateCamera(aircraft, dt);
    this.renderer.render(this.scene, this.camera);
  }

  _updateCamera(aircraft, dt) {
    const isFW = this.aircraftType === 'FIXED_WING';
    if (this.cameraMode === 'FPV') {
      // Quadcopter nose camera OR MALE UAV under-chin EO/IR Gimbal Turret view!
      const localOff = isFW ? new THREE.Vector3(0, -0.24, -1.62) : new THREE.Vector3(0, 0.035, -0.135);
      const camOffset = localOff.applyQuaternion(aircraft.quaternion);
      this.camera.position.copy(aircraft.position).add(camOffset);
      const tiltRad = isFW ? (-4 * Math.PI) / 180 : (10 * Math.PI) / 180;
      const fpvTilt = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), tiltRad);
      this.camera.quaternion.copy(aircraft.quaternion).multiply(fpvTilt);
    } else if (this.cameraMode === 'CHASE') {
      const euler = new THREE.Euler().setFromQuaternion(aircraft.quaternion, 'YXZ');
      const yawOnly = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), euler.y);

      const idealOffset = (isFW ? new THREE.Vector3(0, 2.5, 8.8) : new THREE.Vector3(0, 1.35, 3.4)).applyQuaternion(
        yawOnly
      );
      const idealPos = aircraft.position.clone().add(idealOffset);
      idealPos.y = Math.max(0.6, idealPos.y);

      const smooth = 1 - Math.exp(-6.5 * dt);
      this.chasePos.lerp(idealPos, smooth);
      this.camera.position.copy(this.chasePos);

      const lookOffset = (isFW ? new THREE.Vector3(0, 0.2, -3.5) : new THREE.Vector3(0, 0.25, -1.2)).applyQuaternion(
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

  onResize() {
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }
}
