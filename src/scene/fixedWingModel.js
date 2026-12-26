import * as THREE from 'three';
import { FIXED_WING_SPECS } from '../physics/fixedWingPhysics.js';

/**
 * Detailed Procedural 3D Model of an MQ-9-Class MALE Fixed-Wing Reconnaissance/Research UAV
 * Features:
 *  - Sculpted aerospace-gray fuselage with bulbous SATCOM nose radome
 *  - Under-chin EO/IR gimbal turret ball with optical lenses & nose pitot tube
 *  - Long high-aspect-ratio tapered swept wings (6.4m span) with animated Ailerons
 *  - Underwing aerodynamic sensor / external fuel pods on pylons
 *  - Iconic upward V-tail with animated V-mixed Ruddervators + downward ventral stabilizer fin
 *  - Dorsal turboprop intake scoop + rear metallic spinner & 3-blade pusher propeller with blur disc
 *  - Animated retractable tricycle landing gear
 */

export function createFixedWingModel() {
  const root = new THREE.Group();

  // Materials matching the matte tactical aerospace gray aesthetic
  const bodyMat = new THREE.MeshStandardMaterial({
    color: 0xb4bec9,
    roughness: 0.42,
    metalness: 0.22,
  });
  const darkBellyMat = new THREE.MeshStandardMaterial({
    color: 0x5c6878,
    roughness: 0.5,
    metalness: 0.2,
  });
  const wingMat = new THREE.MeshStandardMaterial({
    color: 0xbcc6d1,
    roughness: 0.38,
    metalness: 0.2,
  });
  const controlSurfMat = new THREE.MeshStandardMaterial({
    color: 0x94a3b8,
    roughness: 0.45,
    metalness: 0.25,
  });
  const darkMetalMat = new THREE.MeshStandardMaterial({
    color: 0x1e293b,
    roughness: 0.35,
    metalness: 0.7,
  });
  const chromeMat = new THREE.MeshStandardMaterial({
    color: 0xdbe2ea,
    roughness: 0.22,
    metalness: 0.85,
  });
  const glassMat = new THREE.MeshStandardMaterial({
    color: 0x090d16,
    roughness: 0.08,
    metalness: 0.95,
  });
  const stripeMat = new THREE.MeshStandardMaterial({
    color: 0x334155,
    roughness: 0.5,
  });

  // ------------------------------------------------------------------
  // 1. SCULPTED FUSELAGE (Lathe along Z: nose at -1.95m, tail at +1.75m)
  // ------------------------------------------------------------------
  const lathePts = [
    new THREE.Vector2(0.001, -1.92),
    new THREE.Vector2(0.07, -1.85),
    new THREE.Vector2(0.16, -1.62),
    new THREE.Vector2(0.21, -1.25),
    new THREE.Vector2(0.20, -0.65),
    new THREE.Vector2(0.19, 0.25),
    new THREE.Vector2(0.18, 0.95),
    new THREE.Vector2(0.15, 1.48),
    new THREE.Vector2(0.10, 1.72),
    new THREE.Vector2(0.001, 1.74),
  ];
  const fuseGeo = new THREE.LatheGeometry(lathePts, 28);
  fuseGeo.rotateX(Math.PI / 2); // Align Lathe Y-axis along +Z (nose at -Z)
  fuseGeo.scale(0.95, 0.88, 1.0);
  const fuselage = new THREE.Mesh(fuseGeo, bodyMat);
  fuselage.castShadow = true;
  fuselage.receiveShadow = true;
  root.add(fuselage);

  // Signature bulbous upper SATCOM nose radome hump (iconic MQ-9 silhouette!)
  const radomeGeo = new THREE.SphereGeometry(0.22, 24, 18);
  radomeGeo.scale(0.84, 0.72, 2.35);
  const radome = new THREE.Mesh(radomeGeo, bodyMat);
  radome.position.set(0, 0.11, -1.22);
  radome.castShadow = true;
  root.add(radome);

  // Darker aerodynamic lower chin fairing
  const chinGeo = new THREE.SphereGeometry(0.18, 18, 12);
  chinGeo.scale(0.82, 0.42, 2.6);
  const chin = new THREE.Mesh(chinGeo, darkBellyMat);
  chin.position.set(0, -0.10, -1.18);
  root.add(chin);

  // Nose Pitot Tube
  const pitot = new THREE.Mesh(new THREE.CylinderGeometry(0.006, 0.009, 0.34, 8), chromeMat);
  pitot.rotation.x = Math.PI / 2;
  pitot.position.set(0, -0.02, -2.06);
  root.add(pitot);

  // Under-Chin EO/IR Gimbal Sensor Turret Ball
  const turretGroup = new THREE.Group();
  turretGroup.position.set(0, -0.22, -1.42);
  const turretNeck = new THREE.Mesh(new THREE.CylinderGeometry(0.065, 0.075, 0.1, 14), darkMetalMat);
  turretNeck.position.y = 0.07;
  const turretBall = new THREE.Mesh(new THREE.SphereGeometry(0.11, 20, 16), darkMetalMat);
  turretBall.castShadow = true;
  const mainLens = new THREE.Mesh(new THREE.CylinderGeometry(0.048, 0.052, 0.04, 16), glassMat);
  mainLens.rotation.x = Math.PI / 2;
  mainLens.position.set(0, -0.01, -0.095);
  const subLens = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.024, 0.03, 12), glassMat);
  subLens.rotation.x = Math.PI / 2;
  subLens.position.set(0.045, 0.02, -0.088);
  turretGroup.add(turretNeck, turretBall, mainLens, subLens);
  root.add(turretGroup);

  // Dorsal SATCOM dome & blade VHF antenna on fuselage spine
  const satBlister = new THREE.Mesh(new THREE.SphereGeometry(0.075, 16, 12), bodyMat);
  satBlister.scale.set(1.0, 0.65, 1.35);
  satBlister.position.set(0, 0.21, -0.68);
  root.add(satBlister);

  const bladeAnt = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.18, 0.07), bodyMat);
  bladeAnt.position.set(0, 0.26, -0.42);
  bladeAnt.rotation.x = -0.22;
  root.add(bladeAnt);

  // Dorsal Turboprop Engine Air Intake Scoop (ahead of tail)
  const intakeOuter = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.13, 0.68, 18), bodyMat);
  intakeOuter.rotation.x = Math.PI / 2;
  intakeOuter.scale.set(1.1, 0.72, 1.0);
  intakeOuter.position.set(0, 0.16, 1.15);
  intakeOuter.castShadow = true;
  root.add(intakeOuter);

  const intakeHole = new THREE.Mesh(new THREE.CylinderGeometry(0.085, 0.085, 0.05, 14), glassMat);
  intakeHole.rotation.x = Math.PI / 2;
  intakeHole.scale.set(1.05, 0.65, 1.0);
  intakeHole.position.set(0, 0.16, 0.81);
  root.add(intakeHole);

  // ------------------------------------------------------------------
  // 2. LONG HIGH-ASPECT-RATIO TAPERED SWEPT WINGS (6.4m total span)
  // ------------------------------------------------------------------
  const halfSpan = FIXED_WING_SPECS.wingspan / 2; // 3.2m per wing

  function buildWingSide(side) {
    // side: +1 = Right (+X), -1 = Left (-X)
    const wingGroup = new THREE.Group();
    wingGroup.position.set(0, -0.02, -0.08);
    // Subtle +2.5 deg dihedral for realistic roll stability
    wingGroup.rotation.z = side * 0.042;

    // Tapered swept wing shape in XZ plane, extruded slightly in Y
    const shape = new THREE.Shape();
    const rootChord = 0.56;
    const tipChord = 0.20;
    const sweepBack = 0.34;

    shape.moveTo(0, -rootChord * 0.42);
    shape.lineTo(side * halfSpan, sweepBack - tipChord * 0.42);
    shape.lineTo(side * halfSpan, sweepBack + tipChord * 0.58);
    shape.lineTo(0, rootChord * 0.58);
    shape.closePath();

    const extrude = new THREE.ExtrudeGeometry(shape, {
      depth: 0.042,
      bevelEnabled: true,
      bevelThickness: 0.012,
      bevelSize: 0.012,
      bevelSegments: 3,
    });
    extrude.rotateX(Math.PI / 2); // Map shape (x, y) -> (x, 0, y)
    const wingMesh = new THREE.Mesh(extrude, wingMat);
    wingMesh.position.y = 0.02;
    wingMesh.castShadow = true;
    wingMesh.receiveShadow = true;
    wingGroup.add(wingMesh);

    // Animated Aileron on outer trailing edge
    const aileronPivot = new THREE.Group();
    aileronPivot.position.set(side * 2.25, 0, 0.31);
    aileronPivot.rotation.y = side * -0.06;
    const aileronMesh = new THREE.Mesh(new THREE.BoxGeometry(1.15, 0.022, 0.095), controlSurfMat);
    aileronMesh.position.z = 0.045;
    aileronPivot.add(aileronMesh);
    wingGroup.add(aileronPivot);

    // Wingtip Nav LED (Red = Left, Green = Right)
    const navLed = new THREE.Mesh(
      new THREE.SphereGeometry(0.028, 10, 10),
      new THREE.MeshBasicMaterial({ color: side > 0 ? 0x22c55e : 0xef4444 })
    );
    navLed.position.set(side * (halfSpan + 0.02), 0.0, sweepBack + 0.02);
    wingGroup.add(navLed);

    // Underwing Pylons + Aerodynamic External Sensor / Auxiliary Fuel Pods (research pods)
    const podGroup = new THREE.Group();
    const pylon1 = new THREE.Mesh(new THREE.BoxGeometry(0.045, 0.16, 0.26), darkMetalMat);
    pylon1.position.set(side * 0.85, -0.09, 0.06);
    const podBody = new THREE.Mesh(new THREE.CapsuleGeometry(0.075, 0.62, 10, 16), bodyMat);
    podBody.rotation.x = Math.PI / 2;
    podBody.position.set(side * 0.85, -0.21, 0.04);
    podBody.castShadow = true;
    const podCap = new THREE.Mesh(new THREE.SphereGeometry(0.074, 12, 10), darkMetalMat);
    podCap.position.set(side * 0.85, -0.21, -0.29);
    podGroup.add(pylon1, podBody, podCap);

    // Outer smaller telemetry/weather-probe pylon
    const pylon2 = new THREE.Mesh(new THREE.BoxGeometry(0.036, 0.13, 0.2), darkMetalMat);
    pylon2.position.set(side * 1.38, -0.08, 0.14);
    const probe = new THREE.Mesh(new THREE.CylinderGeometry(0.038, 0.042, 0.56, 12), chromeMat);
    probe.rotation.x = Math.PI / 2;
    probe.position.set(side * 1.38, -0.17, 0.12);
    probe.castShadow = true;
    podGroup.add(pylon2, probe);

    wingGroup.add(podGroup);

    return { wingGroup, aileronPivot, podGroup };
  }

  const rightWing = buildWingSide(+1);
  const leftWing = buildWingSide(-1);
  root.add(rightWing.wingGroup, leftWing.wingGroup);

  // ------------------------------------------------------------------
  // 3. ICONIC UPWARD V-TAIL (BUTTERFLY TAIL) + VENTRAL FIN
  // ------------------------------------------------------------------
  const vTailSurfaces = [];
  [-1, +1].forEach((side) => {
    const finGroup = new THREE.Group();
    finGroup.position.set(side * 0.08, 0.06, 1.32);
    // Outward 38-deg V-tail cant
    finGroup.rotation.z = side * -0.66;

    const vShape = new THREE.Shape();
    vShape.moveTo(0, 0);
    vShape.lineTo(0.24, 1.05);
    vShape.lineTo(0.46, 1.05);
    vShape.lineTo(0.46, 0);
    vShape.closePath();

    const vGeo = new THREE.ExtrudeGeometry(vShape, {
      depth: 0.032,
      bevelEnabled: true,
      bevelThickness: 0.008,
      bevelSize: 0.008,
      bevelSegments: 2,
    });
    vGeo.rotateY(-Math.PI / 2); // Align cord along +Z, height along +Y
    const finMesh = new THREE.Mesh(vGeo, bodyMat);
    finMesh.castShadow = true;
    finGroup.add(finMesh);

    // Dark accent stripe near V-tail tip (matches the photo!)
    const tipStripe = new THREE.Mesh(new THREE.BoxGeometry(0.044, 0.045, 0.24), stripeMat);
    tipStripe.position.set(-0.015, 0.94, 0.34);
    finGroup.add(tipStripe);

    // Animated Ruddervator on V-tail trailing edge
    const rvPivot = new THREE.Group();
    rvPivot.position.set(-0.015, 0.52, 0.45);
    const rvMesh = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.85, 0.09), controlSurfMat);
    rvMesh.position.z = 0.04;
    rvPivot.add(rvMesh);
    finGroup.add(rvPivot);

    root.add(finGroup);
    vTailSurfaces.push({ side, rvPivot });
  });

  // Downward Ventral Stabilizer Fin (distinctive MQ-9 feature under rear tail!)
  const ventralShape = new THREE.Shape();
  ventralShape.moveTo(0, 0);
  ventralShape.lineTo(0.14, -0.52);
  ventralShape.lineTo(0.36, -0.52);
  ventralShape.lineTo(0.40, 0);
  ventralShape.closePath();
  const ventralGeo = new THREE.ExtrudeGeometry(ventralShape, {
    depth: 0.028,
    bevelEnabled: true,
    bevelThickness: 0.006,
    bevelSize: 0.006,
    bevelSegments: 2,
  });
  ventralGeo.rotateY(-Math.PI / 2);
  const ventralFin = new THREE.Mesh(ventralGeo, darkBellyMat);
  ventralFin.position.set(0.014, -0.08, 1.24);
  ventralFin.castShadow = true;
  root.add(ventralFin);

  // ------------------------------------------------------------------
  // 4. REAR PUSHER 3-BLADE PROPELLER + METALLIC SPINNER
  // ------------------------------------------------------------------
  const propGroup = new THREE.Group();
  propGroup.position.set(0, 0.02, 1.78);

  const spinner = new THREE.Mesh(new THREE.ConeGeometry(0.12, 0.28, 20), chromeMat);
  spinner.rotation.x = Math.PI / 2;
  spinner.position.z = 0.12;
  spinner.castShadow = true;
  propGroup.add(spinner);

  const propRadius = 0.56;
  const bladeMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.4, metalness: 0.35 });
  const tipMat = new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.4 });

  for (let b = 0; b < 3; b++) {
    const bPivot = new THREE.Group();
    bPivot.rotation.z = (b * Math.PI * 2) / 3;
    const blade = new THREE.Mesh(new THREE.BoxGeometry(0.068, propRadius, 0.014), bladeMat);
    blade.position.y = propRadius / 2;
    blade.rotation.y = 0.28; // Propeller blade pitch
    const tip = new THREE.Mesh(new THREE.BoxGeometry(0.064, 0.055, 0.016), tipMat);
    tip.position.y = propRadius - 0.025;
    tip.rotation.y = 0.28;
    bPivot.add(blade, tip);
    propGroup.add(bPivot);
  }
  root.add(propGroup);

  // High-RPM pusher blur disc
  const blurDisc = new THREE.Mesh(
    new THREE.CircleGeometry(propRadius, 32),
    new THREE.MeshBasicMaterial({
      color: 0x94a3b8,
      transparent: true,
      opacity: 0.0,
      side: THREE.DoubleSide,
      depthWrite: false,
    })
  );
  blurDisc.position.set(0, 0.02, 1.80);
  root.add(blurDisc);

  // ------------------------------------------------------------------
  // 5. RETRACTABLE TRICYCLE LANDING GEAR
  // ------------------------------------------------------------------
  const gearGroup = new THREE.Group();
  const tireMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.9 });

  function makeWheel(x, z, r = 0.095) {
    const g = new THREE.Group();
    g.position.set(x, -0.14, z);
    const strutH = FIXED_WING_SPECS.gearHeight - 0.14 - r;
    const strut = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.016, strutH, 10), chromeMat);
    strut.position.y = -strutH / 2;
    const tire = new THREE.Mesh(new THREE.CylinderGeometry(r, r, 0.055, 18), tireMat);
    tire.rotation.z = Math.PI / 2;
    tire.position.y = -strutH;
    tire.castShadow = true;
    g.add(strut, tire);
    return g;
  }

  const noseGear = makeWheel(0, -1.05, 0.08);
  const leftGear = makeWheel(-0.52, 0.16, 0.105);
  const rightGear = makeWheel(0.52, 0.16, 0.105);
  gearGroup.add(noseGear, leftGear, rightGear);
  root.add(gearGroup);

  // ------------------------------------------------------------------
  // UPDATE METHOD (Animates pusher prop, control surfaces, gear & pods)
  // ------------------------------------------------------------------
  function updateVisuals(plane, dt) {
    // Spin rear pusher propeller
    const omega = (plane.propRPM * 2 * Math.PI) / 60;
    propGroup.rotation.z += Math.min(omega, 95) * dt;
    const rpmNorm = Math.min(1, plane.propRPM / FIXED_WING_SPECS.maxPropRPM);
    blurDisc.material.opacity = rpmNorm > 0.25 ? (rpmNorm - 0.25) * 0.38 : 0;

    // Animate Ailerons (opposite deflections!)
    const maxAil = 0.42;
    rightWing.aileronPivot.rotation.x = plane.aileron * maxAil;
    leftWing.aileronPivot.rotation.x = -plane.aileron * maxAil;

    // Animate V-Tail Ruddervators (elevator moves symmetrically, rudder moves differentially!)
    const maxRv = 0.45;
    vTailSurfaces.forEach(({ side, rvPivot }) => {
      rvPivot.rotation.y = (plane.elevator * 0.7 + side * plane.rudder * 0.6) * maxRv;
    });

    // Smooth landing gear retraction
    const g = plane.gearDeployed;
    gearGroup.visible = g > 0.04;
    gearGroup.scale.y = Math.max(0.01, g);
    noseGear.rotation.x = (1 - g) * 1.45;

    // Show extra wing payload pods prominently (always visible sleek sensor pods, scaled slightly with payload)
    const podScale = 0.92 + (plane.payloadMass / 28) * 0.32;
    rightWing.podGroup.scale.set(podScale, podScale, podScale);
    leftWing.podGroup.scale.set(podScale, podScale, podScale);
  }

  return {
    root,
    updateVisuals,
  };
}
