import { DronePhysics, DRONE_SPECS } from './physics/dronePhysics.js';
import { FlightController } from './physics/flightController.js';
import { FixedWingPhysics, FIXED_WING_SPECS } from './physics/fixedWingPhysics.js';
import { FixedWingController } from './physics/fixedWingController.js';
import { EngineLabPhysics } from './physics/engineLabPhysics.js';
import { DroneScene } from './scene/droneScene.js';
import { EngineLabScene } from './scene/engineLabScene.js';
import { DroneAudio } from './audio/droneAudio.js';
import { InputManager } from './ui/input.js';
import { TelemetryChart } from './ui/telemetryChart.js';
import { LabChart } from './ui/labChart.js';
import { TouchSticks } from './ui/touchControls.js';
import { MobileLayout, isTouch } from './ui/mobileLayout.js';
import { t, setLang, getLang, applyStaticTranslations } from './ui/i18n.js';

// Core simulation modules (Dual-Aircraft Proving Ground + 3D Propulsion Test Lab!)
const container = document.getElementById('canvas-container');
const quadDrone = new DronePhysics();
const quadCtrl = new FlightController();
const fwPlane = new FixedWingPhysics();
const fwCtrl = new FixedWingController();
const engineLab = new EngineLabPhysics();
engineLab.throttleCmd = 0.35;

const scene3d = new DroneScene(container, { touch: isTouch() });
const labScene3d = new EngineLabScene(scene3d.renderer, container);
const audio = new DroneAudio();
const scope = new TelemetryChart(document.getElementById('scope-canvas'));
const labChart = new LabChart(document.getElementById('lab-canvas'));

quadDrone.setObstacles(scene3d.obstacles);
fwPlane.setObstacles(scene3d.obstacles);

// Dynamically sync topbar height to CSS so side panels NEVER overlap on any screen width!
const topbarEl = document.querySelector('.hud-topbar');
const syncTopbarHeight = () => {
  if (topbarEl) {
    document.documentElement.style.setProperty('--topbar-h', `${topbarEl.offsetHeight}px`);
  }
};
if (typeof ResizeObserver !== 'undefined' && topbarEl) {
  new ResizeObserver(syncTopbarHeight).observe(topbarEl);
}
window.addEventListener('resize', syncTopbarHeight);
syncTopbarHeight();

// Active workspace mode: 'QUADCOPTER' | 'FIXED_WING' | 'LAB'
let activeType = 'FIXED_WING';
let activeAircraft = fwPlane;
let activeController = fwCtrl;
let toastMsg = '';
let toastTimer = 0;

function showToast(msg, duration = 3.2) {
  toastMsg = msg;
  toastTimer = duration;
}

// DOM elements
const els = {
  langBtns: document.querySelectorAll('#lang-selector button'),
  flightOnly: document.querySelectorAll('.flight-only'),
  labOnly: document.querySelectorAll('.lab-only'),
  aircraftBtns: document.querySelectorAll('#aircraft-selector button'),
  modeBtns: document.querySelectorAll('#mode-selector button'),
  modeBtn1: document.getElementById('mode-btn-1'),
  modeBtn2: document.getElementById('mode-btn-2'),
  modeBtn3: document.getElementById('mode-btn-3'),
  camBtns: document.querySelectorAll('#cam-selector button'),
  tabBtns: document.querySelectorAll('#right-tabs button'),
  tabPanes: document.querySelectorAll('.tab-pane'),
  scopeBtns: document.querySelectorAll('#scope-tabs button'),
  btnTakeoff: document.getElementById('btn-takeoff'),
  btnLand: document.getElementById('btn-land'),
  btnReset: document.getElementById('btn-reset'),
  btnAudio: document.getElementById('btn-audio'),
  btnRecharge: document.getElementById('btn-recharge'),
  alertBanner: document.getElementById('alert-banner'),
  alertText: document.getElementById('alert-text'),
  fpvOverlay: document.getElementById('fpv-overlay'),
  horizonGroup: document.getElementById('horizon-group'),
  valGates: document.getElementById('val-gates'),
  miniAlt: document.getElementById('mini-alt'),
  miniSpd: document.getElementById('mini-spd'),
  miniVs: document.getElementById('mini-vs'),
  miniEnergyLbl: document.getElementById('mini-energy-lbl'),
  miniEnergy: document.getElementById('mini-energy'),
  miniGates: document.getElementById('mini-gates'),
  stickL1: document.getElementById('stick-l1'),
  stickL2: document.getElementById('stick-l2'),
  stickR1: document.getElementById('stick-r1'),
  stickR2: document.getElementById('stick-r2'),
  btnFullscreen: document.getElementById('btn-fullscreen'),
  valAlt: document.getElementById('val-alt'),
  valSpd: document.getElementById('val-spd'),
  valVs: document.getElementById('val-vs'),
  valThrust: document.getElementById('val-thrust'),
  lblSpdTitle: document.getElementById('lbl-spd-title'),
  lblThrustTitle: document.getElementById('lbl-thrust-title'),
  valPitch: document.getElementById('val-pitch'),
  valRoll: document.getElementById('val-roll'),
  valYaw: document.getElementById('val-yaw'),
  lblAero1: document.getElementById('lbl-aero-1'),
  lblAero2: document.getElementById('lbl-aero-2'),
  lblAero3: document.getElementById('lbl-aero-3'),
  valGe: document.getElementById('val-ge'),
  valEtl: document.getElementById('val-etl'),
  valVrs: document.getElementById('val-vrs'),
  valRho: document.getElementById('val-rho'),
  valWindLive: document.getElementById('val-wind-live'),
  valDrag: document.getElementById('val-drag'),
  valMassTwr: document.getElementById('val-mass-twr'),
  lblEnergyTitle: document.getElementById('lbl-energy-title'),
  lblE1: document.getElementById('lbl-e-1'),
  lblE2: document.getElementById('lbl-e-2'),
  lblE3: document.getElementById('lbl-e-3'),
  batBar: document.getElementById('bat-bar'),
  valVolt: document.getElementById('val-volt'),
  valSoc: document.getElementById('val-soc'),
  valPower: document.getElementById('val-power'),
  quadMotorsSection: document.getElementById('quad-motors-section'),
  fwPropulsionSection: document.getElementById('fw-propulsion-section'),
  motorItems: document.querySelectorAll('.motor-item[data-m]'),
  faultBtns: document.querySelectorAll('.fault-btn[data-fault]'),
  fwRpm: document.getElementById('fw-rpm'),
  fwRpmBar: document.getElementById('fw-rpm-bar'),
  fwThrustN: document.getElementById('fw-thrust-n'),
  fwEgt: document.getElementById('fw-egt'),
  fwAil: document.getElementById('fw-ail'),
  fwEle: document.getElementById('fw-ele'),
  fwRud: document.getElementById('fw-rud'),
  fwGear: document.getElementById('fw-gear'),
  btnFwFault: document.getElementById('btn-fw-fault'),
  hintPitch: document.getElementById('hint-pitch'),
  hintRoll: document.getElementById('hint-roll'),
  hintThr: document.getElementById('hint-thr'),
  hintYaw: document.getElementById('hint-yaw'),
  slPayload: document.getElementById('sl-payload'),
  lblPayload: document.getElementById('lbl-payload'),
  slCogX: document.getElementById('sl-cog-x'),
  lblCogX: document.getElementById('lbl-cog-x'),
  slCogZ: document.getElementById('sl-cog-z'),
  lblCogZ: document.getElementById('lbl-cog-z'),
  slWindSpd: document.getElementById('sl-wind-spd'),
  lblWindSpd: document.getElementById('lbl-wind-spd'),
  slWindDir: document.getElementById('sl-wind-dir'),
  lblWindDir: document.getElementById('lbl-wind-dir'),
  slTurb: document.getElementById('sl-turb'),
  lblTurb: document.getElementById('lbl-turb'),
  btnGust: document.getElementById('btn-gust'),
  slElev: document.getElementById('sl-elev'),
  lblElev: document.getElementById('lbl-elev'),
  slTemp: document.getElementById('sl-temp'),
  lblTemp: document.getElementById('lbl-temp'),
  chkSensorNoise: document.getElementById('chk-sensor-noise'),
  chkVectors: document.getElementById('chk-vectors'),
  chkTrail: document.getElementById('chk-trail'),
  btnClearTrail: document.getElementById('btn-clear-trail'),
  btnTestAlt: document.getElementById('btn-test-alt'),
  btnTestRoll: document.getElementById('btn-test-roll'),
  btnTestSquare: document.getElementById('btn-test-square'),
  btnTestStop: document.getElementById('btn-test-stop'),
  slKp: document.getElementById('sl-kp'),
  lblKp: document.getElementById('lbl-kp'),
  slKi: document.getElementById('sl-ki'),
  lblKi: document.getElementById('lbl-ki'),
  slKd: document.getElementById('sl-kd'),
  lblKd: document.getElementById('lbl-kd'),
  slAkp: document.getElementById('sl-akp'),
  lblAkp: document.getElementById('lbl-akp'),
  btnPidReset: document.getElementById('btn-pid-reset'),
  btnRec: document.getElementById('btn-rec'),
  btnCsv: document.getElementById('btn-csv'),
  lblRecStatus: document.getElementById('lbl-rec-status'),
  // Propulsion Lab DOM elements
  labTypeBtns: document.querySelectorAll('#lab-type-tabs button'),
  labChartBtns: document.querySelectorAll('#lab-chart-tabs button'),
  labCfgBldc: document.getElementById('lab-cfg-bldc'),
  labCfgTurbo: document.getElementById('lab-cfg-turbo'),
  labThrust: document.getElementById('lab-thrust'),
  labRpm: document.getElementById('lab-rpm'),
  labPower: document.getElementById('lab-power'),
  labPwrLbl: document.getElementById('lab-pwr-lbl'),
  labPwrUnit: document.getElementById('lab-pwr-unit'),
  labTemp: document.getElementById('lab-temp'),
  labTempLbl: document.getElementById('lab-temp-lbl'),
  labTorque: document.getElementById('lab-torque'),
  labShaft: document.getElementById('lab-shaft'),
  labEff: document.getElementById('lab-eff'),
  labGpw: document.getElementById('lab-gpw'),
  labGpwLbl: document.getElementById('lab-gpw-lbl'),
  labMach: document.getElementById('lab-mach'),
  labVe: document.getElementById('lab-ve'),
  labElec: document.getElementById('lab-elec'),
  labElecLbl: document.getElementById('lab-elec-lbl'),
  slLabThr: document.getElementById('sl-lab-thr'),
  labThrLbl: document.getElementById('lab-thr-lbl'),
  btnLabSweep: document.getElementById('btn-lab-sweep'),
  btnLabCool: document.getElementById('btn-lab-cool'),
  btnLabCsv: document.getElementById('btn-lab-csv'),
  btnLabApply: document.getElementById('btn-lab-apply'),
  slLabKv: document.getElementById('sl-lab-kv'),
  lblLabKv: document.getElementById('lbl-lab-kv'),
  slLabRm: document.getElementById('sl-lab-rm'),
  lblLabRm: document.getElementById('lbl-lab-rm'),
  slLabCells: document.getElementById('sl-lab-cells'),
  lblLabCells: document.getElementById('lbl-lab-cells'),
  slLabDiam: document.getElementById('sl-lab-diam'),
  lblLabDiam: document.getElementById('lbl-lab-diam'),
  slLabPitch: document.getElementById('sl-lab-pitch'),
  lblLabPitch: document.getElementById('lbl-lab-pitch'),
  slLabBlades: document.getElementById('sl-lab-blades'),
  lblLabBlades: document.getElementById('lbl-lab-blades'),
  slLabTkw: document.getElementById('sl-lab-tkw'),
  lblLabTkw: document.getElementById('lbl-lab-tkw'),
  slLabTdiam: document.getElementById('sl-lab-tdiam'),
  lblLabTdiam: document.getElementById('lbl-lab-tdiam'),
  slLabTpitch: document.getElementById('sl-lab-tpitch'),
  lblLabTpitch: document.getElementById('lbl-lab-tpitch'),
  slLabTblades: document.getElementById('sl-lab-tblades'),
  lblLabTblades: document.getElementById('lbl-lab-tblades'),
  slLabTcomp: document.getElementById('sl-lab-tcomp'),
  lblLabTcomp: document.getElementById('lbl-lab-tcomp'),
  slLabElev: document.getElementById('sl-lab-elev'),
  lblLabElev: document.getElementById('lbl-lab-elev'),
  slLabTemp: document.getElementById('sl-lab-temp'),
  lblLabTemp: document.getElementById('lbl-lab-temp'),
};

function syncEnvironmentToBoth() {
  const spd = parseFloat(els.slWindSpd.value);
  const dir = parseFloat(els.slWindDir.value);
  const turb = parseFloat(els.slTurb.value) / 100;
  const elev = parseFloat(els.slElev.value);
  const temp = parseFloat(els.slTemp.value);
  const noise = els.chkSensorNoise.checked;

  [quadDrone, fwPlane].forEach((a) => {
    a.windSpeed = spd;
    a.windDirDeg = dir;
    a.turbulence = turb;
    a.fieldElevationM = elev;
    a.ambientTempC = temp;
    a.sensorNoiseEnabled = noise;
  });
}

function refreshDynamicLabels() {
  const isFW = activeType === 'FIXED_WING' || (activeType === 'LAB' && activeAircraft === fwPlane);
  els.modeBtn1.textContent = isFW ? t('modeAuto') : t('modeHover');
  els.modeBtn2.textContent = isFW ? t('modeFbw') : t('modeStabilize');
  els.modeBtn3.textContent = isFW ? t('modeManual') : t('modeAcro');

  els.lblSpdTitle.textContent = isFW ? t('lblSpdFw') : t('lblSpdQuad');
  els.lblThrustTitle.textContent = isFW ? t('lblThrustFw') : t('lblThrustQuad');

  els.lblAero1.textContent = isFW ? t('aeroAoa') : t('aeroGe');
  els.lblAero2.textContent = isFW ? t('aeroLd') : t('aeroEtl');
  els.lblAero3.textContent = isFW ? t('aeroStall') : t('aeroVrs');

  els.lblEnergyTitle.textContent = isFW ? t('energyFuelTitle') : t('energyBatTitle');
  els.lblE1.textContent = isFW ? t('ePusher') : t('eVolt');
  els.lblE2.textContent = isFW ? t('eFuelRem') : t('eSoc');
  els.lblE3.textContent = isFW ? t('eFuelFlow') : t('ePower');

  els.btnTestAlt.textContent = isFW ? t('testAltFw') : t('testAltQuad');
  els.btnTestRoll.textContent = isFW ? t('testRollFw') : t('testRollQuad');
  els.btnTestSquare.textContent = isFW ? t('testSqFw') : t('testSqQuad');

  els.hintPitch.textContent = isFW ? t('hintPitchFw') : t('hintPitchQuad');
  els.hintRoll.textContent = isFW ? t('hintRollFw') : t('hintRollQuad');
  els.hintThr.textContent = isFW ? t('hintThrFw') : t('hintThrQuad');
  els.hintYaw.textContent = isFW ? t('hintYawFw') : t('hintYawQuad');

  els.stickL1.textContent = `↕ ${els.hintThr.textContent}`;
  els.stickL2.textContent = `↔ ${els.hintYaw.textContent}`;
  els.stickR1.textContent = `↕ ${els.hintPitch.textContent}`;
  els.stickR2.textContent = `↔ ${els.hintRoll.textContent}`;

  els.btnAudio.textContent = audio.enabled ? t('audioOn') : t('audioOff');
  els.btnRec.textContent = scope.recording ? t('btnRecStop') : t('btnRecStart');
  if (!scope.recording && scope.logRows.length === 0) {
    els.lblRecStatus.textContent = t('recIdle');
  }

  // Lab dynamic labels
  const isBldc = engineLab.engineType === 'BLDC';
  els.labPwrLbl.textContent = isBldc ? t('labElecPwr') : t('labShaftPwrLbl');
  els.labPwrUnit.textContent = isBldc ? 'W' : 'kW';
  els.labTempLbl.textContent = isBldc ? t('labTempBldc') : t('labTempTurbo');
  els.labGpwLbl.textContent = isBldc ? t('labGpwBldc') : t('labGpwTurbo');
  els.labElecLbl.textContent = isBldc ? t('labElecBldc') : t('labElecTurbo');
  els.lblLabBlades.textContent = `${engineLab.bldc.blades} ${t('unitBlades')}`;
  els.lblLabTblades.textContent = `${engineLab.turboprop.blades} ${t('unitBlades')}`;
  els.btnLabSweep.textContent = engineLab.sweepActive ? t('btnSweepStop') : t('btnSweepStart');
}

function applyLanguageUI(lang) {
  setLang(lang);
  els.langBtns.forEach((b) => b.classList.toggle('active', b.dataset.lang === lang));
  refreshDynamicLabels();
  syncTopbarHeight();
}

els.langBtns.forEach((btn) =>
  btn.addEventListener('click', () => applyLanguageUI(btn.dataset.lang))
);

function switchAircraft(type) {
  activeType = type;
  const isLab = type === 'LAB';
  const isFW = type === 'FIXED_WING';

  els.aircraftBtns.forEach((b) => b.classList.toggle('active', b.dataset.aircraft === type));
  els.flightOnly.forEach((el) => el.classList.toggle('hidden', isLab));
  els.labOnly.forEach((el) => el.classList.toggle('hidden', !isLab));
  els.fpvOverlay.classList.toggle('hidden', isLab);

  labScene3d.setEnabled(isLab);
  scene3d.orbitControls.enabled = !isLab && scene3d.cameraMode === 'ORBIT';
  // The lab has no sticks: open its throttle/telemetry sheet right away on small screens
  mobile.setSheet(isLab && mobile.compact ? 'telemetry' : '');

  if (isLab) {
    refreshDynamicLabels();
    syncTopbarHeight();
    return;
  }

  activeAircraft = isFW ? fwPlane : quadDrone;
  activeController = isFW ? fwCtrl : quadCtrl;
  scene3d.setAircraftType(type);

  els.quadMotorsSection.style.display = isFW ? 'none' : 'block';
  els.fwPropulsionSection.style.display = isFW ? 'block' : 'none';

  refreshDynamicLabels();
  syncPayload();
  syncEnvironmentToBoth();

  if (isFW) {
    fwPlane.reset(true);
    fwCtrl.mode = 'HOVER';
    fwCtrl.loiterActive = true;
    fwCtrl.targetAltitude = 28.0;
    fwCtrl.targetAirspeed = 28.0;
    fwCtrl.resetIntegrators();
  } else {
    quadDrone.reset(0, 0, false);
    quadCtrl.triggerTakeoff(0);
  }
  setModeUI('HOVER');
  syncTopbarHeight();
}

function setModeUI(mode) {
  activeController.setMode(mode);
  els.modeBtns.forEach((b) => b.classList.toggle('active', b.dataset.mode === mode));
}

function setCamUI(cam) {
  scene3d.setCameraMode(cam);
  els.camBtns.forEach((b) => b.classList.toggle('active', b.dataset.cam === cam));
  els.fpvOverlay.style.opacity = cam === 'FPV' ? '0.92' : '0.28';
}

const camOrder = ['CHASE', 'FPV', 'ORBIT', 'GROUND'];
function cycleCamera() {
  if (activeType === 'LAB') return;
  const next = camOrder[(camOrder.indexOf(scene3d.cameraMode) + 1) % camOrder.length];
  setCamUI(next);
}

function toggleAudio() {
  const on = audio.toggle();
  els.btnAudio.textContent = on ? t('audioOn') : t('audioOff');
  els.btnAudio.classList.toggle('btn-primary', on);
}

function resetAircraft() {
  if (activeType === 'LAB') {
    engineLab.coolDown();
    return;
  }
  if (activeType === 'FIXED_WING') {
    fwPlane.reset(false);
    fwPlane.engineHealth = 1.0;
    updateFwFaultUI();
    fwCtrl.stopTest();
    fwCtrl.autoTakeoff = false;
    fwCtrl.autoLand = false;
    fwCtrl.loiterActive = false;
    fwCtrl.manualThrottle = 0;
    fwCtrl.resetIntegrators();
  } else {
    quadDrone.reset(0, 0, false);
    quadDrone.motorHealth = [1, 1, 1, 1];
    updateFaultButtonsUI();
    quadCtrl.stopTest();
    quadCtrl.resetIntegrators();
    quadCtrl.targetAltitude = 0;
    quadCtrl.autoTakeoff = false;
    quadCtrl.autoLand = false;
  }
  scene3d.clearTrail();
}

function updateFaultButtonsUI() {
  els.faultBtns.forEach((btn) => {
    const idx = parseInt(btn.dataset.fault, 10);
    const h = quadDrone.motorHealth[idx];
    btn.classList.remove('degraded', 'cut');
    if (h >= 0.95) btn.textContent = '100%';
    else if (h >= 0.4) {
      btn.textContent = '50%';
      btn.classList.add('degraded');
    } else {
      btn.textContent = '0% OFF';
      btn.classList.add('cut');
    }
  });
}

function updateFwFaultUI() {
  const h = fwPlane.engineHealth;
  els.btnFwFault.classList.remove('degraded', 'cut');
  if (h >= 0.95) els.btnFwFault.textContent = '100%';
  else if (h >= 0.4) {
    els.btnFwFault.textContent = '50%';
    els.btnFwFault.classList.add('degraded');
  } else {
    els.btnFwFault.textContent = '0% OFF';
    els.btnFwFault.classList.add('cut');
  }
}

// --- FLIGHT EVENT LISTENERS ---
els.aircraftBtns.forEach((btn) =>
  btn.addEventListener('click', () => switchAircraft(btn.dataset.aircraft))
);

els.tabBtns.forEach((btn) => {
  btn.addEventListener('click', () => {
    const target = btn.dataset.tab;
    els.tabBtns.forEach((b) => b.classList.toggle('active', b === btn));
    els.tabPanes.forEach((p) => p.classList.toggle('active', p.id === `tab-${target}`));
  });
});

els.scopeBtns.forEach((btn) => {
  btn.addEventListener('click', () => {
    scope.setMode(btn.dataset.scope);
    els.scopeBtns.forEach((b) => b.classList.toggle('active', b === btn));
  });
});

els.modeBtns.forEach((btn) => btn.addEventListener('click', () => setModeUI(btn.dataset.mode)));
els.camBtns.forEach((btn) => btn.addEventListener('click', () => setCamUI(btn.dataset.cam)));

els.btnTakeoff.addEventListener('click', () => {
  if (activeAircraft.crashed) {
    if (activeType === 'FIXED_WING') fwPlane.reset(false);
    else quadDrone.reset(quadDrone.position.x, quadDrone.position.z, false);
  }
  const baseH = activeType === 'FIXED_WING' ? FIXED_WING_SPECS.gearHeight : DRONE_SPECS.skidHeight;
  activeController.triggerTakeoff(Math.max(0, activeAircraft.position.y - baseH));
  setModeUI('HOVER');
});
els.btnLand.addEventListener('click', () => {
  activeController.triggerLand();
  setModeUI('HOVER');
});
els.btnReset.addEventListener('click', resetAircraft);
els.btnAudio.addEventListener('click', toggleAudio);
els.btnRecharge.addEventListener('click', () => {
  quadDrone.rechargeBattery();
  fwPlane.refuel();
  updateFwFaultUI();
});

els.faultBtns.forEach((btn) => {
  btn.addEventListener('click', () => {
    const idx = parseInt(btn.dataset.fault, 10);
    const cur = quadDrone.motorHealth[idx];
    quadDrone.motorHealth[idx] = cur > 0.75 ? 0.5 : cur > 0.1 ? 0.0 : 1.0;
    updateFaultButtonsUI();
  });
});

els.btnFwFault.addEventListener('click', () => {
  const cur = fwPlane.engineHealth;
  fwPlane.engineHealth = cur > 0.75 ? 0.5 : cur > 0.1 ? 0.0 : 1.0;
  updateFwFaultUI();
});

function syncPayload() {
  const m = parseFloat(els.slPayload.value);
  const cx = parseFloat(els.slCogX.value) / 100;
  const cz = parseFloat(els.slCogZ.value) / 100;
  quadDrone.setPayload(m, cx, cz);
  fwPlane.setPayload(m, cx, cz);
  const dispMass = activeType === 'FIXED_WING' ? m * 20 : m;
  els.lblPayload.textContent = `${dispMass.toFixed(activeType === 'FIXED_WING' ? 1 : 2)} kg`;
  els.lblCogX.textContent = `${els.slCogX.value} cm`;
  els.lblCogZ.textContent = `${els.slCogZ.value} cm`;
}
els.slPayload.addEventListener('input', syncPayload);
els.slCogX.addEventListener('input', syncPayload);
els.slCogZ.addEventListener('input', syncPayload);

els.slWindSpd.addEventListener('input', (e) => {
  els.lblWindSpd.textContent = `${parseFloat(e.target.value).toFixed(1)} m/s`;
  syncEnvironmentToBoth();
});
els.slWindDir.addEventListener('input', (e) => {
  els.lblWindDir.textContent = `${parseFloat(e.target.value).toFixed(0)}°`;
  syncEnvironmentToBoth();
});
els.slTurb.addEventListener('input', (e) => {
  els.lblTurb.textContent = `${e.target.value}%`;
  syncEnvironmentToBoth();
});
els.btnGust.addEventListener('click', () => activeAircraft.triggerGustPulse(12.0, 2.8));
els.slElev.addEventListener('input', (e) => {
  els.lblElev.textContent = `${parseFloat(e.target.value).toFixed(0)} m`;
  syncEnvironmentToBoth();
});
els.slTemp.addEventListener('input', (e) => {
  els.lblTemp.textContent = `${parseFloat(e.target.value).toFixed(0)}°C`;
  syncEnvironmentToBoth();
});
els.chkSensorNoise.addEventListener('change', syncEnvironmentToBoth);
els.chkVectors.addEventListener('change', (e) => scene3d.setShowVectors(e.target.checked));
els.chkTrail.addEventListener('change', (e) => scene3d.setShowTrail(e.target.checked));
els.btnClearTrail.addEventListener('click', () => scene3d.clearTrail());

function launchTest(name, scopeMode) {
  if (activeAircraft.crashed) resetAircraft();
  setModeUI('HOVER');
  activeController.startTest(name, activeAircraft);
  if (scopeMode) {
    scope.setMode(scopeMode);
    els.scopeBtns.forEach((b) => b.classList.toggle('active', b.dataset.scope === scopeMode));
  }
}
els.btnTestAlt.addEventListener('click', () => launchTest('STEP_ALT', 'ALT'));
els.btnTestRoll.addEventListener('click', () => launchTest('STEP_ROLL', 'PID'));
els.btnTestSquare.addEventListener('click', () => launchTest('SQUARE', 'ALT'));
els.btnTestStop.addEventListener('click', () => activeController.stopTest());

function syncPIDSliders() {
  const gains = {
    rateKp: parseFloat(els.slKp.value),
    rateKi: parseFloat(els.slKi.value),
    rateKd: parseFloat(els.slKd.value),
    angleKp: parseFloat(els.slAkp.value),
  };
  quadCtrl.setPIDGains(gains);
  fwCtrl.setPIDGains(gains);
  els.lblKp.textContent = gains.rateKp.toFixed(2);
  els.lblKi.textContent = gains.rateKi.toFixed(2);
  els.lblKd.textContent = gains.rateKd.toFixed(4);
  els.lblAkp.textContent = gains.angleKp.toFixed(1);
}
els.slKp.addEventListener('input', syncPIDSliders);
els.slKi.addEventListener('input', syncPIDSliders);
els.slKd.addEventListener('input', syncPIDSliders);
els.slAkp.addEventListener('input', syncPIDSliders);
els.btnPidReset.addEventListener('click', () => {
  quadCtrl.resetDefaultPID();
  fwCtrl.resetDefaultPID();
  els.slKp.value = 0.18;
  els.slKi.value = 0.06;
  els.slKd.value = 0.0045;
  els.slAkp.value = 5.2;
  syncPIDSliders();
});

els.btnRec.addEventListener('click', () => {
  const rec = scope.toggleRecording(activeAircraft.simTime);
  els.btnRec.textContent = rec ? t('btnRecStop') : t('btnRecStart');
  els.btnRec.classList.toggle('btn-rec-active', rec);
});
els.btnCsv.addEventListener('click', () => {
  if (!scope.exportCSV()) {
    els.lblRecStatus.textContent = t('recNeedFirst');
  }
});

// --- PROPULSION LABORATORY EVENT LISTENERS ---
els.labTypeBtns.forEach((btn) => {
  btn.addEventListener('click', () => {
    const type = btn.dataset.labtype;
    engineLab.setEngineType(type);
    els.labTypeBtns.forEach((b) => b.classList.toggle('active', b === btn));
    const isBldc = type === 'BLDC';
    els.labCfgBldc.style.display = isBldc ? 'block' : 'none';
    els.labCfgTurbo.style.display = isBldc ? 'none' : 'block';
    refreshDynamicLabels();
    els.slLabThr.value = Math.round(engineLab.throttleCmd * 100);
    els.labThrLbl.textContent = `${els.slLabThr.value}%`;
  });
});

els.labChartBtns.forEach((btn) => {
  btn.addEventListener('click', () => {
    labChart.setMode(btn.dataset.lchart);
    els.labChartBtns.forEach((b) => b.classList.toggle('active', b === btn));
  });
});

els.slLabThr.addEventListener('input', (e) => {
  engineLab.stopSweep();
  engineLab.throttleCmd = parseFloat(e.target.value) / 100;
  els.labThrLbl.textContent = `${e.target.value}%`;
});

els.btnLabSweep.addEventListener('click', () => {
  if (engineLab.sweepActive) {
    engineLab.stopSweep();
  } else {
    engineLab.startSweep();
  }
});

els.btnLabCool.addEventListener('click', () => engineLab.coolDown());
els.btnLabCsv.addEventListener('click', () => labChart.exportSweepCSV(engineLab));

// Apply engineered propulsion parameters directly onto the live flight aircraft!
els.btnLabApply.addEventListener('click', () => {
  const exported = engineLab.exportFlightParameters();
  if (exported.type === 'QUADCOPTER') {
    DRONE_SPECS.kT = exported.kT;
    DRONE_SPECS.kQ = exported.kQ;
    DRONE_SPECS.maxOmegaNom = exported.maxOmegaNom;
    DRONE_SPECS.propRadius = exported.propRadius;
    DRONE_SPECS.motorWindingR = exported.motorWindingR;
    showToast(t('toastQuadApplied', { summary: exported.summary }), 4.0);
  } else {
    FIXED_WING_SPECS.maxStaticThrustN = exported.maxStaticThrustN;
    FIXED_WING_SPECS.maxPropRPM = exported.maxPropRPM;
    showToast(t('toastFwApplied', { summary: exported.summary }), 4.0);
  }
});

// Lab hardware sliders
els.slLabKv.addEventListener('input', (e) => {
  engineLab.bldc.kv = parseFloat(e.target.value);
  els.lblLabKv.textContent = `${engineLab.bldc.kv} KV`;
});
els.slLabRm.addEventListener('input', (e) => {
  engineLab.bldc.resistanceOhm = parseFloat(e.target.value);
  els.lblLabRm.textContent = `${engineLab.bldc.resistanceOhm.toFixed(3)} Ω`;
});
els.slLabCells.addEventListener('input', (e) => {
  engineLab.bldc.cells = parseInt(e.target.value, 10);
  els.lblLabCells.textContent = `${engineLab.bldc.cells}S (${(engineLab.bldc.cells * 4.05).toFixed(1)}V)`;
});
els.slLabDiam.addEventListener('input', (e) => {
  engineLab.bldc.propDiamIn = parseFloat(e.target.value);
  els.lblLabDiam.textContent = `${engineLab.bldc.propDiamIn.toFixed(1)}"`;
});
els.slLabPitch.addEventListener('input', (e) => {
  engineLab.bldc.propPitchIn = parseFloat(e.target.value);
  els.lblLabPitch.textContent = `${engineLab.bldc.propPitchIn.toFixed(1)}"`;
});
els.slLabBlades.addEventListener('input', (e) => {
  engineLab.bldc.blades = parseInt(e.target.value, 10);
  els.lblLabBlades.textContent = `${engineLab.bldc.blades} ${t('unitBlades')}`;
});

els.slLabTkw.addEventListener('input', (e) => {
  engineLab.turboprop.maxPowerKw = parseFloat(e.target.value);
  els.lblLabTkw.textContent = `${engineLab.turboprop.maxPowerKw} kW`;
});
els.slLabTdiam.addEventListener('input', (e) => {
  engineLab.turboprop.propDiamM = parseFloat(e.target.value);
  els.lblLabTdiam.textContent = `${engineLab.turboprop.propDiamM.toFixed(2)} m`;
});
els.slLabTpitch.addEventListener('input', (e) => {
  engineLab.turboprop.bladePitchDeg = parseFloat(e.target.value);
  els.lblLabTpitch.textContent = `${engineLab.turboprop.bladePitchDeg}°`;
});
els.slLabTblades.addEventListener('input', (e) => {
  engineLab.turboprop.blades = parseInt(e.target.value, 10);
  els.lblLabTblades.textContent = `${engineLab.turboprop.blades} ${t('unitBlades')}`;
});
els.slLabTcomp.addEventListener('input', (e) => {
  engineLab.turboprop.compressionRatio = parseFloat(e.target.value);
  els.lblLabTcomp.textContent = `${engineLab.turboprop.compressionRatio.toFixed(1)}:1`;
});

els.slLabElev.addEventListener('input', (e) => {
  engineLab.elevationM = parseFloat(e.target.value);
  els.lblLabElev.textContent = `${engineLab.elevationM} m`;
});
els.slLabTemp.addEventListener('input', (e) => {
  engineLab.ambientTempC = parseFloat(e.target.value);
  els.lblLabTemp.textContent = `${engineLab.ambientTempC}°C`;
});

const inputMgr = new InputManager({
  onMode: (m) => activeType !== 'LAB' && setModeUI(m),
  onCycleCamera: cycleCamera,
  onReset: resetAircraft,
  onTakeoff: () => {
    if (activeType === 'LAB') return;
    const baseH = activeType === 'FIXED_WING' ? FIXED_WING_SPECS.gearHeight : DRONE_SPECS.skidHeight;
    if (activeAircraft.crashed) resetAircraft();
    activeController.triggerTakeoff(Math.max(0, activeAircraft.position.y - baseH));
    setModeUI('HOVER');
  },
  onLand: () => {
    if (activeType === 'LAB') return;
    activeController.triggerLand();
    setModeUI('HOVER');
  },
  onToggleVectors: () => {
    if (activeType === 'LAB') return;
    els.chkVectors.checked = !els.chkVectors.checked;
    scene3d.setShowVectors(els.chkVectors.checked);
  },
  onToggleAudio: toggleAudio,
});

// --- TOUCH & COMPACT LAYOUT ---
const sticks = new TouchSticks(document.getElementById('touch-ui'), (axes) => Object.assign(inputMgr.touch, axes));
const mobile = new MobileLayout({
  onSheet: () => sticks.release(),
  onInsets: (insets) => {
    scene3d.layout(insets);
    labScene3d.layout(insets);
    const { style } = document.documentElement;
    style.setProperty('--view-x', `calc(50% + ${(insets.left - insets.right) / 2}px)`);
    style.setProperty('--view-y', `calc(50% + ${(insets.top - insets.bottom) / 2}px)`);
  },
});
// Observing the element (not window resize) also catches iOS toolbar and rotation changes
new ResizeObserver(() => {
  scene3d.renderer.setSize(container.clientWidth, container.clientHeight);
  mobile.refresh();
}).observe(container);
new ResizeObserver(() => mobile.refresh()).observe(topbarEl);

document.getElementById('touch-takeoff').addEventListener('click', () => els.btnTakeoff.click());
document.getElementById('touch-land').addEventListener('click', () => els.btnLand.click());
document.getElementById('touch-cam').addEventListener('click', cycleCamera);

if (isTouch() && document.fullscreenEnabled) {
  els.btnFullscreen.classList.remove('hidden');
  els.btnFullscreen.addEventListener('click', () => {
    if (document.fullscreenElement) document.exitFullscreen();
    else document.documentElement.requestFullscreen().catch(() => {});
  });
}

// Phones differ wildly in GPU speed: step the resolution down while frames stay slow
let slowTime = 0;
function adaptResolution(rawDt) {
  if (rawDt > 0.25) return; // tab switch or one-off hitch
  slowTime = rawDt > 1 / 38 ? slowTime + rawDt : Math.max(0, slowTime - rawDt);
  const ratio = scene3d.renderer.getPixelRatio();
  if (slowTime > 2 && ratio > 1) {
    slowTime = 0;
    scene3d.renderer.setPixelRatio(Math.max(1, ratio - 0.25));
  }
}

// Initialize saved/default language and start in MALE Fixed-Wing UAV cruise mode
applyStaticTranslations();
els.langBtns.forEach((b) => b.classList.toggle('active', b.dataset.lang === getLang()));
switchAircraft('FIXED_WING');
setCamUI('CHASE');

// Fixed-timestep 240Hz physics + 20Hz HUD update loop
const FIXED_DT = 1 / 240;
let accumulator = 0;
const isTouchDevice = isTouch();
let lastTime = performance.now();
let hudTimer = 0;

function updateLabHUD() {
  const isBldc = engineLab.engineType === 'BLDC';

  els.labThrust.textContent = engineLab.thrustN.toFixed(isBldc ? 2 : 1);
  els.labRpm.textContent = Math.round(engineLab.rpm).toString();
  els.labPower.textContent = isBldc
    ? Math.round(engineLab.elecPowerW).toString()
    : (engineLab.shaftPowerW / 1000).toFixed(1);
  els.labTemp.textContent = Math.round(engineLab.tempC).toString();
  els.labTemp.className = engineLab.overheated ? 'accent-danger' : '';

  els.labTorque.textContent = `${engineLab.torqueNm.toFixed(isBldc ? 3 : 1)} N·m`;
  els.labShaft.textContent = isBldc
    ? `${Math.round(engineLab.shaftPowerW)} W`
    : `${(engineLab.shaftPowerW / 1000).toFixed(2)} kW`;
  els.labEff.textContent = `${engineLab.efficiencyPct.toFixed(1)}%`;
  els.labGpw.textContent = isBldc
    ? `${engineLab.gramsPerWatt.toFixed(2)} g/W`
    : `${engineLab.gramsPerWatt.toFixed(2)} kg/kW`;
  els.labMach.textContent = `${engineLab.tipMach.toFixed(2)} M (${Math.round(engineLab.tipSpeedMs)} m/s)`;
  els.labMach.className = engineLab.transonicWarn ? 'accent-warn' : '';
  els.labVe.textContent = `${engineLab.exhaustVelMs.toFixed(1)} m/s`;
  els.labElec.textContent = isBldc
    ? `${engineLab.currentA.toFixed(1)} A • ${engineLab.busVoltageV.toFixed(2)} V`
    : `${engineLab.fuelFlowKgh.toFixed(2)} kg/h • ${Math.round(engineLab.sfcGkwh)} g/kWh`;

  if (engineLab.sweepActive) {
    const pct = Math.round(engineLab.throttleCmd * 100);
    els.slLabThr.value = pct;
    els.labThrLbl.textContent = `${pct}%`;
    els.btnLabSweep.textContent = t('btnSweepStop');
  } else {
    els.btnLabSweep.textContent = t('btnSweepStart');
  }

  labChart.pushLive(engineLab);
  labChart.render(engineLab);

  // Alert banner in Lab
  els.alertBanner.classList.remove('hidden', 'info', 'warn');
  if (toastTimer > 0) {
    els.alertBanner.classList.add('info');
    els.alertText.textContent = toastMsg;
  } else if (engineLab.overheated) {
    els.alertText.textContent = isBldc
      ? t('alertOverheatBldc', { t: Math.round(engineLab.tempC) })
      : t('alertOverheatTurbo', { t: Math.round(engineLab.tempC) });
  } else if (engineLab.transonicWarn) {
    els.alertBanner.classList.add('warn');
    els.alertText.textContent = t('alertTransonic', { m: engineLab.tipMach.toFixed(2) });
  } else if (engineLab.sweepActive) {
    els.alertBanner.classList.add('info');
    els.alertText.textContent = t('alertSweep', {
      pct: Math.round(engineLab.throttleCmd * 100),
      n: engineLab.sweepData.length,
    });
  } else {
    els.alertBanner.classList.add('hidden');
  }
}

function updateFlightHUD() {
  const isFW = activeType === 'FIXED_WING';
  const a = activeAircraft;
  const c = activeController;
  const baseH = isFW ? FIXED_WING_SPECS.gearHeight : DRONE_SPECS.skidHeight;
  const alt = Math.max(0, a.position.y - baseH);
  const vs = a.velocity.y;
  const angles = a.getEulerAngles();
  const radToDeg = 180 / Math.PI;
  const pitchDeg = angles.pitch * radToDeg;
  const rollDeg = angles.roll * radToDeg;
  const yawDeg = ((angles.yaw * radToDeg) % 360 + 360) % 360;

  els.valAlt.textContent = alt.toFixed(1);
  els.valVs.textContent = (vs >= 0 ? '+' : '') + vs.toFixed(1);
  els.valPitch.textContent = `${pitchDeg.toFixed(1)}°`;
  els.valRoll.textContent = `${rollDeg.toFixed(1)}°`;
  els.valYaw.textContent = `${yawDeg.toFixed(0)}°`;

  const pitchPx = Math.max(-75, Math.min(75, pitchDeg * 2.2));
  els.horizonGroup.setAttribute(
    'transform',
    `rotate(${-rollDeg.toFixed(1)}) translate(0, ${pitchPx.toFixed(1)})`
  );

  els.valRho.textContent = `${a.airDensity.toFixed(3)} kg/m³`;
  const windSpdLive = a.currentWindVec.length();
  els.valWindLive.textContent = `${windSpdLive.toFixed(1)} m/s${a.inBuildingWake ? ' (Wake)' : ''}`;
  els.valGates.textContent = `${scene3d.gatesPassed} / ${scene3d.gates.length}`;

  els.miniAlt.textContent = `${alt.toFixed(1)}m`;
  els.miniSpd.textContent = (isFW ? a.airspeed : a.velocity.length()).toFixed(1);
  els.miniVs.textContent = els.valVs.textContent;
  els.miniEnergyLbl.textContent = isFW ? 'FUEL' : 'BAT';
  els.miniEnergy.textContent = `${((isFW ? a.fuelLevel : a.batterySoc) * 100).toFixed(0)}%`;
  els.miniGates.textContent = `${scene3d.gatesPassed}/${scene3d.gates.length}`;

  let rpms = [0, 0, 0, 0];
  let totalThrust = 0;
  let voltPlot = 16;
  let currPlot = 0;

  if (isFW) {
    els.valSpd.textContent = a.airspeed.toFixed(1);
    els.valThrust.textContent = a.liftN.toFixed(0);
    totalThrust = a.thrustN;

    els.valGe.textContent = `${a.aoaDeg.toFixed(1)}°`;
    els.valGe.className =
      Math.abs(a.aoaDeg) > 14 ? 'accent-danger' : Math.abs(a.aoaDeg) > 10 ? 'accent-warn' : 'accent-green';
    els.valEtl.textContent = `${a.liftToDrag.toFixed(1)}:1`;
    els.valVrs.textContent = a.isStalling ? t('stallWarn') : t('stallSafe');
    els.valVrs.className = a.isStalling ? 'accent-danger' : 'accent-green';
    els.valDrag.textContent = `${a.dragN.toFixed(1)} N`;

    const twr =
      (FIXED_WING_SPECS.maxStaticThrustN * a.engineHealth * (a.airDensity / 1.225)) /
      (a.totalMass * FIXED_WING_SPECS.gravity);
    els.valMassTwr.textContent = `${a.totalMass.toFixed(1)} kg • ${twr.toFixed(2)}:1`;

    const fuelPct = a.fuelLevel * 100;
    els.batBar.style.width = `${fuelPct.toFixed(1)}%`;
    els.batBar.style.background =
      fuelPct < 15 ? '#ef4444' : fuelPct < 35 ? '#f59e0b' : 'linear-gradient(90deg, #22c55e, #38bdf8)';
    els.valVolt.textContent = `${a.thrustN.toFixed(0)} N`;
    els.valSoc.textContent = `${fuelPct.toFixed(0)}% (${a.fuelUsedKg.toFixed(2)} kg)`;
    els.valPower.textContent = `${a.fuelFlowKgh.toFixed(1)} kg/h • ${a.engineTempC.toFixed(0)}°C`;

    els.fwRpm.textContent = `${Math.round(a.propRPM)} RPM`;
    els.fwRpmBar.style.width = `${Math.min(100, (a.propRPM / FIXED_WING_SPECS.maxPropRPM) * 100).toFixed(1)}%`;
    els.fwThrustN.textContent = `${a.thrustN.toFixed(0)} N`;
    els.fwEgt.textContent = `EGT ${a.engineTempC.toFixed(0)}°C`;
    els.fwAil.textContent = `${(a.aileron * 100).toFixed(0)}%`;
    els.fwEle.textContent = `${(a.elevator * 100).toFixed(0)}%`;
    els.fwRud.textContent = `${(a.rudder * 100).toFixed(0)}%`;
    els.fwGear.textContent = a.gearDeployed > 0.5 ? t('gearDown') : t('gearUp');

    const scaledRpm = (a.propRPM / FIXED_WING_SPECS.maxPropRPM) * 10000;
    rpms = [scaledRpm, scaledRpm, scaledRpm, scaledRpm];
    voltPlot = 12 + a.throttleActual * 5;
    currPlot = a.airspeed;
  } else {
    els.valSpd.textContent = a.velocity.length().toFixed(1);
    totalThrust = a.motorThrust[0] + a.motorThrust[1] + a.motorThrust[2] + a.motorThrust[3];
    els.valThrust.textContent = totalThrust.toFixed(1);

    const gePct = (a.groundEffectFactor - 1.0) * 100;
    const etlPct = (a.etlFactor - 1.0) * 100;
    const vrsPct = a.vrsIntensity * 100;

    els.valGe.textContent = `+${gePct.toFixed(1)}%`;
    els.valGe.className = 'accent-green';
    els.valEtl.textContent = `+${etlPct.toFixed(1)}%`;
    els.valVrs.textContent = `${vrsPct.toFixed(0)}%`;
    els.valVrs.className = vrsPct > 35 ? 'accent-danger' : vrsPct > 10 ? 'accent-warn' : '';
    els.valDrag.textContent = `${a.lastDragForce.length().toFixed(2)} N`;

    const rhoRatio = a.airDensity / 1.225;
    const vScale = Math.max(0.55, a.batteryVoltage / DRONE_SPECS.batteryNominalV);
    const wMax = DRONE_SPECS.maxOmegaNom * vScale;
    const healthSum = a.motorHealth[0] + a.motorHealth[1] + a.motorHealth[2] + a.motorHealth[3];
    const maxAvailThrust = DRONE_SPECS.kT * rhoRatio * wMax * wMax * healthSum;
    const twr = maxAvailThrust / (a.totalMass * DRONE_SPECS.gravity);
    els.valMassTwr.textContent = `${a.totalMass.toFixed(2)} kg • ${twr.toFixed(2)}:1`;

    const socPct = a.batterySoc * 100;
    els.batBar.style.width = `${socPct.toFixed(1)}%`;
    els.batBar.style.background =
      socPct < 20 ? '#ef4444' : socPct < 45 ? '#f59e0b' : 'linear-gradient(90deg, #22c55e, #38bdf8)';
    els.valVolt.textContent = `${a.batteryVoltage.toFixed(2)} V`;
    els.valSoc.textContent = `${socPct.toFixed(0)}% (${a.mahUsed.toFixed(0)} mAh)`;
    els.valPower.textContent = `${a.batteryCurrent.toFixed(1)} A • ${a.batteryPowerW.toFixed(0)} W`;

    els.motorItems.forEach((item) => {
      const idx = parseInt(item.dataset.m, 10);
      const rpm = (a.motorOmega[idx] * 60) / (2 * Math.PI);
      rpms[idx] = rpm;
      const pct = Math.min(100, (a.motorOmega[idx] / DRONE_SPECS.maxOmegaNom) * 100);
      item.querySelector('.m-rpm').textContent = `${Math.round(rpm)} RPM`;
      item.querySelector('.m-bar').style.width = `${pct.toFixed(1)}%`;
      item.querySelector('.m-n').textContent = `${a.motorThrust[idx].toFixed(2)} N`;
      item.querySelector('.m-t').textContent = `${a.motorTempC[idx].toFixed(0)}°C`;
    });

    voltPlot = a.batteryVoltage;
    currPlot = a.batteryCurrent;
  }

  scope.pushSample({
    time: a.simTime,
    x: a.position.x,
    z: a.position.z,
    altActual: alt,
    altTarget: c.targetAltitude,
    vx: a.velocity.x,
    vy: a.velocity.y,
    vz: a.velocity.z,
    pitchActual: pitchDeg,
    rollActual: rollDeg,
    rollTarget: c.targetRollDeg,
    yawDeg,
    rpm: rpms,
    totalThrust,
    voltage: voltPlot,
    current: currPlot,
    powerW: isFW ? a.thrustN * a.airspeed : a.batteryPowerW,
    windSpd: windSpdLive,
    vrs: isFW ? (a.isStalling ? 1 : 0) : a.vrsIntensity,
    ge: a.groundEffectFactor,
  });
  scope.render();

  if (scope.recording) {
    const dur = Math.max(0, a.simTime - scope.recStartTime);
    els.lblRecStatus.textContent = t('recActive', { dur: dur.toFixed(1), n: scope.logRows.length });
  } else if (scope.logRows.length > 0) {
    els.lblRecStatus.textContent = t('recReady', { n: scope.logRows.length });
  }

  els.alertBanner.classList.remove('hidden', 'info', 'warn');
  if (toastTimer > 0) {
    els.alertBanner.classList.add('info');
    els.alertText.textContent = toastMsg;
  } else if (a.crashed) {
    els.alertText.textContent = t('alertCrash');
  } else if (isFW && a.isStalling) {
    els.alertText.textContent = t('alertStall', { aoa: a.aoaDeg.toFixed(1) });
  } else if (!isFW && a.vrsIntensity > 0.35) {
    els.alertBanner.classList.add('warn');
    els.alertText.textContent = t('alertVrs', { pct: (a.vrsIntensity * 100).toFixed(0) });
  } else if ((isFW && a.fuelLevel < 0.1) || (!isFW && a.batterySoc < 0.12)) {
    els.alertText.textContent = isFW ? t('alertLowFuel') : t('alertLowBat');
  } else if (a.gustPulseTimer > 0) {
    els.alertBanner.classList.add('warn');
    els.alertText.textContent = t('alertGust', { spd: windSpdLive.toFixed(1) });
  } else if (c.activeTest) {
    els.alertBanner.classList.add('info');
    els.alertText.textContent = t('alertTest', { name: c.activeTest, t: c.testTimer.toFixed(1) });
  } else {
    els.alertBanner.classList.add('hidden');
  }
}

function animate(now) {
  requestAnimationFrame(animate);

  const rawDt = (now - lastTime) / 1000;
  const frameDt = Math.min(0.05, rawDt);
  if (isTouchDevice) adaptResolution(rawDt);
  lastTime = now;
  if (toastTimer > 0) toastTimer = Math.max(0, toastTimer - frameDt);

  const stickInput = inputMgr.update(frameDt);

  // Fixed-step 240Hz physics loop
  accumulator += frameDt;
  while (accumulator >= FIXED_DT) {
    if (activeType === 'LAB') {
      engineLab.step(FIXED_DT);
    } else {
      const cmds = activeController.update(activeAircraft, stickInput, FIXED_DT);
      activeAircraft.step(FIXED_DT, cmds);
    }
    accumulator -= FIXED_DT;
  }

  // Render active 3D scene & update audio
  if (activeType === 'LAB') {
    labScene3d.update(engineLab, frameDt);
    const maxW = engineLab.engineType === 'BLDC' ? 1100 : 280;
    audio.update(
      [engineLab.omega, engineLab.omega, engineLab.omega, engineLab.omega],
      maxW,
      engineLab.engineType === 'TURBOPROP'
    );
  } else {
    scene3d.update(activeAircraft, activeController, frameDt);
    if (activeType === 'FIXED_WING') {
      const wProp = (fwPlane.propRPM * 2 * Math.PI) / 60;
      const wMax = (FIXED_WING_SPECS.maxPropRPM * 2 * Math.PI) / 60;
      audio.update([wProp, wProp, wProp, wProp], wMax, true);
    } else {
      audio.update(quadDrone.motorOmega, DRONE_SPECS.maxOmegaNom, false);
    }
  }

  // 20Hz HUD update
  hudTimer += frameDt;
  if (hudTimer >= 0.05) {
    if (activeType === 'LAB') updateLabHUD();
    else updateFlightHUD();
    hudTimer = 0;
  }
}

requestAnimationFrame(animate);
