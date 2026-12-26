import * as THREE from 'three';

/**
 * Puts an aircraft in the mission's starting state. Shared by the app and the
 * headless mission tests, so both fly exactly the same mission.
 */
export function placeForMission(mission, aircraft, controller) {
  const winged = 'fuelLevel' in aircraft;
  if (winged) {
    aircraft.refuel();
    aircraft.reset(false);
    aircraft.engineHealth = mission.engineOut ? 0 : 1;
    controller.loiterActive = false;
    controller.manualThrottle = mission.engineOut ? 0 : aircraft.spec.cruiseThrottle;
    controller.parked = false;
  } else {
    aircraft.reset(0, 0, true);
    aircraft.rechargeBattery();
  }
  aircraft.motorHealth?.fill(1);
  aircraft.gustPulseTimer = 0;
  aircraft.setPayload(1.4 * (mission.payload ?? 0), 0, 0);

  controller.stopTest();
  controller.autoTakeoff = false;
  controller.autoLand = false;
  controller.resetIntegrators();
  controller.setMode('HOVER');
  if ('hoverAltitude' in controller) {
    controller.phase = 'HOVER';
    controller.hoverAltitude = 0;
  }
  if (!winged || 'hoverAltitude' in controller) controller.targetAltitude = 0;

  if (mission.start === 'AUTO') controller.triggerTakeoff(0);
  if (mission.start === 'AIR') {
    const { x, y, z } = mission.startAt;
    aircraft.reset(true);
    aircraft.position.set(x, y, z);
    aircraft.velocity.copy(new THREE.Vector3(0, 0, -aircraft.spec.vCruise));
    aircraft.gearDeployed = 1;
    if (mission.engineOut) {
      aircraft.throttleActual = 0;
      aircraft.propRPM = 0;
    }
  }
  if (mission.mode) controller.setMode(mission.mode);
}
