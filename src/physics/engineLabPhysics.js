/**
 * Propulsion & Engine Dynamometer Testbed Physics Engine
 * Supports two full physical propulsion models on a static thrust stand:
 *  1) BLDC: Brushless Electric Motor + Multi-Blade Propeller (Electromechanical + Momentum/Blade-Element)
 *  2) TURBOPROP: MALE UAV Pusher Gas-Turbine Turboprop (Brayton/Shaft Power + Variable-Pitch Prop)
 */

export class EngineLabPhysics {
  constructor() {
    this.engineType = 'BLDC'; // 'BLDC' | 'TURBOPROP'

    // Shared environmental parameters (ISA)
    this.elevationM = 450;
    this.ambientTempC = 22.0;

    // Throttle control & automated sweep
    this.throttleCmd = 0.0; // 0..1
    this.sweepActive = false;
    this.sweepTime = 0;
    this.sweepDuration = 8.0; // 8s smooth 0 -> 100% ramp
    this.sweepData = [];      // Collected characteristic curve points

    // --- BLDC Configurable Hardware Specs ---
    this.bldc = {
      kv: 920,              // RPM/V (400..2600)
      resistanceOhm: 0.085, // Winding resistance Rm (Ohms)
      noLoadCurrentA: 0.9,  // I0 (Amps)
      cells: 4,             // 3S / 4S / 6S LiPo
      propDiamIn: 10.0,     // inches (5..15)
      propPitchIn: 4.5,     // inches (2.5..8.0)
      blades: 3,            // 2 / 3 / 4
    };

    // --- Turboprop Configurable Hardware Specs (Matched to 48kg MALE UAV: 10 kW / 1.00m prop) ---
    this.turboprop = {
      maxPowerKw: 10.0,     // Shaft kW at sea level (5..45 kW)
      propDiamM: 1.00,      // meters (0.72..1.60)
      bladePitchDeg: 18.0,  // degrees (10..32)
      blades: 3,            // 3 / 4 / 5
      compressionRatio: 8.5,
    };

    // Live dynamic state
    this.simTime = 0;
    this.omega = 0;         // rad/s
    this.rpm = 0;
    this.thrustN = 0;
    this.torqueNm = 0;
    this.shaftPowerW = 0;
    this.elecPowerW = 0;
    this.currentA = 0;
    this.busVoltageV = 16.0;
    this.efficiencyPct = 0;
    this.gramsPerWatt = 0;
    this.tipSpeedMs = 0;
    this.tipMach = 0;
    this.exhaustVelMs = 0;  // Induced slipstream velocity (m/s)
    this.tempC = 22.0;      // Winding temp (BLDC) or EGT (Turboprop)
    this.fuelFlowKgh = 0;
    this.sfcGkwh = 0;
    this.airDensity = 1.165;
    this.overheated = false;
    this.transonicWarn = false;

    this._lastSweepSample = -1;
  }

  setEngineType(type) {
    if (this.engineType !== type) {
      this.engineType = type;
      this.stopSweep();
      this.omega = 0;
      this.rpm = 0;
      this.throttleCmd = 0.25;
      this.tempC = type === 'BLDC' ? this.ambientTempC : 290;
      this.sweepData = [];
    }
  }

  startSweep() {
    this.sweepActive = true;
    this.sweepTime = 0;
    this.sweepData = [];
    this._lastSweepSample = -1;
    this.throttleCmd = 0.0;
  }

  stopSweep() {
    this.sweepActive = false;
  }

  coolDown() {
    this.tempC = this.engineType === 'BLDC' ? this.ambientTempC : 280;
    this.overheated = false;
  }

  computeAirDensity() {
    const tempK = Math.max(220, this.ambientTempC + 273.15);
    const pressurePa = 101325 * Math.pow(1 - 2.25577e-5 * this.elevationM, 5.25588);
    return pressurePa / (287.058 * tempK);
  }

  computeSpeedOfSound() {
    return 331.3 * Math.sqrt((this.ambientTempC + 273.15) / 273.15);
  }

  /**
   * Computes propeller kT (N/(rad/s)^2) & kQ (N*m/(rad/s)^2) from physical geometry
   */
  computePropCoefficients(diamM, pitchRatio, blades, tipMach = 0) {
    // Realistic static aerodynamic Ct & Cp curves calibrated against real APC/T-Motor wind-tunnel data
    const bladeFactor = Math.pow(blades / 2, 0.72);
    const cT = 0.095 * Math.pow(Math.max(0.25, pitchRatio), 0.55) * bladeFactor;
    let cP = 0.066 * Math.pow(Math.max(0.25, pitchRatio), 1.38) * Math.pow(blades / 2, 0.85);

    // Transonic tip compressibility wave drag rise above Mach 0.72
    if (tipMach > 0.72) {
      cP *= 1.0 + 3.2 * Math.pow(tipMach - 0.72, 2);
    }

    // Strict Actuator Disk / Momentum Theory Energy Conservation Guard:
    // Figure of Merit FM = sqrt(2/pi) * cT^(3/2) / cP must never exceed 0.82!
    const minPhysicalCp = (0.797885 / 0.82) * Math.pow(cT, 1.5);
    if (cP < minPhysicalCp) cP = minPhysicalCp;

    const twoPi2 = (2 * Math.PI) * (2 * Math.PI);
    const twoPi3 = twoPi2 * (2 * Math.PI);

    // T = rho * Ct * n^2 * D^4  -> kT_base = Ct * D^4 / (2*pi)^2
    // Q = rho * Cp * n^2 * D^5 / (2*pi) -> kQ_base = Cp * D^5 / (2*pi)^3
    const kTBase = (cT * Math.pow(diamM, 4)) / twoPi2;
    const kQBase = (cP * Math.pow(diamM, 5)) / twoPi3;
    return { kTBase, kQBase };
  }

  step(dt) {
    this.simTime += dt;
    this.airDensity = this.computeAirDensity();
    const speedOfSound = this.computeSpeedOfSound();

    // Handle automated 0 -> 100% dynamometer throttle sweep
    if (this.sweepActive) {
      this.sweepTime += dt;
      const prog = Math.min(1.0, this.sweepTime / this.sweepDuration);
      this.throttleCmd = prog;
      if (this.sweepTime >= this.sweepDuration + 0.35) {
        this.sweepActive = false;
      }
    }

    const u = Math.max(0, Math.min(1, this.throttleCmd));

    if (this.engineType === 'BLDC') {
      const { kv, resistanceOhm, noLoadCurrentA, cells, propDiamIn, propPitchIn, blades } = this.bldc;
      const diamM = propDiamIn * 0.0254;
      const pitchRatio = propPitchIn / propDiamIn;
      const estMach = (this.omega * (diamM / 2)) / speedOfSound;
      const { kTBase, kQBase } = this.computePropCoefficients(diamM, pitchRatio, blades, estMach);

      const kT = this.airDensity * kTBase;
      const kQ = this.airDensity * kQBase;

      // Battery nominal & sagged bus voltage (LiPo 3.95V/cell loaded average, R_pack ~ 0.01 * cells)
      const vOcv = cells * 4.05;
      const rPack = 0.011 * cells;
      // Copper resistance rises with temperature: R(T) = R20 * (1 + 0.00393 * (T - 20))
      const rWindingHot = resistanceOhm * (1 + 0.00393 * Math.max(0, this.tempC - 20));
      const rTotal = rWindingHot + 0.018; // motor + ESC MOSFETs

      // Motor constants: Ke (V/(rad/s)) = Kt (N*m/A) = 60 / (2*pi*KV)
      const kt = 60 / (2 * Math.PI * kv);
      const backEmf = kt * this.omega;

      // Solve phase current & PWM-averaged battery input current (buck-converter ESC physics)
      const vApplied = Math.max(0, vOcv * u);
      const rawIPhase =
        u > 0.01 ? Math.max(noLoadCurrentA, (vApplied - backEmf) / (rTotal + rPack * u * u)) : 0;
      const phaseCurrentA = Math.min(140, rawIPhase);
      // Battery draws current only during PWM on-duty (u), plus ~4% ESC switching overhead
      const batCurrentA = phaseCurrentA * u * 1.04 + (u > 0.01 ? 0.15 : 0);
      this.currentA = batCurrentA;
      this.busVoltageV = Math.max(cells * 3.1, vOcv - batCurrentA * rPack);

      // Electromagnetic torque comes from phase current: tau = Kt * (I_phase - I0)
      const tauElec = u > 0.01 ? kt * Math.max(0, phaseCurrentA - noLoadCurrentA) : 0;
      const tauAero = kQ * this.omega * this.omega + 5.0e-6 * this.omega;

      // Rotor + propeller rotational inertia scales with D^4
      const rotorJ = 4.5e-5 * Math.pow(diamM / 0.254, 4) * (blades / 3) + 1.5e-5;
      const alpha = (tauElec - tauAero) / rotorJ;
      this.omega = Math.max(0, this.omega + alpha * dt);
      this.rpm = (this.omega * 60) / (2 * Math.PI);

      // Aerodynamic outputs
      this.thrustN = kT * this.omega * this.omega;
      this.torqueNm = kQ * this.omega * this.omega;
      this.shaftPowerW = this.torqueNm * this.omega;
      this.elecPowerW = this.busVoltageV * batCurrentA;

      this.efficiencyPct =
        this.elecPowerW > 5 ? Math.min(93, (this.shaftPowerW / this.elecPowerW) * 100) : 0;
      const thrustGrams = (this.thrustN / 9.80665) * 1000;
      this.gramsPerWatt = this.elecPowerW > 5 ? thrustGrams / this.elecPowerW : 0;

      // Actuator disk induced slipstream velocity: v_e = sqrt(2 * T / (rho * A))
      const discArea = Math.PI * (diamM / 2) * (diamM / 2);
      this.exhaustVelMs = Math.sqrt((2 * this.thrustN) / Math.max(0.01, this.airDensity * discArea));

      // Tip speed & Mach number
      this.tipSpeedMs = this.omega * (diamM / 2);
      this.tipMach = this.tipSpeedMs / speedOfSound;

      // Thermal dynamics (phase copper I^2*R + iron loss vs convective downwash cooling)
      const heatIn = phaseCurrentA * phaseCurrentA * rWindingHot + this.elecPowerW * 0.03;
      const coolRate = 0.28 + 0.055 * this.exhaustVelMs;
      const heatOut = coolRate * (this.tempC - this.ambientTempC);
      this.tempC += ((heatIn - heatOut) / 22.0) * dt;

      this.overheated = this.tempC > 95;
      this.transonicWarn = this.tipMach > 0.72;
      this.fuelFlowKgh = 0;
      this.sfcGkwh = 0;
    } else {
      // --- MALE UAV TURBOPROP PUSHER ENGINE ---
      const { maxPowerKw, propDiamM, bladePitchDeg, blades, compressionRatio } = this.turboprop;
      const rhoRatio = this.airDensity / 1.225;

      // Pitch ratio from blade pitch angle at 75% radius: P/D = 0.75 * pi * tan(pitch)
      const pitchRatio = 0.75 * Math.PI * Math.tan((bladePitchDeg * Math.PI) / 180);
      const estMach = (this.omega * (propDiamM / 2)) / speedOfSound;
      const { kTBase, kQBase } = this.computePropCoefficients(propDiamM, pitchRatio, blades, estMach);
      const kT = this.airDensity * kTBase;
      const kQ = this.airDensity * kQBase;

      // Brayton cycle power scales with air density & compression efficiency
      const availPowerW = maxPowerKw * 1000 * Math.pow(rhoRatio, 0.85) * (0.9 + compressionRatio * 0.012);
      const targetPowerW = availPowerW * (0.04 + 0.96 * Math.pow(u, 1.35));

      // Equilibrium propeller speed from available power (capped at governor redline 2900 RPM)
      const omegaTarget = Math.min(
        (2900 * 2 * Math.PI) / 60,
        Math.cbrt(Math.max(0, targetPowerW) / Math.max(1e-7, kQ))
      );
      this.omega += (omegaTarget - this.omega) * Math.min(1.0, dt * 3.2);
      this.rpm = (this.omega * 60) / (2 * Math.PI);

      // Exact physical shaft power balance: P_shaft === Torque * omega
      this.thrustN = kT * this.omega * this.omega;
      this.torqueNm = kQ * this.omega * this.omega;
      this.shaftPowerW = this.torqueNm * this.omega;

      // Specific Fuel Consumption (SFC g/kWh) improves at higher compression ratio & mid-high load
      const loadFrac = Math.max(0.05, u);
      const baseSfc = 395 - (compressionRatio - 6) * 14;
      this.sfcGkwh = baseSfc * (1 + 0.45 * Math.pow(1 - loadFrac, 2));
      this.fuelFlowKgh = ((this.shaftPowerW / 1000) * this.sfcGkwh) / 1000;

      // Thermal efficiency of turboprop (fuel chemical energy = 43.1 MJ/kg)
      const fuelPowerW = (this.fuelFlowKgh / 3600) * 43.1e6;
      this.elecPowerW = fuelPowerW;
      this.efficiencyPct = fuelPowerW > 50 ? (this.shaftPowerW / fuelPowerW) * 100 : 0;
      this.gramsPerWatt = this.shaftPowerW > 50 ? (this.thrustN / 9.80665) / (this.shaftPowerW / 1000) : 0;

      // Exhaust Gas Temperature (EGT °C)
      const targetEgt =
        this.ambientTempC + 275 + 485 * Math.pow(u, 1.15) + (bladePitchDeg - 22) * 4.5 + (1 - rhoRatio) * 65;
      this.tempC += (targetEgt - this.tempC) * Math.min(1.0, dt * 1.1);

      const discArea = Math.PI * (propDiamM / 2) * (propDiamM / 2);
      this.exhaustVelMs = Math.sqrt((2 * this.thrustN) / Math.max(0.05, this.airDensity * discArea));
      this.tipSpeedMs = this.omega * (propDiamM / 2);
      this.tipMach = this.tipSpeedMs / speedOfSound;

      this.overheated = this.tempC > 760;
      this.transonicWarn = this.tipMach > 0.78;
      this.currentA = 0;
      this.busVoltageV = 28.0;
    }

    // Record sweep point every ~2.5% throttle step during automated sweep
    if (this.sweepActive) {
      const bucket = Math.floor(u * 40);
      if (bucket > this._lastSweepSample) {
        this._lastSweepSample = bucket;
        this.sweepData.push({
          throttlePct: u * 100,
          rpm: this.rpm,
          thrustN: this.thrustN,
          torqueNm: this.torqueNm,
          shaftPowerW: this.shaftPowerW,
          inputPowerW: this.elecPowerW,
          currentA: this.currentA,
          voltageV: this.busVoltageV,
          efficiencyPct: this.efficiencyPct,
          gramsPerWatt: this.gramsPerWatt,
          tempC: this.tempC,
          tipMach: this.tipMach,
          fuelFlowKgh: this.fuelFlowKgh,
        });
      }
    }
  }

  /**
   * Computes flight-ready parameters to push this engineered propulsion setup directly
   * onto the live Quadcopter or MALE UAV in the Proving Ground!
   */
  exportFlightParameters() {
    if (this.engineType === 'BLDC') {
      const { kv, resistanceOhm, cells, propDiamIn, propPitchIn, blades } = this.bldc;
      const diamM = propDiamIn * 0.0254;
      const pitchRatio = propPitchIn / propDiamIn;
      const estMach = (this.omega * (diamM / 2)) / this.computeSpeedOfSound();
      const { kTBase, kQBase } = this.computePropCoefficients(diamM, pitchRatio, blades, estMach);
      // Estimate peak loaded angular velocity at 100% throttle
      const vNom = cells * 3.85;
      const estMaxOmega = Math.min(1800, Math.max(550, (kv * vNom * 0.76 * 2 * Math.PI) / 60));
      return {
        type: 'QUADCOPTER',
        kT: 1.225 * kTBase,
        kQ: 1.225 * kQBase,
        maxOmegaNom: estMaxOmega,
        propRadius: diamM / 2,
        motorWindingR: resistanceOhm,
        summary: `${kv}KV • ${cells}S • ${propDiamIn}x${propPitchIn} (${blades} parrak)`,
      };
    } else {
      const { maxPowerKw, propDiamM, bladePitchDeg, blades } = this.turboprop;
      const pitchRatio = 0.75 * Math.PI * Math.tan((bladePitchDeg * Math.PI) / 180);
      const { kTBase, kQBase } = this.computePropCoefficients(propDiamM, pitchRatio, blades);
      const kQ = 1.225 * kQBase;
      const maxOmega = Math.min(
        (2900 * 2 * Math.PI) / 60,
        Math.cbrt((maxPowerKw * 1000) / Math.max(1e-7, kQ))
      );
      const maxStaticThrustN = Math.max(120, Math.min(600, 1.225 * kTBase * maxOmega * maxOmega));
      return {
        type: 'FIXED_WING',
        maxStaticThrustN,
        maxPropRPM: (maxOmega * 60) / (2 * Math.PI),
        summary: `${maxPowerKw}kW • D=${propDiamM}m • ${bladePitchDeg}° (${blades} parrak)`,
      };
    }
  }
}
