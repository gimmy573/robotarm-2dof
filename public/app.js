/**
 * Simulatore Cinematica Braccio Planare 2 DOF + 3° Asse Pennarello — v3.0
 * Include:
 *  - API /api/calcola (+ fallback locale)
 *  - Zona raggiungibile teorica + zona reale limiti motori (SVG)
 *  - Interpolazione cartesiana rettilinea (linee dritte vere) + confronto visivo
 *  - Disegno a mano libera sul grafico + generatore testo vettoriale
 *  - Grafico didattico profili angolari nel tempo (theta1, theta2, penna + playhead)
 *  - Calibrazione guidata (Wizard goniometro) + salvataggio EEPROM su Arduino Uno
 *  - Pulsante di Emergenza STOP (con interruzione immediata via Web Serial)
 */
(() => {
  'use strict';

  const STORAGE_KEY = 'robotarm_2dof_v3_config';

  const DEFAULT_CONFIG = {
    motorType: 'servo',
    syncMove: true,
    autoElbow: true,
    linearInterp: true,
    linearStepCm: 0.6,
    showMotorZone: true,
    stepMs: 650,
    pins: {
      servo1: 9,
      servo2: 10,
      servoPen: 11,
      step1: 2,
      dir1: 5,
      step2: 3,
      dir2: 6,
      stepPen: 4,
      dirPen: 7
    },
    stepsPerRev: 200,
    cal: {
      a1: { zero: 90, offset: 0, scale: 1.0, invert: false, min: 0, max: 180 },
      a2: { zero: 90, offset: 0, scale: 1.0, invert: false, min: 0, max: 180 },
      penUp: 55,
      penDown: 15,
      penDelay: 250
    }
  };

  const state = {
    mode: 'diretta',
    elbow: 'basso',
    L1: 20,
    L2: 15,
    theta1: 35,
    theta2: 45,
    xT: 18.99,
    yT: 26.24,
    x1: 16.38,
    y1: 11.47,
    r: 32.39,
    phiDeg: 54.1,
    phiRad: 0.944,
    rMin: 5,
    rMax: 35,
    reachable: true,
    penDown: true,
    clickAction: 'move', // 'move' | 'add' | 'freehand'
    drawingFreehand: false,
    lastFreehandPt: null,
    trajectory: [],
    activeRow: -1,
    playing: false,
    playAbort: false,
    playProgressRatio: null,
    animId: null,
    config: loadConfig(),
    serial: {
      port: null,
      writer: null,
      reader: null,
      connected: false,
      readBuffer: '',
      waiters: []
    },
    lastPreviewCode: ''
  };

  const $ = id => document.getElementById(id);

  function loadConfig() {
    try {
      const raw = localStorage.getItem(STORAGE_KEY);
      if (!raw) return structuredClone(DEFAULT_CONFIG);
      const parsed = JSON.parse(raw);
      return {
        ...DEFAULT_CONFIG,
        ...parsed,
        pins: { ...DEFAULT_CONFIG.pins, ...(parsed.pins || {}) },
        cal: {
          ...DEFAULT_CONFIG.cal,
          ...(parsed.cal || {}),
          a1: { ...DEFAULT_CONFIG.cal.a1, ...(parsed.cal?.a1 || {}) },
          a2: { ...DEFAULT_CONFIG.cal.a2, ...(parsed.cal?.a2 || {}) }
        }
      };
    } catch {
      return structuredClone(DEFAULT_CONFIG);
    }
  }

  function saveConfig() {
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify(state.config));
    } catch {
      // ignore storage quota errors
    }
  }

  // --- Kinematics (local mirror of /api/calcola) ---
  function computeLocalKinematics(payload) {
    const mode = payload.mode === 'inversa' ? 'inversa' : 'diretta';
    const L1 = Number(payload.L1);
    const L2 = Number(payload.L2);
    const rMin = Math.abs(L1 - L2);
    const rMax = L1 + L2;
    const rd = (v, d = 3) => Math.round(v * 10 ** d) / 10 ** d;

    if (mode === 'diretta') {
      const t1 = (Number(payload.theta1) * Math.PI) / 180;
      const t2 = (Number(payload.theta2) * Math.PI) / 180;
      const x1 = L1 * Math.cos(t1);
      const y1 = L1 * Math.sin(t1);
      const xT = x1 + L2 * Math.cos(t1 + t2);
      const yT = y1 + L2 * Math.sin(t1 + t2);
      const r = Math.hypot(xT, yT);
      const phiRad = Math.atan2(yT, xT);
      return {
        ok: true,
        reachable: true,
        mode: 'diretta',
        message: 'Cinematica diretta calcolata',
        L1, L2, rMin: rd(rMin), rMax: rd(rMax),
        theta1: rd(Number(payload.theta1), 2),
        theta2: rd(Number(payload.theta2), 2),
        x1: rd(x1), y1: rd(y1), xT: rd(xT), yT: rd(yT),
        r: rd(r), phiDeg: rd((phiRad * 180) / Math.PI, 2), phiRad: rd(phiRad, 4)
      };
    }

    const xT = Number(payload.xT);
    const yT = Number(payload.yT);
    const requestedElbow = payload.elbow === 'alto' ? 'alto' : (payload.elbow === 'auto' ? 'auto' : 'basso');
    const r = Math.hypot(xT, yT);
    const phiRad = Math.atan2(yT, xT);

    if (r < rMin - 1e-6 || r > rMax + 1e-6) {
      return {
        ok: true,
        reachable: false,
        mode: 'inversa',
        elbow: requestedElbow,
        message: `Punto fuori zona raggiungibile (${rd(rMin, 1)} ≤ r ≤ ${rd(rMax, 1)} cm)`,
        L1, L2, rMin: rd(rMin), rMax: rd(rMax),
        xT: rd(xT), yT: rd(yT), r: rd(r),
        phiDeg: rd((phiRad * 180) / Math.PI, 2), phiRad: rd(phiRad, 4),
        theta1: null, theta2: null, x1: null, y1: null
      };
    }

    let cosT2 = (xT * xT + yT * yT - L1 * L1 - L2 * L2) / (2 * L1 * L2);
    cosT2 = Math.max(-1, Math.min(1, cosT2));
    const sinMag = Math.sqrt(Math.max(0, 1 - cosT2 * cosT2));

    const norm = a => {
      let d = ((a + 180) % 360 + 360) % 360 - 180;
      return Object.is(d, -0) ? 0 : d;
    };

    const solveOne = kind => {
      const sinT2 = kind === 'alto' ? -sinMag : sinMag;
      const t2Rad = Math.atan2(sinT2, cosT2);
      const t1Rad = Math.atan2(yT, xT) - Math.atan2(L2 * sinT2, L1 + L2 * cosT2);
      return {
        elbow: kind,
        theta1: norm((t1Rad * 180) / Math.PI),
        theta2: norm((t2Rad * 180) / Math.PI),
        x1: L1 * Math.cos(t1Rad),
        y1: L1 * Math.sin(t1Rad)
      };
    };

    let chosen;
    if (requestedElbow === 'auto') {
      const sB = solveOne('basso');
      const sA = solveOne('alto');
      const prevT1 = Number.isFinite(Number(payload.prevTheta1)) ? Number(payload.prevTheta1) : 0;
      const prevT2 = Number.isFinite(Number(payload.prevTheta2)) ? Number(payload.prevTheta2) : 0;
      const lim = payload.limits || getMotorLimits();
      const viol = s =>
        Math.max(0, lim.t1.min - s.theta1, s.theta1 - lim.t1.max) +
        Math.max(0, lim.t2.min - s.theta2, s.theta2 - lim.t2.max);
      const travel = s => Math.abs(s.theta1 - prevT1) + Math.abs(s.theta2 - prevT2);

      const vB = viol(sB);
      const vA = viol(sA);
      if (Math.abs(vB - vA) > 1e-4) {
        chosen = vB <= vA ? sB : sA;
      } else {
        chosen = travel(sB) <= travel(sA) ? sB : sA;
      }
    } else {
      chosen = solveOne(requestedElbow);
    }

    const label = chosen.elbow === 'alto' ? 'gomito alto' : 'gomito basso';
    return {
      ok: true,
      reachable: true,
      mode: 'inversa',
      elbow: chosen.elbow,
      autoElbow: requestedElbow === 'auto',
      message: requestedElbow === 'auto'
        ? `Cinematica inversa (Auto → ${label})`
        : `Cinematica inversa calcolata (${label})`,
      L1, L2, rMin: rd(rMin), rMax: rd(rMax),
      theta1: rd(chosen.theta1, 2),
      theta2: rd(chosen.theta2, 2),
      x1: rd(chosen.x1), y1: rd(chosen.y1),
      xT: rd(xT), yT: rd(yT), r: rd(r),
      phiDeg: rd((phiRad * 180) / Math.PI, 2), phiRad: rd(phiRad, 4)
    };
  }

  let apiAvailable = true;
  async function callKinematicsApi(payload, preferFastLocal = false) {
    if (preferFastLocal || !apiAvailable) {
      $('calcSourceTag').textContent = preferFastLocal ? 'Locale (realtime)' : 'Locale (offline)';
      return computeLocalKinematics(payload);
    }
    try {
      const resp = await fetch('/api/calcola', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload)
      });
      if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
      const data = await resp.json();
      $('calcSourceTag').textContent = 'API /api/calcola';
      return data;
    } catch {
      apiAvailable = false;
      $('calcSourceTag').textContent = 'Locale (fallback)';
      return computeLocalKinematics(payload);
    }
  }

  // --- Calibration & Mechanical Joint Limits ---
  function applyAxisCal(theta, axisCfg) {
    const dir = axisCfg.invert ? -1 : 1;
    let v = axisCfg.zero + dir * (theta * axisCfg.scale + axisCfg.offset);
    v = Math.max(axisCfg.min, Math.min(axisCfg.max, v));
    return v;
  }

  /**
   * Calcola l'intervallo di angoli logici [minTheta, maxTheta] realmente raggiungibile
   * senza saturare i limiti [min, max] del motore.
   */
  function getAxisJointRange(axisCfg) {
    const dir = axisCfg.invert ? -1 : 1;
    const scale = Math.abs(axisCfg.scale) > 1e-4 ? axisCfg.scale : 1;
    const tA = ((axisCfg.min - axisCfg.zero) / dir - axisCfg.offset) / scale;
    const tB = ((axisCfg.max - axisCfg.zero) / dir - axisCfg.offset) / scale;
    return {
      min: Math.max(-180, Math.min(tA, tB)),
      max: Math.min(180, Math.max(tA, tB))
    };
  }

  function getMotorLimits() {
    return {
      t1: getAxisJointRange(state.config.cal.a1),
      t2: getAxisJointRange(state.config.cal.a2)
    };
  }

  function isWithinMotorLimits(theta1, theta2) {
    if (theta1 === null || theta2 === null) return false;
    const lim = getMotorLimits();
    const eps = 0.05;
    return (
      theta1 >= lim.t1.min - eps &&
      theta1 <= lim.t1.max + eps &&
      theta2 >= lim.t2.min - eps &&
      theta2 <= lim.t2.max + eps
    );
  }

  function formatCalibratedOutput(theta1, theta2, penDown) {
    const c = state.config.cal;
    if (theta1 === null || theta2 === null) return '— (fuori zona)';
    const a1 = applyAxisCal(theta1, c.a1);
    const a2 = applyAxisCal(theta2, c.a2);
    const penVal = penDown ? c.penDown : c.penUp;

    if (state.config.motorType === 'stepper') {
      const s1 = Math.round(((a1 - c.a1.zero) / 360) * state.config.stepsPerRev);
      const s2 = Math.round(((a2 - c.a2.zero) / 360) * state.config.stepsPerRev);
      return `A1: ${s1} step · A2: ${s2} step · Z: ${Math.round(penVal)} step`;
    }
    return `A1: ${a1.toFixed(1)}° · A2: ${a2.toFixed(1)}° · Z: ${penVal.toFixed(0)}°`;
  }

  // --- Cartesian Linear Interpolation Plan ---
  /**
   * Converte la tabella di traiettoria in sequenza di esecuzione effettiva:
   * se linearInterp è attivo, suddivide ogni segmento con penna GIÙ in micro-punti
   * rettilinei distanziati al massimo di linearStepCm, così la punta disegna linee dritte.
   */
  function buildExecutionPlan(trajectory) {
    if (!trajectory.length) return [];
    const useLinear = state.config.linearInterp;
    const stepCm = Math.max(0.2, Number(state.config.linearStepCm) || 0.6);
    const baseMs = Math.max(120, Number(state.config.stepMs) || 650);

    const plan = [];
    for (let i = 0; i < trajectory.length; i++) {
      const pt = trajectory[i];
      if (i === 0 || !useLinear || !pt.pen) {
        plan.push({
          ...pt,
          sourceIdx: i,
          durMs: baseMs,
          subdivided: false
        });
        continue;
      }

      const prev = trajectory[i - 1];
      const dist = Math.hypot(pt.xT - prev.xT, pt.yT - prev.yT);
      const segs = Math.max(1, Math.min(80, Math.ceil(dist / stepCm)));

      if (segs <= 1) {
        plan.push({ ...pt, sourceIdx: i, durMs: baseMs, subdivided: false });
        continue;
      }

      const subDur = Math.max(35, Math.round(baseMs / segs));
      let lastT1 = prev.theta1;
      let lastT2 = prev.theta2;
      const lim = getMotorLimits();
      for (let s = 1; s <= segs; s++) {
        const f = s / segs;
        const ix = prev.xT + (pt.xT - prev.xT) * f;
        const iy = prev.yT + (pt.yT - prev.yT) * f;
        const ik = computeLocalKinematics({
          mode: 'inversa',
          L1: state.L1,
          L2: state.L2,
          xT: ix,
          yT: iy,
          elbow: state.config.autoElbow ? 'auto' : state.elbow,
          prevTheta1: lastT1,
          prevTheta2: lastT2,
          limits: lim
        });
        if (ik.reachable) {
          lastT1 = ik.theta1;
          lastT2 = ik.theta2;
          plan.push({
            xT: ik.xT,
            yT: ik.yT,
            theta1: ik.theta1,
            theta2: ik.theta2,
            pen: 1,
            sourceIdx: i,
            durMs: subDur,
            subdivided: s < segs
          });
        }
      }
    }
    return plan;
  }

  // --- UI Sync ---
  function updateModeUI() {
    const isDir = state.mode === 'diretta';
    $('tabDiretta').classList.toggle('active', isDir);
    $('tabInversa').classList.toggle('active', !isDir);
    $('tabDiretta').setAttribute('aria-selected', String(isDir));
    $('tabInversa').setAttribute('aria-selected', String(!isDir));
    $('panelDiretta').classList.toggle('hidden', !isDir);
    $('panelInversa').classList.toggle('hidden', isDir);
  }

  function updatePenUI() {
    $('btnPenDown').classList.toggle('active', state.penDown);
    $('btnPenUp').classList.toggle('active', !state.penDown);
    $('outPen').textContent = state.penDown ? 'GIÙ (Disegna)' : 'SU (Alzata)';
    $('outCalibrated').textContent = formatCalibratedOutput(
      state.reachable ? state.theta1 : null,
      state.reachable ? state.theta2 : null,
      state.penDown
    );
  }

  function syncInputsFromState() {
    $('inputL1').value = state.L1;
    $('inputL2').value = state.L2;
    if (state.theta1 !== null) {
      $('inputTheta1').value = state.theta1.toFixed(1);
      $('sliderTheta1').value = Math.max(-180, Math.min(180, state.theta1));
    }
    if (state.theta2 !== null) {
      $('inputTheta2').value = state.theta2.toFixed(1);
      $('sliderTheta2').value = Math.max(-180, Math.min(180, state.theta2));
    }
    $('inputXT').value = state.xT.toFixed(2);
    $('inputYT').value = state.yT.toFixed(2);
    $('btnElbowBasso').classList.toggle('active', state.elbow === 'basso');
    $('btnElbowAlto').classList.toggle('active', state.elbow === 'alto');
  }

  function renderResults(res) {
    const pill = $('resultStatus');
    const inMotorLim = res.reachable && isWithinMotorLimits(res.theta1, res.theta2);

    if (!res.reachable) {
      pill.textContent = res.message || 'Fuori zona raggiungibile';
      pill.className = 'result-pill pill-err';
    } else if (!inMotorLim) {
      pill.textContent = `${res.message || 'Calcolato'} — attenzione: oltre limiti Min/Max motore!`;
      pill.className = 'result-pill pill-warn';
    } else {
      pill.textContent = res.message || 'Calcolato';
      pill.className = 'result-pill pill-ok';
    }

    $('outXT').textContent = `${Number(res.xT).toFixed(2)} cm`;
    $('outYT').textContent = `${Number(res.yT).toFixed(2)} cm`;
    $('outR').textContent = `${Number(res.r).toFixed(2)} cm`;
    $('outPhi').textContent = `${Number(res.phiDeg).toFixed(1)}° (${Number(res.phiRad).toFixed(3)} rad)`;
    $('outAngles').textContent = res.reachable
      ? `${Number(res.theta1).toFixed(1)}° , ${Number(res.theta2).toFixed(1)}°`
      : 'Non raggiungibile';
    updatePenUI();
  }

  async function calculateAndRender({ fastLocal = false, sendToArduino = false, animate = false } = {}) {
    const prevT1 = state.theta1 ?? 0;
    const prevT2 = state.theta2 ?? 0;

    state.L1 = Math.max(1, Number($('inputL1').value) || 20);
    state.L2 = Math.max(1, Number($('inputL2').value) || 15);

    const payload = state.mode === 'diretta'
      ? {
          mode: 'diretta',
          L1: state.L1,
          L2: state.L2,
          theta1: Number($('inputTheta1').value) || 0,
          theta2: Number($('inputTheta2').value) || 0
        }
      : {
          mode: 'inversa',
          L1: state.L1,
          L2: state.L2,
          xT: Number($('inputXT').value) || 0,
          yT: Number($('inputYT').value) || 0,
          elbow: state.config.autoElbow ? 'auto' : state.elbow,
          prevTheta1: prevT1,
          prevTheta2: prevT2,
          limits: getMotorLimits()
        };

    const res = await callKinematicsApi(payload, fastLocal);
    if (!res.ok) {
      $('resultStatus').textContent = res.error || 'Errore di calcolo';
      $('resultStatus').className = 'result-pill pill-err';
      return;
    }

    state.rMin = res.rMin;
    state.rMax = res.rMax;
    state.reachable = res.reachable;
    state.xT = res.xT;
    state.yT = res.yT;
    state.r = res.r;
    state.phiDeg = res.phiDeg;
    state.phiRad = res.phiRad;

    if (res.reachable) {
      state.theta1 = res.theta1;
      state.theta2 = res.theta2;
      state.x1 = res.x1;
      state.y1 = res.y1;
      if (res.elbow === 'alto' || res.elbow === 'basso') {
        state.elbow = res.elbow;
      }
    }

    syncInputsFromState();
    renderResults(res);

    if (animate && res.reachable) {
      await animateArmBetween(prevT1, prevT2, state.theta1, state.theta2, Math.min(state.config.stepMs, 500));
    } else {
      renderSvg();
    }

    if (sendToArduino && res.reachable && state.serial.connected && $('chkLiveSync').checked) {
      sendMoveCommand(state.theta1, state.theta2, state.penDown, state.config.syncMove, Math.min(state.config.stepMs, 450));
    }
  }

  // --- Smooth Arm Animation (Sync vs Sequential) ---
  function animateArmBetween(fromT1, fromT2, toT1, toT2, durationMs, onProgress = null) {
    if (state.animId) cancelAnimationFrame(state.animId);

    const sync = state.config.syncMove;
    const dur = Math.max(25, durationMs);
    const t0 = performance.now();

    return new Promise(resolve => {
      function frame(now) {
        if (state.playAbort) {
          state.animId = null;
          resolve();
          return;
        }
        const elapsed = now - t0;
        const p = Math.min(1, elapsed / dur);
        const ease = dur > 120
          ? (p < 0.5 ? 2 * p * p : 1 - Math.pow(-2 * p + 2, 2) / 2)
          : p;

        let curT1, curT2;
        if (sync) {
          curT1 = fromT1 + (toT1 - fromT1) * ease;
          curT2 = fromT2 + (toT2 - fromT2) * ease;
        } else {
          if (p <= 0.5) {
            const p1 = p * 2;
            const e1 = p1 < 0.5 ? 2 * p1 * p1 : 1 - Math.pow(-2 * p1 + 2, 2) / 2;
            curT1 = fromT1 + (toT1 - fromT1) * e1;
            curT2 = fromT2;
          } else {
            const p2 = (p - 0.5) * 2;
            const e2 = p2 < 0.5 ? 2 * p2 * p2 : 1 - Math.pow(-2 * p2 + 2, 2) / 2;
            curT1 = toT1;
            curT2 = fromT2 + (toT2 - fromT2) * e2;
          }
        }

        const r1 = (curT1 * Math.PI) / 180;
        const r2 = (curT2 * Math.PI) / 180;
        const x1 = state.L1 * Math.cos(r1);
        const y1 = state.L1 * Math.sin(r1);
        const xT = x1 + state.L2 * Math.cos(r1 + r2);
        const yT = y1 + state.L2 * Math.sin(r1 + r2);

        if (onProgress) onProgress(p);
        renderSvg({ overridePose: { theta1: curT1, theta2: curT2, x1, y1, xT, yT } });

        if (p < 1) {
          state.animId = requestAnimationFrame(frame);
        } else {
          state.animId = null;
          renderSvg();
          resolve();
        }
      }
      state.animId = requestAnimationFrame(frame);
    });
  }

  // --- Real Motor Workspace SVG Layer (exact forward-kinematics image of [t1_min,t1_max] x [t2_min,t2_max]) ---
  function buildMotorWorkspaceSvg() {
    if (!state.config.showMotorZone) return '';
    const lim = getMotorLimits();
    if (lim.t1.max - lim.t1.min < 1 || lim.t2.max - lim.t2.min < 1) return '';

    const N1 = 36;
    const N2 = 16;
    const dt1 = (lim.t1.max - lim.t1.min) / N1;
    const dt2 = (lim.t2.max - lim.t2.min) / N2;
    const fkPt = (d1, d2) => {
      const r1 = (d1 * Math.PI) / 180;
      const r12 = ((d1 + d2) * Math.PI) / 180;
      const x = state.L1 * Math.cos(r1) + state.L2 * Math.cos(r12);
      const y = -(state.L1 * Math.sin(r1) + state.L2 * Math.sin(r12));
      return `${x.toFixed(2)},${y.toFixed(2)}`;
    };

    const strips = [];
    for (let i = 0; i < N1; i++) {
      const a1 = lim.t1.min + i * dt1;
      const b1 = a1 + dt1;
      const pts = [];
      for (let j = 0; j <= N2; j++) {
        pts.push(fkPt(a1, lim.t2.min + j * dt2));
      }
      for (let j = N2; j >= 0; j--) {
        pts.push(fkPt(b1, lim.t2.min + j * dt2));
      }
      strips.push(`<polygon points="${pts.join(' ')}" fill="#0d9488" />`);
    }
    return `<g opacity="0.22">${strips.join('')}</g>`;
  }

  // --- SVG Rendering ---
  function renderSvg(opts = {}) {
    const svg = $('armSvg');
    const rMax = Math.max(state.rMax, 5);
    const rMin = Math.max(state.rMin, 0);
    const extent = Math.ceil(rMax * 1.26);
    svg.setAttribute('viewBox', `${-extent} ${-extent} ${extent * 2} ${extent * 2}`);

    const scaleU = extent / 45;
    const gridStep = rMax <= 20 ? 5 : rMax <= 60 ? 10 : rMax <= 150 ? 25 : 50;

    const pose = opts.overridePose || {
      theta1: state.theta1,
      theta2: state.theta2,
      x1: state.x1,
      y1: state.y1,
      xT: state.xT,
      yT: state.yT
    };

    const parts = [];

    parts.push(`
      <defs>
        <marker id="axisArrow" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">
          <path d="M 0 1 L 10 5 L 0 9 z" fill="#475569"/>
        </marker>
      </defs>
    `);

    // Cartesian grid
    const maxGrid = Math.floor((extent - gridStep * 0.4) / gridStep) * gridStep;
    for (let g = -maxGrid; g <= maxGrid; g += gridStep) {
      if (g === 0) continue;
      parts.push(`<line x1="${g}" y1="${-extent + 2}" x2="${g}" y2="${extent - 2}" stroke="#e9eef6" stroke-width="${0.22 * scaleU}" />`);
      parts.push(`<line x1="${-extent + 2}" y1="${g}" x2="${extent - 2}" y2="${g}" stroke="#e9eef6" stroke-width="${0.22 * scaleU}" />`);
    }

    // Theoretical reachable annulus
    parts.push(`<circle cx="0" cy="0" r="${rMax}" fill="rgba(59,130,246,0.08)" stroke="#2563eb" stroke-width="${0.42 * scaleU}" stroke-dasharray="${1.5 * scaleU} ${1.1 * scaleU}" />`);

    // Real motor-limited workspace (rendered as uniform flat teal area)
    parts.push(buildMotorWorkspaceSvg());

    if (rMin > 0.01) {
      parts.push(`<circle cx="0" cy="0" r="${rMin}" fill="#fcfdff" stroke="#64748b" stroke-width="${0.38 * scaleU}" stroke-dasharray="${1.2 * scaleU} ${0.9 * scaleU}" />`);
    }

    // Axes
    const axisLen = extent - 3.8 * scaleU;
    parts.push(`<line x1="${-axisLen}" y1="0" x2="${axisLen}" y2="0" stroke="#475569" stroke-width="${0.38 * scaleU}" marker-end="url(#axisArrow)" />`);
    parts.push(`<line x1="0" y1="${axisLen}" x2="0" y2="${-axisLen}" stroke="#475569" stroke-width="${0.38 * scaleU}" marker-end="url(#axisArrow)" />`);

    const fs = 2.1 * scaleU;
    const halo = `paint-order="stroke" stroke="#fcfdff" stroke-width="${0.9 * scaleU}" stroke-linejoin="round"`;
    parts.push(`<text x="${axisLen - 1.2 * scaleU}" y="${3.2 * scaleU}" text-anchor="end" font-size="${fs}" font-weight="700" fill="#334155" ${halo}>x (cm)</text>`);
    parts.push(`<text x="${1.6 * scaleU}" y="${-axisLen + 2.0 * scaleU}" text-anchor="start" font-size="${fs}" font-weight="700" fill="#334155" ${halo}>y (cm)</text>`);

    // r_max & r_min labels
    const rMaxAngle = (130 * Math.PI) / 180;
    const rMaxLx = (rMax + 2.1 * scaleU) * Math.cos(rMaxAngle);
    const rMaxLy = -(rMax + 2.1 * scaleU) * Math.sin(rMaxAngle);
    parts.push(`<text x="${rMaxLx}" y="${rMaxLy}" text-anchor="end" font-size="${1.7 * scaleU}" font-weight="600" fill="#2563eb" ${halo}>r_max = ${rMax.toFixed(1)} cm</text>`);

    if (rMin > 0.5) {
      const t1Norm = ((pose.theta1 ?? 35) % 360 + 360) % 360;
      const labelAngle = (t1Norm > 160 && t1Norm < 290) ? (45 * Math.PI) / 180 : (-135 * Math.PI) / 180;
      const dist = rMin + 2.2 * scaleU;
      const rMinLx = dist * Math.cos(labelAngle);
      const rMinLy = -dist * Math.sin(labelAngle);
      const anchor = Math.cos(labelAngle) < 0 ? 'end' : 'start';
      parts.push(`<text x="${rMinLx}" y="${rMinLy}" text-anchor="${anchor}" font-size="${1.55 * scaleU}" font-weight="600" fill="#475569" ${halo}>r_min = ${rMin.toFixed(1)} cm</text>`);
    }

    // Trajectory rendering
    if (state.trajectory.length > 0) {
      for (let i = 1; i < state.trajectory.length; i++) {
        const prev = state.trajectory[i - 1];
        const curr = state.trajectory[i];
        if (curr.pen) {
          if (state.config.linearInterp) {
            // Straight Cartesian stroke
            parts.push(`<line x1="${prev.xT}" y1="${-prev.yT}" x2="${curr.xT}" y2="${-curr.yT}" stroke="#16a34a" stroke-width="${0.75 * scaleU}" stroke-linecap="round" />`);
          } else {
            // Show actual curved joint-space path so students can see the difference!
            const curvePts = sampleJointPath(prev.theta1, prev.theta2, curr.theta1, curr.theta2, state.config.syncMove, 14);
            parts.push(`<polyline points="${curvePts}" fill="none" stroke="#16a34a" stroke-width="${0.75 * scaleU}" stroke-linecap="round" stroke-linejoin="round" />`);
          }
        } else {
          parts.push(`<line x1="${prev.xT}" y1="${-prev.yT}" x2="${curr.xT}" y2="${-curr.yT}" stroke="#f59e0b" stroke-width="${0.48 * scaleU}" stroke-dasharray="${1.3 * scaleU} ${1.0 * scaleU}" />`);
        }
      }

      const dotBase = state.trajectory.length > 10 ? 0.36 : 0.62;
      state.trajectory.forEach((pt, idx) => {
        const isCurrent = idx === state.activeRow;
        const rad = (isCurrent ? 1.05 : dotBase) * scaleU;
        const fill = pt.pen ? '#16a34a' : '#fff';
        const stroke = pt.pen ? '#14532d' : '#d97706';
        parts.push(`<circle cx="${pt.xT}" cy="${-pt.yT}" r="${rad}" fill="${fill}" stroke="${stroke}" stroke-width="${0.26 * scaleU}" />`);
      });
    }

    // Arm & End-Effector
    const px = pose.xT;
    const py = -pose.yT;

    if (state.reachable && pose.x1 !== null && pose.y1 !== null) {
      const ex = pose.x1;
      const ey = -pose.y1;

      parts.push(`<line x1="${px}" y1="0" x2="${px}" y2="${py}" stroke="#ef4444" stroke-opacity="0.5" stroke-width="${0.3 * scaleU}" stroke-dasharray="${1.0 * scaleU} ${0.9 * scaleU}" />`);
      parts.push(`<line x1="0" y1="${py}" x2="${px}" y2="${py}" stroke="#ef4444" stroke-opacity="0.5" stroke-width="${0.3 * scaleU}" stroke-dasharray="${1.0 * scaleU} ${0.9 * scaleU}" />`);

      const extLen = Math.min(state.L2 * 0.72, 10.5 * scaleU);
      const t1Rad = ((pose.theta1 ?? 0) * Math.PI) / 180;
      const extX = ex + extLen * Math.cos(t1Rad);
      const extY = ey - extLen * Math.sin(t1Rad);
      parts.push(`<line x1="${ex}" y1="${ey}" x2="${extX}" y2="${extY}" stroke="#94a3b8" stroke-width="${0.3 * scaleU}" stroke-dasharray="${1.0 * scaleU} ${0.8 * scaleU}" />`);

      const arc1R = Math.min(state.L1 * 0.4, 6.8 * scaleU);
      if (Math.abs(pose.theta1) > 2) {
        parts.push(makeArcPath(0, 0, arc1R, 0, pose.theta1, '#334155', 0.34 * scaleU));
        const mid1 = (pose.theta1 * 0.5 * Math.PI) / 180;
        const a1x = (arc1R + 2.3 * scaleU) * Math.cos(mid1);
        const a1y = -(arc1R + 2.3 * scaleU) * Math.sin(mid1);
        parts.push(`<text x="${a1x}" y="${a1y}" text-anchor="middle" dominant-baseline="middle" font-size="${1.6 * scaleU}" font-weight="600" fill="#1e293b" ${halo}>θ₁=${pose.theta1.toFixed(0)}°</text>`);
      }

      const arc2R = Math.min(state.L2 * 0.4, 5.8 * scaleU);
      if (Math.abs(pose.theta2) > 2) {
        parts.push(makeArcPath(ex, ey, arc2R, pose.theta1, pose.theta1 + pose.theta2, '#d97706', 0.36 * scaleU));
        const mid2 = ((pose.theta1 + pose.theta2 * 0.5) * Math.PI) / 180;
        const a2x = ex + (arc2R + 2.4 * scaleU) * Math.cos(mid2);
        const a2y = ey - (arc2R + 2.4 * scaleU) * Math.sin(mid2);
        parts.push(`<text x="${a2x}" y="${a2y}" text-anchor="middle" dominant-baseline="middle" font-size="${1.6 * scaleU}" font-weight="600" fill="#b45309" ${halo}>θ₂=${pose.theta2.toFixed(0)}°</text>`);
      }

      parts.push(`<line x1="0" y1="0" x2="${ex}" y2="${ey}" stroke="#0f172a" stroke-width="${1.25 * scaleU}" stroke-linecap="round" />`);
      parts.push(`<line x1="${ex}" y1="${ey}" x2="${px}" y2="${py}" stroke="#2563eb" stroke-width="${1.15 * scaleU}" stroke-linecap="round" />`);

      const bendSign = (pose.theta2 ?? 0) >= 0 ? 1 : -1;
      const n1x = Math.sin(t1Rad) * bendSign;
      const n1y = Math.cos(t1Rad) * bendSign;
      parts.push(`<text x="${ex * 0.5 + n1x * 2.8 * scaleU}" y="${ey * 0.5 + n1y * 2.8 * scaleU}" text-anchor="middle" dominant-baseline="middle" font-size="${1.68 * scaleU}" font-weight="700" fill="#0f172a" ${halo}>L₁ (${state.L1.toFixed(1)})</text>`);

      const t12Rad = ((pose.theta1 + pose.theta2) * Math.PI) / 180;
      const n2x = -Math.sin(t12Rad) * bendSign;
      const n2y = -Math.cos(t12Rad) * bendSign;
      parts.push(`<text x="${(ex + px) * 0.5 + n2x * 2.8 * scaleU}" y="${(ey + py) * 0.5 + n2y * 2.8 * scaleU}" text-anchor="middle" dominant-baseline="middle" font-size="${1.68 * scaleU}" font-weight="700" fill="#1d4ed8" ${halo}>L₂ (${state.L2.toFixed(1)})</text>`);

      parts.push(`<circle cx="0" cy="0" r="${1.15 * scaleU}" fill="#0f172a" stroke="#fff" stroke-width="${0.35 * scaleU}" />`);
      parts.push(`<circle cx="${ex}" cy="${ey}" r="${1.1 * scaleU}" fill="#f59e0b" stroke="#0f172a" stroke-width="${0.35 * scaleU}" />`);
    } else {
      parts.push(`<circle cx="0" cy="0" r="${1.15 * scaleU}" fill="#0f172a" />`);
    }

    const penFill = !state.reachable ? '#dc2626' : (state.penDown ? '#16a34a' : '#ffffff');
    const penStroke = !state.reachable ? '#7f1d1d' : (state.penDown ? '#14532d' : '#d97706');
    parts.push(`<circle cx="${px}" cy="${py}" r="${1.25 * scaleU}" fill="${penFill}" stroke="${penStroke}" stroke-width="${0.48 * scaleU}" />`);

    const labelRight = px < extent * 0.42;
    const tx = px + (labelRight ? 2.0 : -2.0) * scaleU;
    const ty = py + (py < -extent * 0.72 ? 3.2 : -1.9) * scaleU;
    const penTag = state.penDown ? 'GIÙ' : 'SU';
    parts.push(`<text x="${tx}" y="${ty}" text-anchor="${labelRight ? 'start' : 'end'}" font-size="${1.75 * scaleU}" font-weight="700" fill="${state.reachable ? '#dc2626' : '#b91c1c'}" ${halo}>P (${pose.xT.toFixed(1)}, ${pose.yT.toFixed(1)}) · ${penTag}</text>`);

    svg.innerHTML = parts.join('');
  }

  function sampleJointPath(t1a, t2a, t1b, t2b, sync, steps) {
    const pts = [];
    for (let i = 0; i <= steps; i++) {
      const f = i / steps;
      let t1, t2;
      if (sync) {
        t1 = t1a + (t1b - t1a) * f;
        t2 = t2a + (t2b - t2a) * f;
      } else if (f <= 0.5) {
        t1 = t1a + (t1b - t1a) * (f * 2);
        t2 = t2a;
      } else {
        t1 = t1b;
        t2 = t2a + (t2b - t2a) * ((f - 0.5) * 2);
      }
      const r1 = (t1 * Math.PI) / 180;
      const r12 = ((t1 + t2) * Math.PI) / 180;
      const x = state.L1 * Math.cos(r1) + state.L2 * Math.cos(r12);
      const y = -(state.L1 * Math.sin(r1) + state.L2 * Math.sin(r12));
      pts.push(`${x.toFixed(2)},${y.toFixed(2)}`);
    }
    return pts.join(' ');
  }

  function makeArcPath(cx, cy, r, startDeg, endDeg, color, strokeWidth) {
    const delta = endDeg - startDeg;
    const steps = Math.max(8, Math.ceil(Math.abs(delta) / 8));
    let d = '';
    for (let i = 0; i <= steps; i++) {
      const a = ((startDeg + (delta * i) / steps) * Math.PI) / 180;
      const x = cx + r * Math.cos(a);
      const y = cy - r * Math.sin(a);
      d += i === 0 ? `M ${x.toFixed(2)} ${y.toFixed(2)}` : ` L ${x.toFixed(2)} ${y.toFixed(2)}`;
    }
    return `<path d="${d}" fill="none" stroke="${color}" stroke-width="${strokeWidth}" />`;
  }

  function svgPointFromEvent(ev) {
    const svg = $('armSvg');
    const pt = svg.createSVGPoint();
    pt.x = ev.clientX;
    pt.y = ev.clientY;
    const ctm = svg.getScreenCTM();
    if (!ctm) return null;
    const loc = pt.matrixTransform(ctm.inverse());
    return { x: loc.x, y: -loc.y };
  }

  // --- Angle Profile Time Chart (Didactic SVG Chart) ---
  function renderAngleChart() {
    const svg = $('angleChartSvg');
    const W = 960;
    const H = 200;
    const padL = 46;
    const padR = 18;
    const padT = 16;
    const padB = 28;
    const plotW = W - padL - padR;
    const plotH = H - padT - padB;

    const plan = buildExecutionPlan(state.trajectory);
    const meta = $('chartMetaTag');

    if (plan.length < 2) {
      meta.textContent = `${state.trajectory.length} punti`;
      svg.innerHTML = `
        <rect x="${padL}" y="${padT}" width="${plotW}" height="${plotH}" fill="#f8fafc" stroke="#e2e8f0" rx="6" />
        <text x="${W / 2}" y="${H / 2 + 4}" text-anchor="middle" font-size="13" fill="#64748b">
          Aggiungi almeno 2 punti (o scegli una forma rapida / scrivi un testo) per visualizzare il profilo di θ₁ e θ₂ nel tempo.
        </text>
      `;
      return;
    }

    // Build time samples reflecting sync vs sequential motion
    const samples = [];
    let tAcc = 0;
    samples.push({ t: 0, t1: plan[0].theta1, t2: plan[0].theta2, pen: plan[0].pen });

    for (let i = 1; i < plan.length; i++) {
      const prev = plan[i - 1];
      const curr = plan[i];
      const durS = (curr.durMs || 400) / 1000;
      if (state.config.syncMove) {
        tAcc += durS;
        samples.push({ t: tAcc, t1: curr.theta1, t2: curr.theta2, pen: curr.pen });
      } else {
        // Sequential: first half moves t1, second half moves t2
        tAcc += durS / 2;
        samples.push({ t: tAcc, t1: curr.theta1, t2: prev.theta2, pen: curr.pen });
        tAcc += durS / 2;
        samples.push({ t: tAcc, t1: curr.theta1, t2: curr.theta2, pen: curr.pen });
      }
    }

    const totalTime = Math.max(0.1, tAcc);
    meta.textContent = `${state.trajectory.length} vertici · ${plan.length} passi · ${totalTime.toFixed(1)} s`;

    const xOf = t => padL + (t / totalTime) * plotW;
    const yOf = deg => padT + ((180 - Math.max(-180, Math.min(180, deg))) / 360) * plotH;

    const parts = [];
    parts.push(`<rect x="${padL}" y="${padT}" width="${plotW}" height="${plotH}" fill="#ffffff" stroke="#e2e8f0" />`);

    // Green pen-down background bands
    for (let i = 1; i < samples.length; i++) {
      if (samples[i].pen) {
        const x1 = xOf(samples[i - 1].t);
        const x2 = xOf(samples[i].t);
        parts.push(`<rect x="${x1.toFixed(1)}" y="${padT}" width="${Math.max(0.5, x2 - x1).toFixed(1)}" height="${plotH}" fill="rgba(22,163,74,0.12)" />`);
      }
    }

    // Horizontal grid & Y labels (-180, -90, 0, +90, +180)
    [-180, -90, 0, 90, 180].forEach(deg => {
      const y = yOf(deg);
      const isZero = deg === 0;
      parts.push(`<line x1="${padL}" y1="${y.toFixed(1)}" x2="${W - padR}" y2="${y.toFixed(1)}" stroke="${isZero ? '#94a3b8' : '#e2e8f0'}" stroke-dasharray="${isZero ? '' : '4 4'}" />`);
      parts.push(`<text x="${padL - 7}" y="${(y + 4).toFixed(1)}" text-anchor="end" font-size="10.5" font-family="monospace" fill="#64748b">${deg}°</text>`);
    });

    // Time ticks on X axis
    const tickCount = 6;
    for (let k = 0; k <= tickCount; k++) {
      const tVal = (totalTime * k) / tickCount;
      const x = xOf(tVal);
      parts.push(`<line x1="${x.toFixed(1)}" y1="${padT}" x2="${x.toFixed(1)}" y2="${H - padB}" stroke="#f1f5f9" />`);
      parts.push(`<text x="${x.toFixed(1)}" y="${H - 9}" text-anchor="middle" font-size="10.5" font-family="monospace" fill="#64748b">${tVal.toFixed(1)}s</text>`);
    }

    // Curves theta1 (blue) & theta2 (orange)
    const pts1 = samples.map(s => `${xOf(s.t).toFixed(1)},${yOf(s.t1).toFixed(1)}`).join(' ');
    const pts2 = samples.map(s => `${xOf(s.t).toFixed(1)},${yOf(s.t2).toFixed(1)}`).join(' ');
    parts.push(`<polyline points="${pts1}" fill="none" stroke="#2563eb" stroke-width="2.2" stroke-linejoin="round" />`);
    parts.push(`<polyline points="${pts2}" fill="none" stroke="#ea580c" stroke-width="2.2" stroke-linejoin="round" />`);

    // Live playhead
    if (state.playProgressRatio !== null) {
      const px = padL + Math.max(0, Math.min(1, state.playProgressRatio)) * plotW;
      parts.push(`<line x1="${px.toFixed(1)}" y1="${padT}" x2="${px.toFixed(1)}" y2="${H - padB}" stroke="#dc2626" stroke-width="2" />`);
    }

    svg.innerHTML = parts.join('');
  }

  // --- Trajectory Management ---
  function renderTrajectoryTable() {
    const tbody = $('trajBody');
    const plan = buildExecutionPlan(state.trajectory);
    const outOfLimCount = state.trajectory.filter(pt => !isWithinMotorLimits(pt.theta1, pt.theta2)).length;

    if (state.trajectory.length === 0) {
      tbody.innerHTML = `<tr class="empty-row"><td colspan="7">La traiettoria è vuota. Premi <strong>+ Punto</strong>, disegna a mano libera, scegli una forma o scrivi un testo.</td></tr>`;
      $('trajStats').textContent = 'Modifica un valore direttamente in tabella per ricalcolare. Clicca su GIÙ / SU per cambiare il pennarello.';
    } else {
      tbody.innerHTML = state.trajectory.map((pt, idx) => {
        const limWarn = !isWithinMotorLimits(pt.theta1, pt.theta2);
        return `
          <tr draggable="true" data-idx="${idx}" class="${idx === state.activeRow ? 'active-row' : ''}">
            <td class="drag-idx" title="${limWarn ? 'Attenzione: oltre limiti motore Min/Max' : 'Trascina per riordinare'}">⋮⋮ ${idx + 1}${limWarn ? ' ⚠' : ''}</td>
            <td><input class="cell-input" data-field="xT" data-idx="${idx}" type="number" step="0.1" value="${pt.xT.toFixed(2)}" /></td>
            <td><input class="cell-input" data-field="yT" data-idx="${idx}" type="number" step="0.1" value="${pt.yT.toFixed(2)}" /></td>
            <td><input class="cell-input" data-field="theta1" data-idx="${idx}" type="number" step="0.5" value="${pt.theta1.toFixed(1)}" /></td>
            <td><input class="cell-input" data-field="theta2" data-idx="${idx}" type="number" step="0.5" value="${pt.theta2.toFixed(1)}" /></td>
            <td>
              <button type="button" class="pen-badge ${pt.pen ? 'down' : 'up'}" data-toggle-pen="${idx}">
                ${pt.pen ? 'GIÙ' : 'SU'}
              </button>
            </td>
            <td><button type="button" class="row-del" data-del="${idx}" title="Elimina punto">&times;</button></td>
          </tr>
        `;
      }).join('');

      const extra = state.config.linearInterp
        ? ` · Con linee dritte: ${plan.length} micro-passi.`
        : '';
      const warnTxt = outOfLimCount > 0
        ? ` ⚠ ${outOfLimCount} punti oltre i limiti Min/Max dei motori.`
        : '';
      $('trajStats').textContent = `${state.trajectory.length} punti in tabella${extra}${warnTxt}`;
    }

    renderAngleChart();
  }

  function addPointObject(xT, yT, theta1, theta2, pen) {
    state.trajectory.push({
      xT: Number(xT.toFixed(2)),
      yT: Number(yT.toFixed(2)),
      theta1: Number(theta1.toFixed(2)),
      theta2: Number(theta2.toFixed(2)),
      pen: pen ? 1 : 0
    });
    state.activeRow = state.trajectory.length - 1;
  }

  function addCurrentPointToTrajectory() {
    if (!state.reachable || state.theta1 === null) {
      alert('Il punto corrente è fuori dalla zona raggiungibile.');
      return;
    }
    addPointObject(state.xT, state.yT, state.theta1, state.theta2, state.penDown);
    renderTrajectoryTable();
    renderSvg();
  }

  /**
   * Calcola un centro comodo dentro la zona reale dei motori per posizionare forme e testi.
   */
  function getSweetSpotBox() {
    const lim = getMotorLimits();
    const t1Mid = Math.max(lim.t1.min + 20, Math.min(lim.t1.max - 20, 42));
    const t2Mid = Math.max(lim.t2.min + 15, Math.min(lim.t2.max - 15, 52));
    const fk = computeLocalKinematics({
      mode: 'diretta', L1: state.L1, L2: state.L2, theta1: t1Mid, theta2: t2Mid
    });
    const span = Math.min((state.rMax - state.rMin) * 0.24, 6.2);
    return { cx: fk.xT, cy: fk.yT, size: span };
  }

  function loadRawPointsIntoTrajectory(rawPts) {
    const built = [];
    let skipped = 0;
    const lim = getMotorLimits();
    let prevT1 = state.theta1 ?? 0;
    let prevT2 = state.theta2 ?? 0;
    for (const [x, y, pen] of rawPts) {
      const res = computeLocalKinematics({
        mode: 'inversa',
        L1: state.L1,
        L2: state.L2,
        xT: x,
        yT: y,
        elbow: state.config.autoElbow ? 'auto' : state.elbow,
        prevTheta1: prevT1,
        prevTheta2: prevT2,
        limits: lim
      });
      if (res.reachable) {
        prevT1 = res.theta1;
        prevT2 = res.theta2;
        built.push({ xT: res.xT, yT: res.yT, theta1: res.theta1, theta2: res.theta2, pen });
      } else {
        skipped++;
      }
    }
    if (built.length === 0) {
      alert('Tutti i punti sono fuori dalla zona raggiungibile. Clicca più all\'interno della zona azzurra o riduci l\'altezza.');
      return;
    }
    state.trajectory = built;
    state.activeRow = 0;
    applyPointToState(built[0]);
    renderTrajectoryTable();
    renderSvg();
    if (skipped > 0) {
      $('trajStats').textContent += ` · ⚠ ${skipped} punti tagliati perché fuori dal cerchio raggiungibile (sposta P più a sinistra o riduci Alt. cm).`;
    }
  }

  function loadPresetShape(shape) {
    const useP = $('chkStartFromP')?.checked && state.reachable;
    const box = getSweetSpotBox();
    const cx = useP ? state.xT : box.cx;
    const cy = useP ? state.yT : box.cy;
    const size = box.size;
    let rawPts = [];
    if (shape === 'square') {
      const h = size * 0.65;
      rawPts = [
        [cx - h, cy - h, 0],
        [cx + h, cy - h, 1],
        [cx + h, cy + h, 1],
        [cx - h, cy + h, 1],
        [cx - h, cy - h, 1]
      ];
    } else if (shape === 'triangle') {
      const h = size * 0.72;
      rawPts = [
        [cx - h, cy - h * 0.65, 0],
        [cx + h, cy - h * 0.65, 1],
        [cx, cy + h * 0.85, 1],
        [cx - h, cy - h * 0.65, 1]
      ];
    } else if (shape === 'circle') {
      const rad = size * 0.68;
      const N = 18;
      for (let i = 0; i <= N; i++) {
        const a = (i / N) * Math.PI * 2;
        rawPts.push([cx + rad * Math.cos(a), cy + rad * Math.sin(a), i === 0 ? 0 : 1]);
      }
    } else if (shape === 'letter') {
      const w = size * 0.65;
      const h = size * 0.82;
      rawPts = [
        [cx - w, cy - h, 0],
        [cx, cy + h, 1],
        [cx + w, cy - h, 1],
        [cx - w * 0.55, cy - h * 0.15, 0],
        [cx + w * 0.55, cy - h * 0.15, 1]
      ];
    }
    loadRawPointsIntoTrajectory(rawPts);
    const svgCard = $('armSvg').closest('.card');
    if (svgCard) svgCard.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
  }

  function generateTextTrajectory() {
    const txt = $('inputDrawText').value.trim();
    if (!txt) {
      $('inputDrawText').focus();
      return;
    }
    const charH = Math.max(1.5, Number($('inputTextHeight')?.value) || 4.5);
    const useStartP = $('chkStartFromP')?.checked && state.reachable;

    let rawPts;
    if (useStartP) {
      rawPts = window.StrokeFont.textToPointsFromStart(txt, state.xT, state.yT, charH);
    } else {
      const { cx, cy, size } = getSweetSpotBox();
      rawPts = window.StrokeFont.textToPoints(txt, cx, cy, size * 2.2, charH);
    }

    if (!rawPts.length) {
      alert('Usa lettere A-Z, numeri 0-9 o simboli (- ! . +).');
      return;
    }
    loadRawPointsIntoTrajectory(rawPts);
    const svgCard = $('armSvg').closest('.card');
    if (svgCard) svgCard.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
  }

  function applyPointToState(pt) {
    state.theta1 = pt.theta1;
    state.theta2 = pt.theta2;
    state.xT = pt.xT;
    state.yT = pt.yT;
    state.penDown = Boolean(pt.pen);
    const fk = computeLocalKinematics({
      mode: 'diretta', L1: state.L1, L2: state.L2, theta1: pt.theta1, theta2: pt.theta2
    });
    state.x1 = fk.x1;
    state.y1 = fk.y1;
    state.r = fk.r;
    state.phiDeg = fk.phiDeg;
    state.phiRad = fk.phiRad;
    state.reachable = true;
    syncInputsFromState();
    renderResults(fk);
  }

  // --- Playback & Emergency STOP ---
  function setPlayButtonsState(isPlaying) {
    ['btnPlay', 'btnPlayTop'].forEach(id => {
      const btn = $(id);
      if (!btn) return;
      btn.textContent = isPlaying ? 'Stop' : 'Play';
      btn.classList.toggle('btn-danger', isPlaying);
      btn.classList.toggle('btn-success', !isPlaying);
    });
  }

  function stopPlaybackUI() {
    state.playing = false;
    state.playProgressRatio = null;
    setPlayButtonsState(false);
    renderAngleChart();
  }

  function scrollRowInsideTableOnly(rowEl) {
    if (!rowEl) return;
    const wrap = rowEl.closest('.table-wrap');
    if (!wrap) return;
    const top = rowEl.offsetTop;
    const bottom = top + rowEl.offsetHeight;
    if (top < wrap.scrollTop + 32) {
      wrap.scrollTop = Math.max(0, top - 34);
    } else if (bottom > wrap.scrollTop + wrap.clientHeight) {
      wrap.scrollTop = bottom - wrap.clientHeight;
    }
  }

  async function triggerEmergencyStop() {
    state.playAbort = true;
    if (state.animId) {
      cancelAnimationFrame(state.animId);
      state.animId = null;
    }
    state.penDown = false;
    updatePenUI();
    stopPlaybackUI();
    renderSvg();

    logSerial('⛔ STOP DI EMERGENZA ATTIVATO! Movimento interrotto e penna alzata.', 'log-err');
    if (state.serial.connected && state.serial.writer) {
      try {
        // Invia carattere immediato '!' (interrompe anche a metà passo su Arduino) + STOP
        await state.serial.writer.write('!\nSTOP\n');
        state.serial.waiters.forEach(w => w.resolve('STOP'));
        state.serial.waiters = [];
      } catch (err) {
        logSerial(`Errore invio STOP: ${err.message}`, 'log-err');
      }
    }
  }

  async function togglePlayback() {
    if (state.playing) {
      state.playAbort = true;
      stopPlaybackUI();
      return;
    }

    if (state.trajectory.length === 0) {
      alert('Aggiungi almeno un punto, disegna a mano libera o genera una forma prima di premere Play.');
      return;
    }

    const plan = buildExecutionPlan(state.trajectory);
    const totalDur = Math.max(1, plan.slice(1).reduce((s, p) => s + (p.durMs || 400), 0));

    state.playing = true;
    state.playAbort = false;
    state.playProgressRatio = 0;
    setPlayButtonsState(true);

    let prevT1 = state.theta1 ?? 0;
    let prevT2 = state.theta2 ?? 0;
    let elapsedDur = 0;

    for (let i = 0; i < plan.length; i++) {
      if (state.playAbort) break;
      const step = plan[i];
      if (state.activeRow !== step.sourceIdx) {
        state.activeRow = step.sourceIdx;
        renderTrajectoryTable();
        const activeTr = $('trajBody').querySelector(`tr[data-idx="${step.sourceIdx}"]`);
        scrollRowInsideTableOnly(activeTr);
      }

      state.penDown = Boolean(step.pen);
      updatePenUI();

      const stepDur = step.durMs || state.config.stepMs;
      const baseElapsed = elapsedDur;
      const tasks = [
        animateArmBetween(prevT1, prevT2, step.theta1, step.theta2, stepDur, p => {
          if (i > 0) {
            state.playProgressRatio = (baseElapsed + p * stepDur) / totalDur;
            renderAngleChart();
          }
        })
      ];

      if (state.serial.connected) {
        tasks.push(
          sendMoveCommand(step.theta1, step.theta2, Boolean(step.pen), state.config.syncMove, stepDur, true)
        );
      }

      await Promise.all(tasks);
      if (state.playAbort) break;

      if (i > 0) elapsedDur += stepDur;
      applyPointToState(step);
      renderSvg();
      prevT1 = step.theta1;
      prevT2 = step.theta2;

      if (!step.subdivided) await sleep(60);
    }

    state.playAbort = false;
    stopPlaybackUI();
  }

  function sleep(ms) {
    return new Promise(r => setTimeout(r, ms));
  }

  // --- Excel Save / Open ---
  function saveTrajectoryExcel() {
    if (typeof XLSX === 'undefined') {
      alert('Libreria Excel non caricata.');
      return;
    }
    if (state.trajectory.length === 0) {
      alert('La traiettoria è vuota.');
      return;
    }
    const rows = state.trajectory.map((pt, i) => ({
      Indice: i + 1,
      XT_cm: pt.xT,
      YT_cm: pt.yT,
      Theta1_deg: pt.theta1,
      Theta2_deg: pt.theta2,
      Penna: pt.pen ? 'GIU' : 'SU'
    }));
    const ws = XLSX.utils.json_to_sheet(rows);
    const wb = XLSX.utils.book_new();
    XLSX.utils.book_append_sheet(wb, ws, 'Traiettoria');
    XLSX.writeFile(wb, 'traiettoria_braccio_2dof_penna.xlsx');
  }

  async function openTrajectoryExcel(file) {
    if (typeof XLSX === 'undefined') {
      alert('Libreria Excel non caricata.');
      return;
    }
    try {
      const buf = await file.arrayBuffer();
      const wb = XLSX.read(buf, { type: 'array' });
      const ws = wb.Sheets[wb.SheetNames[0]];
      const rows = XLSX.utils.sheet_to_json(ws);
      const parsed = [];

      for (const row of rows) {
        const xVal = row.XT_cm ?? row.XT ?? row.xT ?? row.X;
        const yVal = row.YT_cm ?? row.YT ?? row.yT ?? row.Y;
        const t1Val = row.Theta1_deg ?? row.theta1 ?? row['θ1'] ?? row.T1;
        const t2Val = row.Theta2_deg ?? row.theta2 ?? row['θ2'] ?? row.T2;
        const penRaw = row.Penna ?? row.penna ?? row.Pen ?? row.Z ?? 'GIU';
        const pen = (String(penRaw).trim().toUpperCase() === 'SU' || String(penRaw).trim() === '0' || penRaw === false) ? 0 : 1;

        let res = null;
        if (xVal !== undefined && yVal !== undefined && Number.isFinite(Number(xVal)) && Number.isFinite(Number(yVal))) {
          const prev = parsed[parsed.length - 1];
          res = computeLocalKinematics({
            mode: 'inversa',
            L1: state.L1,
            L2: state.L2,
            xT: Number(xVal),
            yT: Number(yVal),
            elbow: state.config.autoElbow ? 'auto' : state.elbow,
            prevTheta1: prev ? prev.theta1 : (state.theta1 ?? 0),
            prevTheta2: prev ? prev.theta2 : (state.theta2 ?? 0),
            limits: getMotorLimits()
          });
        } else if (t1Val !== undefined && t2Val !== undefined) {
          res = computeLocalKinematics({ mode: 'diretta', L1: state.L1, L2: state.L2, theta1: Number(t1Val), theta2: Number(t2Val) });
        }
        if (res && res.reachable) {
          parsed.push({ xT: res.xT, yT: res.yT, theta1: res.theta1, theta2: res.theta2, pen });
        }
      }

      if (parsed.length === 0) {
        alert('Nessun punto valido trovato nel file Excel.');
        return;
      }

      state.trajectory = parsed;
      state.activeRow = 0;
      applyPointToState(parsed[0]);
      renderTrajectoryTable();
      renderSvg();
    } catch (err) {
      alert(`Errore apertura file: ${err.message}`);
    }
  }

  // --- Arduino Config UI ---
  function loadConfigIntoUI() {
    const c = state.config;
    $('selectMotorType').value = c.motorType;
    $('chkSyncMove').checked = c.syncMove;
    $('chkAutoElbow').checked = c.autoElbow;
    $('chkLinearInterp').checked = c.linearInterp;
    $('inputLinearStep').value = c.linearStepCm;
    $('chkShowMotorZone').checked = c.showMotorZone;
    $('sliderStepMs').value = c.stepMs;
    $('lblStepMs').textContent = `${c.stepMs} ms`;

    $('pinServo1').value = c.pins.servo1;
    $('pinServo2').value = c.pins.servo2;
    $('pinServoPen').value = c.pins.servoPen;
    $('pinStep1').value = c.pins.step1;
    $('pinDir1').value = c.pins.dir1;
    $('pinStep2').value = c.pins.step2;
    $('pinDir2').value = c.pins.dir2;
    $('pinStepPen').value = c.pins.stepPen;
    $('pinDirPen').value = c.pins.dirPen;
    $('stepperStepsPerRev').value = c.stepsPerRev;

    $('calZero1').value = c.cal.a1.zero;
    $('calOffset1').value = c.cal.a1.offset;
    $('calScale1').value = c.cal.a1.scale;
    $('calInv1').checked = c.cal.a1.invert;
    $('calMin1').value = c.cal.a1.min;
    $('calMax1').value = c.cal.a1.max;

    $('calZero2').value = c.cal.a2.zero;
    $('calOffset2').value = c.cal.a2.offset;
    $('calScale2').value = c.cal.a2.scale;
    $('calInv2').checked = c.cal.a2.invert;
    $('calMin2').value = c.cal.a2.min;
    $('calMax2').value = c.cal.a2.max;

    $('calPenUp').value = c.cal.penUp;
    $('calPenDown').value = c.cal.penDown;
    $('calPenDelay').value = c.cal.penDelay;

    updateMotorTypeVisibility();
    updateMotorLimitsSummary();
    updatePenUI();
  }

  function readConfigFromUI() {
    const c = state.config;
    c.motorType = $('selectMotorType').value;
    c.syncMove = $('chkSyncMove').checked;
    c.autoElbow = $('chkAutoElbow').checked;
    c.linearInterp = $('chkLinearInterp').checked;
    c.linearStepCm = Math.max(0.2, Number($('inputLinearStep').value) || 0.6);
    c.showMotorZone = $('chkShowMotorZone').checked;
    c.stepMs = Number($('sliderStepMs').value) || 650;

    c.pins.servo1 = Number($('pinServo1').value) || 9;
    c.pins.servo2 = Number($('pinServo2').value) || 10;
    c.pins.servoPen = Number($('pinServoPen').value) || 11;
    c.pins.step1 = Number($('pinStep1').value) || 2;
    c.pins.dir1 = Number($('pinDir1').value) || 5;
    c.pins.step2 = Number($('pinStep2').value) || 3;
    c.pins.dir2 = Number($('pinDir2').value) || 6;
    c.pins.stepPen = Number($('pinStepPen').value) || 4;
    c.pins.dirPen = Number($('pinDirPen').value) || 7;
    c.stepsPerRev = Number($('stepperStepsPerRev').value) || 200;

    c.cal.a1.zero = Number($('calZero1').value) || 0;
    c.cal.a1.offset = Number($('calOffset1').value) || 0;
    c.cal.a1.scale = Number($('calScale1').value) || 1;
    c.cal.a1.invert = $('calInv1').checked;
    c.cal.a1.min = Number($('calMin1').value);
    c.cal.a1.max = Number($('calMax1').value);

    c.cal.a2.zero = Number($('calZero2').value) || 0;
    c.cal.a2.offset = Number($('calOffset2').value) || 0;
    c.cal.a2.scale = Number($('calScale2').value) || 1;
    c.cal.a2.invert = $('calInv2').checked;
    c.cal.a2.min = Number($('calMin2').value);
    c.cal.a2.max = Number($('calMax2').value);

    c.cal.penUp = Number($('calPenUp').value) || 0;
    c.cal.penDown = Number($('calPenDown').value) || 0;
    c.cal.penDelay = Number($('calPenDelay').value) || 0;

    saveConfig();
    updateMotorTypeVisibility();
    updateMotorLimitsSummary();
    updatePenUI();
    renderTrajectoryTable();
    renderSvg();
  }

  function updateMotorTypeVisibility() {
    const isStepper = state.config.motorType === 'stepper';
    $('pinsServoBox').classList.toggle('hidden', isStepper);
    $('pinsStepperBox').classList.toggle('hidden', !isStepper);
    $('lblPenUpVal').textContent = isStepper ? 'Penna SU (passi)' : 'Penna SU (°)';
    $('lblPenDownVal').textContent = isStepper ? 'Penna GIÙ (passi)' : 'Penna GIÙ (°)';
  }

  function updateMotorLimitsSummary() {
    const lim = getMotorLimits();
    $('motorLimitsSummary').innerHTML =
      `Escursione utile attuale (entro Min/Max motore): <strong>&theta;<sub>1</sub> &isin; [${lim.t1.min.toFixed(0)}°, ${lim.t1.max.toFixed(0)}°]</strong>, ` +
      `<strong>&theta;<sub>2</sub> &isin; [${lim.t2.min.toFixed(0)}°, ${lim.t2.max.toFixed(0)}°]</strong>. Salvato automaticamente nel browser.`;
  }

  // --- Calibration Wizard (Goniometer 2-Point Math) ---
  function computeWizardCalibration() {
    const axisKey = $('wizAxis').value;
    const axisCfg = state.config.cal[axisKey];
    const targetB = Number($('wizTargetB').value) || 60;
    const mA = Number($('wizMeasA').value);
    const mB = Number($('wizMeasB').value);

    if (!Number.isFinite(mA) || !Number.isFinite(mB) || Math.abs(mB - mA) < 1) {
      return { valid: false, message: 'Inserisci due misure reali diverse (differenza almeno 1°).' };
    }

    const k = targetB / (mB - mA);
    let newScale = axisCfg.scale * k;
    let newInvert = axisCfg.invert;
    let newOffset = axisCfg.offset - mA * newScale;

    if (newScale < 0) {
      // Il motore gira al contrario rispetto alla convenzione: inverti direzione
      newInvert = !axisCfg.invert;
      newScale = Math.abs(newScale);
      newOffset = -newOffset;
    }

    return {
      valid: true,
      axisKey,
      offset: Number(newOffset.toFixed(2)),
      scale: Number(newScale.toFixed(3)),
      invert: newInvert
    };
  }

  function updateWizardPreview() {
    $('wizTargetBLbl').textContent = $('wizTargetB').value || '60';
    const res = computeWizardCalibration();
    const box = $('wizPreviewBox');
    if (!res.valid) {
      box.innerHTML = `<span style="color:#b91c1c">${res.message}</span>`;
      $('btnWizApply').disabled = true;
    } else {
      const invTxt = res.invert ? ' · <strong>Direzione invertita</strong>' : '';
      box.innerHTML = `Nuova calibrazione calcolata per <strong>${res.axisKey === 'a1' ? 'Asse 1 (θ₁)' : 'Asse 2 (θ₂)'}</strong>: ` +
        `<strong>Offset = ${res.offset}°</strong> · <strong>Scala = ${res.scale}</strong>${invTxt}`;
      $('btnWizApply').disabled = false;
    }
  }

  async function sendWizardTestAngle(angleDeg) {
    const axisKey = $('wizAxis').value;
    const t1 = axisKey === 'a1' ? angleDeg : 0;
    const t2 = axisKey === 'a2' ? angleDeg : 0;
    state.mode = 'diretta';
    state.penDown = false;
    $('inputTheta1').value = t1;
    $('inputTheta2').value = t2;
    updateModeUI();
    await calculateAndRender({ animate: true });
    if (state.serial.connected) {
      await sendMoveCommand(t1, t2, false, true, 650, true);
    } else {
      logSerial(`Wizard test (${axisKey.toUpperCase()} → ${angleDeg}°): Arduino non connesso, mostrato nel simulatore.`, 'log-warn');
    }
  }

  // --- Web Serial API ---
  function logSerial(msg, cls = 'log-info') {
    const box = $('serialLog');
    const div = document.createElement('div');
    div.className = `log-line ${cls}`;
    const ts = new Date().toLocaleTimeString('it-IT', { hour12: false });
    div.textContent = `[${ts}] ${msg}`;
    box.appendChild(div);
    box.scrollTop = box.scrollHeight;
  }

  function updateSerialUI() {
    const conn = state.serial.connected;
    const badge = $('serialStatusBadge');
    badge.textContent = conn ? 'Arduino: Connesso (USB)' : 'Arduino: Disconnesso';
    badge.className = `status-dot ${conn ? 'status-connected' : 'status-disconnected'}`;

    $('btnHeaderConnect').textContent = conn ? 'Disconnetti USB' : 'Connetti USB';
    $('btnConnectUsb').textContent = conn ? 'Disconnetti Arduino' : 'Connetti Arduino (USB)';
    $('btnSendCal').disabled = !conn;
    $('btnSaveEeprom').disabled = !conn;
    $('btnTestPen').disabled = !conn;
  }

  async function toggleSerialConnection() {
    if (state.serial.connected) {
      await disconnectSerial();
      return;
    }

    if (!('serial' in navigator)) {
      logSerial('Web Serial non supportato da questo browser. Usa Google Chrome o Microsoft Edge su PC.', 'log-err');
      alert('La connessione USB diretta richiede Google Chrome o Microsoft Edge su PC (in HTTPS o localhost).');
      return;
    }

    try {
      const port = await navigator.serial.requestPort();
      await port.open({ baudRate: 115200 });

      const encoder = new TextEncoderStream();
      encoder.readable.pipeTo(port.writable);
      const writer = encoder.writable.getWriter();

      const decoder = new TextDecoderStream();
      port.readable.pipeTo(decoder.writable);
      const reader = decoder.readable.getReader();

      state.serial.port = port;
      state.serial.writer = writer;
      state.serial.reader = reader;
      state.serial.connected = true;
      updateSerialUI();
      logSerial('Porta USB aperta a 115200 baud. Attesa avvio Arduino...', 'log-info');

      readSerialLoop();
      await sleep(1900);
      if (state.serial.connected) {
        await sendCalibrationToArduino();
      }
    } catch (err) {
      logSerial(`Connessione annullata o fallita: ${err.message}`, 'log-err');
    }
  }

  async function disconnectSerial() {
    try {
      if (state.serial.reader) {
        await state.serial.reader.cancel();
        state.serial.reader.releaseLock();
      }
      if (state.serial.writer) {
        await state.serial.writer.close();
      }
      if (state.serial.port) {
        await state.serial.port.close();
      }
    } catch {
      // ignore disconnect errors
    } finally {
      state.serial.port = null;
      state.serial.writer = null;
      state.serial.reader = null;
      state.serial.connected = false;
      state.serial.waiters.forEach(w => w.resolve(null));
      state.serial.waiters = [];
      updateSerialUI();
      logSerial('Arduino disconnesso.', 'log-info');
    }
  }

  async function readSerialLoop() {
    try {
      while (state.serial.connected && state.serial.reader) {
        const { value, done } = await state.serial.reader.read();
        if (done) break;
        if (value) {
          state.serial.readBuffer += value;
          const lines = state.serial.readBuffer.split(/\r?\n/);
          state.serial.readBuffer = lines.pop() || '';
          for (const raw of lines) {
            const line = raw.trim();
            if (!line) continue;
            logSerial(`RX ← ${line}`, 'log-rx');
            if (line.startsWith('OK') || line.startsWith('PONG')) {
              const w = state.serial.waiters.shift();
              if (w) w.resolve(line);
            }
          }
        }
      }
    } catch (err) {
      if (state.serial.connected) {
        logSerial(`Connessione seriale interrotta: ${err.message}`, 'log-err');
        await disconnectSerial();
      }
    }
  }

  async function sendSerialLine(cmd, waitForOk = false, timeoutMs = 4000) {
    if (!state.serial.connected || !state.serial.writer) return;
    logSerial(`TX → ${cmd}`, 'log-tx');
    await state.serial.writer.write(`${cmd}\n`);

    if (!waitForOk) return;
    return new Promise(resolve => {
      const waiter = { resolve };
      state.serial.waiters.push(waiter);
      setTimeout(() => {
        const idx = state.serial.waiters.indexOf(waiter);
        if (idx >= 0) {
          state.serial.waiters.splice(idx, 1);
          resolve('TIMEOUT');
        }
      }, timeoutMs);
    });
  }

  async function sendMoveCommand(t1, t2, penDown, syncMove, durMs, waitForOk = false) {
    const cmd = `MOVE ${t1.toFixed(2)} ${t2.toFixed(2)} ${penDown ? 1 : 0} ${syncMove ? 1 : 0} ${Math.round(durMs)}`;
    return sendSerialLine(cmd, waitForOk, Math.max(3000, durMs + 2500));
  }

  async function sendCalibrationToArduino() {
    const c = state.config.cal;
    const cmd = [
      'CAL',
      c.a1.zero, c.a1.offset, c.a1.scale, c.a1.invert ? -1 : 1, c.a1.min, c.a1.max,
      c.a2.zero, c.a2.offset, c.a2.scale, c.a2.invert ? -1 : 1, c.a2.min, c.a2.max,
      c.penUp, c.penDown, c.penDelay
    ].join(' ');
    await sendSerialLine(cmd, true, 2500);
  }

  async function saveCalibrationEepromArduino() {
    await sendCalibrationToArduino();
    const reply = await sendSerialLine('SAVE_CAL', true, 2500);
    if (reply && reply.startsWith('OK')) {
      logSerial('Calibrazione salvata permanentemente nella EEPROM di Arduino Uno!', 'log-rx');
    }
  }

  // --- Arduino .ino Download & Preview ---
  function downloadTextFile(filename, text) {
    const blob = new Blob([text], { type: 'text/plain;charset=utf-8' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    URL.revokeObjectURL(url);
  }

  function openCodePreview(title, code) {
    state.lastPreviewCode = code;
    $('codeModalTitle').textContent = title;
    $('codePreview').textContent = code;
    $('codeModal').classList.remove('hidden');
  }

  function setSvgClickMode(mode) {
    state.clickAction = mode;
    $('btnClickMove').classList.toggle('active', mode === 'move');
    $('btnClickAdd').classList.toggle('active', mode === 'add');
    $('btnClickFreehand').classList.toggle('active', mode === 'freehand');
  }

  // --- Event Listeners ---
  function bindEvents() {
    // Emergency STOP button + ESC shortcut
    $('btnEmergencyStop').addEventListener('click', triggerEmergencyStop);
    window.addEventListener('keydown', e => {
      if (e.key === 'Escape' && (state.playing || state.serial.connected)) {
        triggerEmergencyStop();
      }
    });

    // Mode tabs
    $('tabDiretta').addEventListener('click', () => {
      state.mode = 'diretta';
      updateModeUI();
      calculateAndRender({ fastLocal: false });
    });
    $('tabInversa').addEventListener('click', () => {
      state.mode = 'inversa';
      updateModeUI();
      calculateAndRender({ fastLocal: false });
    });

    // Elbow buttons (selezionare manualmente disattiva la spunta Auto)
    $('btnElbowBasso').addEventListener('click', () => {
      state.config.autoElbow = false;
      $('chkAutoElbow').checked = false;
      saveConfig();
      state.elbow = 'basso';
      syncInputsFromState();
      calculateAndRender({ fastLocal: false, sendToArduino: true });
    });
    $('btnElbowAlto').addEventListener('click', () => {
      state.config.autoElbow = false;
      $('chkAutoElbow').checked = false;
      saveConfig();
      state.elbow = 'alto';
      syncInputsFromState();
      calculateAndRender({ fastLocal: false, sendToArduino: true });
    });

    // Pen toggle
    $('btnPenDown').addEventListener('click', () => {
      state.penDown = true;
      updatePenUI();
      renderSvg();
      if (state.serial.connected && $('chkLiveSync').checked) sendSerialLine('PEN 1');
    });
    $('btnPenUp').addEventListener('click', () => {
      state.penDown = false;
      updatePenUI();
      renderSvg();
      if (state.serial.connected && $('chkLiveSync').checked) sendSerialLine('PEN 0');
    });

    // Sliders & numeric inputs
    $('sliderTheta1').addEventListener('input', e => {
      $('inputTheta1').value = e.target.value;
      state.mode = 'diretta';
      updateModeUI();
      calculateAndRender({ fastLocal: true, sendToArduino: true });
    });
    $('sliderTheta2').addEventListener('input', e => {
      $('inputTheta2').value = e.target.value;
      state.mode = 'diretta';
      updateModeUI();
      calculateAndRender({ fastLocal: true, sendToArduino: true });
    });
    $('inputTheta1').addEventListener('change', () => calculateAndRender({ sendToArduino: true }));
    $('inputTheta2').addEventListener('change', () => calculateAndRender({ sendToArduino: true }));
    $('inputL1').addEventListener('change', () => { calculateAndRender(); renderAngleChart(); });
    $('inputL2').addEventListener('change', () => { calculateAndRender(); renderAngleChart(); });
    $('inputXT').addEventListener('change', () => calculateAndRender({ sendToArduino: true }));
    $('inputYT').addEventListener('change', () => calculateAndRender({ sendToArduino: true }));

    // Calculate & Home
    $('btnCalcola').addEventListener('click', () => calculateAndRender({ animate: true, sendToArduino: true }));
    $('btnHome').addEventListener('click', async () => {
      state.mode = 'diretta';
      state.penDown = false;
      $('inputTheta1').value = 0;
      $('inputTheta2').value = 0;
      updateModeUI();
      updatePenUI();
      await calculateAndRender({ animate: true });
      if (state.serial.connected) sendSerialLine('HOME');
    });

    // Movement options
    $('chkSyncMove').addEventListener('change', readConfigFromUI);
    $('chkAutoElbow').addEventListener('change', () => {
      readConfigFromUI();
      if (state.mode === 'inversa') calculateAndRender({ fastLocal: false, animate: true });
    });
    $('chkLinearInterp').addEventListener('change', readConfigFromUI);
    $('inputLinearStep').addEventListener('change', readConfigFromUI);
    $('chkShowMotorZone').addEventListener('change', readConfigFromUI);
    $('sliderStepMs').addEventListener('input', e => {
      $('lblStepMs').textContent = `${e.target.value} ms`;
      readConfigFromUI();
    });

    // SVG click / freehand modes
    $('btnClickMove').addEventListener('click', () => setSvgClickMode('move'));
    $('btnClickAdd').addEventListener('click', () => setSvgClickMode('add'));
    $('btnClickFreehand').addEventListener('click', () => setSvgClickMode('freehand'));

    const svg = $('armSvg');
    svg.addEventListener('pointerdown', async e => {
      const p = svgPointFromEvent(e);
      if (!p) return;

      if (state.clickAction === 'freehand') {
        const res = computeLocalKinematics({
          mode: 'inversa',
          L1: state.L1,
          L2: state.L2,
          xT: p.x,
          yT: p.y,
          elbow: state.config.autoElbow ? 'auto' : state.elbow,
          prevTheta1: state.theta1 ?? 0,
          prevTheta2: state.theta2 ?? 0,
          limits: getMotorLimits()
        });
        if (!res.reachable) return;
        state.drawingFreehand = true;
        state.lastFreehandPt = { x: res.xT, y: res.yT };
        svg.setPointerCapture(e.pointerId);
        // Primo punto del tratto a mano libera: penna SU per arrivare all'inizio del tratto
        addPointObject(res.xT, res.yT, res.theta1, res.theta2, 0);
        applyPointToState(state.trajectory[state.trajectory.length - 1]);
        renderTrajectoryTable();
        renderSvg();
        return;
      }

      // Click Sposta o + Punto
      state.mode = 'inversa';
      updateModeUI();
      $('inputXT').value = p.x.toFixed(2);
      $('inputYT').value = p.y.toFixed(2);
      await calculateAndRender({ fastLocal: false, animate: true, sendToArduino: true });
      if (state.clickAction === 'add' && state.reachable) {
        addCurrentPointToTrajectory();
      }
    });

    svg.addEventListener('pointermove', e => {
      const p = svgPointFromEvent(e);
      if (!p) return;
      const r = Math.hypot(p.x, p.y);
      const ok = r >= state.rMin && r <= state.rMax;
      const modeHint = state.clickAction === 'freehand' ? ' [Mano libera]' : '';
      $('hoverCoords').textContent = `X: ${p.x.toFixed(1)} · Y: ${p.y.toFixed(1)} cm${ok ? modeHint : ' (fuori zona)'}`;

      if (state.drawingFreehand && state.clickAction === 'freehand' && ok) {
        const dist = state.lastFreehandPt
          ? Math.hypot(p.x - state.lastFreehandPt.x, p.y - state.lastFreehandPt.y)
          : 999;
        if (dist >= 1.0) {
          const res = computeLocalKinematics({
            mode: 'inversa',
            L1: state.L1,
            L2: state.L2,
            xT: p.x,
            yT: p.y,
            elbow: state.config.autoElbow ? 'auto' : state.elbow,
            prevTheta1: state.theta1 ?? 0,
            prevTheta2: state.theta2 ?? 0,
            limits: getMotorLimits()
          });
          if (res.reachable) {
            state.lastFreehandPt = { x: res.xT, y: res.yT };
            addPointObject(res.xT, res.yT, res.theta1, res.theta2, 1);
            applyPointToState(state.trajectory[state.trajectory.length - 1]);
            renderTrajectoryTable();
            renderSvg();
          }
        }
      }
    });

    const endFreehand = () => {
      state.drawingFreehand = false;
      state.lastFreehandPt = null;
    };
    svg.addEventListener('pointerup', endFreehand);
    svg.addEventListener('pointercancel', endFreehand);
    svg.addEventListener('pointerleave', () => {
      if (!state.drawingFreehand) {
        $('hoverCoords').textContent = 'Passa o clicca sul piano';
      }
    });

    // Trajectory controls
    $('btnAddPoint').addEventListener('click', addCurrentPointToTrajectory);
    $('btnPlay').addEventListener('click', togglePlayback);
    $('btnPlayTop').addEventListener('click', togglePlayback);
    $('btnSaveExcel').addEventListener('click', saveTrajectoryExcel);
    $('btnOpenExcel').addEventListener('click', () => $('fileExcelInput').click());
    $('fileExcelInput').addEventListener('change', e => {
      if (e.target.files?.[0]) {
        openTrajectoryExcel(e.target.files[0]);
        e.target.value = '';
      }
    });
    $('btnClearTraj').addEventListener('click', () => {
      state.trajectory = [];
      state.activeRow = -1;
      renderTrajectoryTable();
      renderSvg();
    });

    document.querySelectorAll('.preset-btn').forEach(btn => {
      btn.addEventListener('click', () => loadPresetShape(btn.dataset.shape));
    });
    $('btnGenerateText').addEventListener('click', generateTextTrajectory);
    $('inputDrawText').addEventListener('keydown', e => {
      if (e.key === 'Enter') generateTextTrajectory();
    });

    // Table delegation
    const tbody = $('trajBody');
    tbody.addEventListener('click', e => {
      const delBtn = e.target.closest('[data-del]');
      if (delBtn) {
        const idx = Number(delBtn.dataset.del);
        state.trajectory.splice(idx, 1);
        state.activeRow = Math.min(state.activeRow, state.trajectory.length - 1);
        renderTrajectoryTable();
        renderSvg();
        return;
      }
      const penBtn = e.target.closest('[data-toggle-pen]');
      if (penBtn) {
        const idx = Number(penBtn.dataset.togglePen);
        state.trajectory[idx].pen = state.trajectory[idx].pen ? 0 : 1;
        renderTrajectoryTable();
        renderSvg();
        return;
      }
      const tr = e.target.closest('tr[data-idx]');
      if (tr && !e.target.matches('input')) {
        const idx = Number(tr.dataset.idx);
        state.activeRow = idx;
        applyPointToState(state.trajectory[idx]);
        renderTrajectoryTable();
        renderSvg();
      }
    });

    tbody.addEventListener('change', e => {
      if (!e.target.matches('input.cell-input')) return;
      const idx = Number(e.target.dataset.idx);
      const field = e.target.dataset.field;
      const val = Number(e.target.value);
      if (!Number.isFinite(val)) return;

      const pt = state.trajectory[idx];
      pt[field] = val;
      if (field === 'xT' || field === 'yT') {
        const prev = idx > 0 ? state.trajectory[idx - 1] : null;
        const res = computeLocalKinematics({
          mode: 'inversa',
          L1: state.L1,
          L2: state.L2,
          xT: pt.xT,
          yT: pt.yT,
          elbow: state.config.autoElbow ? 'auto' : state.elbow,
          prevTheta1: prev ? prev.theta1 : (state.theta1 ?? 0),
          prevTheta2: prev ? prev.theta2 : (state.theta2 ?? 0),
          limits: getMotorLimits()
        });
        if (res.reachable) {
          pt.theta1 = res.theta1;
          pt.theta2 = res.theta2;
        } else {
          alert('Coordinate fuori dalla zona raggiungibile.');
        }
      } else {
        const res = computeLocalKinematics({
          mode: 'diretta', L1: state.L1, L2: state.L2, theta1: pt.theta1, theta2: pt.theta2
        });
        pt.xT = res.xT;
        pt.yT = res.yT;
      }
      state.activeRow = idx;
      applyPointToState(pt);
      renderTrajectoryTable();
      renderSvg();
    });

    let dragFromIdx = null;
    tbody.addEventListener('dragstart', e => {
      const tr = e.target.closest('tr[data-idx]');
      if (!tr) return;
      dragFromIdx = Number(tr.dataset.idx);
      e.dataTransfer.effectAllowed = 'move';
    });
    tbody.addEventListener('dragover', e => e.preventDefault());
    tbody.addEventListener('drop', e => {
      e.preventDefault();
      const tr = e.target.closest('tr[data-idx]');
      if (!tr || dragFromIdx === null) return;
      const toIdx = Number(tr.dataset.idx);
      if (toIdx === dragFromIdx) return;
      const [moved] = state.trajectory.splice(dragFromIdx, 1);
      state.trajectory.splice(toIdx, 0, moved);
      state.activeRow = toIdx;
      dragFromIdx = null;
      renderTrajectoryTable();
      renderSvg();
    });

    // Quando cambi tipo di motori tra Servo (180°) e Stepper (360°), aggiorna i limiti di default
    $('selectMotorType').addEventListener('change', () => {
      const nextType = $('selectMotorType').value;
      if (nextType === 'stepper' && Number($('calMin1').value) === 0 && Number($('calMax1').value) === 180) {
        $('calZero1').value = 0; $('calMin1').value = -180; $('calMax1').value = 180;
        $('calZero2').value = 0; $('calMin2').value = -180; $('calMax2').value = 180;
      } else if (nextType === 'servo' && Number($('calMin1').value) === -180 && Number($('calMax1').value) === 180) {
        $('calZero1').value = 90; $('calMin1').value = 0; $('calMax1').value = 180;
        $('calZero2').value = 90; $('calMin2').value = 0; $('calMax2').value = 180;
      }
      readConfigFromUI();
    });

    // Arduino config inputs
    const calInputIds = [
      'pinServo1', 'pinServo2', 'pinServoPen',
      'pinStep1', 'pinDir1', 'pinStep2', 'pinDir2', 'pinStepPen', 'pinDirPen',
      'stepperStepsPerRev', 'calZero1', 'calOffset1', 'calScale1', 'calInv1',
      'calMin1', 'calMax1', 'calZero2', 'calOffset2', 'calScale2', 'calInv2',
      'calMin2', 'calMax2', 'calPenUp', 'calPenDown', 'calPenDelay'
    ];
    calInputIds.forEach(id => {
      $(id).addEventListener('change', readConfigFromUI);
      $(id).addEventListener('input', readConfigFromUI);
    });

    $('btnResetCal').addEventListener('click', () => {
      state.config = structuredClone(DEFAULT_CONFIG);
      saveConfig();
      loadConfigIntoUI();
      renderTrajectoryTable();
      renderSvg();
    });

    // Wizard modal
    const closeWizard = () => $('wizardModal').classList.add('hidden');
    $('btnOpenWizard').addEventListener('click', () => {
      updateWizardPreview();
      $('wizardModal').classList.remove('hidden');
    });
    $('btnCloseWizard').addEventListener('click', closeWizard);
    $('wizardBackdrop').addEventListener('click', closeWizard);
    ['wizAxis', 'wizTargetB', 'wizMeasA', 'wizMeasB'].forEach(id => {
      $(id).addEventListener('input', updateWizardPreview);
      $(id).addEventListener('change', updateWizardPreview);
    });
    $('btnWizSendA').addEventListener('click', () => sendWizardTestAngle(0));
    $('btnWizSendB').addEventListener('click', () => sendWizardTestAngle(Number($('wizTargetB').value) || 60));
    $('btnWizApply').addEventListener('click', async () => {
      const res = computeWizardCalibration();
      if (!res.valid) return;
      state.config.cal[res.axisKey].offset = res.offset;
      state.config.cal[res.axisKey].scale = res.scale;
      state.config.cal[res.axisKey].invert = res.invert;
      saveConfig();
      loadConfigIntoUI();
      renderTrajectoryTable();
      renderSvg();
      if (state.serial.connected) {
        await sendCalibrationToArduino();
      }
      logSerial(`Wizard applicato su ${res.axisKey.toUpperCase()}: Offset=${res.offset}°, Scala=${res.scale}`, 'log-info');
      closeWizard();
    });

    // Web Serial buttons
    $('btnHeaderConnect').addEventListener('click', toggleSerialConnection);
    $('btnConnectUsb').addEventListener('click', toggleSerialConnection);
    $('btnSendCal').addEventListener('click', sendCalibrationToArduino);
    $('btnSaveEeprom').addEventListener('click', saveCalibrationEepromArduino);
    $('btnTestPen').addEventListener('click', async () => {
      state.penDown = !state.penDown;
      updatePenUI();
      renderSvg();
      await sendSerialLine(state.penDown ? 'PEN 1' : 'PEN 0', true, 2000);
    });

    // Arduino .ino downloads & previews (stand-alone usa il piano interpolato!)
    $('btnDownloadFirmware').addEventListener('click', () => {
      readConfigFromUI();
      const code = window.ArduinoGenerator.generateArduinoSketch(state.config, state.trajectory, false);
      downloadTextFile('robotarm_2dof_usb_live.ino', code);
    });
    $('btnDownloadStandalone').addEventListener('click', () => {
      readConfigFromUI();
      const plan = buildExecutionPlan(state.trajectory);
      const code = window.ArduinoGenerator.generateArduinoSketch(state.config, plan, true);
      downloadTextFile('robotarm_2dof_standalone.ino', code);
    });
    $('btnPreviewFirmware').addEventListener('click', () => {
      readConfigFromUI();
      const code = window.ArduinoGenerator.generateArduinoSketch(state.config, state.trajectory, false);
      openCodePreview('Firmware USB Live (con EEPROM & STOP) — robotarm_2dof_usb_live.ino', code);
    });
    $('btnPreviewStandalone').addEventListener('click', () => {
      readConfigFromUI();
      const plan = buildExecutionPlan(state.trajectory);
      const code = window.ArduinoGenerator.generateArduinoSketch(state.config, plan, true);
      openCodePreview(`Sketch Stand-alone (${plan.length} passi in PROGMEM) — robotarm_2dof_standalone.ino`, code);
    });

    // Code modal controls
    const closeModal = () => $('codeModal').classList.add('hidden');
    $('btnCloseModal').addEventListener('click', closeModal);
    $('modalBackdrop').addEventListener('click', closeModal);
    $('btnCopyCode').addEventListener('click', async () => {
      try {
        await navigator.clipboard.writeText(state.lastPreviewCode);
        $('btnCopyCode').textContent = 'Copiato!';
        setTimeout(() => { $('btnCopyCode').textContent = 'Copia codice'; }, 1500);
      } catch {
        alert('Copia manuale: seleziona il testo dal riquadro.');
      }
    });
  }

  // --- Init ---
  document.addEventListener('DOMContentLoaded', () => {
    loadConfigIntoUI();
    updateModeUI();
    updatePenUI();
    updateSerialUI();
    renderTrajectoryTable();
    bindEvents();
    calculateAndRender({ fastLocal: false });
  });
})();
