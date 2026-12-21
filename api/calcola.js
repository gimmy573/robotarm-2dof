/**
 * Vercel Serverless Function: POST /api/calcola
 * Cinematica Diretta e Inversa per Braccio Robotico Planare 2 DOF (RR)
 *
 * Convenzioni:
 *  - theta1 (gradi): angolo di L1 rispetto all'asse +x (antiorario)
 *  - theta2 (gradi): angolo di L2 rispetto al prolungamento di L1 (antiorario)
 *  - Gomito basso: theta2 >= 0
 *  - Gomito alto:  theta2 <= 0
 */

function degToRad(deg) {
  return (deg * Math.PI) / 180;
}

function radToDeg(rad) {
  return (rad * 180) / Math.PI;
}

function normalizeAngleDeg(deg) {
  let a = ((deg + 180) % 360 + 360) % 360 - 180;
  if (Object.is(a, -0)) a = 0;
  return a;
}

function round(val, decimals = 4) {
  const factor = Math.pow(10, decimals);
  return Math.round(val * factor) / factor;
}

function computeKinematics(payload) {
  const mode = payload.mode === 'inversa' ? 'inversa' : 'diretta';
  const L1 = Number(payload.L1);
  const L2 = Number(payload.L2);

  if (!Number.isFinite(L1) || !Number.isFinite(L2) || L1 <= 0 || L2 <= 0) {
    return {
      ok: false,
      error: 'Le lunghezze L1 e L2 devono essere numeri positivi.'
    };
  }

  const rMin = Math.abs(L1 - L2);
  const rMax = L1 + L2;

  if (mode === 'diretta') {
    const theta1 = Number(payload.theta1);
    const theta2 = Number(payload.theta2);
    if (!Number.isFinite(theta1) || !Number.isFinite(theta2)) {
      return { ok: false, error: 'Angoli theta1 e theta2 non validi.' };
    }

    const t1 = degToRad(theta1);
    const t2 = degToRad(theta2);

    const x1 = L1 * Math.cos(t1);
    const y1 = L1 * Math.sin(t1);
    const xT = x1 + L2 * Math.cos(t1 + t2);
    const yT = y1 + L2 * Math.sin(t1 + t2);

    const r = Math.hypot(xT, yT);
    const phiRad = Math.atan2(yT, xT);
    const phiDeg = radToDeg(phiRad);

    return {
      ok: true,
      reachable: true,
      mode: 'diretta',
      message: 'Cinematica diretta calcolata',
      L1,
      L2,
      rMin: round(rMin, 3),
      rMax: round(rMax, 3),
      theta1: round(theta1, 2),
      theta2: round(theta2, 2),
      x1: round(x1, 3),
      y1: round(y1, 3),
      xT: round(xT, 3),
      yT: round(yT, 3),
      r: round(r, 3),
      phiDeg: round(phiDeg, 2),
      phiRad: round(phiRad, 4)
    };
  }

  // Cinematica Inversa (supporta 'basso', 'alto' e 'auto')
  const xT = Number(payload.xT);
  const yT = Number(payload.yT);
  const requestedElbow = payload.elbow === 'alto' ? 'alto' : (payload.elbow === 'auto' ? 'auto' : 'basso');

  if (!Number.isFinite(xT) || !Number.isFinite(yT)) {
    return { ok: false, error: 'Coordinate XT e YT non valide.' };
  }

  const r = Math.hypot(xT, yT);
  const phiRad = Math.atan2(yT, xT);
  const phiDeg = radToDeg(phiRad);
  const eps = 1e-6;

  if (r < rMin - eps || r > rMax + eps) {
    return {
      ok: true,
      reachable: false,
      mode: 'inversa',
      elbow: requestedElbow,
      message: `Punto fuori zona raggiungibile (${round(rMin, 2)} ≤ r ≤ ${round(rMax, 2)} cm)`,
      L1,
      L2,
      rMin: round(rMin, 3),
      rMax: round(rMax, 3),
      xT: round(xT, 3),
      yT: round(yT, 3),
      r: round(r, 3),
      phiDeg: round(phiDeg, 2),
      phiRad: round(phiRad, 4),
      theta1: null,
      theta2: null,
      x1: null,
      y1: null
    };
  }

  let cosT2 = (xT * xT + yT * yT - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  cosT2 = Math.max(-1, Math.min(1, cosT2));
  const sinMag = Math.sqrt(Math.max(0, 1 - cosT2 * cosT2));

  function solveForElbow(elbowKind) {
    const sinT2 = elbowKind === 'alto' ? -sinMag : sinMag;
    const t2Rad = Math.atan2(sinT2, cosT2);
    const k1 = L1 + L2 * cosT2;
    const k2 = L2 * sinT2;
    const t1Rad = Math.atan2(yT, xT) - Math.atan2(k2, k1);
    return {
      elbow: elbowKind,
      theta1: normalizeAngleDeg(radToDeg(t1Rad)),
      theta2: normalizeAngleDeg(radToDeg(t2Rad)),
      x1: L1 * Math.cos(t1Rad),
      y1: L1 * Math.sin(t1Rad)
    };
  }

  let chosen;
  if (requestedElbow === 'auto') {
    const sBasso = solveForElbow('basso');
    const sAlto = solveForElbow('alto');
    const prevT1 = Number.isFinite(Number(payload.prevTheta1)) ? Number(payload.prevTheta1) : 0;
    const prevT2 = Number.isFinite(Number(payload.prevTheta2)) ? Number(payload.prevTheta2) : 0;
    const lim = payload.limits || null;

    const violation = s => {
      if (!lim || !lim.t1 || !lim.t2) return 0;
      const v1 = Math.max(0, lim.t1.min - s.theta1, s.theta1 - lim.t1.max);
      const v2 = Math.max(0, lim.t2.min - s.theta2, s.theta2 - lim.t2.max);
      return v1 + v2;
    };
    const travel = s => Math.abs(s.theta1 - prevT1) + Math.abs(s.theta2 - prevT2);

    const vB = violation(sBasso);
    const vA = violation(sAlto);
    if (Math.abs(vB - vA) > 1e-4) {
      chosen = vB <= vA ? sBasso : sAlto;
    } else {
      chosen = travel(sBasso) <= travel(sAlto) ? sBasso : sAlto;
    }
  } else {
    chosen = solveForElbow(requestedElbow);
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
    L1,
    L2,
    rMin: round(rMin, 3),
    rMax: round(rMax, 3),
    theta1: round(chosen.theta1, 2),
    theta2: round(chosen.theta2, 2),
    x1: round(chosen.x1, 3),
    y1: round(chosen.y1, 3),
    xT: round(xT, 3),
    yT: round(yT, 3),
    r: round(r, 3),
    phiDeg: round(phiDeg, 2),
    phiRad: round(phiRad, 4)
  };
}

function handler(req, res) {
  res.setHeader('Access-Control-Allow-Origin', '*');
  res.setHeader('Access-Control-Allow-Methods', 'POST, OPTIONS');
  res.setHeader('Access-Control-Allow-Headers', 'Content-Type');

  if (req.method === 'OPTIONS') {
    res.status(204).end();
    return;
  }

  if (req.method !== 'POST') {
    res.status(405).json({ ok: false, error: 'Metodo non consentito. Usa POST.' });
    return;
  }

  let body = {};
  try {
    body = typeof req.body === 'string' ? JSON.parse(req.body || '{}') : (req.body || {});
  } catch {
    res.status(400).json({ ok: false, error: 'JSON non valido.' });
    return;
  }

  const result = computeKinematics(body);
  res.status(result.ok ? 200 : 400).json(result);
}

module.exports = handler;
module.exports.computeKinematics = computeKinematics;
