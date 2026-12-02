/* ============================================================
   Gravity Drain Tank engine. Pure functions, no DOM.
   Internal units: SI (m, m^3/s, m^2, s). Config and output use
   cm, L/min, cm^2, % (the display units), converted at the boundary.
   ============================================================ */
(function (root) {
'use strict';

const LPM = 1e-3 / 60;        // m^3/s per (L/min)
const DT = 0.05;              // integration step, s (fixed)
const STRIDE = 10;            // record every 10 steps -> 0.5 s samples
const clamp = (x, a, b) => (x < a ? a : x > b ? b : x);

const DEFAULTS = {
  process: 'gravity',   // 'gravity' (self-regulating) | 'integrating' (constant outflow)
  mode: 'closed',       // 'closed' | 'open'
  A: 100,               // tank cross-section, cm^2
  Cv: 1.0,              // outlet coefficient, (L/min)/sqrt(cm)
  Fmax: 12,             // inlet valve flow at 100 %, L/min
  H: 100,               // tank height, cm
  sp0: 50, sp1: 70, tSp: 20,       // setpoint (cm) and step time (s)
  Fd: 0, tD: 300,                  // extra inlet flow (L/min) and its start time (s)
  du: 10,                          // open-loop valve step, %
  ctrl: 'PI', Kc: 2, tauI: 60, tauD: 0,  // %/cm, s, s
  dMode: 'meas',                   // derivative on 'meas' or 'error'
  antiWindup: true,
  duration: 600,
  models: 'nl'                     // 'nl' | 'lin' | 'both' (display choice)
};
const mk = (c) => Object.assign({}, DEFAULTS, c || {});

/* ---------- process ---------- */
function toSI(cfg) {
  return {
    A: cfg.A * 1e-4,
    Cv: cfg.Cv * 10 * LPM,     // (L/min)/sqrt(cm) -> m^3/s / sqrt(m)
    Fmax: cfg.Fmax * LPM,
    H: cfg.H / 100,
    sp0: cfg.sp0 / 100
  };
}

function makePlant(cfgIn) {
  const cfg = mk(cfgIn);
  const p = toSI(cfg);
  const grav = cfg.process === 'gravity';
  const Fconst = p.Cv * Math.sqrt(p.sp0);
  const fout = (h) => (grav ? p.Cv * Math.sqrt(h > 0 ? h : 0) : Fconst);
  const deriv = (h, Fin) => (Fin - fout(h)) / p.A;
  function step(h, Fin, dt) {   // classical RK4, Fin held constant over the step
    const k1 = deriv(h, Fin);
    const k2 = deriv(h + 0.5 * dt * k1, Fin);
    const k3 = deriv(h + 0.5 * dt * k2, Fin);
    const k4 = deriv(h + dt * k3, Fin);
    return h + (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
  }
  return { cfg, p, grav, Fconst, fout, deriv, step };
}

/* Valve % that makes inlet flow equal outlet flow at level spCm with extra feed FdLpm. */
function holdU(cfgIn, spCm, FdLpm) {
  const cfg = mk(cfgIn);
  const Fout = cfg.process === 'gravity' ? cfg.Cv * Math.sqrt(spCm) : cfg.Cv * Math.sqrt(cfg.sp0);
  return (100 * (Fout - (FdLpm || 0))) / cfg.Fmax;
}

/* Linearization at level hCm: tau (s), K (cm per L/min), outlet flow (L/min). */
function opPoint(cfgIn, hCm) {
  const cfg = mk(cfgIn);
  const p = toSI(cfg);
  const hm = hCm / 100;
  const F = (cfg.process === 'gravity' ? cfg.Cv * Math.sqrt(hCm) : cfg.Cv * Math.sqrt(cfg.sp0));
  if (cfg.process !== 'gravity') {
    return { F, tau: Infinity, K: Infinity, Kint: (LPM / p.A) * 100 };  // Kint: cm/s per L/min
  }
  const tau = (2 * p.A * Math.sqrt(hm)) / p.Cv;
  const K = ((2 * Math.sqrt(hm)) / p.Cv) * 100 * LPM;
  return { F, tau, K };
}

/* ---------- controller ---------- */
function pidStep(c, s, spCm, pvCm, dt) {
  const e = spCm - pvCm;
  const P = c.Kc * e;
  let D = 0;
  if (c.ctrl === 'PID' && c.tauD > 0) {
    D = c.dMode === 'meas'
      ? -c.Kc * c.tauD * ((pvCm - s.pvPrev) / dt)
      : c.Kc * c.tauD * ((e - s.ePrev) / dt);
  }
  const useI = (c.ctrl === 'PI' || c.ctrl === 'PID') && c.tauI > 0;
  let I = s.I;
  if (useI) I = s.I + ((c.Kc / c.tauI) * e * dt);
  let uu = c.bias + P + I + D;
  let aw = false;
  if (c.antiWindup && useI && ((uu > 100 && e > 0) || (uu < 0 && e < 0))) {
    I = s.I;                 // conditional integration: freeze integral while saturated
    aw = true;
    uu = c.bias + P + I + D;
  }
  const sat = uu > 100 ? 1 : uu < 0 ? -1 : 0;
  s.I = I; s.pvPrev = pvCm; s.ePrev = e;
  return { u: clamp(uu, 0, 100), P, I, D, sat, aw };
}

/* ---------- simulation ---------- */
function simulate(userCfg, opts) {
  const cfg = mk(userCfg);
  opts = opts || {};
  const stride = opts.stride || STRIDE;
  const plant = makePlant(cfg);
  const p = plant.p;
  const open = cfg.mode === 'open';
  const N = Math.round(cfg.duration / DT);
  const u0 = clamp(holdU(cfg, cfg.sp0, 0), 0, 100);
  const ctrlCfg = { ctrl: cfg.ctrl, Kc: cfg.Kc, tauI: cfg.tauI, tauD: cfg.tauD,
                    dMode: cfg.dMode, antiWindup: cfg.antiWindup, bias: u0 };

  // linearized model about the INITIAL operating point (it does not move when SP moves)
  const grav = cfg.process === 'gravity';
  const Fs = p.Cv * Math.sqrt(p.sp0);
  const klin = grav ? p.Cv / (2 * Math.sqrt(p.sp0)) : 0;
  const dlin = (d, Fin) => (Fin - Fs - klin * d) / p.A;
  const stepLin = (d, Fin, dt) => {
    const k1 = dlin(d, Fin), k2 = dlin(d + 0.5 * dt * k1, Fin);
    const k3 = dlin(d + 0.5 * dt * k2, Fin), k4 = dlin(d + dt * k3, Fin);
    return d + (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
  };

  const keys = ['t', 'sp', 'pv', 'pvLin', 'u', 'uLin', 'fin', 'fout', 'net', 'dhdt',
                'P', 'I', 'D', 'sat', 'aw', 'ovf', 'empty'];
  const d = {};
  keys.forEach((k) => { d[k] = []; });
  let h = p.sp0, dl = 0;
  const cs = { I: 0, pvPrev: cfg.sp0, ePrev: 0 };
  const cl = { I: 0, pvPrev: cfg.sp0, ePrev: 0 };
  let satSteps = 0, ovfSteps = 0, emptySteps = 0;

  for (let i = 0; i <= N; i++) {
    const t = i * DT;
    const sp = t >= cfg.tSp ? cfg.sp1 : cfg.sp0;
    const Fd = (t >= cfg.tD ? cfg.Fd : 0) * LPM;
    let ctl, u;
    if (open) {
      u = clamp(u0 + (t >= cfg.tSp ? cfg.du : 0), 0, 100);
      ctl = { P: 0, I: 0, D: 0, sat: (u <= 0 ? -1 : u >= 100 ? 1 : 0), aw: false };
    } else {
      ctl = pidStep(ctrlCfg, cs, sp, h * 100, DT);
      u = ctl.u;
    }
    const Fin = Math.max(0, (p.Fmax * u) / 100 + Fd);
    let Fout = plant.fout(h);
    const empty = h <= 1e-12 && Fin <= Fout;
    if (empty) Fout = Fin;
    const ovf = h >= p.H - 1e-12 && Fin > Fout;

    // linearized run, own controller instance, same disturbance
    let ul;
    if (open) ul = u;
    else ul = pidStep(ctrlCfg, cl, sp, (p.sp0 + dl) * 100, DT).u;
    const FinL = Math.max(0, (p.Fmax * ul) / 100 + Fd);

    if (i % stride === 0) {
      d.t.push(t); d.sp.push(sp); d.pv.push(h * 100); d.pvLin.push((p.sp0 + dl) * 100);
      d.u.push(u); d.uLin.push(ul);
      d.fin.push(Fin / LPM); d.fout.push(Fout / LPM); d.net.push((Fin - Fout) / LPM);
      d.dhdt.push(((Fin - Fout) / p.A) * 100);
      d.P.push(ctl.P); d.I.push(ctl.I); d.D.push(ctl.D);
      d.sat.push(ctl.sat); d.aw.push(ctl.aw ? 1 : 0); d.ovf.push(ovf ? 1 : 0); d.empty.push(empty ? 1 : 0);
    }
    if (i === N) break;
    if (ctl.sat !== 0) satSteps++;
    if (ovf) ovfSteps++;
    if (empty) emptySteps++;
    h = clamp(plant.step(h, Fin, DT), 0, p.H);
    dl = stepLin(dl, FinL, DT);
  }
  d.dtRec = DT * stride;
  d.cfg = cfg;
  d.u0 = u0;
  d.spUsed = !open;
  d.satTime = satSteps * DT;
  d.ovfTime = ovfSteps * DT;
  d.emptyTime = emptySteps * DT;
  d.m = analyze(d, cfg);
  return d;
}

/* ---------- metrics ---------- */
function idxAt(d, t) { return clamp(Math.round(t / d.dtRec), 0, d.t.length - 1); }
function lastInside(arr, i0, i1) { let s = 0; for (let k = i0; k <= i1; k++) s += arr[k]; return s / (i1 - i0 + 1); }

function analyze(d, cfg) {
  const n = d.t.length, last = n - 1;
  const m = { open: cfg.mode === 'open' };
  const tailN = Math.max(1, Math.round(5 / d.dtRec));
  const pvEnd = lastInside(d.pv, last - tailN + 1, last);
  m.pvEnd = pvEnd;

  const events = [];
  const S = cfg.sp1 - cfg.sp0;
  if (!m.open && Math.abs(S) > 0.05) events.push({ type: 'sp', t: cfg.tSp });
  if (m.open && Math.abs(cfg.du) > 0.01) events.push({ type: 'valve', t: cfg.tSp });
  if (Math.abs(cfg.Fd) > 0.01) events.push({ type: 'dist', t: cfg.tD });
  events.sort((a, b) => a.t - b.t);
  events.forEach((ev, k) => { ev.tEnd = k + 1 < events.length ? events[k + 1].t : cfg.duration; });
  m.events = events;
  m.t0 = events.length ? events[0].t : 0;

  if (m.open) {
    const ev = events[0];
    if (ev) {
      const i0 = idxAt(d, ev.t), i1 = idxAt(d, ev.tEnd);
      const pv0 = d.pv[Math.max(0, i0 - 1)];
      const pvF = lastInside(d.pv, Math.max(i0, i1 - tailN + 1), i1);
      m.dh = pvF - pv0;
      const F0 = d.fin[Math.max(0, i0 - 1)];
      const F1 = lastInside(d.fin, Math.max(i0, i1 - tailN + 1), i1);
      m.dF = F1 - F0;
      m.Kmeas = Math.abs(m.dF) > 1e-9 ? m.dh / m.dF : null;
      const target = pv0 + 0.632 * m.dh;
      m.t63 = null;
      if (Math.abs(m.dh) > 0.2) {
        for (let k = i0; k <= i1; k++) {
          if ((m.dh > 0 && d.pv[k] >= target) || (m.dh < 0 && d.pv[k] <= target)) { m.t63 = d.t[k] - ev.t; break; }
        }
      }
      m.rate = (d.dhdt[Math.min(last, i0 + Math.round(10 / d.dtRec))]);
    }
  } else {
    // setpoint-step metrics, within the window up to the next event
    const evSp = events.find((e) => e.type === 'sp');
    if (evSp) {
      const i0 = idxAt(d, evSp.t), i1 = idxAt(d, evSp.tEnd);
      const sgn = S > 0 ? 1 : -1, aS = Math.abs(S);
      let ov = 0;
      for (let k = i0; k <= i1; k++) ov = Math.max(ov, sgn * (d.pv[k] - cfg.sp1));
      m.overshoot = (ov / aS) * 100;
      const lo = cfg.sp0 + 0.1 * S, hi = cfg.sp0 + 0.9 * S;
      let tLo = null, tHi = null;
      for (let k = i0; k <= i1; k++) {
        if (tLo === null && sgn * (d.pv[k] - lo) >= 0) tLo = d.t[k];
        if (tHi === null && sgn * (d.pv[k] - hi) >= 0) { tHi = d.t[k]; break; }
      }
      m.rise = tLo !== null && tHi !== null ? tHi - tLo : null;
      const band = Math.max(0.02 * aS, 0.2);
      m.band = band;
      let lastOut = -1;
      for (let k = i0; k <= i1; k++) if (Math.abs(d.pv[k] - cfg.sp1) > band) lastOut = k;
      m.settle = lastOut === i1 ? null : (lastOut < 0 ? 0 : d.t[lastOut] - evSp.t);
      m.spWindow = [evSp.t, evSp.tEnd];
      m.osc = oscillation(d, i0, i1, cfg.sp1, band);
    }
    const evD = events.find((e) => e.type === 'dist');
    if (evD) {
      const i0 = idxAt(d, evD.t), i1 = idxAt(d, evD.tEnd);
      const ref = evD.t >= cfg.tSp ? cfg.sp1 : cfg.sp0;
      let pk = 0;
      for (let k = i0; k <= i1; k++) pk = Math.max(pk, Math.abs(d.pv[k] - ref));
      m.peakDev = pk;
      let lastOut = -1;
      for (let k = i0; k <= i1; k++) if (Math.abs(d.pv[k] - ref) > 0.5) lastOut = k;
      m.recover = lastOut === i1 ? null : (lastOut < 0 ? 0 : d.t[lastOut] - evD.t);
      if (!evSp) m.osc = oscillation(d, i0, i1, ref, 0.5);
    }
    m.offset = d.sp[last] - pvEnd;          // SP - PV at the end of the run
    // integral error criteria over the whole run
    let iae = 0, ise = 0, itae = 0;
    for (let k = 1; k < n; k++) {
      const e0 = d.sp[k - 1] - d.pv[k - 1], e1 = d.sp[k] - d.pv[k];
      iae += 0.5 * (Math.abs(e0) + Math.abs(e1)) * d.dtRec;
      ise += 0.5 * (e0 * e0 + e1 * e1) * d.dtRec;
      itae += 0.5 * (Math.max(0, d.t[k - 1] - m.t0) * Math.abs(e0) + Math.max(0, d.t[k] - m.t0) * Math.abs(e1)) * d.dtRec;
    }
    m.iae = iae; m.ise = ise; m.itae = itae;
  }
  m.satTime = d.satTime; m.ovfTime = d.ovfTime; m.emptyTime = d.emptyTime;
  let awT = 0; for (let k = 0; k < n; k++) awT += d.aw[k] * d.dtRec;
  m.awTime = awT;
  // max linearization error
  let me = 0;
  for (let k = 0; k < n; k++) me = Math.max(me, Math.abs(d.pv[k] - d.pvLin[k]));
  m.linErr = me;
  return m;
}

/* peaks of e = pv - ref that exceed the band and alternate in sign */
function oscillation(d, i0, i1, ref, band) {
  const peaks = [];
  for (let k = i0 + 1; k < i1; k++) {
    const a = d.pv[k - 1] - ref, b = d.pv[k] - ref, c = d.pv[k + 1] - ref;
    if ((b > a && b >= c) || (b < a && b <= c)) {
      if (Math.abs(b) > band && b !== a) {
        const s = Math.sign(b);
        if (!peaks.length || Math.sign(peaks[peaks.length - 1].v) !== s) peaks.push({ t: d.t[k], v: b });
        else if (Math.abs(b) > Math.abs(peaks[peaks.length - 1].v)) peaks[peaks.length - 1] = { t: d.t[k], v: b };
      }
    }
  }
  const out = { peaks: peaks.length };
  if (peaks.length >= 3) out.ratio = Math.abs(peaks[2].v) / Math.abs(peaks[0].v);
  out.sustained = peaks.length >= 3 && Math.abs(peaks[peaks.length - 1].v) >= 0.9 * Math.abs(peaks[0].v);
  out.oscillatory = peaks.length >= 3;
  return out;
}

/* ---------- predictions shown in the operating-point box ---------- */
function predictions(cfgIn) {
  const cfg = mk(cfgIn);
  const o0 = opPoint(cfg, cfg.sp0);
  const r = { Fs: o0.F, tau0: o0.tau, K0: o0.K, Kint: o0.Kint, u0: holdU(cfg, cfg.sp0, 0) };
  r.unsat0 = r.u0 < 0 || r.u0 > 100;
  if (cfg.mode === 'closed') {
    const FdEnd = Math.abs(cfg.Fd) > 0.01 ? cfg.Fd : 0;
    r.uHold = holdU(cfg, cfg.sp1, FdEnd);
    r.unreachable = r.uHold < 0 || r.uHold > 100;
    const o1 = opPoint(cfg, cfg.sp1);
    r.tau1 = o1.tau; r.K1 = o1.K;
  } else {
    const uF = clamp(r.u0 + cfg.du, 0, 100);
    const FinF = (cfg.Fmax * uF) / 100 + cfg.Fd;
    r.uF = uF; r.FinF = FinF;
    if (cfg.process === 'gravity') {
      const hs = Math.pow(FinF / cfg.Cv, 2);
      r.hFinal = Math.min(hs, cfg.H); r.overflow = hs > cfg.H;
      const o1 = opPoint(cfg, Math.max(0.1, r.hFinal));
      r.tau1 = o1.tau; r.K1 = o1.K;
    } else {
      r.rate = ((FinF - r.Fs) * LPM / (cfg.A * 1e-4)) * 100;  // cm/s
    }
  }
  return r;
}

/* ---------- diagnostics: only things the run can actually show ---------- */
const LABELS = { Kc: 'Kc', tauI: 'τI', tauD: 'τD', ctrl: 'controller', A: 'tank area', Cv: 'Cv',
  Fmax: 'valve Fmax', sp0: 'starting level', sp1: 'target level', tSp: 'step time', Fd: 'disturbance',
  tD: 'disturbance time', du: 'valve step', process: 'outlet model', mode: 'loop mode',
  dMode: 'derivative on', antiWindup: 'anti-windup', duration: 'duration' };
const SHOWV = (k, v) => (k === 'process' ? (v === 'gravity' ? 'gravity drain' : 'constant outflow')
  : k === 'mode' ? (v === 'open' ? 'open loop' : 'closed loop')
  : k === 'dMode' ? (v === 'meas' ? 'measurement' : 'error')
  : k === 'antiWindup' ? (v ? 'on' : 'off') : String(v));
function diffCfg(a, b) {
  const out = [];
  Object.keys(LABELS).forEach((k) => { if (a[k] !== b[k]) out.push({ key: k, label: LABELS[k], a: a[k], b: b[k], sa: SHOWV(k, a[k]), sb: SHOWV(k, b[k]) }); });
  return out;
}
const f1 = (x) => (Math.abs(x) >= 100 ? x.toFixed(0) : x.toFixed(1));

function diagnose(d, runA) {
  const cfg = d.cfg, m = d.m, out = [];
  const add = (kind, text) => out.push({ kind, text });
  if (m.open) {
    if (cfg.process === 'integrating' && (m.ovfTime > 0 || m.emptyTime > 0)) add('warn', 'No new equilibrium: with constant outflow the level keeps ramping until the tank ' + (m.ovfTime > 0 ? 'overflows.' : 'runs empty.'));
    else if (cfg.process === 'integrating') add('info', 'Level ramps at a constant rate set by the flow imbalance. There is no self-correction.');
    else if (m.t63 !== null) add('info', 'Level settled at a new value. It reached 63% of the change after ' + f1(m.t63) + ' s.');
    if (m.ovfTime > 0 && cfg.process === 'gravity') add('warn', 'Tank overflowed for ' + f1(m.ovfTime) + ' s.');
  } else {
    if (m.overshoot !== undefined) {
      if (m.overshoot > 2) add('warn', 'Overshoot detected: ' + f1(m.overshoot) + '% of the setpoint step.');
      else add('ok', 'No meaningful overshoot (' + f1(Math.max(0, m.overshoot)) + '%).');
    }
    if (m.osc && m.osc.oscillatory) {
      add('warn', (m.osc.sustained ? 'Sustained oscillation: ' : 'Oscillation before settling: ') + m.osc.peaks + ' peaks above the settling band' + (m.osc.ratio !== undefined ? ', third peak is ' + (m.osc.ratio * 100).toFixed(0) + '% of the first.' : '.'));
    } else if (m.osc && m.osc.peaks === 2) {
      add('info', 'Response overshoots, then slightly undershoots, then settles.');
    }
    if (m.satTime > 0) add('warn', 'Controller output was saturated (0% or 100%) for ' + f1(m.satTime) + ' s.');
    if (m.awTime > 0) add('info', 'Anti-windup held the integral for ' + f1(m.awTime) + ' s.');
    if (m.ovfTime > 0) add('warn', 'Tank overflowed for ' + f1(m.ovfTime) + ' s.');
    if (m.emptyTime > 0) add('warn', 'Tank ran empty for ' + f1(m.emptyTime) + ' s.');
    const hasI = (cfg.ctrl === 'PI' || cfg.ctrl === 'PID') && cfg.tauI > 0;
    if (m.events.length) {
      if (Math.abs(m.offset) > 0.5) add('warn', 'Steady-state offset: the level ended ' + f1(Math.abs(m.offset)) + ' cm ' + (m.offset > 0 ? 'below' : 'above') + ' the setpoint.');
      else if (hasI) add('ok', 'Integral action removed the offset (final error ' + Math.abs(m.offset).toFixed(2) + ' cm).');
      else add('ok', 'Final error is ' + Math.abs(m.offset).toFixed(2) + ' cm.');
    }
  }
  if (runA) {
    const a = runA.m, ch = diffCfg(runA.cfg, cfg);
    if (ch.length) {
      const names = ch.map((c) => c.label + ' ' + c.sa + ' → ' + c.sb).join(', ');
      const bits = [];
      if (!m.open) {
        if (a.overshoot !== undefined && m.overshoot !== undefined && Math.abs(a.overshoot - m.overshoot) > 1) bits.push('overshoot ' + f1(Math.max(0, a.overshoot)) + '% → ' + f1(Math.max(0, m.overshoot)) + '%');
        if (a.settle != null && m.settle != null && Math.abs(a.settle - m.settle) > 2) bits.push('settling time ' + f1(a.settle) + ' s → ' + f1(m.settle) + ' s' + (m.settle < a.settle ? ' (faster)' : ' (slower)'));
        if (a.offset !== undefined && Math.abs(a.offset - m.offset) > 0.5) bits.push('final offset ' + f1(Math.abs(a.offset)) + ' cm → ' + f1(Math.abs(m.offset)) + ' cm');
        if (a.iae !== undefined && Math.abs(a.iae - m.iae) / Math.max(1, a.iae) > 0.03) bits.push('IAE ' + f1(a.iae) + ' → ' + f1(m.iae) + ' cm·s');
      } else if (a.t63 != null && m.t63 != null && runA.cfg.process === 'gravity' && cfg.process === 'gravity') {
        bits.push('time to 63%: ' + f1(a.t63) + ' s → ' + f1(m.t63) + ' s');
        if (a.Kmeas != null && m.Kmeas != null) bits.push('measured gain ' + f1(a.Kmeas) + ' → ' + f1(m.Kmeas) + ' cm per L/min');
      }
      add('compare', 'Compared with Run A (' + names + '): ' + (bits.length ? bits.join('; ') + '.' : 'no large change in the measured results.') + (ch.length === 1 ? ' Only that parameter changed.' : ''));
    }
  }
  return out;
}

/* what the run actually did, for the prediction quiz */
function classifyOutcome(d) {
  const m = d.m, cfg = d.cfg;
  if (m.ovfTime > 0 || m.emptyTime > 0) return 'runaway';
  if (m.osc && m.osc.sustained) return 'oscillate';
  if (!m.open && m.events.length && Math.abs(m.offset) > 0.5) return 'offset';
  return 'settle';
}

/* ---------- self-checks ---------- */
function runSelfChecks() {
  const res = [];
  const add = (name, pass, detail) => res.push({ name, pass: !!pass, detail });
  const near = (a, b, tol) => Math.abs(a - b) <= tol;
  const last = (a) => a[a.length - 1];

  // 1 steady state
  {
    const d = simulate({ mode: 'open', du: 0, Fd: 0, duration: 200 });
    let worst = 0, fio = 0;
    for (let k = 0; k < d.t.length; k++) { worst = Math.max(worst, Math.abs(d.pv[k] - 50)); fio = Math.max(fio, Math.abs(d.fin[k] - d.fout[k])); }
    const d2 = simulate({ mode: 'open', du: 10, A: 50, duration: 2400 });
    const Fin = last(d2.fin), hss = Math.pow(Fin / DEFAULTS.Cv, 2);
    add('Steady state: Fin = Fout, and h = (Fin/Cv)²', worst < 1e-6 && fio < 1e-6 && near(last(d2.pv), hss, 0.01),
      'held 50 cm to ' + worst.toExponential(1) + ' cm; after a +10% valve step h = ' + last(d2.pv).toFixed(3) + ' cm vs (Fin/Cv)² = ' + hss.toFixed(3) + ' cm');
  }
  // 2 RK4 order
  {
    const pl = makePlant({ A: 5 });
    const Fin = pl.p.Cv * Math.sqrt(0.5);
    const run = (dt) => { let h = 0.2; const n = Math.round(20 / dt); for (let i = 0; i < n; i++) h = pl.step(h, Fin, dt); return h; };
    const ref = run(0.001);
    const e1 = Math.abs(run(1) - ref), e2 = Math.abs(run(0.5) - ref), e3 = Math.abs(run(0.25) - ref);
    const r1 = e1 / e2, r2 = e2 / e3;
    add('RK4 is fourth order: halving dt cuts error about 16×', r1 > 12 && r1 < 20 && r2 > 12 && r2 < 20,
      'error ratios ' + r1.toFixed(1) + ' and ' + r2.toFixed(1) + ' (errors ' + (e1 * 100).toExponential(1) + ', ' + (e2 * 100).toExponential(1) + ', ' + (e3 * 100).toExponential(1) + ' cm)');
  }
  // 3 mass balance closure
  {
    const cfg = { A: 100, duration: 600 };
    const d = simulate(cfg, { stride: 1 });
    let vol = 0;
    for (let k = 1; k < d.t.length; k++) vol += 0.5 * (d.net[k - 1] + d.net[k]) * LPM * DT;   // m^3
    const dV = (last(d.pv) - d.pv[0]) / 100 * (cfg.A * 1e-4);
    const rel = Math.abs(vol - dV) / Math.abs(dV);
    add('Mass balance closes: ∫(Fin − Fout)dt = A·Δh', rel < 1e-3, 'inflow minus outflow = ' + (vol * 1000).toFixed(4) + ' L, A·Δh = ' + (dV * 1000).toFixed(4) + ' L (relative gap ' + rel.toExponential(1) + ')');
  }
  // 4 linearization
  {
    const e = (du) => { const d = simulate({ mode: 'open', du, duration: 1200 }); let me = 0; for (let k = 0; k < d.t.length; k++) me = Math.max(me, Math.abs(d.pv[k] - d.pvLin[k])); return { me, dh: Math.abs(last(d.pv) - 50) }; };
    const a = e(1), b = e(2), c = e(8);
    const ratio = b.me / a.me;
    add('Linearized model matches for small steps; error grows ~ step²', ratio > 3.3 && ratio < 4.7 && a.me / a.dh < 0.02 && c.me > 5 * a.me,
      'max error for +1%, +2%, +8% valve step: ' + a.me.toFixed(3) + ', ' + b.me.toFixed(3) + ', ' + c.me.toFixed(2) + ' cm (2× step gives ' + ratio.toFixed(2) + '× error)');
  }
  // 5 P-only offset vs bisection
  {
    const cfg = { ctrl: 'P', Kc: 1, sp1: 70, duration: 900 };
    const d = simulate(cfg);
    const c = mk(cfg), bias = holdU(c, c.sp0, 0);
    const f = (h) => c.Fmax * (bias + c.Kc * (c.sp1 - h)) / 100 - c.Cv * Math.sqrt(h);
    let lo = 0, hi = 100; for (let i = 0; i < 80; i++) { const mid = 0.5 * (lo + hi); if (f(mid) > 0) lo = mid; else hi = mid; }
    const uEnd = bias + c.Kc * (c.sp1 - lo);
    add('P-only leaves the offset predicted by the steady-state balance', near(last(d.pv), lo, 0.02) && uEnd > 0 && uEnd < 100 && Math.abs(d.m.offset) > 1,
      'simulated final level ' + last(d.pv).toFixed(3) + ' cm, bisection solution ' + lo.toFixed(3) + ' cm, offset ' + (70 - lo).toFixed(2) + ' cm (valve ' + uEnd.toFixed(1) + '%)');
  }
  // 6 PI/PID zero offset
  {
    const a = simulate({ ctrl: 'PI', Kc: 2, tauI: 60, Fd: 3, tD: 600, duration: 1500 });
    const b = simulate({ ctrl: 'PID', Kc: 2, tauI: 60, tauD: 10, Fd: 3, tD: 600, duration: 1500 });
    add('PI and PID drive the offset to zero when the valve is not saturated', Math.abs(a.m.offset) < 0.02 && Math.abs(b.m.offset) < 0.02 && a.satTime === 0,
      'final error after a setpoint step and a +3 L/min disturbance: PI ' + a.m.offset.toFixed(4) + ' cm, PID ' + b.m.offset.toFixed(4) + ' cm');
  }
  // 7 anti-windup
  {
    const base = { sp0: 20, sp1: 90, Kc: 2, tauI: 30, duration: 900 };
    const on = simulate(Object.assign({}, base, { antiWindup: true }));
    const off = simulate(Object.assign({}, base, { antiWindup: false }));
    add('Anti-windup recovers faster from saturation', on.m.overshoot < off.m.overshoot && on.m.iae < off.m.iae && on.m.satTime > 0,
      'overshoot ' + on.m.overshoot.toFixed(1) + '% with vs ' + off.m.overshoot.toFixed(1) + '% without; IAE ' + on.m.iae.toFixed(0) + ' vs ' + off.m.iae.toFixed(0) + ' cm·s');
  }
  // 8 derivative kick
  {
    const base = { ctrl: 'PID', Kc: 2, tauI: 60, tauD: 20, duration: 100 };
    const iStep = Math.round(base.tSp === undefined ? DEFAULTS.tSp / DT : base.tSp / DT);
    const m1 = simulate(Object.assign({}, base, { dMode: 'meas' }), { stride: 1 });
    const m2 = simulate(Object.assign({}, base, { dMode: 'error' }), { stride: 1 });
    add('No derivative kick on a setpoint step (derivative on measurement)', Math.abs(m1.D[iStep]) < 1e-9 && Math.abs(m2.D[iStep]) > 1000,
      'D term at the step: ' + m1.D[iStep].toFixed(3) + '% on measurement vs ' + m2.D[iStep].toFixed(0) + '% on error');
  }
  // 9 determinism
  {
    const a = simulate({ ctrl: 'PID', tauD: 5, Fd: 2 }), b = simulate({ ctrl: 'PID', tauD: 5, Fd: 2 });
    const same = ['pv', 'u', 'fin', 'fout', 'pvLin'].every((k) => a[k].length === b[k].length && a[k].every((v, i) => v === b[k][i]));
    add('Replay is deterministic: identical inputs give identical arrays', same, a.t.length + ' samples compared, all equal');
  }
  // 10 integrating ramp
  {
    const d = simulate({ process: 'integrating', mode: 'open', du: 10, duration: 150 });
    const i = Math.round(120 / d.dtRec);
    const expect = 50 + (DEFAULTS.Fmax * 0.1 / 60000 / (DEFAULTS.A * 1e-4)) * 100 * (120 - 20);
    add('Constant-outflow tank ramps at (Fin − Fout)/A', near(d.pv[i], expect, 0.01), 'level at t = 120 s: ' + d.pv[i].toFixed(3) + ' cm, expected ' + expect.toFixed(3) + ' cm');
  }
  // 11 unreachable setpoint
  {
    const cfg = { sp1: 10, Fd: 4, tD: 10, duration: 1500, A: 50 };
    const p = predictions(cfg);
    const d = simulate(cfg);
    add('Unreachable setpoint is flagged and the valve saturates', p.unreachable && near(last(d.pv), 16, 0.1) && last(d.u) < 0.1,
      'predicted valve ' + p.uHold.toFixed(1) + '% (flagged), valve ends at ' + last(d.u).toFixed(2) + '%, final level ' + last(d.pv).toFixed(2) + ' cm vs (4/1)² = 16 cm with the valve shut');
  }
  return res;
}

const Engine = { DEFAULTS, DT, STRIDE, LPM, mk, toSI, makePlant, holdU, opPoint, pidStep, simulate, analyze,
  predictions, diagnose, diffCfg, classifyOutcome, runSelfChecks, LABELS, SHOWV, clamp };
if (typeof module !== 'undefined' && module.exports) module.exports = Engine;
else root.Engine = Engine;
})(typeof window !== 'undefined' ? window : globalThis);
