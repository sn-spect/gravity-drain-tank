(function () {
'use strict';
const E = window.Engine, DEF = E.DEFAULTS, clamp = E.clamp;
const $ = (s, r) => (r || document).querySelector(s);
const $$ = (s, r) => Array.from((r || document).querySelectorAll(s));
const fx = (v, d) => (Number.isFinite(v) ? v.toFixed(d === undefined ? 1 : d) : '—');
const sg = (v, d) => (v >= -1e-9 ? '+' : '−') + Math.abs(v).toFixed(d === undefined ? 1 : d);
const store = { get(k) { try { return localStorage.getItem(k); } catch (e) { return null; } }, set(k, v) { try { localStorage.setItem(k, v); } catch (e) { /* ignore */ } } };

/* ---------------- scenarios ---------------- */
const TIERS = ['1 · Understand the process', '2 · Understand feedback', '3 · Tune the controller', '4 · Limits'];
const PRESETS = [
  { id: 'valve', tier: 0, label: 'Valve step, open loop', cfg: { mode: 'open', du: 10 },
    cap: 'Open loop: the valve moves +10% at t = 20 s and nothing corrects the level. The level rises along a first-order curve and levels off on its own, because a higher level pushes more water out. Compare the measured time to 63% with τ in the operating-point box.' },
  { id: 'levels', tier: 0, label: 'Same step, different level', cfg: { mode: 'open', du: 10, sp0: 70 }, A: { sp0: 30 },
    cap: 'The same +10% valve step from two starting levels. Gray is Run A from 30 cm, blue is now from 70 cm. A deeper tank has a larger τ and a larger gain K, so it responds more slowly and moves further. That is the √h nonlinearity.' },
  { id: 'integrating', tier: 0, label: 'Gravity drain vs constant outflow', cfg: { mode: 'open', du: 10, process: 'integrating', duration: 400 }, A: { process: 'gravity' },
    cap: 'Gray is the gravity-drain tank, which levels off. Blue is a tank with constant outflow. Nothing raises the outflow when the level rises, so the level ramps at (Fin − Fout)/A until the tank overflows. This is an integrating process.' },
  { id: 'sp', tier: 1, label: 'Setpoint step with PI', cfg: {},
    cap: 'The controller raises the valve above its final position to push the level up, then backs off as the level approaches the target. Watch the mass balance in the lower chart: Fin is larger than Fout while the level rises and the two meet when it stops.' },
  { id: 'offset', tier: 1, label: 'P-only vs PI: offset', cfg: { Fd: 3, tD: 350, duration: 700 }, A: { ctrl: 'P' },
    cap: 'Gray is P-only, blue is PI. P-only stops short of the setpoint, and the gap widens when the +3 L/min disturbance arrives. The integral term keeps moving the valve until the error is zero.' },
  { id: 'kc', tier: 2, label: 'Low vs high Kc', cfg: { Kc: 6 }, A: { Kc: 0.5 },
    cap: 'Gray uses Kc = 0.5 %/cm, blue uses Kc = 6 %/cm. A larger Kc moves the valve harder for the same error, so the level gets there sooner. Compare overshoot and settling time in the table to see what it costs.' },
  { id: 'ti', tier: 2, label: 'Integral too aggressive', cfg: { tauI: 8 }, A: { tauI: 60 },
    cap: 'A short τI means a large integral contribution. The integral keeps pushing after the level reaches the target, so the response overshoots and rings. Gray is τI = 60 s, blue is τI = 8 s.' },
  { id: 'pid', tier: 2, label: 'Adding derivative', cfg: { ctrl: 'PID', Kc: 3, tauI: 30, tauD: 15 }, A: { ctrl: 'PI', Kc: 3, tauI: 30 },
    cap: 'Derivative reacts to how fast the level is moving, so it adds damping. For this first-order tank the effect is modest. Because it acts on the measurement, a setpoint step does not produce a derivative spike.' },
  { id: 'windup', tier: 3, label: 'Saturation and windup', cfg: { sp0: 20, sp1: 90, tauI: 30 }, A: { antiWindup: false },
    cap: 'A large setpoint step drives the valve to 100%. Gray has no anti-windup, so the integral keeps growing while the valve is stuck and the level overshoots badly. Blue freezes the integral while saturated.' },
  { id: 'lin', tier: 3, label: 'Nonlinear vs linearized', cfg: { mode: 'open', du: 20, models: 'both', duration: 900 },
    cap: 'The dashed green curve is the linearized model, fixed at the starting level. For a small step the two agree. For this large step the real tank (blue) ends higher and moves at a different speed, because τ and K change with level.' }
];

/* ---------------- state ---------------- */
let cfg = E.mk({}), data = null, runA = null, presetId = null;
const play = { t: 0, playing: false, speed: 1, hoverT: null, last: 0, pos: { inn: 0, out: 0 } };
const hidden = { net: true };
const predict = { on: false, choice: null, shown: false };
let chart1 = null, chart2 = null;
const COL = {};

/* ---------------- controls ---------------- */
const TIP = {
  mode: 'Closed loop: the controller moves the valve to hold the setpoint. Open loop: you set the valve position and nothing corrects the level.',
  sp0: 'The tank starts at steady state at this level, with the valve holding it there.',
  sp1: 'The setpoint moves to this level at the step time.',
  du: 'Open-loop change in valve position at the step time, in % of full travel.',
  tSp: 'Time of the setpoint step (closed loop) or valve step (open loop).',
  Fd: 'Extra flow entering the tank besides the valve, for example a second feed line. Inlet flow = valve flow + this. A negative value diverts flow away; total inlet flow cannot go below zero.',
  tD: 'Time when the extra inlet flow switches on.',
  duration: 'Length of the simulated run.',
  Kc: 'Controller gain: valve % change per cm of error. Higher is more aggressive.',
  tauI: 'Integral time: seconds for the integral term to repeat the proportional action. Smaller means stronger integral action.',
  tauD: 'Derivative time: how strongly the controller reacts to the rate of change of the level.',
  A: 'Tank cross-section area. A larger area means the level changes more slowly for the same flow imbalance.',
  Cv: 'Outlet coefficient: Fout = Cv·√h, with h in cm and Fout in L/min. A larger Cv drains faster.',
  Fmax: 'Inlet flow when the valve is 100% open.'
};
const GROUPS = [
  { title: 'Scenario', items: [
    { t: 'seg', k: 'mode', label: 'Loop', opts: [['closed', 'Closed loop'], ['open', 'Open loop']] },
    { t: 'range', k: 'sp0', label: 'Starting level', u: 'cm', min: 10, max: 90, step: 1 },
    { t: 'range', k: 'sp1', label: 'Target level after step', u: 'cm', min: 10, max: 90, step: 1, show: (c) => c.mode === 'closed' },
    { t: 'range', k: 'du', label: 'Valve step', u: '%', min: -30, max: 30, step: 1, show: (c) => c.mode === 'open' },
    { t: 'range', k: 'tSp', label: 'Step time', u: 's', min: 0, max: 200, step: 5 },
    { t: 'range', k: 'Fd', label: 'Extra inlet flow (disturbance)', u: 'L/min', min: -3, max: 5, step: 0.5 },
    { t: 'range', k: 'tD', label: 'Disturbance starts at', u: 's', min: 0, max: 900, step: 10, off: (c) => Math.abs(c.Fd) < 0.01 },
    { t: 'sel', k: 'duration', label: 'Run length', opts: [300, 400, 600, 700, 900, 1200], u: 's' }
  ] },
  { title: 'Controller', items: [
    { t: 'seg', k: 'ctrl', label: 'Type', opts: [['P', 'P'], ['PI', 'PI'], ['PID', 'PID']], off: (c) => c.mode === 'open' },
    { t: 'range', k: 'Kc', label: 'Gain Kc', u: '%/cm', min: 0.1, max: 10, step: 0.1, off: (c) => c.mode === 'open' },
    { t: 'range', k: 'tauI', label: 'Integral time τI', u: 's', min: 2, max: 300, step: 1, off: (c) => c.mode === 'open' || c.ctrl === 'P' },
    { t: 'range', k: 'tauD', label: 'Derivative time τD', u: 's', min: 0, max: 60, step: 1, off: (c) => c.mode === 'open' || c.ctrl !== 'PID' },
    { t: 'seg', k: 'dMode', label: 'Derivative acts on', opts: [['meas', 'Measurement'], ['error', 'Error']], off: (c) => c.mode === 'open' || c.ctrl !== 'PID', adv: true },
    { t: 'chk', k: 'antiWindup', label: 'Anti-windup (freeze integral while saturated)', off: (c) => c.mode === 'open' || c.ctrl === 'P' }
  ] },
  { title: 'Tank and valve', cls: 'adv', items: [
    { t: 'seg', k: 'process', label: 'Outlet model', opts: [['gravity', 'Gravity drain (self-regulating)'], ['integrating', 'Constant outflow (integrating)']] },
    { t: 'range', k: 'A', label: 'Tank area A', u: 'cm²', min: 20, max: 400, step: 5 },
    { t: 'range', k: 'Cv', label: 'Outlet coefficient Cv', u: 'L/min/√cm', min: 0.5, max: 1.5, step: 0.05, off: (c) => c.process === 'integrating' },
    { t: 'range', k: 'Fmax', label: 'Valve full-open flow', u: 'L/min', min: 8, max: 20, step: 0.5 }
  ] },
  { title: 'Model on the chart', items: [
    { t: 'seg', k: 'models', label: 'Show', opts: [['nl', 'Nonlinear'], ['lin', 'Linearized'], ['both', 'Both']], dis: (c, v) => c.process === 'integrating' && v !== 'nl' },
    { t: 'note', text: 'The linearized model uses the deviation form A·dΔh/dt = ΔFin − (Cv / 2√hs)·Δh around the starting level. It does not move when the setpoint moves, so the gap grows for large steps.' }
  ] }
];
const fieldEls = {};
function buildControls() {
  const root = $('#controls');
  GROUPS.forEach((g) => {
    const card = document.createElement('div');
    card.className = 'card ' + (g.cls || '');
    card.innerHTML = '<h2>' + g.title + '</h2>';
    g.items.forEach((it) => {
      const el = document.createElement('div');
      el.className = 'field' + (it.adv ? ' adv' : '');
      const tip = TIP[it.k] ? '<span class="tip"><button type="button" aria-label="About ' + it.label + '">?</button><span class="box">' + TIP[it.k] + '</span></span>' : '';
      if (it.t === 'range') {
        el.innerHTML = '<label for="f_' + it.k + '">' + it.label + tip + '</label><output id="o_' + it.k + '"></output>' +
          '<input type="range" id="f_' + it.k + '" min="' + it.min + '" max="' + it.max + '" step="' + it.step + '">';
        $('input', el).addEventListener('input', (e) => { cfg[it.k] = Number(e.target.value); changed(it.k); });
      } else if (it.t === 'seg') {
        el.style.display = 'block';
        el.innerHTML = '<p class="seglabel">' + it.label + tip + '</p><div class="seg" role="radiogroup" aria-label="' + it.label + '">' +
          it.opts.map((o) => '<label data-v="' + o[0] + '"><input type="radio" name="s_' + it.k + '" value="' + o[0] + '">' + o[1] + '</label>').join('') + '</div>';
        $$('input', el).forEach((inp) => inp.addEventListener('change', (e) => { cfg[it.k] = e.target.value; changed(it.k); }));
      } else if (it.t === 'sel') {
        el.innerHTML = '<label for="f_' + it.k + '">' + it.label + tip + '</label><select id="f_' + it.k + '">' + it.opts.map((o) => '<option value="' + o + '">' + o + ' ' + it.u + '</option>').join('') + '</select>';
        $('select', el).addEventListener('change', (e) => { cfg[it.k] = Number(e.target.value); changed(it.k); });
      } else if (it.t === 'chk') {
        el.style.display = 'block';
        el.innerHTML = '<label class="switch"><input type="checkbox" id="f_' + it.k + '">' + it.label + '</label>';
        $('input', el).addEventListener('change', (e) => { cfg[it.k] = e.target.checked; changed(it.k); });
      } else if (it.t === 'note') {
        el.style.display = 'block';
        el.innerHTML = '<p class="foot">' + it.text + '</p>';
      }
      fieldEls[it.k || ('n' + Math.random())] = { el, it };
      card.appendChild(el);
    });
    root.appendChild(card);
  });
}
function syncControls() {
  GROUPS.forEach((g) => g.items.forEach((it) => {
    const f = fieldEls[it.k]; if (!f) return;
    const el = f.el;
    if (it.t === 'range') {
      const inp = $('input', el); inp.value = cfg[it.k];
      $('output', el).textContent = fx(cfg[it.k], it.step < 1 ? (it.step < 0.1 ? 2 : 1) : 0) + ' ' + it.u;
    } else if (it.t === 'seg') {
      $$('label', el).forEach((l) => {
        const v = l.dataset.v; $('input', l).checked = String(cfg[it.k]) === v;
        l.classList.toggle('dis', !!(it.dis && it.dis(cfg, v)));
      });
    } else if (it.t === 'sel') {
      const s = $('select', el);
      if (!Array.from(s.options).some((o) => Number(o.value) === cfg[it.k])) { const o = document.createElement('option'); o.value = cfg[it.k]; o.textContent = cfg[it.k] + ' s'; s.appendChild(o); }
      s.value = cfg[it.k];
    } else if (it.t === 'chk') { $('input', el).checked = !!cfg[it.k]; }
    el.hidden = !!(it.show && !it.show(cfg));
    el.dataset.off = it.off && it.off(cfg) ? '1' : '';
  }));
}

/* ---------------- charts ---------------- */
function readColors() {
  const cs = getComputedStyle(document.documentElement);
  ['--c-pv', '--c-sp', '--c-lin', '--c-runa', '--c-valve', '--c-fin', '--c-fout', '--c-net', '--c-alarm', '--ink', '--ink2', '--line', '--line2', '--panel'].forEach((n) => { COL[n] = cs.getPropertyValue(n).trim(); });
}
const DS1 = [
  { id: 'alarmHi', leg: 'alarm', tok: '--c-alarm', w: 1.3, dash: [3, 4], noClip: true },
  { id: 'alarmLo', leg: 'alarm', tok: '--c-alarm', w: 1.3, dash: [3, 4], noClip: true },
  { id: 'runA', leg: 'runA', tok: '--c-runa', w: 2.5, dash: [] },
  { id: 'sp', leg: 'sp', tok: '--c-sp', w: 2.2, dash: [8, 5], noClip: true },
  { id: 'lin', leg: 'lin', tok: '--c-lin', w: 2.5, dash: [2, 3] },
  { id: 'pv', leg: 'pv', tok: '--c-pv', w: 3, dash: [] }
];
const DS2 = [
  { id: 'runAv', leg: 'runAv', tok: '--c-runa', w: 2, dash: [] },
  { id: 'fin', leg: 'fin', tok: '--c-fin', w: 4.5, dash: [] },
  { id: 'valve', leg: 'valve', tok: '--c-valve', w: 2, dash: [] },
  { id: 'fout', leg: 'fout', tok: '--c-fout', w: 2.5, dash: [7, 4] },
  { id: 'net', leg: 'net', tok: '--c-net', w: 1.8, dash: [2, 3] }
];
const LEG1 = [['pv', 'Level PV', '--c-pv', 3, []], ['lin', 'PV, linearized model', '--c-lin', 2.5, [2, 3]], ['sp', 'Setpoint SP', '--c-sp', 2.2, [8, 5]], ['alarm', 'Alarm limits', '--c-alarm', 1.3, [3, 4]], ['runA', 'Run A level', '--c-runa', 2.5, []]];
const LEG2 = [['fin', 'Inlet flow Fin (valve + disturbance)', '--c-fin', 4.5, []], ['valve', 'Valve flow (u % × Fmax)', '--c-valve', 2, []], ['fout', 'Outlet flow Fout', '--c-fout', 2.5, [7, 4]], ['net', 'Net flow Fin − Fout', '--c-net', 1.8, [2, 3]], ['runAv', 'Run A valve flow', '--c-runa', 2, []]];

const syncPlugin = {
  id: 'sync',
  beforeDatasetDraw(chart, args) {
    const ds = chart.data.datasets[args.index];
    if (ds.noClip) return;
    const a = chart.chartArea, xn = chart.scales.x.getPixelForValue(play.t), c = chart.ctx;
    c.save(); c.beginPath(); c.rect(a.left - 3, a.top - 3, Math.max(0, xn - a.left + 3), a.bottom - a.top + 6); c.clip();
  },
  afterDatasetDraw(chart, args) { if (!chart.data.datasets[args.index].noClip) chart.ctx.restore(); },
  afterDatasetsDraw(chart) {
    const a = chart.chartArea, c = chart.ctx, x = chart.scales.x;
    const line = (t, col, w, dash) => {
      const px = x.getPixelForValue(t);
      c.save(); c.beginPath(); c.strokeStyle = col; c.lineWidth = w; c.setLineDash(dash); c.moveTo(px, a.top); c.lineTo(px, a.bottom); c.stroke(); c.restore();
    };
    if (play.hoverT !== null) line(play.hoverT, COL['--ink2'], 1.2, [4, 4]);
    line(play.t, COL['--ink'], 2, []);
  }
};

function niceStep(d) { return d <= 400 ? 50 : d <= 900 ? 100 : 200; }
function makeCharts() {
  if (!window.Chart) {
    $('#cw1').innerHTML = '<p class="foot" style="padding:20px">Chart.js could not be loaded from the CDN. Connect to the internet and reload to see the charts. The tank, readouts and tables still work.</p>';
    $('#cw2').hidden = true; return;
  }
  Chart.defaults.font.family = "'IBM Plex Sans', system-ui, sans-serif";
  readColors();
  const mkScales = (top) => ({
    x: { type: 'linear', min: 0, max: cfg.duration, ticks: { stepSize: niceStep(cfg.duration), display: !top, color: COL['--ink2'], font: { size: 12 } }, grid: { color: COL['--line2'] }, border: { color: COL['--line'] },
      title: { display: !top, text: 'Time (s)', color: COL['--ink2'] } },
    y: { type: 'linear', position: 'left', min: 0, max: 100, ticks: { color: COL['--ink2'], font: { size: 12 } }, grid: { color: COL['--line2'] }, border: { color: COL['--line'] },
      title: { display: true, text: top ? 'Level (cm)' : 'Flow (L/min)', color: COL['--ink2'] }, afterFit: (ax) => { ax.width = 62; } }
  });
  const base = (ds, scales) => ({
    type: 'line', plugins: [syncPlugin],
    data: { datasets: ds.map((d) => ({ label: d.id, data: [], borderWidth: d.w, borderDash: d.dash, pointRadius: 0, pointHitRadius: 0, tension: 0, noClip: !!d.noClip, borderColor: '#888', _id: d.id })) },
    options: { responsive: true, maintainAspectRatio: false, animation: false, parsing: false, normalized: true, events: [],
      layout: { padding: { right: 4, top: 6 } }, plugins: { legend: { display: false }, tooltip: { enabled: false } }, scales }
  });
  const s1 = mkScales(true);
  s1.y1 = { type: 'linear', display: true, position: 'right', min: 0, max: 100, grid: { display: false }, border: { display: false }, ticks: { display: false }, afterFit: (ax) => { ax.width = 52; } };
  chart1 = new Chart($('#c1'), base(DS1, s1));
  const s2 = mkScales(false);
  s2.y1 = { type: 'linear', display: true, position: 'right', min: 0, max: 12, grid: { display: false }, border: { color: COL['--line'] },
    title: { display: true, text: 'Valve (%)', color: COL['--ink2'] }, ticks: { color: COL['--ink2'], font: { size: 12 }, callback: (v) => Math.round(v / cfg.Fmax * 100) + '%' },
    afterBuildTicks: (ax) => { ax.ticks = [0, 25, 50, 75, 100].map((p) => ({ value: p * cfg.Fmax / 100 })).filter((t) => t.value >= ax.min - 1e-9 && t.value <= ax.max + 1e-9); },
    afterFit: (ax) => { ax.width = 52; } };
  chart2 = new Chart($('#c2'), base(DS2, s2));
  [[chart1, $('#c1')], [chart2, $('#c2')]].forEach(([ch, cv]) => bindPointer(cv, ch));
}
function bindPointer(cv, ch) {
  const tOf = (e) => { const r = cv.getBoundingClientRect(); return clamp(ch.scales.x.getValueForPixel(e.clientX - r.left), 0, cfg.duration); };
  cv.addEventListener('pointerdown', (e) => { cv.setPointerCapture(e.pointerId); stopPlay(); play.t = tOf(e); play.hoverT = play.t; renderAll(); });
  cv.addEventListener('pointermove', (e) => { play.hoverT = tOf(e); if (e.buttons & 1) { play.t = play.hoverT; } renderAll(); });
  cv.addEventListener('pointerleave', () => { play.hoverT = null; renderAll(); });
}
const pts = (xs, ys) => { const o = new Array(xs.length); for (let i = 0; i < xs.length; i++) o[i] = { x: xs[i], y: ys[i] }; return o; };
function available(key) {
  if (key === 'lin') return cfg.models !== 'nl' && cfg.process === 'gravity';
  if (key === 'pv') return cfg.models !== 'lin';
  if (key === 'sp') return cfg.mode === 'closed';
  if (key === 'runA' || key === 'runAv') return !!runA;
  return true;
}
function refreshCharts() {
  if (!chart1) { buildLegends(); return; }
  readColors();
  const d = data, t = d.t, dur = cfg.duration;
  const set = (ch, id, arr) => { ch.data.datasets.find((x) => x._id === id).data = arr; };
  set(chart1, 'alarmHi', [{ x: 0, y: 90 }, { x: dur, y: 90 }]);
  set(chart1, 'alarmLo', [{ x: 0, y: 10 }, { x: dur, y: 10 }]);
  set(chart1, 'sp', d.spUsed ? pts(t, d.sp) : []);
  set(chart1, 'pv', pts(t, d.pv));
  set(chart1, 'lin', pts(t, d.pvLin));
  set(chart1, 'runA', runA ? pts(runA.data.t, runA.data.pv) : []);
  const vf = d.u.map((u) => cfg.Fmax * u / 100);
  set(chart2, 'fin', pts(t, d.fin));
  set(chart2, 'valve', pts(t, vf));
  set(chart2, 'fout', pts(t, d.fout));
  set(chart2, 'net', pts(t, d.net));
  set(chart2, 'runAv', runA ? pts(runA.data.t, runA.data.u.map((u) => runA.cfg.Fmax * u / 100)) : []);
  // axes
  [chart1, chart2].forEach((ch) => { ch.options.scales.x.max = dur; ch.options.scales.x.ticks.stepSize = niceStep(dur); });
  chart1.options.scales.y.max = cfg.H;
  let ymax = Math.max(cfg.Fmax + Math.max(cfg.Fd, 0), ...d.fin);
  if (runA) ymax = Math.max(ymax, ...runA.data.fin);
  ymax = Math.ceil(ymax * 1.06);
  let ymin = 0;
  if (!hidden.net) ymin = Math.floor(Math.min(0, ...d.net) - 0.5);
  chart2.options.scales.y.min = ymin; chart2.options.scales.y.max = ymax;
  chart2.options.scales.y1.min = ymin; chart2.options.scales.y1.max = ymax;
  applyChartTheme();
  buildLegends();
}
function applyChartTheme() {
  if (!chart1) return;
  readColors();
  const fs = document.body.classList.contains('classroom') ? 14 : 12;
  [[chart1, DS1], [chart2, DS2]].forEach(([ch, defs]) => {
    ch.data.datasets.forEach((ds, i) => {
      const def = defs[i];
      ds.borderColor = COL[def.tok];
      const key = def.leg;
      ds.hidden = !available(key) || !!hidden[key];
    });
    Object.values(ch.options.scales).forEach((sc) => {
      if (sc.ticks) { sc.ticks.color = COL['--ink2']; sc.ticks.font = { size: fs }; }
      if (sc.grid && sc.grid.display !== false) sc.grid.color = COL['--line2'];
      if (sc.border && sc.border.display !== false) sc.border.color = COL['--line'];
      if (sc.title) { sc.title.color = COL['--ink2']; sc.title.font = { size: fs }; }
    });
    ch.update('none');
  });
}
function legendSVG(tok, w, dash) {
  return '<svg viewBox="0 0 30 10" aria-hidden="true"><line x1="1" x2="29" y1="5" y2="5" stroke="var(' + tok + ')" stroke-width="' + Math.min(w, 5) + '" stroke-dasharray="' + (dash.length ? dash.join(' ') : 'none') + '"/></svg>';
}
function buildLegends() {
  [[LEG1, '#leg1'], [LEG2, '#leg2']].forEach(([list, sel]) => {
    const root = $(sel); root.innerHTML = '';
    list.forEach(([key, label, tok, w, dash]) => {
      if (!available(key)) return;
      const b = document.createElement('button');
      b.type = 'button'; b.className = 'leg'; b.setAttribute('aria-pressed', hidden[key] ? 'false' : 'true');
      b.title = 'Click to show or hide';
      b.innerHTML = legendSVG(tok, w, dash) + '<span>' + label + '</span>';
      b.addEventListener('click', () => {
        hidden[key] = !hidden[key];
        if (key === 'net') refreshCharts(); else { applyChartTheme(); buildLegends(); }
      });
      root.appendChild(b);
    });
  });
}

/* ---------------- sampling ---------------- */
function sampleAt(d, t) {
  const dt = d.dtRec, n = d.t.length;
  const f = clamp(t / dt, 0, n - 1), i = Math.min(n - 2, Math.floor(f)), a = f - i;
  const g = (k) => d[k][i] * (1 - a) + d[k][i + 1] * a;
  const nr = a < 0.5 ? i : i + 1;
  return { t, sp: d.sp[nr], pv: g('pv'), pvLin: g('pvLin'), u: g('u'), fin: g('fin'), fout: g('fout'), net: g('net'), dhdt: g('dhdt'),
    P: g('P'), I: g('I'), D: g('D'), sat: d.sat[nr], aw: d.aw[nr], ovf: d.ovf[nr], empty: d.empty[nr] };
}

/* ---------------- tank drawing ---------------- */
const yOf = (h) => 380 - 3 * h;
function initTank() {
  let tk = '';
  for (let h = 0; h <= 100; h += 10) {
    const y = yOf(h), long = h % 20 === 0;
    tk += '<line x1="122" x2="' + (long ? 132 : 128) + '" y1="' + y + '" y2="' + y + '" stroke="var(--ink2)" stroke-width="1.2"/>';
    if (long) tk += '<text x="116" y="' + (y + 3) + '" font-size="9" text-anchor="end" class="t-small">' + h + '</text>';
  }
  tk += '<text x="116" y="64" font-size="9" text-anchor="end" class="t-small">cm</text>';
  $('#ticks').innerHTML = tk;
  let d = 'M90 0';
  for (let k = 0; k < 8; k++) d += ' q10 -5 20 0 t20 0';
  d += ' L410 60 L90 60 Z';
  $('#wavePath').setAttribute('d', d);
}
function renderTank(s) {
  const open = cfg.mode === 'open';
  const ys = yOf(clamp(s.pv, 0, 100));
  $('#waterG').setAttribute('transform', 'translate(0,' + ys.toFixed(2) + ')');
  const pvl = $('#pvLbl');
  pvl.textContent = fx(s.pv, 1) + ' cm';
  pvl.setAttribute('y', clamp(ys + 24, 96, 366).toFixed(1));
  pvl.style.fill = s.pv < 9 ? 'var(--ink)' : '#fff';
  const spG = $('#spG');
  spG.style.display = open ? 'none' : '';
  if (!open) { spG.setAttribute('transform', 'translate(0,' + yOf(s.sp).toFixed(1) + ')'); $('#spLbl').textContent = 'SP ' + fx(s.sp, 1); }
  $('#spTag').textContent = open ? 'MAN' : 'SP ' + fx(s.sp, 1);
  $('#modeTag').textContent = open ? 'LOOP OPEN' : '';
  $('#tank').classList.toggle('openloop', open);
  $('#disc').setAttribute('transform', 'rotate(' + (90 * s.u / 100).toFixed(1) + ' 80 44)');
  $('#valveTxt').textContent = 'u ' + fx(s.u, 1) + '%';
  $('#finTxt').textContent = 'Fin ' + fx(s.fin, 1) + ' L/min';
  $('#foutTxt').textContent = 'Fout ' + fx(s.fout, 1) + ' L/min';
  const flow = (id, F) => { const e = $(id); e.style.opacity = F > 0.02 ? 1 : 0; e.setAttribute('stroke-width', (1.5 + Math.min(F, 14) * 0.5).toFixed(2)); };
  flow('#inflow', s.fin); flow('#outflow', s.fout);
  const st = $('#stream');
  st.setAttribute('y2', Math.max(80, ys).toFixed(1));
  st.style.opacity = s.fin > 0.02 && ys > 82 ? 1 : 0;
  st.setAttribute('stroke-width', (1.5 + Math.min(s.fin, 14) * 0.45).toFixed(2));
  $('#inflow').setAttribute('stroke-dashoffset', (-play.pos.inn).toFixed(1));
  st.setAttribute('stroke-dashoffset', (-play.pos.inn).toFixed(1));
  $('#outflow').setAttribute('stroke-dashoffset', (-play.pos.out).toFixed(1));
  $('#stateLbl').textContent = s.ovf ? 'OVERFLOW' : s.empty ? 'EMPTY' : '';
  $('#tankWall').setAttribute('stroke', s.ovf ? 'var(--bad)' : 'var(--ink)');
  // badges
  const b = [];
  if (open) b.push(['info', 'Open loop: controller disconnected']);
  if (!open && s.sat > 0) b.push(['warn', '⚠ Output saturated at 100%']);
  if (!open && s.sat < 0) b.push(['warn', '⚠ Output saturated at 0%']);
  if (!open && s.aw) b.push(['warn', 'Integral held (anti-windup)']);
  if (s.ovf) b.push(['bad', 'Tank overflowing']);
  if (s.empty) b.push(['bad', 'Tank empty']);
  $('#badges').innerHTML = b.map((x) => '<span class="badge ' + x[0] + '">' + x[1] + '</span>').join('');
}
const ROWS = [['pv', 'Level PV', 'cm'], ['sp', 'Setpoint SP', 'cm'], ['err', 'Error SP − PV', 'cm'], ['u', 'Valve u', '%'], ['fin', 'Inlet Fin', 'L/min'], ['fout', 'Outlet Fout', 'L/min'], ['net', 'Fin − Fout', 'L/min'], ['dh', 'dh/dt', 'cm/s']];
function initReadouts() {
  $('#readouts').innerHTML = ROWS.map((r) => '<div class="ro"><span>' + r[1] + '</span><b id="r_' + r[0] + '">–</b></div>').join('');
  $('#pid').innerHTML = ['bias:Bias', 'P:P  Kc·e', 'I:I  integral', 'D:D  rate of PV', 'u:Output u'].map((s) => {
    const [k, l] = s.split(':');
    return '<span class="lab ' + (k === 'u' ? 'tot' : '') + '">' + l + '</span><span class="val ' + (k === 'u' ? 'tot' : '') + '" id="p_' + k + '">–</span><span class="bar"><i id="pb_' + k + '"></i></span>';
  }).join('');
}
function setBar(id, v) {
  const e = $(id), w = clamp(Math.abs(v), 0, 100) / 2;
  e.style.width = w + '%'; e.style.left = v >= 0 ? '50%' : (50 - w) + '%';
}
function renderReadouts(s) {
  const open = cfg.mode === 'open';
  const set = (k, v) => { $('#r_' + k).textContent = v; };
  set('pv', fx(s.pv, 2)); set('sp', open ? '—' : fx(s.sp, 2)); set('err', open ? '—' : sg(s.sp - s.pv, 2));
  set('u', fx(s.u, 1)); set('fin', fx(s.fin, 2)); set('fout', fx(s.fout, 2)); set('net', sg(s.net, 2)); set('dh', sg(s.dhdt, 3));
  const dirTxt = Math.abs(s.net) < 0.03 ? 'Fin = Fout: the level is steady.' : s.net > 0 ? 'Fin > Fout: the level rises.' : 'Fin < Fout: the level falls.';
  $('#mb').innerHTML = '<b>Mass balance</b>: A·dh/dt = Fin − Fout<span class="mono">' + fx(s.fin, 2) + ' − ' + fx(s.fout, 2) + ' = ' + sg(s.net, 2) + ' L/min</span><span class="mono">dh/dt = ' + sg(s.net, 2) + ' / A = ' + sg(s.dhdt, 3) + ' cm/s</span><span>' + dirTxt + '</span>';
  const pc = $('#pid');
  if (open) { pc.innerHTML = '<span class="foot" style="grid-column:1/-1">Controller disconnected. The valve is set by hand.</span>'; pc.dataset.open = '1'; return; }
  if (pc.dataset.open) { delete pc.dataset.open; initPid(); }
  const bias = data.u0;
  $('#p_bias').textContent = fx(bias, 1) + '%'; setBar('#pb_bias', bias);
  $('#p_P').textContent = sg(s.P, 1) + '%'; setBar('#pb_P', s.P);
  $('#p_I').textContent = sg(s.I, 1) + '%'; setBar('#pb_I', s.I);
  $('#p_D').textContent = sg(s.D, 1) + '%'; setBar('#pb_D', s.D);
  $('#p_u').textContent = fx(s.u, 1) + '%'; setBar('#pb_u', s.u);
}
function initPid() {
  $('#pid').innerHTML = ['bias:Bias', 'P:P  Kc·e', 'I:I  integral', 'D:D  rate of PV', 'u:Output u'].map((s) => {
    const [k, l] = s.split(':');
    return '<span class="lab ' + (k === 'u' ? 'tot' : '') + '">' + l + '</span><span class="val ' + (k === 'u' ? 'tot' : '') + '" id="p_' + k + '">–</span><span class="bar"><i id="pb_' + k + '"></i></span>';
  }).join('');
}

/* ---------------- panels ---------------- */
function describe() {
  const f = cfg;
  let s;
  if (f.mode === 'open') s = 'Open loop: valve ' + (f.du >= 0 ? '+' : '−') + Math.abs(f.du) + '% at t = ' + f.tSp + ' s from ' + f.sp0 + ' cm';
  else {
    s = 'Setpoint ' + f.sp0 + ' → ' + f.sp1 + ' cm at t = ' + f.tSp + ' s · ' + f.ctrl + ', Kc ' + fx(f.Kc, 1) + ' %/cm';
    if (f.ctrl !== 'P') s += ', τI ' + f.tauI + ' s';
    if (f.ctrl === 'PID') s += ', τD ' + f.tauD + ' s';
  }
  if (Math.abs(f.Fd) > 0.01) s += ' · extra inlet flow ' + sg(f.Fd, 1) + ' L/min at t = ' + f.tD + ' s';
  if (f.process === 'integrating') s += ' · constant outflow';
  return s;
}
function renderStatus() {
  $('#status').innerHTML = '<span><b>' + (presetId ? PRESETS.find((p) => p.id === presetId).label : 'Custom scenario') + '</b></span><span>' + describe() + '</span>';
}
function renderOp() {
  const p = E.predictions(cfg), c = cfg, el = $('#opCard');
  let h = '<h2>Operating point</h2><dl>';
  h += '<dt>Starting level h<sub>s</sub></dt><dd>' + fx(c.sp0, 1) + ' cm</dd>';
  h += '<dt>Flow at steady state F<sub>s</sub></dt><dd>' + fx(p.Fs, 2) + ' L/min</dd>';
  h += '<dt>Valve that holds it</dt><dd>' + fx(p.u0, 1) + ' %</dd>';
  if (c.process === 'gravity') {
    h += '<dt>τ = 2A√h<sub>s</sub> / C<sub>v</sub></dt><dd>' + fx(p.tau0, 1) + ' s</dd>';
    h += '<dt>K = 2√h<sub>s</sub> / C<sub>v</sub></dt><dd>' + fx(p.K0, 2) + ' cm per L/min</dd>';
    if (p.tau1 !== undefined) {
      h += '<dt>τ at ' + (c.mode === 'closed' ? 'target level' : 'final level') + '</dt><dd>' + fx(p.tau1, 1) + ' s</dd>';
      h += '<dt>K at ' + (c.mode === 'closed' ? 'target level' : 'final level') + '</dt><dd>' + fx(p.K1, 2) + ' cm per L/min</dd>';
    }
  } else {
    h += '<dt>Integrating gain 1/A</dt><dd>' + fx(p.Kint, 3) + ' cm/s per L/min</dd>';
  }
  h += '</dl>';
  h += '<p class="note">K is the level change per unit change in inlet flow. It is not the controller gain Kc.</p>';
  if (c.mode === 'closed') {
    h += '<dl style="margin-top:10px"><dt><b>Predicted valve position at steady state</b></dt><dd><b>' + fx(p.uHold, 1) + ' %</b></dd></dl>';
    if (p.unreachable) h += '<p class="alert">Setpoint unreachable: the valve would need ' + fx(p.uHold, 1) + '%, so it will saturate and feedback cannot hold ' + c.sp1 + ' cm.</p>';
  } else if (c.process === 'gravity') {
    h += '<dl style="margin-top:10px"><dt><b>Predicted final level</b></dt><dd><b>' + fx(p.hFinal, 1) + ' cm</b></dd></dl>';
    if (p.overflow) h += '<p class="alert">The tank will overflow: this inlet flow needs more than ' + c.H + ' cm to balance.</p>';
  } else {
    h += '<dl style="margin-top:10px"><dt><b>No equilibrium: level ramps at</b></dt><dd><b>' + sg(p.rate, 3) + ' cm/s</b></dd></dl>';
  }
  if (p.unsat0) h += '<p class="alert">The starting level is not a steady state with this valve and outlet. Adjust Cv, Fmax or the level.</p>';
  if (c.models !== 'nl' && c.process === 'gravity') h += '<dl style="margin-top:10px"><dt>Max linearization error</dt><dd>' + fx(data.m.linErr, 2) + ' cm</dd></dl>';
  el.innerHTML = h;
}
const ROWDEF_CLOSED = [
  ['Overshoot', (m) => m.overshoot, (v) => fx(Math.max(0, v), 1) + ' %', 'low'],
  ['Rise time (10–90%)', (m) => m.rise, (v) => fx(v, 1) + ' s', 'low'],
  ['Settling time (±2%)', (m) => (m.settle === undefined ? undefined : m.settle), (v) => fx(v, 1) + ' s', 'low'],
  ['Peak deviation after disturbance', (m) => m.peakDev, (v) => fx(v, 2) + ' cm', 'low'],
  ['Recovery time after disturbance', (m) => m.recover, (v) => fx(v, 1) + ' s', 'low'],
  ['Final offset (SP − PV)', (m) => m.offset, (v) => sg(v, 2) + ' cm', 'abs'],
  ['IAE', (m) => m.iae, (v) => fx(v, 0) + ' cm·s', 'low'],
  ['ISE', (m) => m.ise, (v) => fx(v, 0) + ' cm²·s', 'low'],
  ['ITAE', (m) => m.itae, (v) => fx(v, 0) + ' cm·s²', 'low'],
  ['Time saturated', (m) => m.satTime, (v) => fx(v, 1) + ' s', 'low']
];
const ROWDEF_OPEN = [
  ['Level change Δh', (m) => m.dh, (v) => sg(v, 1) + ' cm', null],
  ['Measured gain Δh / ΔF', (m) => m.Kmeas, (v) => fx(v, 2) + ' cm per L/min', null],
  ['Time to 63% of change', (m) => m.t63, (v) => fx(v, 1) + ' s', null],
  ['Time overflowing', (m) => m.ovfTime, (v) => fx(v, 1) + ' s', null]
];
function renderMetrics() {
  const open = cfg.mode === 'open', rows = open ? ROWDEF_OPEN : ROWDEF_CLOSED;
  const mB = data.m, mA = runA ? runA.data.m : null;
  const cell = (m, def) => {
    if (!m || m.open !== open) return { s: '—', n: null };
    const v = def[1](m);
    if (v === undefined) return { s: '—', n: null };
    if (v === null) return { s: def[0].indexOf('Rise') === 0 ? 'not reached' : 'not settled', n: null };
    return { s: def[2](v), n: v };
  };
  let h = '<table><thead><tr><th>Metric</th>' + (mA ? '<th>Run A</th><th>This run</th>' : '<th>This run</th>') + '</tr></thead><tbody>';
  rows.forEach((def) => {
    const a = cell(mA, def), b = cell(mB, def);
    if (b.s === '—' && a.s === '—') return;
    let ca = '', cb = '';
    if (mA && def[3] && a.n !== null && b.n !== null) {
      const va = def[3] === 'abs' ? Math.abs(a.n) : a.n, vb = def[3] === 'abs' ? Math.abs(b.n) : b.n;
      if (Math.abs(va - vb) > 0.01 * Math.max(Math.abs(va), Math.abs(vb), 1e-9) && Math.abs(va - vb) > 1e-6) { if (va < vb) ca = 'best'; else cb = 'best'; }
    }
    h += '<tr><td>' + def[0] + '</td>' + (mA ? '<td class="' + ca + '">' + a.s + '</td>' : '') + '<td class="' + cb + '">' + b.s + '</td></tr>';
  });
  h += '</tbody></table>';
  if (mA) h += '<p class="foot" style="margin-top:8px">Green marks the lower value of each pair. Run A: ' + describeCfg(runA.cfg) + '</p>';
  else h += '<p class="foot" style="margin-top:8px">Pin this run as Run A, change one parameter, and the two runs line up here and on the charts.</p>';
  $('#metrics').innerHTML = h;
  $('#clearA').disabled = !runA;
}
function describeCfg(c) { const save = cfg; cfg = c; const s = describe(); cfg = save; return s; }
function renderDiag() {
  const items = E.diagnose(data, runA ? runA.data : null);
  $('#diag').innerHTML = items.map((x) => '<li class="' + x.kind + '">' + x.text + '</li>').join('') || '<li class="info">Change a parameter or press Play.</li>';
  const pr = PRESETS.find((p) => p.id === presetId);
  $('#caption').textContent = pr ? pr.cap : 'Custom scenario. Change one parameter at a time, pin the run as Run A, and compare.';
}
function renderTable() {
  const d = data, step = Math.round(10 / d.dtRec);
  let h = '<table><thead><tr><th>t (s)</th><th>SP (cm)</th><th>PV (cm)</th><th>u (%)</th><th>Fin (L/min)</th><th>Fout (L/min)</th></tr></thead><tbody>';
  for (let i = 0; i < d.t.length; i += step) h += '<tr><td>' + d.t[i].toFixed(0) + '</td><td>' + (d.spUsed ? fx(d.sp[i], 1) : '—') + '</td><td>' + fx(d.pv[i], 2) + '</td><td>' + fx(d.u[i], 1) + '</td><td>' + fx(d.fin[i], 2) + '</td><td>' + fx(d.fout[i], 2) + '</td></tr>';
  $('#dataTable').innerHTML = h + '</tbody></table>';
}
function renderHover() {
  const s = sampleAt(data, play.hoverT !== null ? play.hoverT : play.t);
  const open = cfg.mode === 'open';
  $('#hoverStrip').innerHTML = '<span>t <b>' + fx(s.t, 1) + ' s</b></span><span>PV <b>' + fx(s.pv, 1) + ' cm</b></span>' + (open ? '' : '<span>SP <b>' + fx(s.sp, 1) + ' cm</b></span>') +
    '<span>u <b>' + fx(s.u, 1) + ' %</b></span><span>Fin <b>' + fx(s.fin, 2) + '</b></span><span>Fout <b>' + fx(s.fout, 2) + '</b></span><span>Fin−Fout <b>' + sg(s.net, 2) + ' L/min</b></span>';
}
function renderEq() {
  $('#eqs').innerHTML =
    '<div>Mass balance:      A · dh/dt = Fin − Fout</div>' +
    '<div>Inlet:             Fin = Fmax · u/100 + Fd        (valve flow + extra inlet flow)</div>' +
    '<div>Gravity outlet:    Fout = Cv · √h                (self-regulating)</div>' +
    '<div>Constant outlet:   Fout = Fs                     (integrating)</div>' +
    '<div>Steady state:      Fin = Cv · √hs  →  hs = (Fin / Cv)²</div>' +
    '<div>Linearized:        A · dΔh/dt = ΔFin − (Cv / 2√hs) · Δh</div>' +
    '<div>                   G(s) = K / (τs + 1),  τ = 2A√hs / Cv,  K = 2√hs / Cv  (level per unit inlet flow)</div>' +
    '<div>Controller:        u = bias + Kc·e + (Kc/τI)∫e dt − Kc·τD·dPV/dt,   e = SP − PV</div>' +
    '<div>Hold position:     u = 100 · (Cv·√SP − Fd) / Fmax    (clamped to 0–100%)</div>';
}

/* ---------------- playback ---------------- */
function renderAll() {
  const s = sampleAt(data, play.t);
  renderTank(s); renderReadouts(s); renderHover();
  if (chart1) { chart1.draw(); chart2.draw(); }
  $('#scrub').value = Math.round(play.t / cfg.duration * 1000);
  $('#timeRead').textContent = fx(play.t, 0) + ' / ' + cfg.duration + ' s';
  $('#btnPlay').textContent = play.playing ? '⏸ Pause' : '▶ Play';
  $('#app').classList.toggle('playing', play.playing);
  document.body.classList.toggle('playing', play.playing);
}
function loop(ts) {
  if (!play.playing) return;
  const dtr = Math.min(0.1, (ts - play.last) / 1000); play.last = ts;
  const rate = cfg.duration / 30 * play.speed;
  play.t += rate * dtr;
  const s = sampleAt(data, play.t);
  play.pos.inn += s.fin * 7 * dtr; play.pos.out += s.fout * 7 * dtr;
  if (play.t >= cfg.duration) { play.t = cfg.duration; play.playing = false; renderAll(); finishRun(); return; }
  renderAll();
  requestAnimationFrame(loop);
}
function startPlay() {
  if (predict.on && (play.t <= 0.01 || play.t >= cfg.duration - 1e-6) && predict.choice === null) { showPredict(); return; }
  if (play.t >= cfg.duration - 1e-6) play.t = 0;
  if (play.t <= 0.01) hidePredictResult();
  play.playing = true; play.last = performance.now();
  requestAnimationFrame(loop); renderAll();
}
function stopPlay() { play.playing = false; }
function restart() { stopPlay(); play.t = 0; renderAll(); startPlay(); }

/* ---------------- predict ---------------- */
const OUT_TXT = {
  closed: { settle: 'The level settles at the target', offset: 'The level settles but misses the target (steady-state offset)', oscillate: 'The level oscillates and keeps oscillating', runaway: 'The tank overflows or runs empty' },
  open: { settle: 'The level settles at a new steady value', oscillate: 'The level oscillates', runaway: 'The tank overflows or runs empty' }
};
function showPredict() {
  const box = $('#predictBox'), set = OUT_TXT[cfg.mode];
  box.hidden = false;
  box.innerHTML = '<div class="predict"><h3>What will the level do?</h3>' +
    Object.keys(set).map((k) => '<label><input type="radio" name="pred" value="' + k + '"> ' + set[k] + '</label>').join('') +
    '<div class="row"><button class="btn primary" type="button" id="predGo" disabled>Lock in and run</button></div></div>';
  $$('input[name=pred]', box).forEach((r) => r.addEventListener('change', () => { $('#predGo').disabled = false; }));
  $('#predGo').addEventListener('click', () => {
    predict.choice = $('input[name=pred]:checked', box).value;
    box.innerHTML = '<div class="predict"><b>Prediction locked:</b> ' + set[predict.choice] + '</div>';
    startPlay();
  });
}
function hidePredictResult() { if (!predict.choice) $('#predictBox').hidden = true; }
function finishRun() {
  if (!predict.on || predict.choice === null) return;
  const actual = E.classifyOutcome(data), set = OUT_TXT[cfg.mode], ok = actual === predict.choice;
  const why = E.diagnose(data, null).filter((x) => x.kind !== 'compare').map((x) => x.text).slice(0, 3).join(' ');
  $('#predictBox').innerHTML = '<div class="predict"><h3>' + (ok ? 'Your prediction matched' : 'Your prediction did not match') + '</h3>' +
    '<p>You predicted: <b>' + set[predict.choice] + '</b></p><p>The simulation shows: <b>' + (set[actual] || actual) + '</b></p><div class="result">' + why + '</div></div>';
  predict.choice = null;
}
function resetPredict() { predict.choice = null; $('#predictBox').hidden = true; }

/* ---------------- run lifecycle ---------------- */
function recompute() {
  if (cfg.process === 'integrating') cfg.models = 'nl';
  data = E.simulate(cfg);
  play.t = cfg.duration; stopPlay();
  syncControls(); renderStatus(); renderOp(); renderMetrics(); renderDiag(); renderTable();
  refreshCharts();
  renderAll();
}
function changed(key) {
  presetId = null; $$('.chip').forEach((c) => c.setAttribute('aria-pressed', 'false'));
  resetPredict();
  if (key === 'process' && cfg.process === 'integrating') cfg.models = 'nl';
  recompute();
}
function loadPreset(id) {
  const p = PRESETS.find((x) => x.id === id);
  cfg = E.mk(p.cfg); presetId = id;
  runA = p.A ? { cfg: E.mk(Object.assign({}, p.cfg, p.A)), data: null } : null;
  if (runA) runA.data = E.simulate(runA.cfg);
  $$('.chip').forEach((c) => c.setAttribute('aria-pressed', c.dataset.id === id ? 'true' : 'false'));
  resetPredict();
  recompute();
}
function buildPresets() {
  $('#presets').innerHTML = TIERS.map((t, i) => '<div class="tier"><h2>' + t + '</h2><div class="chips">' +
    PRESETS.filter((p) => p.tier === i).map((p) => '<button type="button" class="chip" data-id="' + p.id + '" aria-pressed="false">' + p.label + '</button>').join('') + '</div></div>').join('');
  $$('.chip').forEach((c) => c.addEventListener('click', () => loadPreset(c.dataset.id)));
}

/* ---------------- self-checks ---------------- */
function runChecks() {
  const res = E.runSelfChecks();
  const ok = res.filter((r) => r.pass).length;
  $('#checkList').innerHTML = res.map((r) => '<li><span class="' + (r.pass ? 'pass' : 'fail') + '">' + (r.pass ? '✓' : '✗') + '</span><span>' + r.name + '</span><span class="d">' + r.detail + '</span></li>').join('');
  $('#checkBadge').textContent = ok + '/' + res.length + ' passed';
}

/* ---------------- boot ---------------- */
function boot() {
  buildPresets(); buildControls(); initReadouts(); initTank(); renderEq();
  try { makeCharts(); } catch (err) { console.error(err); chart1 = chart2 = null; $('#cw1').innerHTML = '<p class="foot" style="padding:20px">The charts could not start. The rest of the simulator still works.</p>'; $('#cw2').hidden = true; }
  const cls = store.get('gdt-classroom') === '1';
  $('#classroom').checked = cls; document.body.classList.toggle('classroom', cls);
  $('#classroom').addEventListener('change', (e) => {
    document.body.classList.toggle('classroom', e.target.checked); store.set('gdt-classroom', e.target.checked ? '1' : '0');
    if (chart1) { applyChartTheme(); chart1.resize(); chart2.resize(); }
  });
  $('#predictOn').addEventListener('change', (e) => { predict.on = e.target.checked; resetPredict(); });
  $('#btnPlay').addEventListener('click', () => { if (play.playing) { stopPlay(); renderAll(); } else startPlay(); });
  $('#btnReplay').addEventListener('click', restart);
  $('#scrub').addEventListener('input', (e) => { stopPlay(); play.t = Number(e.target.value) / 1000 * cfg.duration; renderAll(); });
  $('#speed').addEventListener('input', (e) => { play.speed = Number(e.target.value); $('#speedRead').textContent = play.speed + '×'; });
  $('#pinA').addEventListener('click', () => { runA = { cfg: E.mk(cfg), data }; renderMetrics(); renderDiag(); refreshCharts(); renderAll(); });
  $('#clearA').addEventListener('click', () => { runA = null; renderMetrics(); renderDiag(); refreshCharts(); renderAll(); });
  $('#runChecks').addEventListener('click', runChecks);
  document.addEventListener('keydown', (e) => {
    if (e.target.closest && e.target.closest('input,select,textarea,button')) return;
    if (document.body.dataset.tab && document.body.dataset.tab !== 'app') return;
    if (e.code === 'Space') { e.preventDefault(); if (play.playing) { stopPlay(); renderAll(); } else startPlay(); }
    if (e.key === 'r' || e.key === 'R') restart();
  });
  const onTheme = () => { applyChartTheme(); renderAll(); };
  if (window.matchMedia) { try { window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', onTheme); } catch (e) { /* older browsers */ } }
  new MutationObserver(onTheme).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
  loadPreset('sp');
  setTimeout(runChecks, 400);
  window.__app = { get cfg() { return cfg; }, get data() { return data; }, play, loadPreset, startPlay, restart, PRESETS, chart: () => [chart1, chart2] };
}
boot();
})();
