/* Cobra Box log analyzer + virtual dyno. One file, no dependencies, no page code: the phone page, the tuner app and
   Node all use it as it is.  const r = CobraLog.analyze(csvText, {weight_lb: 3650})
   Columns are found by name, so extra or missing columns are fine.
   The tuner app runs it in Qt's JavaScript engine, which has no object spread ({ ...x }): use Object.assign. */
(function (root, make) { if (typeof module === 'object' && module.exports) module.exports = make(); else root.CobraLog = make(); })(typeof self !== 'undefined' ? self : this, function () {
'use strict';
// Defaults: 1996 Cobra, TKX, 3.73. Anything here can be passed in, so another car only needs its own numbers.
const CAR = { gears: [3.27, 1.98, 1.34, 1.00, 0.72], axle: 3.73, tire_revs_mile: 805, weight_lb: 3650, cda_m2: 0.73, crr: 0.013,
  mph_lag_s: 0.75, wot_tp: 80, lean_wot_afr: 13.2, air_psi: 14.7 };      // tire and MPH lag: measured in the Dec 2026 drive logs
const clock = t => Math.floor(t / 60) + ':' + String(Math.floor(t % 60)).padStart(2, '0');
const LB = 0.45359237, MPH = 0.44704, HP = 745.7, G = 9.80665;
const ok = v => v === v && v != null;
const mean = a => a.reduce((s, v) => s + v, 0) / a.length;
const median = a => { const b = a.slice().sort((x, y) => x - y), n = b.length; return n ? (n % 2 ? b[n >> 1] : (b[n / 2 - 1] + b[n / 2]) / 2) : NaN; };

function parse(text) {
  const lines = text.split(/\r?\n/), head = lines[0].trim().split(','), c = {};
  if (!head.includes('time_s') || !head.includes('rpm')) throw new Error('This is not a Cobra Box drive log (no time_s and rpm columns).');
  head.forEach(h => c[h] = []);
  for (let i = 1; i < lines.length; i++) {
    const f = lines[i].split(','); if (f.length < head.length) continue;      // blank, or cut off when the key went off
    for (let k = 0; k < head.length; k++) { const s = f[k].trim(); c[head[k]].push(s === '' ? NaN : +s); }
  }
  c.n = c.time_s.length;
  if (!c.n) throw new Error('The log has no data rows.');
  return c;
}
const col = (c, name) => c[name] || new Array(c.n).fill(NaN);

// Tire revs per mile from steady cruising, so RPM converts to the same speed the PCM reports.
function tireRevs(c, car) {
  const v = [], mph = col(c, 'mph'), gear = col(c, 'gear'), tp = col(c, 'tp_pct');
  for (let i = 5; i < c.n; i++) {
    const g = car.gears[gear[i] - 1];
    if (g && mph[i] > 35 && gear[i] === gear[i - 5] && Math.abs(c.rpm[i] - c.rpm[i - 5]) < 25 && Math.abs(mph[i] - mph[i - 5]) < 0.7 && !(tp[i] > 50)) v.push(c.rpm[i] * 60 / (mph[i] * g * car.axle));
  }
  const m = median(v);
  return v.length >= 50 && Math.abs(m / car.tire_revs_mile - 1) < 0.08 ? { v: m, from: 'log' } : { v: car.tire_revs_mile, from: 'default' };
}

/* ---- Fuel trims. Positive = the PCM is adding fuel (the tune is lean there).
   Two traps, both seen in real logs:
   - In open loop this PCM reports its planned enrichment as short-term trim (+15% at high load), so those rows are not
     trims. The loop column (firmware v2.5: 1 = closed loop) settles it. Without it: skip high load, and skip spells where
     both banks read the same and don't move, which closed loop never does for long.
   - Over OBD each trim and the airflow are read about every 5 s, at different moments, so only driving that was steady for
     the last 5 s counts. ---- */
function trims(c) {
  const s1 = col(c, 'stft1'), l1 = col(c, 'ltft1'), s2 = col(c, 'stft2'), l2 = col(c, 'ltft2'), tp = col(c, 'tp_pct'), maf = col(c, 'maf_gs'), ect = col(c, 'ect_f'), load = col(c, 'load_pct'), loop = col(c, 'loop');
  let from = 0;
  const steady = i => {
    while (c.time_s[i] - c.time_s[from] > 5) from++;
    if (!from) return false;
    let tl = tp[i], th = tl, rl = c.rpm[i], rh = rl, still = Math.abs(s1[i] - s2[i]) < 0.9;
    for (let k = from; k < i; k++) { if (tp[k] < tl) tl = tp[k]; if (tp[k] > th) th = tp[k]; if (c.rpm[k] < rl) rl = c.rpm[k]; if (c.rpm[k] > rh) rh = c.rpm[k]; if (s1[k] !== s1[i] || s2[k] !== s2[i]) still = false; }
    return th - tl < 5 && rh - rl < 400 && (ok(loop[i]) ? loop[i] === 1 : !still && !(load[i] > 65));
  };
  if (!c.stft1 || !c.stft2) return { rows: 0, none: true };
  const rows = [];
  for (let i = 0; i < c.n; i++) {
    if (!(c.rpm[i] > 500 && ect[i] > 160 && tp[i] < 60) || !steady(i)) continue;
    const a = s1[i] + l1[i], b = s2[i] + l2[i]; if (!ok(a) || !ok(b)) continue;
    rows.push({ rpm: c.rpm[i], load: load[i], maf: maf[i], a, b, t: (a + b) / 2 });
  }
  if (rows.length < 50) return { rows: rows.length };
  const bin = (key, edges, min) => edges.slice(0, -1).map((lo, k) => { const r = rows.filter(x => x[key] >= lo && x[key] < edges[k + 1]);
    return { lo, hi: edges[k + 1], n: r.length, trim: r.length >= min ? mean(r.map(x => x.t)) : NaN, b1: r.length >= min ? mean(r.map(x => x.a)) : NaN, b2: r.length >= min ? mean(r.map(x => x.b)) : NaN }; });
  const RPM = [500, 1000, 1500, 2000, 2500, 3000, 4000, 7500], LOAD = [0, 20, 30, 40, 50, 60, 80, 101];
  const map = LOAD.slice(0, -1).map((lo, y) => RPM.slice(0, -1).map((rl, x) => { const r = rows.filter(q => q.load >= lo && q.load < LOAD[y + 1] && q.rpm >= rl && q.rpm < RPM[x + 1]); return { n: r.length, trim: r.length >= 20 ? mean(r.map(q => q.t)) : NaN }; }));
  return { rows: rows.length, avg: mean(rows.map(r => r.t)), b1: mean(rows.map(r => r.a)), b2: mean(rows.map(r => r.b)), maf: bin('maf', [0, 5, 10, 15, 20, 30, 40, 60, 90, 400], 150), map, RPM, LOAD };
}

/* ---- Knock counters (8-bit, they wrap). Columns come with firmware v2.5. ---- */
function knock(c) {
  const k = col(c, 'knock_all'), sp = col(c, 'spark_deg'), load = col(c, 'load_pct'), ev = [];
  // Starting the engine makes counts of its own, and the box can be 3 s late in seeing them: skip the first 4 s of running.
  let last = NaN, start = NaN, seen = 0;
  for (let i = 0; i < c.n; i++) {
    if (!(c.rpm[i] > 700)) start = NaN; else if (!ok(start)) start = c.time_s[i];
    if (!(k[i] >= 0)) continue; seen++;
    if (ok(last) && k[i] !== last && c.time_s[i] - start > 4) { const d = (k[i] - last + 256) % 256; if (d < 128) ev.push({ t: c.time_s[i], n: d, rpm: c.rpm[i], load: load[i], spark: sp[i] }); }
    last = k[i];
  }
  return { logged: seen > 0, events: ev, total: ev.reduce((s, e) => s + e.n, 0) };
}

/* ---- Virtual dyno ----
   In one locked gear RPM gives road speed far more finely than the PCM's MPH. Wheel power = speed x (force to accelerate
   the car + air drag + rolling drag). Slope of the road is not known, so it reads as power. The engine, clutch and rear
   wheels get no credit for their own spin-up, as on a chassis dyno and in the tuner app's road_power.py.
   The PCM's MPH runs about 0.75 s late, so in a hard pull the log's gear column drops to 0 or shows the wrong gear.
   The gear is worked out here instead, from RPM against the MPH logged 0.75 s later. */
function dyno(c, car, tire) {
  const tp = col(c, 'tp_pct'), mph = col(c, 'mph'), afr = col(c, 'afr'), sp = col(c, 'spark_deg'), iat = col(c, 'iat_f'), slot = col(c, 'tune_slot');
  const pulls = [], skipped = []; let i = 0;
  while (i < c.n) {
    if (!(tp[i] > car.wot_tp)) { i++; continue; }
    let j = i; while (j + 1 < c.n && tp[j + 1] > car.wot_tp && c.time_s[j + 1] - c.time_s[j] < 0.5 && c.rpm[j + 1] > c.rpm[j] - 60) j++;
    const p = pull(i, j); if (p) (p.why ? skipped : pulls).push(p);
    i = j + 1;
  }
  return { pulls, skipped, tire };

  // Gear whose speed fits the late MPH over the pull, or 0 when none does (wheelspin, clutch slip).
  function lockedGear(a, b) {
    const ratio = []; let q = a;
    for (let k = a; k <= b; k++) {
      while (q < c.n && c.time_s[q] < c.time_s[k] + car.mph_lag_s) q++;
      if (q < c.n && mph[q] > 10) ratio.push(c.rpm[k] * 60 / (mph[q] * car.axle * tire.v));
    }
    const m = median(ratio); let best = 0;
    car.gears.forEach((r, k) => { if (Math.abs(m / r - 1) < 0.08) best = k + 1; });
    return best;
  }

  function pull(a, b) {
    const t0 = c.time_s[a], info = { t: t0, gear: 0, rpm_lo: c.rpm[a], rpm_hi: c.rpm[b] }, why = w => Object.assign(info, { why: w });
    if (c.rpm[b] - c.rpm[a] < 800) return null;                                       // a stab of throttle, not a pull
    const g = info.gear = lockedGear(a, b);
    if (!g) return why('wheelspin or clutch slip');
    if (g < 2) return why('1st gear');
    if (c.rpm[b] - c.rpm[a] < 1200 || c.time_s[b] - t0 < 1.5) return why('too short');
    // The log repeats a reading until the next one arrives: keep only rows where RPM changed.
    const T = [], R = []; for (let k = a; k <= b; k++) if (ok(c.rpm[k]) && (k === a || c.rpm[k] !== c.rpm[k - 1])) { T.push(c.time_s[k]); R.push(c.rpm[k]); }
    if (T.length < 12) return why('too few RPM readings');
    const over = car.gears[g - 1] * car.axle, toMs = 60 / (over * tire.v) * MPH;       // engine rpm -> m/s
    const m = car.weight_lb * LB, mi = m + 29 /* kg, front wheels */, rho = 1.225 * (car.air_psi / 14.696) * 518.67 / ((median(iat.slice(a, b + 1).filter(ok)) || 70) + 459.67);
    // +/- seconds in each slope fit: at least 3 readings each side, wider on long pulls where RPM climbs slowly.
    // 0.55 s: ten real 2nd gear pulls repeat within about 3 hp (0.35 s: 11 hp, RPM readings arrive unevenly).
    const pts = [], W = Math.max(0.55, 3.2 * median(T.slice(1).map((x, k) => x - T[k])), 0.05 * (T[T.length - 1] - T[0]));
    for (let r = Math.ceil(R[0] / 100) * 100; r <= R[R.length - 1]; r += 100) {
      let k = R.findIndex(v => v >= r); if (k < 1) continue;
      const tc = T[k - 1] + (T[k] - T[k - 1]) * (r - R[k - 1]) / (R[k] - R[k - 1]);
      if (tc - W < T[0] - 0.02 || tc + W > T[T.length - 1] + 0.02) continue;           // no one-sided fits at the ends
      // Quadratic fit; its slope at the middle is the acceleration.
      let n = 0, s2 = 0, s1 = 0, s3 = 0, s4 = 0, y0 = 0, y1 = 0, y2 = 0;
      for (let q = 0; q < T.length; q++) { const x = T[q] - tc; if (Math.abs(x) > W) continue; const y = R[q] - r; n++; s1 += x; s2 += x * x; s3 += x ** 3; s4 += x ** 4; y0 += y; y1 += x * y; y2 += x * x * y; }
      if (n < 5) continue;
      const D = n * (s2 * s4 - s3 * s3) - s1 * (s1 * s4 - s3 * s2) + s2 * (s1 * s3 - s2 * s2);
      const acc = (n * (y1 * s4 - y2 * s3) - y0 * (s1 * s4 - s3 * s2) + s2 * (s1 * y2 - s2 * y1)) / D * toMs;
      const v = r * toMs, hp = v * (mi * acc + 0.5 * rho * car.cda_m2 * v * v + car.crr * m * G) / HP;
      if (ok(hp)) pts.push({ rpm: r, hp });
    }
    if (pts.length < 8) return why('too few RPM readings');
    const sm = pts.map((p, k) => ({ rpm: p.rpm, hp: mean(pts.slice(Math.max(0, k - 2), k + 3).map(q => q.hp)) })).map(p => ({ rpm: p.rpm, hp: p.hp, tq: p.hp * 5252 / p.rpm }));
    const best = f => sm.reduce((x, y) => y[f] > x[f] ? y : x), rng = (arr) => { const v = arr.slice(a, b + 1).filter(ok); return v.length ? [Math.min(...v), Math.max(...v)] : null; };
    // Skip the first half second for AFR: the wideband is still catching up.
    const s = c.time_s.findIndex(t => t >= t0 + 0.5), av = afr.slice(s, b + 1).filter(ok);
    return Object.assign(info, { secs: c.time_s[b] - t0, pts: sm, hp: best('hp'), tq: best('tq'), afr: av.length ? [Math.min(...av), Math.max(...av)] : null, spark: rng(sp), iat: rng(iat), slot: slot[a] });
  }
}

/* ---- What it means, worst first ---- */
function findings(r, car) {
  const f = [], add = (level, title, text) => f.push({ level, title, text }), pc = v => (v > 0 ? '+' : '') + v.toFixed(1) + '%';
  if (r.lean.length) {
    const e = r.lean.reduce((x, y) => y.afr > x.afr ? y : x), n = r.lean.length;
    add('bad', 'Lean at full throttle' + (n > 1 ? `, ${n} times` : ''), `${n > 1 ? 'Worst: ' : ''}${e.afr.toFixed(1)} AFR for ${e.secs.toFixed(1)} s from ${Math.round(e.rpm)} RPM at ${clock(e.t)}. Do not repeat the pull until you know why.`);
  }
  if (r.knock.total) { const e = r.knock.events.reduce((x, y) => y.n > x.n ? y : x); add('warn', `${r.knock.total} knock counts`, `Seen near ${Math.round(e.rpm)} RPM${ok(e.load) ? `, ${Math.round(e.load)}% load` : ''}${ok(e.spark) ? `, ${e.spark.toFixed(0)}° spark` : ''}, ${clock(e.t)}. The box reads the counter about every 3 seconds, so the RPM is approximate, and engine noise can also trip the sensor.`); }
  const t = r.trims;
  if (t.none) add('info', 'No fuel trims in this log', 'Only the box and the full QuarterHorse RAM logs have them.');
  else if (t.avg == null) add('info', 'Not enough warm, steady driving', 'Fuel trims need a few minutes of cruising with coolant over 160 °F.');
  else {
    const m = t.maf.filter(b => ok(b.trim)), worst = m.length ? m.reduce((x, y) => Math.abs(y.trim) > Math.abs(x.trim) ? y : x) : null;
    if (worst && Math.abs(worst.trim) >= 5) add(Math.abs(worst.trim) >= 12 ? 'warn' : 'info', `Fuel is off ${pc(worst.trim)} at ${worst.lo}-${worst.hi} g/s airflow`, worst.trim > 0 ? 'The PCM is adding fuel there.' : 'The PCM is removing fuel there.');
    else add('good', 'Fuel trims look good', `Average ${pc(t.avg)}, and no airflow range is off by 5% or more.`);
    if (Math.abs(t.b1 - t.b2) >= 5) add('warn', 'The two banks disagree', `Bank 1 ${pc(t.b1)}, bank 2 ${pc(t.b2)}. That points to one side: a leak, an injector or an O2 sensor, not the MAF curve.`);
    const lo = m[0], hi = m[m.length - 1];
    if (m.length > 2 && lo.trim > 8 && hi.trim < lo.trim - 6) add('info', 'Pattern fits a vacuum leak', 'Trims are high at low airflow and settle as airflow rises.');
  }
  const o = { bad: 0, warn: 1, info: 2, good: 3 }; return f.sort((a, b) => o[a.level] - o[b.level]);
}

// Same rule as the box's alert: past the first 0.5 s of full throttle (or of the next gear), above 3,000 RPM, lean for 0.4 s without a break.
// Falling RPM doesn't count: over OBD the throttle is read about once a second, so after a lift the log still says full
// throttle while the engine is already coasting lean, or in the middle of a shift.
// One entry per spell at full throttle, with its longest lean stretch. AFR is the average over that stretch, not one spike.
function leanEvents(c, car) {
  const tp = col(c, 'tp_pct'), afr = col(c, 'afr'), out = []; let since = NaN, run = null, worst = null, k = 0;
  const endRun = i => { if (run && c.time_s[i - 1] - run.t >= 0.4 && (!worst || c.time_s[i - 1] - run.t > worst.secs)) worst = { t: run.t, secs: c.time_s[i - 1] - run.t, afr: mean(run.v), rpm: run.rpm, rpm_hi: c.rpm[i - 1] }; run = null; };
  for (let i = 0; i <= c.n; i++) {
    if (i === c.n || !(tp[i] > car.wot_tp)) { endRun(i); if (worst) out.push(worst); worst = null; since = NaN; continue; }
    if (!ok(since)) since = c.time_s[i];
    while (c.time_s[i] - c.time_s[k] > 0.25) k++;
    if (c.rpm[i] < c.rpm[k]) since = c.time_s[i];
    if (c.time_s[i] - since > 0.5 && c.rpm[i] > 3000 && afr[i] > car.lean_wot_afr) { if (!run) run = { t: c.time_s[i], rpm: c.rpm[i], v: [] }; run.v.push(afr[i]); }
    else endRun(i);
  }
  return out;
}

function analyze(text, opt) {
  const car = Object.assign({}, CAR, opt), c = parse(text), tire = tireRevs(c, car);
  const r = { secs: c.time_s[c.n - 1] - c.time_s[0], rows: c.n, trims: trims(c), knock: knock(c), lean: leanEvents(c, car), dyno: dyno(c, car, tire) };
  r.findings = findings(r, car); return r;
}
// Average difference between two pulls over the RPM both cover.
function compare(a, b) {
  const m = new Map(a.pts.map(p => [p.rpm, p])), both = b.pts.filter(p => m.has(p.rpm)); if (both.length < 5) return null;
  return { lo: both[0].rpm, hi: both[both.length - 1].rpm, hp: mean(both.map(p => p.hp - m.get(p.rpm).hp)), tq: mean(both.map(p => p.tq - m.get(p.rpm).tq)) };
}
return { analyze, compare, clock, CAR };
});
