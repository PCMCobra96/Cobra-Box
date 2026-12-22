// node test/analyzer.test.js : a simulated drive with a KNOWN power curve, trims, knock and lean spot, logged the way the box logs:
// MPH runs 0.75 s late, and the gear column drops to 0 when late MPH doesn't fit the gear.
const L = require('../analyzer.js'), assert = require('assert'), fs = require('fs');
const HEAD = 'time_s,rpm,mph,gear,tp_pct,load_pct,maf_gs,spark_deg,afr,wb_v,oil_psi,ect_f,iat_f,stft1,ltft1,stft2,ltft2,tune_slot,knock_all';
const trueHp = (r, k) => k * (270 - 270 * ((r - 6000) / 5200) ** 2);          // peak 270 whp at 6,000
let seed = 7; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647 - 0.5;
function drive({ k = 1, lean = false, bank = 0, spin = false, hz = 10, gear = 3 } = {}) {
  const C = L.CAR, rows = []; let t = 0, kn = 250;
  const put = (rpm, mph, g, tp, load, maf, afr, tr) => rows.push([t.toFixed(2), Math.round(rpm), mph.toFixed(1), g, tp, load.toFixed(0), maf.toFixed(2), 22, afr.toFixed(2), 1, 50, 195, 80, tr.toFixed(1), '1.0', (tr + bank + (tp < 80 ? rnd() * 2 : 0)).toFixed(1), '1.0', 1, kn].join(','));
  for (let s = 0; s < 6; s++) for (let i = 0; i < 400; i++, t += 0.1) { const rpm = 1500 + s * 200 + rnd() * 10, mph = rpm * 60 / (0.72 * 3.73 * 805); put(rpm, mph, 5, 25, 25 + s * 5, [5, 12, 18, 25, 45, 70][s], 14.6, (s === 4 ? 9 : 1) + rnd()); }
  const over = C.gears[gear - 1] * C.axle, ms = 60 / (over * 805) * 0.44704, m = C.weight_lb * 0.45359237, mi = m + 29, rho = 1.225 * 518.67 / 539.67 * (14.7 / 14.696);
  let rpm = 2400, held = rpm, nextR = 0, nextLog = t; const past = []; const dt = 0.002;
  while (rpm < 6800) {
    const v = rpm * ms, F = trueHp(rpm, k) * 745.7 / v - 0.5 * rho * C.cda_m2 * v * v - C.crr * m * 9.80665; rpm += F / mi / ms * dt; t += dt; past.push(v);
    if (t >= nextR) { held = Math.round(rpm * 4) / 4; nextR = t + 1 / hz * (1 + rnd() * 0.3); }
    if (t >= nextLog) { nextLog += 0.04; if (rpm > 5000 && kn < 253 + 256) kn = kn === 255 ? 0 : kn === 250 ? 255 : kn; const late = past[Math.max(0, past.length - 1 - 375)] / 0.44704 * (spin ? 0.85 : 1), fits = Math.abs(held * ms / 0.44704 / late - 1) < 0.07; put(held, late, fits ? gear : 0, 88, 90, 200, lean && rpm > 5500 ? 13.9 : 12.6, 0); }
  }
  return HEAD + '\n' + rows.join('\n') + '\n12.3,45';     // last line cut off, as on a key-off
}
module.exports = { drive };
if (require.main === module) {
  for (const gear of [2, 3, 4]) for (const hz of [6, 10, 20]) {
    const r = L.analyze(drive({ gear, hz })), p = r.dyno.pulls[0];
    if (!p) { console.log(`gear ${gear} at ${hz} Hz: skipped`, r.dyno.skipped.map(s => s.why)); continue; }
    const e = p.pts.map(q => (q.hp / trueHp(q.rpm, 1) - 1) * 100);
    console.log(`gear ${gear} at ${hz} Hz: peak ${p.hp.hp.toFixed(1)} at ${p.hp.rpm} (true 270 at 6000), ${p.secs.toFixed(1)} s, worst point ${Math.max(...e.map(Math.abs)).toFixed(1)}%`);
    if (gear >= 3) assert(Math.abs(p.hp.hp - 270) < 8);
  }
  const a = L.analyze(drive()), b = L.analyze(drive({ k: 1.05, lean: true, bank: 8 })), d = L.compare(a.dyno.pulls[0], b.dyno.pulls[0]);
  console.log('5% more power reads', d.hp.toFixed(1), 'hp average', d.lo, '-', d.hi);
  assert(d.hp > 8 && d.hp < 16);
  assert.equal(a.knock.total, 6); assert.equal(a.lean.length, 0); assert.equal(b.lean.length, 1);
  assert(a.findings.some(f => /off \+10\.\d% at 40-60/.test(f.title))); assert(b.findings.some(f => /banks disagree/.test(f.title))); assert.equal(b.findings[0].level, 'bad');
  assert.equal(L.analyze(drive({ spin: true })).dyno.skipped[0].why, 'wheelspin or clutch slip');
  // Open loop at high load: the PCM reports its planned +15% as trim on both banks. Not a trim, with or without the loop column.
  const cruise = (i, on, loop) => [i * 0.1, 2500, 60, 4, 45, on ? 80 : 40, on ? 100 : 25, 28, 14.6, 1, 50, 190, 80, on ? 15.6 : i % 7 - 3, 0, on ? 15.6 : i % 5 - 2, 0, 1, 0, loop].join(',');
  for (const col of [',loop', '']) {
    const f = L.analyze([HEAD + col, ...Array.from({ length: 900 }, (_, i) => { const l = cruise(i, i > 450, i > 450 ? 0 : 1); return col ? l : l.replace(/,\d$/, ''); })].join('\n')).trims;
    assert(f.rows > 300 && !(f.maf[8].n > 0) && Math.abs(f.avg) < 1);
  }
  // Lift at 5,000 RPM with the throttle reading a second late: lean coasting is not a lean pull.
  const lift = (t, rpm, tp, afr) => [t, rpm, 60, 0, tp, 90, 200, 28, afr, 1, 50, 190, 80, 0, 0, 0, 0, 1, 0].join(',');
  assert.equal(L.analyze([HEAD, ...Array.from({ length: 50 }, (_, i) => lift(i * 0.04, 4000 + i * 20, 90, 12.6)), ...Array.from({ length: 25 }, (_, i) => lift(2 + i * 0.04, 5000 - i * 30, 90, 17.6))].join('\n')).lean.length, 0);
  // The starter makes knock counts of its own: they don't count.
  const row = (t, rpm, kn) => [t, rpm, 0, 0, 20, 20, 5, 10, 14.6, 1, 50, 100, 80, 0, 0, 0, 0, 1, kn].join(',');
  assert.equal(L.analyze([HEAD, row(0, 200, 0), row(3, 900, 5), row(8, 900, 5), row(9, 900, 6)].join('\n')).knock.total, 1);
  assert.throws(() => L.analyze('a,b\n1,2'));
  assert.equal(L.analyze(HEAD + '\n1,,,,,,,,,,,,,,,,,,').trims.rows, 0);
  console.log(a.findings, b.findings); console.log('all passed');
}
