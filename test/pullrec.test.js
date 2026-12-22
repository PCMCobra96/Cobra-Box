// node test/pullrec.test.js : the simulated pull from analyzer.test.js, sent as the box's Bluetooth frames with late and
// bunched-up deliveries, must give the same power curve as the log.
const assert = require('assert'), L = require('../analyzer.js'), P = require('../pullrec.js'), { drive } = require('./analyzer.test.js');
let seed = 11; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
const csv = drive({ hz: 8 }), rows = csv.trim().split('\n').slice(1, -1).map(l => l.split(',').map(Number)), want = L.analyze(csv).dyno.pulls[0];
function send(late, stall, cut) {
  const out = [], rec = P.recorder(s => out.push(s)); let k = 0, n = 0, arrive = 0, held = -1;
  const pull = rows.findIndex(r => r[4] > 80), from = rows[pull][0] - 20, end = rows[rows.length - 1][0];
  for (let t = from; t < end + 6; t += 0.05, n++) {
    while (k + 1 < rows.length && rows[k + 1][0] <= t) k++;
    const r = rows[k], tp = t > end ? 0 : r[4];
    if (cut && t > end - 3) break;
    if (rnd() < stall) held = t + 0.1 + rnd() * 0.3;
    arrive = Math.max(arrive, t + rnd() * late, held > t ? held : 0);
    rec.feed({ f: 'G', r: r[1], m: r[2] }, arrive);
    if (n % 2) rec.feed({ f: 'A', tp, afr: r[8], spk: r[7], iat: r[12], ect: r[11], g: r[3], ka: -1 }, arrive);
  }
  if (cut) { rec.feed({ f: 'A', tp: 0 }, end + 5); assert(!rec.recording, 'a dropped link ends the recording'); }
  return out;
}
for (const [name, late, stall] of [['on time', 0, 0], ['up to 0.1 s late', 0.1, 0], ['held back and bunched up', 0.03, 0.03]]) {
  const got = send(late, stall); assert.equal(got.length, 1, 'one recording per pull');
  const r = L.analyze(got[0]), p = r.dyno.pulls[0], d = L.compare(want, p);
  console.log(`${name}: peak ${p.hp.hp.toFixed(1)} hp (log ${want.hp.hp.toFixed(1)}), curve ${d.hp.toFixed(1)} hp off on average, ${(got[0].length / 1024).toFixed(0)} KB`);
  assert(Math.abs(p.hp.hp - want.hp.hp) < 6 && Math.abs(d.hp) < 3 && p.gear === 3);
  assert(!r.knock.logged, 'no knock counter means blank, not zero');
}
assert.equal(send(0, 0, true).length, 1);
const idle = P.recorder(() => assert.fail('no pull, nothing to save'));
for (let t = 0; t < 60; t += 0.05) { idle.feed({ f: 'A', tp: 20 }, t); idle.feed({ f: 'G', r: 2000, m: 40 }, t); }
console.log('all passed');
