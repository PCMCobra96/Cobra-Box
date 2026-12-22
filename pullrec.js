/* Records full-throttle pulls on the phone from the box's live Bluetooth frames, so the virtual dyno needs no SD card.
     const rec = CobraPulls.recorder(done);  rec.feed(frame, seconds);   done(csvText) once a pull is over
   feed() takes the box's G frames (RPM and MPH, 20 a second) and A frames (throttle, AFR, spark..., 10 a second) with
   the time they arrived. The CSV has the drive log's column names, so analyzer.js reads it like any other log. */
(function (root, make) { if (typeof module === 'object' && module.exports) module.exports = make(); else root.CobraPulls = make(); })(typeof self !== 'undefined' ? self : this, function () {
'use strict';
const COLS = [['rpm', 'r'], ['mph', 'm'], ['gear', 'g'], ['tp_pct', 'tp'], ['spark_deg', 'spk'], ['afr', 'afr'], ['oil_psi', 'oil'], ['ect_f', 'ect'], ['iat_f', 'iat'], ['knock_all', 'ka']];
// PRE: seconds kept from before the pull (knock counts need a few seconds of running first). POST: seconds after it: the
// PCM's MPH is 0.75 s late and the knock counter is read every 3 s. GAP: longest hole in the data before a recording ends.
const WOT = 80, PRE = 5, POST = 3.5, GAP = 2, MAX = 120, STEP = 0.05;

function recorder(done) {
  let rows = [], a = null, aT = -9, on = false, lastWot = 0;
  const text = () => {
    // Bluetooth sometimes holds frames back and delivers several at once, which would bend the power curve. The box never
    // sends G frames closer together than STEP, so a frame that arrived n frames before another left at least n steps earlier.
    for (let i = rows.length - 2; i >= 0; i--) if (rows[i + 1].t - rows[i].t < STEP) rows[i].t = rows[i + 1].t - STEP;
    const t0 = rows[0].t;
    return 'time_s,' + COLS.map(c => c[0]).join(',') + '\n' + rows.map(r => (r.t - t0).toFixed(3) + ',' + r.v.join(',')).join('\n') + '\n';
  };
  const finish = () => { const s = on ? text() : ''; rows = []; on = false; if (s) done(s); };
  return {
    get recording() { return on; },
    feed(d, t) {
      if (rows.length && t - rows[rows.length - 1].t > GAP) finish();                // the link dropped
      if (d.f === 'A') { a = d; aT = t; return; }
      if (d.f !== 'G' || d.r == null || !a || t - aT > 1) return;                    // no fresh throttle reading
      const s = Object.assign({}, a, { r: d.r, m: d.m });
      rows.push({ t, v: COLS.map(c => { const v = s[c[1]]; return v == null || (c[1] === 'ka' && v < 0) ? '' : v; }) });
      if (a.tp > WOT) { on = true; lastWot = t; }
      if (on ? t - lastWot > POST || t - rows[0].t > MAX : false) finish();
      else if (!on) while (t - rows[0].t > PRE) rows.shift();
    }
  };
}
return { recorder };
});
