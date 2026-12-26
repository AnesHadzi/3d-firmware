// Run: node tests/web/live_check.mjs
import assert from 'node:assert/strict';
import { motorTransforms, apply } from '../../web/align.js';
import { liveAligner } from '../../web/live.js';

let seed = 7; const rnd = () => (seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296;
const rad = Math.PI / 180;
const rz = (a) => [Math.cos(a * rad), -Math.sin(a * rad), 0, Math.sin(a * rad), Math.cos(a * rad), 0, 0, 0, 1];
const I = { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0] };
const near = (a, b, e, msg) => assert.ok(a.every((v, i) => Math.abs(v - b[i]) < e), msg + ': ' + a + ' vs ' + b);
const station = (theta, i, more) => ({ first_frame: i, frames: 1, theta_deg: theta, tilt_x_deg: 0, tilt_y_deg: 0, shift_x_mm: 0, shift_y_mm: 0, shift_z_mm: 0, ...more });

// without the dots a station is placed by the motor angle: a point the camera saw at X (axis frame) lands on
// a box with a step on it, each station sees all of it with a little noise; stations 2..4 start wrong
function box(n, noise) {
  const out = [];
  const faces = [[[0, 0, 20], [30, 0, 0], [0, 20, 0]], [[30, 0, 10], [0, 20, 0], [0, 0, 10]], [[-30, 0, 10], [0, 0, 10], [0, 20, 0]],
    [[0, 20, 10], [0, 0, 10], [30, 0, 0]], [[0, -20, 10], [30, 0, 0], [0, 0, 10]], [[15, 8, 26], [6, 0, 0], [0, 5, 0]], [[21, 8, 23], [0, 5, 0], [0, 0, 3]]];
  const area = faces.map(([, u, v]) => Math.hypot(...u) * Math.hypot(...v)), sum = area.reduce((a, b) => a + b);
  while (out.length < n * 3) {
    let r = rnd() * sum, f = 0;
    while (r > area[f]) r -= area[f++];
    const [c, u, v] = faces[f], a = rnd() * 2 - 1, b = rnd() * 2 - 1;
    for (let k = 0; k < 3; k++) out.push(c[k] + a * u[k] + b * v[k] + (rnd() - 0.5) * noise);
  }
  return Float32Array.from(out);
}
const cam = [0, -300, 300], cam2 = [150, -300, 250];
// the live cloud: each finished station is fitted to the ones before it, the one being scanned waits at its motor angle
const three = [station(0, 0), station(-30, 1), station(-60, 2)];
const wrong = [I, { R: rz(0.8), t: [0.4, -0.3, 0.2] }, { R: rz(-0.6), t: [-0.3, 0.2, -0.2] }];
const clouds = wrong.map((w) => { const b = box(40000, 0.04), out = new Float32Array(b.length); for (let i = 0; i < b.length; i += 3) out.set(apply(w, [b[i], b[i + 1], b[i + 2]]), i); return { truth: b, seen: out }; });
const join = (count) => {   // the first `count` points of each station, one station per frame
  const n = count.reduce((a, b) => a + b), pos = new Float32Array(n * 3), frame = new Uint32Array(n);
  let at = 0;
  count.forEach((c, k) => { pos.set(clouds[k].seen.subarray(0, c * 3), at * 3); frame.fill(k, at, at + c); at += c; });
  return { pos, frame, src: new Uint8Array(n).fill(2), n };
};
const cams = Float32Array.from([0, 1, 2].flatMap(() => [0, -300, 300, 150, -300, 250]));
// Where station 1 ended up (the fit may move everything together a little): a rigid map of its points, from three of them.
const frameOf = (a, b, c) => { const u = [0, 1, 2].map((i) => b[i] - a[i]), v = [0, 1, 2].map((i) => c[i] - a[i]);
  const unit = (w) => w.map((x) => x / Math.hypot(...w)), x = unit(u), z = unit([u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]);
  return [x, [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]], z]; };
const off = (pos, at, k) => {   // mm (rms) of station k's points from where they belong, seen from station 1
  const pick = [0, 13000, 27000].map((i) => i * 3), A = pick.map((i) => clouds[0].truth.subarray(i, i + 3)), B = pick.map((i) => pos.subarray(i, i + 3));
  const F = frameOf(...A), G = frameOf(...B), map = (p) => { const l = F.map((e) => e.reduce((s, x, i) => s + x * (p[i] - A[0][i]), 0)); return [0, 1, 2].map((i) => B[0][i] + l[0] * G[0][i] + l[1] * G[1][i] + l[2] * G[2][i]); };
  let sum = 0, m = 0;
  for (let i = 0; i < 40000; i += 100, m++) { const want = map(clouds[k].truth.subarray(i * 3, i * 3 + 3)); for (let a = 0; a < 3; a++) sum += (pos[(at + i) * 3 + a] - want[a]) ** 2; }
  return Math.sqrt(sum / m);
};
const how = { dots: true, icp: true };
const place = liveAligner();
const cloud = join([40000, 40000, 40000]);
const first = place(cloud, cams, three, 30, 1, how);
assert.deepEqual(first, cloud.pos, 'one finished station: nothing to fit it to');
const two = place(cloud, cams, three, 30, 2, how);
console.log('as it came', off(cloud.pos, 40000, 1).toFixed(3), off(cloud.pos, 80000, 2).toFixed(3), '| fitted', off(two, 40000, 1).toFixed(3));
assert.ok(off(two, 40000, 1) < 0.15, 'station 2 is fitted: ' + off(two, 40000, 1));
assert.deepEqual(two.slice(80000 * 3), cloud.pos.slice(80000 * 3), 'the station being scanned is as it came');
const all = place(cloud, cams, three, 30, 3, how);
assert.ok(off(all, 80000, 2) < 0.15, 'station 3 is fitted: ' + off(all, 80000, 2));
// no new station has finished: the fit is kept and used for whatever points there are
const fewer = join([40000, 30000, 40000]);
const kept = place(fewer, cams, three, 30, 3, how);
assert.deepEqual(kept.slice(40000 * 3, 70000 * 3), all.slice(40000 * 3, 70000 * 3), 'the same fit');
// by the motor angle (Dots off) the unfinished station is placed by the motor too
const turned = [station(0, 0), station(-31, 1)], motor = motorTransforms(turned, 30);
const by = liveAligner()(join([1000, 1000]), cams, turned, 30, 1, { dots: false, icp: true });
const want = apply(motor[1], Array.from(clouds[1].seen.subarray(0, 3)));
near(Array.from(by.subarray(3000, 3003)), want, 1e-4, 'motor angle');
console.log('live ok');
