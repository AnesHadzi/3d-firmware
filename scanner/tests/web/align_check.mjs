// Run: node tests/web/align_check.mjs
import assert from 'node:assert/strict';
import { motorTransforms, apply, between, icpStations, align } from '../../web/align.js';

let seed = 7; const rnd = () => (seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296;
const rad = Math.PI / 180;
const rz = (a) => [Math.cos(a * rad), -Math.sin(a * rad), 0, Math.sin(a * rad), Math.cos(a * rad), 0, 0, 0, 1];
const I = { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0] };
const near = (a, b, e, msg) => assert.ok(a.every((v, i) => Math.abs(v - b[i]) < e), msg + ': ' + a + ' vs ' + b);
const station = (theta, i, more) => ({ first_frame: i, frames: 1, theta_deg: theta, tilt_x_deg: 0, tilt_y_deg: 0, shift_x_mm: 0, shift_y_mm: 0, shift_z_mm: 0, ...more });

// without the dots a station is placed by the motor angle: a point the camera saw at X (axis frame) lands on
// Rz(-motor angle) X, whatever the dots said the angle was
const stations = [station(10, 0), station(-21, 1, { shift_x_mm: 2 })];   // the motor turns -30 a station; the dots say -31
const M = motorTransforms(stations, 30);
near(apply(M[0], [5, 6, 7]), [5, 6, 7], 1e-9, 'station 1 is where it was');
const p = [20, 0, 5], X = apply({ R: rz(-21), t: [2, 0, 0] }, p);
near(apply(M[1], p), apply({ R: rz(20), t: [0, 0, 0] }, X), 1e-9, 'station 2 by the motor');

// a station of a tilted turn: its pose is already right, and the level axis of the motor angle does not apply to it
const tilted = [station(10, 0, { shift_x_mm: 1 }), station(-21, 1, { shift_x_mm: 1 }), station(10, 2, { tilt_x_deg: -29, tilt_y_deg: 7, shift_x_mm: -7, shift_y_mm: -20 })];
const T = motorTransforms(tilted, 30);
assert.deepEqual(T[2], T[0], 'a tilted station moves as station 1 does');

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
const wrong = [I, { R: rz(1.2), t: [0.4, -0.3, 0.2] }, { R: rz(-0.8), t: [-0.5, 0.2, -0.1] }, { R: rz(0.5), t: [0, 0.4, 0.3] }];
const clouds = wrong.map(() => box(60000, 0.06));
const out = icpStations(clouds.map((pts) => ({ pts, cam })), wrong);
const probes = [[30, 20, 20], [-30, 20, 0], [30, -20, 0]];
for (let k = 1; k < 4; k++) {   // every station agrees with station 1
  const d = between(out[0], out[k]);
  for (const q of probes) near(apply(d, q), q, 0.12, 'station ' + (k + 1) + ' corrected');
}

// a flat plate: across its face the shape says nothing, so a station stays where it started; its height is corrected
const flat = () => { const o = []; for (let i = 0; i < 40000; i++) o.push(rnd() * 60 - 30, rnd() * 40 - 20, 10 + (rnd() - 0.5) * 0.06); return Float32Array.from(o); };
const slid = [I, { R: rz(0), t: [0.6, -0.4, 0.3] }];
const f = icpStations([{ pts: flat(), cam }, { pts: flat(), cam }], slid);
const d = apply(between(f[0], f[1]), [0, 0, 10]);
assert.ok(Math.abs(d[2] - 10) < 0.03, 'height corrected: ' + d);
assert.ok(Math.abs(d[0] - 0.6) < 0.1 && Math.abs(d[1] + 0.4) < 0.1, 'not slid: ' + d);

// a round object: nothing says how far it turned, so a station is not spun away
const can = () => { const o = []; for (let i = 0; i < 60000; i++) { const a = rnd() * 2 * Math.PI, r = 30 + (rnd() - 0.5) * 0.06; o.push(r * Math.cos(a), r * Math.sin(a), rnd() * 40); } return Float32Array.from(o); };
const c = icpStations([{ pts: can(), cam }, { pts: can(), cam }], [I, I]);
const turned = apply(between(c[0], c[1]), [30, 0, 20]);
assert.ok(Math.hypot(turned[0] - 30, turned[1], turned[2] - 20) < 0.2, 'a round object stays: ' + turned);

// align: points and cameras of a frame move with the station; dots on and icp off changes nothing
const cloud = { pos: Float32Array.from([1, 2, 3, p[0], p[1], p[2]]), frame: Uint32Array.from([0, 1]), src: Uint8Array.from([2, 2]), n: 2 };
const cams = Float32Array.from([...cam, ...cam2, ...cam, ...cam2]);
const same = align(cloud, cams, stations, 30, { dots: true, icp: false });
assert.deepEqual(same.pos, cloud.pos); assert.deepEqual(same.cams, cams);
assert.equal(same.table.length, 2);
assert.equal(same.table[0].deg, 0);
assert.ok(Math.abs(same.table[1].deg - 1) < 1e-6 && same.table[1].marked && !same.table[0].marked, JSON.stringify(same.table));
const motor = align(cloud, cams, stations, 30, { dots: false, icp: false });
near(Array.from(motor.pos.slice(3)), apply(M[1], p), 1e-5, 'point moved');
near(Array.from(motor.cams.slice(6, 9)), apply(M[1], cam), 1e-4, 'camera moved');
assert.ok(motor.table[1].deg < 1e-6 && motor.table[1].marked, 'the mark is about the dots against the motor');
console.log('align ok');
