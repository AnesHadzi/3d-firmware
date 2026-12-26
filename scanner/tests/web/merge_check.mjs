// Run: node tests/web/merge_check.mjs
import assert from 'node:assert/strict';
import { findMatches, combine } from '../../web/merge.js';
import { apply } from '../../web/align.js';

let seed = 11; const rnd = () => (seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296;
const rad = Math.PI / 180;

// Faces of a box 60 x 40 x 20 standing on z = 0, `step` adds a block on one side so that it fits one way only.
// [center, half edge u, half edge v, outward normal]
const faces = (step) => [
  [[30, 0, 10], [0, 20, 0], [0, 0, 10], [1, 0, 0]], [[-30, 0, 10], [0, 20, 0], [0, 0, 10], [-1, 0, 0]],
  [[0, 20, 10], [30, 0, 0], [0, 0, 10], [0, 1, 0]], [[0, -20, 10], [30, 0, 0], [0, 0, 10], [0, -1, 0]],
  [[0, 0, 20], [30, 0, 0], [0, 20, 0], [0, 0, 1]], [[0, 0, 0], [30, 0, 0], [0, 20, 0], [0, 0, -1]],
  ...(step ? [[[36, 8, 7], [0, 6, 0], [0, 0, 4], [1, 0, 0]], [[33, 14, 7], [3, 0, 0], [0, 0, 4], [0, 1, 0]], [[33, 2, 7], [3, 0, 0], [0, 0, 4], [0, -1, 0]], [[33, 8, 11], [3, 0, 0], [0, 6, 0], [0, 0, 1]]] : []),
];
// A scan of the box as it stands after `pose` (object -> disc): every face but the one on the disc, each point seen
// from a camera in front of it.
function scan(step, pose, n = 60000) {
  const F = faces(step), area = F.map(([, u, v]) => Math.hypot(...u) * Math.hypot(...v)), sum = area.reduce((a, b) => a + b);
  const pos = [], frame = [], cams = [];
  const R = (v) => { const o = apply(pose, [0, 0, 0]), p = apply(pose, v); return [p[0] - o[0], p[1] - o[1], p[2] - o[2]]; };
  F.forEach(([c, , , nrm]) => { const at = apply(pose, c), d = R(nrm); const cam = [at[0] + d[0] * 300, at[1] + d[1] * 300, at[2] + d[2] * 300 + 100]; cams.push(...cam, ...cam); });
  while (frame.length < n) {
    let r = rnd() * sum, f = 0;
    while (r > area[f]) r -= area[f++];
    const [c, u, v, nrm] = F[f], a = rnd() * 2 - 1, b = rnd() * 2 - 1;
    if (R(nrm)[2] < -0.5) continue;   // the face it stands on
    const p = apply(pose, [0, 1, 2].map((k) => c[k] + a * u[k] + b * v[k] + (rnd() - 0.5) * 0.06));
    pos.push(...p); frame.push(f);
  }
  return { pos: Float32Array.from(pos), frame: Uint32Array.from(frame), cams: Float32Array.from(cams), w: new Float32Array(n).fill(1), src: new Uint8Array(n).fill(2), n };
}
const upright = { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0] };
// turned over and put down somewhere else: 180 deg about x, then `turn` about z, moved by (x, y); 20 mm tall
const flipped = (turn, x, y) => { const c = Math.cos(turn * rad), s = Math.sin(turn * rad); return { R: [c, s, 0, s, -c, 0, 0, 0, -1], t: [x, y, 20] }; };
const invert = (T) => { const R = [T.R[0], T.R[3], T.R[6], T.R[1], T.R[4], T.R[7], T.R[2], T.R[5], T.R[8]]; const t = apply({ R, t: [0, 0, 0] }, T.t); return { R, t: t.map((v) => -v) }; };
const probes = [[30, 20, 0], [-30, -20, 20], [30, -20, 10]];
const error = (match, truth) => Math.max(...probes.map((p) => { const q = apply(match.T, apply(truth, p)); return Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]); }));

const a = scan(true, upright);
for (const pose of [flipped(37, 8, -5), flipped(200, -6, 4)]) {
  const b = scan(true, pose);
  const m = findMatches(a, b);
  assert.ok(error(m[0], pose) < 0.3, 'found how it was turned over: ' + error(m[0], pose));
  assert.ok(m[0].gap < 0.1, 'the sides meet: ' + m[0].gap);
}

// a plain box fits more than one way: the others are offered, and one of them is the truth
const plain = flipped(20, 3, 2);
const several = findMatches(scan(false, upright), scan(false, plain));
assert.ok(several.length >= 2, 'more than one match: ' + several.length);
assert.ok(several.some((m) => error(m, plain) < 0.6), 'the right one among them: ' + several.map((m) => error(m, plain).toFixed(1)));

// both scans as one: each loses its own disc, the second brings the bottom
const b = scan(true, flipped(37, 8, -5));
const T = findMatches(a, b)[0].T;
const c = combine(a, b, T, 1.5);
assert.ok(c.n > a.n * 1.4 && c.n < a.n + b.n, 'both, less the discs: ' + c.n);
let low = 0;
for (let i = 0; i < c.n; i++) if (Math.abs(c.pos[i * 3 + 2]) < 0.2) low++;
assert.ok(low > 1000, 'the bottom face is there: ' + low);
for (let i = 0; i < c.n; i += 997) assert.ok(Number.isFinite(c.cams[c.frame[i] * 6]), 'every point has its cameras');
assert.throws(() => findMatches(a, { ...b, n: 0, pos: new Float32Array(0), frame: new Uint32Array(0) }), /no object/);
console.log('merge ok');
