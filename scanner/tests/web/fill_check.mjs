// Run: node tests/web/fill_check.mjs
import assert from 'node:assert/strict';
import { fill } from '../../web/fill.js';

// laser lines: points every 0.2 mm along y, one line per x in `xs`, at height z(x)
function lines(xs, z = () => 0, len = 6) {
  const pts = [];
  for (const x of xs) for (let y = 0; y < len; y += 0.2) pts.push([x, y, z(x)]);
  return {
    pos: Float32Array.from(pts.flat()), col: Uint8Array.from(pts.flatMap((p, i) => [i & 255, 0, 0])), w: Float32Array.from(pts, (p, i) => i),
    src: new Uint8Array(pts.length).fill(2), frame: Uint32Array.from(pts, (p, i) => i), n: pts.length,
  };
}
const every = (step, count, from = 0) => Array.from({ length: count }, (_, i) => from + i * step);
const added = (cloud, out) => Array.from({ length: out.n - cloud.n }, (_, k) => [0, 1, 2].map((a) => out.pos[(cloud.n + k) * 3 + a]));
const how = { gap: 1, depth: 0.2 };

// a flat face with lines 0.8 mm apart: points appear between them, on the face
const flat = lines(every(0.8, 8));
const before = flat.pos.slice();
const a = fill(flat, how), extra = added(flat, a);
assert.deepEqual(flat.pos, before, 'the input is not touched');
assert.deepEqual(a.pos.slice(0, flat.n * 3), flat.pos, 'every scanned point stays where it is');
for (let gap = 0; gap < 7; gap++) assert.ok(extra.filter((p) => Math.abs(p[0] - (gap * 0.8 + 0.4)) < 0.2 && p[1] > 1 && p[1] < 5).length >= 12, 'gap ' + gap + ' is filled');
for (const p of extra) assert.ok(Math.abs(p[2]) < 0.01, 'on the face: ' + p);
for (const k of ['w', 'src', 'frame']) assert.equal(a[k].length, a.n);
assert.equal(a.col.length, a.n * 3);
for (let i = flat.n; i < a.n; i += 17) { const f = a.frame[i]; assert.equal(a.w[i], f); assert.deepEqual([...a.col.subarray(i * 3, i * 3 + 3)], [40, 120, 255], 'an added point is blue'); assert.equal(a.src[i], 2); }

// a tilted face (45 deg): lines 0.6 mm apart differ 0.6 mm in height and are still one face
const tilted = lines(every(0.6, 8), (x) => x);
const t = added(tilted, fill(tilted, how));
assert.ok(t.length > 100, 'the slope is filled: ' + t.length);
for (const p of t) assert.ok(Math.abs(p[2] - p[0]) < 0.02, 'on the slope: ' + p);

// lines further apart than the gap stay apart
assert.equal(fill(lines(every(1.4, 6)), how).n, lines(every(1.4, 6)).n);
// a 0.5 mm step stays a step
const step = lines(every(0.8, 12), (x) => (x > 4.2 ? 0.5 : 0));
for (const p of added(step, fill(step, how))) assert.ok(p[2] < 0.05 || p[2] > 0.45, 'no ramp over the step: ' + p);
// one line says nothing about a surface
const one = lines([0]);
assert.equal(fill(one, how).n, one.n);
assert.equal(fill({ ...one, n: 0 }, how).n, 0);
assert.deepEqual(a.col.slice(0, flat.n * 3), flat.col, 'a scanned point keeps its color');
console.log('fill ok');
