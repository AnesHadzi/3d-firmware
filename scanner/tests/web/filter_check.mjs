// Run: node tests/web/filter_check.mjs
import assert from 'node:assert/strict';
import { filter } from '../../web/filter.js';

// a 20 mm block above the disc, the disc below it, and a few loose points in the air
const pts = [];
for (let x = 0; x < 20; x += 0.5) for (let y = 0; y < 20; y += 0.5) { pts.push([x, y, 10]); pts.push([x * 3 - 20, y * 3 - 20, 0.02]); }
const loose = [[60, 0, 30], [60.3, 0, 30], [-50, 40, 5]];
pts.push(...loose);
const cloud = {
  pos: Float32Array.from(pts.flat()), col: Uint8Array.from(pts.flatMap((p, i) => [i & 255, 0, 0])), w: Float32Array.from(pts, (p, i) => i),
  src: new Uint8Array(pts.length).fill(2), frame: Uint32Array.from(pts, (p, i) => i), n: pts.length,
};
const out = filter(cloud, 1.5);
assert.equal(out.n, 1600, 'the block only: the disc is cut, the loose points are dropped');
for (const k of ['w', 'src', 'frame']) assert.equal(out[k].length, out.n);
assert.equal(out.pos.length, out.n * 3); assert.equal(out.col.length, out.n * 3);
// every kept point keeps its own values
for (let i = 0; i < out.n; i += 137) { const f = out.frame[i]; assert.equal(out.w[i], f); assert.equal(out.col[i * 3], f & 255); assert.equal(out.pos[i * 3], cloud.pos[f * 3]); }
assert.equal(cloud.n, pts.length, 'the raw cloud is not touched');
// no cut (a merged scan is cut already): the disc stays, the loose points still go
assert.equal(filter(cloud, null).n, 3200);
assert.equal(filter({ ...cloud, n: 0 }, 1.5).n, 0);
// fuzz a few mm off a surface touches it (same piece) but has hardly anything close around it
const dense = [];
for (let x = 0; x < 20; x += 0.1) for (let y = 0; y < 20; y += 0.1) dense.push(x, y, 10);
const surface = dense.length / 3;
for (let x = 1; x < 20; x += 2) for (let y = 1; y < 20; y += 2) dense.push(x, y, 11.6, x, y, 13);
const n = dense.length / 3;
const fuzzy = filter({ pos: Float32Array.from(dense), w: new Float32Array(n), src: new Uint8Array(n), frame: new Uint32Array(n), n }, 1.5);
assert.equal(fuzzy.n, surface, 'the fuzz goes, the surface stays with its edges and corners');
console.log('filter ok');
