// Run: node tests/web/filter_check.mjs
import assert from 'node:assert/strict';
import { filter } from '../../web/filter.js';

// a 20 mm block above the disc, the disc below it, and a few loose points in the air
const pts = [];
for (let x = 0; x < 20; x += 0.5) for (let y = 0; y < 20; y += 0.5) { pts.push([x, y, 10]); pts.push([x * 3 - 20, y * 3 - 20, 0.02]); }
const loose = [[60, 0, 30], [60.3, 0, 30], [-50, 40, 5]];
pts.push(...loose);
const cloud = {
  pos: Float32Array.from(pts.flat()), col: Uint8Array.from(pts.flatMap((p, i) => [i & 255, 0, 0])), w: Float32Array.from(pts, (p, i) => i + 1),
  src: new Uint8Array(pts.length).fill(2), frame: Uint32Array.from(pts, (p, i) => i), n: pts.length,
};
const out = filter(cloud, 1.5);
assert.equal(out.n, 1600, 'the block only: the disc is cut, the loose points are dropped');
for (const k of ['w', 'src', 'frame']) assert.equal(out[k].length, out.n);
assert.equal(out.pos.length, out.n * 3); assert.equal(out.col.length, out.n * 3);
// every kept point keeps its own values
for (let i = 0; i < out.n; i += 137) { const f = out.frame[i]; assert.equal(out.w[i], f + 1); assert.equal(out.col[i * 3], f & 255); assert.equal(out.pos[i * 3], cloud.pos[f * 3]); }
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
// dim points: among bright ones they are the glow past the end of a line and go; a part that is dim all over (dark plastic) stays
{
  const p = [], w = [];
  for (let x = 0; x < 20; x += 0.1) for (let y = 0; y < 20; y += 0.1) { p.push(x, y, 10); w.push(x < 10 ? 0.02 : 0.0002); }
  for (let x = 2; x < 6; x += 0.1) { p.push(x, 5, 10.3); w.push(0.0001); }
  const m = w.length, out = filter({ pos: Float32Array.from(p), w: Float32Array.from(w), src: new Uint8Array(m), frame: new Uint32Array(m), n: m }, 1.5);
  let glow = 0, dark = 0, darkAll = 0;
  for (let i = 0; i < m; i++) if (Math.fround(p[i * 3]) > 11) darkAll++;
  for (let i = 0; i < out.n; i++) { if (out.pos[i * 3 + 2] > 10.2) glow++; else if (out.pos[i * 3] > 11) dark++; }
  assert.equal(glow, 0, 'the glow goes');
  assert.equal(dark, darkAll, 'the dark part stays');
}
// a dark object: the speckle of the laser makes bright and dim points side by side on the same surface, nothing goes (0.2.107 lost 44% of such a scan)
for (const share of [0.3, 0.6, 0.85]) {
  const p = [], w = [];
  let r = 7;
  for (let x = 0; x < 20; x += 0.1) for (let y = 0; y < 20; y += 0.1) { r = (r * 1664525 + 1013904223) % 4294967296; p.push(x, y, 10 + (r % 7) * 0.01); w.push(r / 4294967296 < share ? 0.0001 : 0.002); }
  const m = w.length, out = filter({ pos: Float32Array.from(p), w: Float32Array.from(w), src: new Uint8Array(m), frame: new Uint32Array(m), n: m }, 1.5);
  assert.ok(out.n > m * 0.995, `a dark surface with ${share * 100}% dim points stays: ${out.n} of ${m}`);
}
// a scrap 1.5 to 3 mm from the object is a piece of its own; a thin wall of single lines 0.8 mm apart is not
{
  const p = [];
  for (let x = 0; x < 20; x += 0.1) for (let y = 0; y < 20; y += 0.1) p.push(x, y, 20);
  const face = p.length / 3;
  for (let z = 5; z < 20; z += 0.1) for (let y = 0; y < 20; y += 0.8) p.push(0, y, z);
  const object = p.length / 3;
  for (let x = 5; x < 7; x += 0.1) for (let y = 5; y < 6; y += 0.1) p.push(x, y, 23.1);
  const m = p.length / 3, out = filter({ pos: Float32Array.from(p), w: new Float32Array(m).fill(0.02), src: new Uint8Array(m), frame: new Uint32Array(m), n: m }, 1.5);
  let scrap = 0; for (let i = 0; i < out.n; i++) if (out.pos[i * 3 + 2] > 22) scrap++;
  assert.equal(scrap, 0, 'the scrap goes');
  assert.ok(out.n > object * 0.98 && object > face, 'the thin wall stays but for the outer ends of its lines (stray points): ' + out.n + ' of ' + object);
}
console.log('filter ok');
