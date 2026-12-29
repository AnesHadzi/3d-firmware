// Run: node tests/web/mesh_check.mjs
import assert from 'node:assert/strict';
import { axisCameras, frameCameras, buildMesh, smooth, flatten, creased } from '../../web/mesh.js';

// cameras in the disc's frame
const rig = { stereo: { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], T: [-190, 0, 0] }, axis: { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0] } };
const ax = axisCameras(rig);
assert.deepEqual(ax[0].map(Math.abs), [0, 0, 0]);
assert.ok(Math.abs(ax[1][0] - 190) < 1e-9);
const csv = 'frame,t_ms,valid,acquired,turn_deg,theta_deg,tilt_deg,tilt_x_deg,tilt_y_deg,shift_x_mm,shift_y_mm,shift_z_mm\n' +
  '0,0,1,1,0,0,0,0,0,0,0,0\n1,16,1,0,90,90,0,0,0,0,0,0\n2,33,0,0,0,0,0,0,0,0,0,0\n3,50,1,0,0,0,0,0,0,0,0,5\n4,66,1,0,0,0';   // the last line is cut off
const cams = frameCameras(csv, rig);
assert.equal(cams.length, 4 * 6, 'the cut-off line makes no frame');
assert.ok(Math.abs(cams[3] - 190) < 1e-4 && Math.abs(cams[4]) < 1e-4);                       // frame 0: cam1 at (190, 0, 0)
assert.ok(Math.abs(cams[6 + 3]) < 1e-4 && Math.abs(cams[6 + 4] + 190) < 1e-4);              // frame 1 turned 90 deg: the camera is at (0, -190, 0) in the disc's frame
assert.ok(Number.isNaN(cams[12]), 'a frame without a pose has no cameras');
assert.ok(Math.abs(cams[18 + 5] + 5) < 1e-4, 'a shift of the disc moves the camera the other way');

// a sphere of radius 20 at (0, 0, 30) scanned by cameras that circle it at 300 mm
let seed = 7; const rnd = () => (seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296;
const N = 60000, frames = 72, camsS = new Float32Array(frames * 6);
for (let f = 0; f < frames; f++) {
  const a = (f / frames) * 2 * Math.PI;
  camsS.set([300 * Math.cos(a), 300 * Math.sin(a), 60, 300 * Math.cos(a + 0.4), 300 * Math.sin(a + 0.4), 60], f * 6);
}
const pos = new Float32Array(N * 3), w = new Float32Array(N), src = new Uint8Array(N), frame = new Uint32Array(N);
let n = 0;
while (n < N) {
  const f = Math.floor(rnd() * frames);
  const z = rnd() * 2 - 1, t = rnd() * 2 * Math.PI, r = Math.sqrt(1 - z * z);
  const nx = r * Math.cos(t), ny = r * Math.sin(t), nz = z;
  const c = [camsS[f * 6], camsS[f * 6 + 1], camsS[f * 6 + 2]];
  const p = [20 * nx, 20 * ny, 30 + 20 * nz];
  const toCam = [c[0] - p[0], c[1] - p[1], c[2] - p[2]], len = Math.hypot(...toCam);
  if ((nx * toCam[0] + ny * toCam[1] + nz * toCam[2]) / len < 0.3) continue;   // facing away from the camera: not seen
  const noise = (rnd() - 0.5) * 0.1;                                              // 0.03 mm sd along the ray
  for (let k = 0; k < 3; k++) pos[n * 3 + k] = p[k] + toCam[k] / len * noise;
  w[n] = 1; src[n] = n % 10 === 0 ? 0 : 2; frame[n] = f; n++;
}
const m = buildMesh({ pos, w, src, frame, n: N }, camsS, { voxel: 0.5 });
assert.ok(m.tris.length > 3000, 'a mesh was made');
assert.equal(m.points, N - Math.ceil(N / 10), 'points seen by one camera are left out');
const err = [], out = [];
for (let i = 0; i < m.verts.length; i += 3) {
  const x = m.verts[i], y = m.verts[i + 1], z = m.verts[i + 2] - 30;
  err.push(Math.abs(Math.hypot(x, y, z) - 20));
}
err.sort((a, b) => a - b);
assert.ok(err[err.length >> 1] < 0.1, 'median radius error ' + err[err.length >> 1]);
assert.ok(err[Math.floor(err.length * 0.99)] < 0.5, 'p99 radius error ' + err[Math.floor(err.length * 0.99)]);
// triangles face outward (toward the cameras)
let outward = 0, total = 0;
for (let i = 0; i < m.tris.length; i += 3) {
  const [a, b, c] = [0, 1, 2].map((k) => m.tris[i + k] * 3);
  const e1 = [0, 1, 2].map((k) => m.verts[b + k] - m.verts[a + k]), e2 = [0, 1, 2].map((k) => m.verts[c + k] - m.verts[a + k]);
  const nrm = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
  const mid = [0, 1, 2].map((k) => (m.verts[a + k] + m.verts[b + k] + m.verts[c + k]) / 3 - (k === 2 ? 30 : 0));
  total++; if (nrm[0] * mid[0] + nrm[1] * mid[1] + nrm[2] * mid[2] > 0) outward++;
}
assert.ok(outward / total > 0.99, 'outward share ' + outward / total);
// smoothing takes bumps out of a flat face and does not shrink the shape
{
  const S = 21, verts = new Float32Array(S * S * 3), tris = [];
  for (let j = 0; j < S; j++) for (let i = 0; i < S; i++) verts.set([i * 0.4, j * 0.4, (rnd() - 0.5) * 0.3], (j * S + i) * 3);
  for (let j = 0; j < S - 1; j++) for (let i = 0; i < S - 1; i++) { const q = j * S + i; tris.push(q, q + 1, q + S + 1, q, q + S + 1, q + S); }
  const rough = (v) => { let sum = 0, k = 0; for (let j = 3; j < S - 3; j++) for (let i = 3; i < S - 3; i++) { sum += v[(j * S + i) * 3 + 2] ** 2; k++; } return Math.sqrt(sum / k); };
  const out = smooth(verts, Uint32Array.from(tris), 5);
  assert.ok(rough(out) < rough(verts) / 2, 'bumps ' + rough(verts).toFixed(3) + ' -> ' + rough(out).toFixed(3));
  const radius = (v) => { let sum = 0; for (let i = 0; i < v.length; i += 3) sum += Math.hypot(v[i], v[i + 1], v[i + 2] - 30); return sum / (v.length / 3); };
  const soft = buildMesh({ pos, w, src, frame, n: N }, camsS, { voxel: 0.5, smooth: 5 });
  assert.equal(soft.tris.length, m.tris.length);
  assert.notDeepEqual(soft.verts, m.verts, 'the smooth option moves the vertices');
  assert.ok(Math.abs(radius(soft.verts) - radius(m.verts)) < 0.02, 'radius ' + radius(m.verts) + ' -> ' + radius(soft.verts));
}
// flatten: the grain of flat faces goes, a 90 degree edge stays where it is and sharp, no vertex moves further than the limit
{
  const S = 41, H = 0.4, verts = new Float32Array(S * S * 3), tris = [], E = 20;   // two faces that meet at column E
  for (let j = 0; j < S; j++) for (let i = 0; i < S; i++) {
    const a = (i - E) * H, g = (rnd() - 0.5) * 0.07;
    verts.set(i <= E ? [a, j * H, g] : [g, j * H, -a], (j * S + i) * 3);
  }
  for (let j = 0; j < S - 1; j++) for (let i = 0; i < S - 1; i++) { const q = j * S + i; tris.push(q, q + 1, q + S + 1, q, q + S + 1, q + S); }
  const T = Uint32Array.from(tris), flat = flatten(verts, T, { rounds: 5, angle: 20, limit: 0.1 });
  const off = (v, from, to, c) => { let s = 0, k = 0; for (let j = 4; j < S - 4; j++) for (let i = from; i <= to; i++) { s += v[(j * S + i) * 3 + c] ** 2; k++; } return Math.sqrt(s / k); };
  for (const [from, to, c] of [[4, E - 3, 2], [E + 3, S - 5, 0]]) assert.ok(off(flat, from, to, c) < off(verts, from, to, c) / 2, 'grain ' + off(verts, from, to, c).toFixed(4) + ' -> ' + off(flat, from, to, c).toFixed(4));
  assert.ok(off(flat, E, E, 0) < 0.04 && off(flat, E, E, 2) < 0.04, 'the edge stays: ' + off(flat, E, E, 0).toFixed(3) + ' ' + off(flat, E, E, 2).toFixed(3));
  for (let i = 0; i < verts.length; i += 3) assert.ok(Math.hypot(flat[i] - verts[i], flat[i + 1] - verts[i + 1], flat[i + 2] - verts[i + 2]) <= 0.1 + 1e-5, 'limit');
  const round = buildMesh({ pos, w, src, frame, n: N }, camsS, { voxel: 0.5, smooth: 5, flat: {} });   // a curved surface keeps its size
  let sum = 0; for (let i = 0; i < round.verts.length; i += 3) sum += Math.hypot(round.verts[i], round.verts[i + 1], round.verts[i + 2] - 30);
  assert.ok(Math.abs(sum / (round.verts.length / 3) - 20) < 0.05, 'radius ' + sum / (round.verts.length / 3));
}
// two grids: a 0.6 mm groove shows deeper than with the coarse grid alone, thinly scanned faces stay closed, nothing grows past the points
{
  const p = [], f = [], up = Float32Array.from([-40, 0, 300, 40, 0, 300]);
  const put = (x, y, z) => { p.push(x, y, z + (rnd() - 0.5) * 0.08); f.push(0); };
  for (let x = -10; x <= 10; x += 0.1) for (let y = -5; y <= 5; y += 0.1) put(x, y, Math.abs(x) < 0.3 ? 9 : 10);
  for (let x = 12; x <= 24; x += 0.6) for (let y = -5; y <= 5; y += 0.1) put(x, y, 10);   // lines 0.6 mm apart
  const m = f.length, c = { pos: Float32Array.from(p), w: new Float32Array(m).fill(1), src: new Uint8Array(m).fill(2), frame: Uint32Array.from(f), n: m };
  const one = buildMesh(c, up, { voxel: 0.4 }), two = buildMesh(c, up, { voxel: 0.4, fine: 0.4 });
  const lowest = (q) => { const z = []; for (let i = 0; i < q.verts.length; i += 3) if (Math.abs(q.verts[i]) < 0.15 && Math.abs(q.verts[i + 1]) < 4) z.push(q.verts[i + 2]); z.sort((a, b) => a - b); return z[z.length >> 1]; };
  assert.ok(lowest(two) < lowest(one) - 0.1 || lowest(two) < 9.15, 'groove floor ' + lowest(one) + ' -> ' + lowest(two));
  const uses = new Map(), v = two.verts;   // an edge with one triangle is the border of a hole
  let faces = 0, open = 0;
  const inside = (i) => v[i * 3] > 13 && v[i * 3] < 23 && Math.abs(v[i * 3 + 1]) < 4;
  for (let t = 0; t < two.tris.length; t += 3) for (let k = 0; k < 3; k++) {
    const i = two.tris[t + k], j = two.tris[t + (k + 1) % 3], key = Math.min(i, j) + ' ' + Math.max(i, j);
    if (inside(i)) { faces++; uses.set(key, (uses.get(key) || 0) + 1); }
  }
  for (const [key, count] of uses) if (count === 1 && key.split(' ').every((i) => inside(+i))) open++;
  assert.ok(faces > 1000 && open === 0, 'the thinly scanned face has no holes: ' + open + ' open edges');
  for (let i = 0; i < two.verts.length; i += 3) assert.ok(two.verts[i] < 25 && two.verts[i] > -11, 'no surface away from the points');
}
// creased: a 90 degree edge gets a normal per side, a flat face stays as it is, the triangles are the same
{
  const v = Float32Array.from([0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1, 0, 0, 0, -1, 0, 1, -1]), t = Uint32Array.from([0, 2, 3, 0, 3, 1, 0, 1, 5, 0, 5, 4]);
  const c = creased(v, t);
  assert.equal(c.verts.length / 3, 8, 'only the two vertices of the edge are doubled');
  for (let i = 0; i < t.length; i++) for (let k = 0; k < 3; k++) assert.equal(c.verts[c.tris[i] * 3 + k], v[t[i] * 3 + k]);
  for (let i = 0; i < 6; i++) assert.ok(Math.abs(c.normals[c.tris[i] * 3 + 2]) > 0.999 && Math.abs(c.normals[c.tris[i + 6] * 3]) > 0.999, 'each side has its own normal');
}
console.log('mesh ok:', m.tris.length / 3, 'triangles, median radius error', err[err.length >> 1].toFixed(3), 'mm');
