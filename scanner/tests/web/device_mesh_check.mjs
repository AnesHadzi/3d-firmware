// Run: node tests/web/device_mesh_check.mjs
import assert from 'node:assert/strict';
import { parseDeviceMesh, keptPoints, movePoints, every } from '../../web/device_mesh.js';
import { PointCloud } from '../../web/cloud.js';

function file(points, keptIds, verts, tris, moves = []) {
  const at = 32 + (verts.length + tris.length) * 4, b = new ArrayBuffer(at + moves.length * 4 + Math.ceil(points / 8)), bits = new Uint8Array(b, at + moves.length * 4);
  new Uint8Array(b).set([...'SCMESH1\n'].map((c) => c.charCodeAt(0)));
  new Uint32Array(b, 8, 6).set([points, keptIds.length, verts.length / 3, tris.length / 3, 1234, (moves.length / 12) | 0]);
  new Float32Array(b, at, moves.length).set(moves);
  new Float32Array(b, 32, verts.length).set(verts); new Uint32Array(b, 32 + verts.length * 4, tris.length).set(tris);
  for (const i of keptIds) bits[i >> 3] |= 1 << (i & 7);
  return b;
}
const cloud = new PointCloud(), put = (x) => cloud.add(x, 0, 5, 1, x, 0, 0, 2, x);
[0, 1, 2, 1, 3, 4, 5, 6, 7, 8, 9].forEach(put);   // record 3 is point 1 again: 11 records, 10 points
assert.deepEqual([cloud.n, cloud.twice], [10, [3]]);
const m = parseDeviceMesh(file(11, [0, 2, 3, 4, 10], [0, 0, 0, 1, 0, 0, 0, 1, 0], [0, 1, 2]));
assert.deepEqual([[...m.tris], m.verts.length, m.ms], [[0, 1, 2], 9, 1234]);
const k = keptPoints(cloud, m);
assert.deepEqual([...k.pos].filter((_, i) => i % 3 === 0), [0, 2, 3, 9]);
assert.deepEqual([...k.col].filter((_, i) => i % 3 === 0), [0, 2, 3, 9]);
assert.throws(() => keptPoints({ ...cloud, n: 9, twice: [3] }, m), /11 points/);
assert.throws(() => parseDeviceMesh(file(11, [0], [], []).slice(0, 33)), /cut off/);
assert.throws(() => parseDeviceMesh(new ArrayBuffer(40)), /not a mesh/);
assert.equal(m.given, null);
// stations moved by the scanner's ICP: the second one by a quarter turn and 5 mm up
const mv = parseDeviceMesh(file(11, [0, 2, 3, 4, 10], [0, 0, 0], [0, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 5, 0.25])), kv = keptPoints(cloud, mv);
assert.equal(mv.given.grip, 0.25); assert.deepEqual(mv.given.moves[1], { R: [0, -1, 0, 1, 0, 0, 0, 0, 1], t: [0, 0, 5] });
assert.deepEqual([...kv.frame], [0, 2, 3, 9]);
movePoints(kv.pos, kv.frame, [{ first_frame: 0, frames: 3 }, { first_frame: 3, frames: 5 }], mv.given.moves);
assert.deepEqual([...kv.pos], [0, 0, 5, 2, 0, 5, 0, 3, 10, 9, 0, 5]);   // frame 9 has no station: it stays
const e = every(cloud, 4);
assert.deepEqual([[...e.frame], e.n], [[0, 4, 8], 3]);
console.log('device mesh ok');
