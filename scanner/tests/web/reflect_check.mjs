// Run: node tests/web/reflect_check.mjs
import assert from 'node:assert/strict';
import { reflections } from '../../web/reflect.js';

// Two stations (frames 0 and 1), each with its own two cameras, looking down at a face at z = 10.
const cams = Float32Array.from([200, 0, 200, 190, 40, 200, -100, 150, 200, -140, 110, 200]);
const stations = [{ first_frame: 0, frames: 1 }, { first_frame: 1, frames: 1 }];
const pts = [], frame = [], name = [];
const add = (p, f, what) => { pts.push(...p); frame.push(f); name.push(what); };
for (let x = 0; x < 20; x += 0.2) for (let y = 0; y < 20; y += 0.2) { add([x, y, 10], 0, 'face'); add([x + 0.05, y + 0.05, 10], 1, 'face'); }
add([5, 5, 15], 0, 'ghost');                                            // only station 1, station 2 looks through it
for (let h = 0.1; h < 4; h += 0.1) add([12, 8, 10 + h], 0, h > 1.1 ? 'spike' : h < 0.45 ? 'root' : 'low');   // a tail on the face; its low part is within reach of the face
add([8, 12, 15], 0, 'twice'); add([8, 12, 15.1], 1, 'twice');           // both stations see it: kept
add([60, 60, 15], 0, 'alone');                                          // nothing behind it: nothing says it is not there
for (let z = 2; z < 10; z += 0.2) add([0, -0.5, z], 0, 'wall');         // a side seen by one station only
const n = frame.length;
const cloud = { pos: Float32Array.from(pts), w: Float32Array.from(name, (_, i) => i), src: new Uint8Array(n).fill(2), frame: Uint32Array.from(frame), col: null, n };

const out = reflections(cloud, cams, stations);
const kept = new Set(out.w), count = (what) => name.reduce((a, v, i) => a + (v === what && kept.has(i) ? 1 : 0), 0), all = (what) => name.filter((v) => v === what).length;
assert.equal(count('face'), all('face'), 'the face stays');
assert.equal(count('ghost'), 0, 'a point one station saw and another looked through goes');
assert.equal(count('spike'), 0, 'so does a tail on a surface');
assert.equal(count('root'), all('root'), 'its root lies on the face another station saw');
assert.equal(count('twice'), 2, 'seen twice: kept');
assert.equal(count('alone'), 1, 'seen once with nothing behind: kept');
assert.equal(count('wall'), all('wall'), 'a side seen once stays');
assert.equal(out.pos.length, out.n * 3); assert.equal(out.frame.length, out.n);
assert.equal(cloud.n, n, 'the input is not touched');
// A wall only station 1 saw, and behind it false points of station 2 in the shape of a triangle: they are no proof that the wall is not
// there (0.2.108 cut such triangles out of a wall). A point in the air in front of the same false points still goes.
{
  const p = [], f = [], what = [], C = cams.subarray(6, 9);
  const put = (q, k, w) => { p.push(...q); f.push(k); what.push(w); };
  for (let x = 0; x < 12; x += 0.15) for (let y = 0; y < 12; y += 0.15) put([x, y, 10], 0, 'wall');
  for (let x = 4; x < 7; x += 0.3) for (let y = 4; y < x; y += 0.3) {   // seen by station 2 through the wall, 1.5 mm behind it
    const d = [x - C[0], y - C[1], 10 - C[2]], l = Math.hypot(...d);
    put([x + d[0] / l * 1.5, y + d[1] / l * 1.5, 10 + d[2] / l * 1.5], 1, 'false');
    if (y < 4.2) put([x - d[0] / l * 3, y - d[1] / l * 3, 10 - d[2] / l * 3], 0, 'air');
  }
  const m = f.length, o = reflections({ pos: Float32Array.from(p), w: Float32Array.from(f, (_, i) => i), src: new Uint8Array(m).fill(2), frame: Uint32Array.from(f), col: null, n: m }, cams, stations);
  const left = {}; for (const i of o.w) left[what[i]] = (left[what[i]] || 0) + 1;
  assert.equal(left.wall, what.filter((v) => v === 'wall').length, 'the wall has no holes');
  assert.ok(!left.air, 'the points in the air go');
}
// Four stations around a face: a false patch above it that two of them see (each confirms the other's) goes, the other two look through it.
{
  const c4 = [], st = [], p = [], f = [];
  for (let s = 0; s < 4; s++) { st.push({ first_frame: s, frames: 1 }); for (const side of [-0.1, 0.1]) c4.push(250 * Math.cos(s * Math.PI / 2 + side), 250 * Math.sin(s * Math.PI / 2 + side), 120); }
  for (let s = 0; s < 4; s++) for (let x = -10; x < 10; x += 0.2) for (let y = -10; y < 10; y += 0.2) { p.push(x, y, 10); f.push(s); }
  const face = f.length;
  for (const s of [0, 1]) for (let x = -3; x < 3; x += 0.2) for (let y = -3; y < 3; y += 0.2) { p.push(x, y, 13); f.push(s); }
  const m = f.length, o = reflections({ pos: Float32Array.from(p), w: Float32Array.from(f, (_, i) => i), src: new Uint8Array(m).fill(2), frame: Uint32Array.from(f), col: null, n: m }, Float32Array.from(c4), st);
  assert.equal(o.w.filter((i) => i >= face).length, 0, 'the false patch goes');
  assert.equal(o.n, face, 'the face stays');
}
// one station cannot judge itself
assert.equal(reflections(cloud, cams, [{ first_frame: 0, frames: 2 }]).n, n);
console.log('reflect ok');
