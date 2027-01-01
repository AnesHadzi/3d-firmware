// Run: node tests/web/cad_check.mjs
import assert from 'node:assert/strict';
import { parseCad, cadText } from '../../web/cad.js';

const b = new ArrayBuffer(16 + 3 * 24 + 12);
new Uint8Array(b).set([...'SCCAD01\n'].map((c) => c.charCodeAt(0)));
new Uint32Array(b, 8, 2).set([3, 1]);
new Float32Array(b, 16, 9).set([0, 0, 0, 1, 0, 0, 0, 1, 0]);
new Float32Array(b, 52, 9).set([0, 0, 1, 0, 0, 1, 0, 0, 1]);
new Uint32Array(b, 88, 3).set([0, 1, 2]);
const c = parseCad(b);
assert.deepEqual([c.verts[3], c.normals[2], [...c.tris]], [1, 1, [0, 1, 2]]);
assert.throws(() => parseCad(b.slice(0, 90)), /cut off/);
assert.throws(() => parseCad(new ArrayBuffer(40)), /not a CAD/);
const sizes = { diameter: 53.977, height: 17.551, holes: [[0, 0, 3]], gear: { teeth: 20 }, within90: 0.161, seconds: 4.12 };
assert.equal(cadText(sizes), 'Ø 53.98 × 17.55 mm · 20 teeth · 1 hole · 90% of the mesh within 0.16 mm · 4.1 s on the scanner');
assert.equal(cadText({ ...sizes, gear: null, holes: [] }), 'Ø 53.98 × 17.55 mm · 90% of the mesh within 0.16 mm · 4.1 s on the scanner');
console.log('cad ok');
