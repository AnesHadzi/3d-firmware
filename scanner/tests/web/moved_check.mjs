// Run: node tests/web/moved_check.mjs
import assert from 'node:assert/strict';
import { turnsOf, anchored, movement, movedText } from '../../web/moved.js';
import { rotExp, compose, apply } from '../../web/align.js';

const rad = Math.PI / 180, mid = [5, -4, 20];
const stations = Array.from({ length: 15 }, (_, k) => ({ tilt_x_deg: k < 5 ? 0.3 : k < 10 ? 15 : -15, tilt_y_deg: k % 2 / 2 }));
assert.deepEqual(turnsOf(stations), [[0, 5], [5, 10], [10, 15]]);
// a turn by the angles about the middle of the object, then a shift
const move = (x, y, z, tx = 0, ty = 0) => { const R = rotExp([x * rad, y * rad, z * rad]), c = apply({ R, t: [0, 0, 0] }, mid); return { R, t: [mid[0] - c[0] + tx, mid[1] - c[1] + ty, mid[2] - c[2]] }; };
const wobble = (k) => 0.1 * Math.sin(k * 2.4);

const still = stations.map((_, k) => move(0, 0, wobble(k)));
let m = movement(still, stations, mid, 0.25);
assert.ok(m.from === -1 && m.deg < 0.2 && m.clear, JSON.stringify(m));
assert.equal(movedText(m, true), '');
// slid by 1.2 degrees before station 12
m = movement(stations.map((_, k) => move(0, 0, wobble(k) - (k >= 11 ? 1.2 : 0))), stations, mid, 0.25);
assert.equal(m.from, 11); assert.ok(Math.abs(m.deg - 1.2) < 0.15, JSON.stringify(m));
assert.match(movedText(m, true), /1\.\d° .* from position 12 on/);
// shifted sideways
m = movement(stations.map((_, k) => move(0, 0, 0, k >= 5 ? 0.8 : 0)), stations, mid, 0.25);
assert.equal(m.from, 5); assert.ok(Math.abs(m.mm - 0.8) < 1e-6);
// one station alone, or tipped ones, is an unsure pose
assert.equal(movement(stations.map((_, k) => move(0, 0, k === 7 ? 1 : 0)), stations, mid, 0.25).from, -1);
assert.equal(movement(stations.map((_, k) => move(0, k > 5 && k < 9 ? 0.5 : 0, 0)), stations, mid, 0.25).from, -1);
// a round object
assert.match(movedText(movement(still, stations, mid, 0.01), true), /cannot show/);
assert.equal(movedText(movement(still, stations, mid, 0.01), false), '');
assert.equal(movement([], [], mid, 0).from, -1);
// everything tipped and shifted together goes back: on average the first turn is where it was, and the stations keep their places to each other
const all = move(4, -1, 2, 0.6), back = anchored(still.map((T) => compose(all, T)), stations, mid), want = anchored(still, stations, mid);
for (let k = 0; k < 15; k++) for (const q of [[30, 0, 0], [0, 30, 40]]) { const a = apply(back[k], q), b = apply(want[k], q), c = apply(still[k], q); a.forEach((v, i) => { assert.ok(Math.abs(v - b[i]) < 1e-9); assert.ok(Math.abs(v - c[i]) < 0.05); }); }
console.log('moved ok');
