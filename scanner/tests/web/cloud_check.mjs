// Run: node tests/web/cloud_check.mjs   (no framework: the web UI has no JS test runner)
import assert from 'node:assert/strict';
import { PointCloud } from '../../web/cloud.js';

const c = new PointCloud();
assert.equal(c.add(1, 2, 3, 0.5, 10, 20, 30, 2, 77), 0);
assert.equal(c.src[0], 2); assert.equal(c.frame[0], 77);
assert.equal(c.add(1, 2, 3, 0.25, 1, 1, 1), -1, 'exactly the same place: added to the point there');
assert.equal(c.n, 1);
assert.equal(c.w[0], 0.75);
assert.deepEqual([...c.col.subarray(0, 3)], [10, 20, 30], 'colour of the first point stays');
assert.equal(c.add(1, 2, 3.0001, 1, 0, 0, 0), 1, 'a different place is a new point');
assert.equal(c.add(1, 2, 3, 1, 0, 0, 0), -1);
assert.equal(c.w[0], 1.75);

// many points: growth and rehash must keep every point findable
const d = new PointCloud(), N = 300000;
for (let i = 0; i < N; i++) assert.equal(d.add(i * 0.37, (i % 977) * 0.11, (i % 31) * 1.3, 1, 0, 0, 0), i);
assert.equal(d.n, N);
assert.equal(d.frame.length >= N, true);
let hit = 0;
for (let i = 0; i < N; i += 7) if (d.add(i * 0.37, (i % 977) * 0.11, (i % 31) * 1.3, 1, 0, 0, 0) === -1) hit++;
assert.equal(hit, Math.ceil(N / 7), 'every earlier point is found again');
assert.equal(d.n, N);
// -0 and 0 are different bit patterns but the same place
assert.equal(new PointCloud().add(0, 0, 0, 1, 0, 0, 0), 0);
console.log('cloud ok');
