// Run: node tests/web/scanfile_check.mjs
import assert from 'node:assert/strict';
import { stationsFromPoses, posesCsv, buildScanFile, parseScanFile, binaryStl, duration, posesReader } from '../../web/scanfile.js';
import { frameCameras } from '../../web/mesh.js';

const HEAD = 'frame,t_ms,valid,acquired,turn_deg,theta_deg,tilt_deg,tilt_x_deg,tilt_y_deg,shift_x_mm,shift_y_mm,shift_z_mm\n';
const line = (f, valid, theta, sz) => `${f},0,${valid},0,0,${theta},0,0.1,-0.2,1.5,-2.5,${sz}\n`;
const csv = HEAD + line(0, 1, 14.3829, -0.105) + line(1, 1, 14.3829, -0.105) + line(2, 0, 0, 0) +
  line(3, 1, -15.6217, -0.099) + line(4, 1, -15.6217, -0.099) + '5,0,1';   // cut off

const st = stationsFromPoses(csv);
assert.equal(st.length, 2);
assert.deepEqual(st[0], { first_frame: 0, frames: 2, theta_deg: 14.3829, tilt_x_deg: 0.1, tilt_y_deg: -0.2, shift_x_mm: 1.5, shift_y_mm: -2.5, shift_z_mm: -0.105 });
assert.deepEqual([st[1].first_frame, st[1].frames, st[1].theta_deg], [3, 2, -15.6217]);

// the cameras from the stations are those from the scanner's poses; a frame without a pose stays without
const rig = { stereo: { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], T: [-190, 0, 0] }, axis: { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 300] }, step_deg: 30 };
assert.deepEqual(frameCameras(posesCsv(st), rig), frameCameras(csv, rig));

// the scan file is the scanner's scan.ply with one more header line
const header = 'ply\nformat binary_little_endian 1.0\ncomment source 0=cam0 1=cam1 2=both\nelement vertex 0000000002\n' +
  ['float x', 'float y', 'float z', 'float weight', 'uchar source', 'uint frame', 'float u', 'float v', 'uchar red', 'uchar green', 'uchar blue']
    .map((p) => 'property ' + p + '\n').join('') + 'end_header\n';
const body = Uint8Array.from({ length: 64 }, (_, i) => (i * 7) & 255);
const ply = new Uint8Array([...new TextEncoder().encode(header), ...body]);
const parts = buildScanFile(ply, { rig: { stereo: rig.stereo, axis: rig.axis }, step_deg: 30, stations: st });
const file = new Uint8Array(await new Blob(parts).arrayBuffer());
const text = new TextDecoder().decode(file.subarray(0, file.length - body.length));
const added = text.split('\n').filter((l) => l.startsWith('comment scanner '));
assert.equal(added.length, 1);
assert.equal(text.replace(added[0] + '\n', ''), header);
assert.deepEqual(file.slice(file.length - body.length), body);

const back = parseScanFile(file.buffer);
assert.equal(back.meta.version, 1);
assert.equal(back.meta.step_deg, 30);
assert.deepEqual(back.meta.rig, { stereo: rig.stereo, axis: rig.axis });
assert.deepEqual(back.meta.stations, st);
assert.equal(back.recordBytes, 32);
assert.deepEqual(new Uint8Array(back.records), body);

// what is not a saved scan is refused with a reason
const buf = (s, extra = 0) => new Uint8Array([...new TextEncoder().encode(s), ...new Uint8Array(extra)]).buffer;
assert.throws(() => parseScanFile(buf('solid x\n')), /not a saved scan/);
assert.throws(() => parseScanFile(ply.buffer), /not a saved scan/, "the scanner's own scan.ply has no poses");
assert.throws(() => parseScanFile(file.buffer.slice(0, file.length - 5)), /cut off/);
assert.throws(() => buildScanFile(ply.slice(0, ply.length - 1), { stations: st }), /cut off/);

// binary STL: 80 bytes, the count, then 50 bytes a triangle with its unit normal
const stl = binaryStl(Float32Array.from([0, 0, 0, 2, 0, 0, 0, 3, 0]), Uint32Array.from([0, 1, 2]));
assert.equal(stl.byteLength, 84 + 50);
const dv = new DataView(stl);
assert.equal(dv.getUint32(80, true), 1);
assert.deepEqual([0, 1, 2].map((i) => dv.getFloat32(84 + i * 4, true)), [0, 0, 1]);
assert.deepEqual([0, 1, 2, 3, 4, 5, 6, 7, 8].map((i) => dv.getFloat32(96 + i * 4, true)), [0, 0, 0, 2, 0, 0, 0, 3, 0]);
assert.deepEqual([8.4, 59.6, 492.5, 3725].map(duration), ['8 s', '1 min 0 s', '8 min 13 s', '1 h 2 min']);

// poses.csv only grows while a scan runs: each time only what is new is fetched; another scan starts from the beginning
const asked = [];
let onScanner = csv.slice(0, 200);
const read = posesReader(async (from) => { asked.push(from); return onScanner.slice(from); });
assert.equal(await read(1), csv.slice(0, 200));
onScanner = csv;
const both = await Promise.all([read(1), read(1)]);   // two at a time do not double the lines
assert.deepEqual(both, [csv, csv]);
assert.equal(await read(1), csv);
onScanner = HEAD;
assert.equal(await read(2), HEAD);
assert.deepEqual(asked, [0, 200, 200, csv.length, 0]);
console.log('scanfile ok');
