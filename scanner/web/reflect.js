// Reflections: points that are not there. A point goes when no other station has a point next to it AND another station
// looked straight through its place at something behind. A side only one station saw stays, and so does a reflection that
// two stations see in the same place. What lies behind may be a reflection itself, which would cut a hole of its shape into a good side:
// a point that lies on the surface around it goes only when enough of what is behind was seen by yet another station.
// Nothing here touches the page.

import { keyOf, smallest } from './align.js';
import { select } from './filter.js';

const PROOF = 20;     // points behind that a third station (or the first) confirms: with these a point goes even if it lies on the surface around it
const ON = 0.15;      // mm: this close to the surface around it a point is part of it
const BIN = 0.0025;   // the size of a direction bin seen from a camera, in radians: about 0.6 mm at 250 mm

// cloud {pos, w, src, frame, col, n}, cams (6 per frame, mesh.js frameCameras), stations (scanfile.js).
// near: how close another station's point confirms one; margin: how far behind something must lie to be seen through.
export function reflections(cloud, cams, stations, { near = 0.5, margin = 0.6 } = {}) {
  if (!cloud.n || stations.length < 2) return cloud;
  const { pos, frame, n } = cloud;
  const stationOf = new Int16Array(cams.length / 6).fill(-1);
  stations.forEach((s, k) => stationOf.fill(k, s.first_frame, s.first_frame + s.frames));
  const of = (i) => stationOf[frame[i]] ?? -1;

  // seen again: per cube of side `near`, one point of every station that has one there
  const cubes = new Map(), cube = (v) => Math.floor(v / near);
  for (let i = 0; i < n; i++) {
    const s = of(i);
    if (s < 0) continue;
    const key = keyOf(cube(pos[i * 3]), cube(pos[i * 3 + 1]), cube(pos[i * 3 + 2]));
    let c = cubes.get(key);
    if (!c) cubes.set(key, c = new Map());
    if (!c.has(s)) c.set(s, i);
  }
  const seen = new Uint8Array(n);
  for (let i = 0; i < n; i++) {
    const s = of(i), x = pos[i * 3], y = pos[i * 3 + 1], z = pos[i * 3 + 2];
    if (s < 0) { seen[i] = 1; continue; }
    search: for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) {
      const list = cubes.get(keyOf(cube(x) + a, cube(y) + b, cube(z) + c));
      if (list) for (const [t, j] of list) if (t !== s && Math.hypot(pos[j * 3] - x, pos[j * 3 + 1] - y, pos[j * 3 + 2] - z) <= near) { seen[i] = 1; break search; }
    }
  }

  // seen through: station by station, the nearest thing each of its cameras saw in every direction
  const gone = new Uint8Array(n), proof = new Uint16Array(n), members = stations.map(() => []);
  for (let i = 0; i < n; i++) if (of(i) >= 0) members[of(i)].push(i);
  stations.forEach((station, s) => {
    if (!members[s].length) return;
    for (let c = 0; c < 2; c++) {
      const o = frame[members[s][0]] * 6 + c * 3, C = [cams[o], cams[o + 1], cams[o + 2]];
      if (!C.every(Number.isFinite)) continue;
      // a flat picture plane facing the middle of the scan (the origin of the turntable's frame)
      const unit = (v) => { const l = Math.hypot(...v) || 1; return v.map((q) => q / l); };
      const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
      const f = unit(C.map((v) => -v)), e1 = unit(cross(f, Math.abs(f[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0])), e2 = cross(f, e1);
      const look = (i) => {
        const dx = pos[i * 3] - C[0], dy = pos[i * 3 + 1] - C[1], dz = pos[i * 3 + 2] - C[2], w = dx * f[0] + dy * f[1] + dz * f[2];
        if (!(w > 0)) return null;
        return [Math.floor((dx * e1[0] + dy * e1[1] + dz * e1[2]) / w / BIN), Math.floor((dx * e2[0] + dy * e2[1] + dz * e2[2]) / w / BIN), Math.hypot(dx, dy, dz)];
      };
      const nearest = new Map(), sure = new Map(), bin = (u, v) => (u + 8192) * 16384 + v + 8192;
      for (const i of members[s]) {
        const q = look(i);
        if (!q) continue;
        const key = bin(q[0], q[1]), had = nearest.get(key);
        if (had === undefined || q[2] < had) nearest.set(key, q[2]);
        if (seen[i]) sure.set(key, (sure.get(key) || 0) + 1);
      }
      for (let i = 0; i < n; i++) {
        if (seen[i] || proof[i] >= PROOF || of(i) === s) continue;
        const q = look(i);
        if (!q) continue;
        let first = Infinity;   // the nearest in the bins around too: an edge close by protects the point
        for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) { const d = nearest.get(bin(q[0] + a, q[1] + b)); if (d < first) first = d; }
        if (first === Infinity || !(first > q[2] + margin)) continue;
        gone[i] = 1;
        let c = 0;
        for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) c += sure.get(bin(q[0] + a, q[1] + b)) || 0;
        proof[i] = Math.max(proof[i], Math.min(c, PROOF));
      }
    }
  });
  spare(pos, n, gone, proof, (i) => (seen[i] ? 0 : of(i) + 1));
  return select(cloud, (i) => !gone[i]);
}

// Takes back the points of `gone` that have little proof against them and lie on the surface the other points make around them.
// From the border of a hole inward: a point taken back counts for the next round. by(i): 0 for a point another station confirms, else
// 1 + its station. Unconfirmed points of other stations are left out of the surface: they are the false ones behind it.
function spare(pos, n, gone, proof, by) {
  const FINE = 0.3, REACH = 5, ROUNDS = 4, CELLS = 25;   // the surface: one average point per cube of FINE mm, up to REACH cubes away, CELLS of them at least (on fewer, reflections joined it on a gear)
  const at = (v) => Math.floor(v / FINE), big = (v) => Math.floor(v / (FINE * REACH));
  let open = [];
  for (let i = 0; i < n; i++) if (gone[i] && proof[i] < PROOF) open.push(i);
  if (!open.length) return;
  const around = new Set();   // where the surface is needed
  for (const i of open) for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) around.add(keyOf(big(pos[i * 3]) + a, big(pos[i * 3 + 1]) + b, big(pos[i * 3 + 2]) + c));
  const cubes = new Map();   // big cube -> its small cubes: [x, y, z, count, by] sums
  const put = (i) => {
    const x = pos[i * 3], y = pos[i * 3 + 1], z = pos[i * 3 + 2], b = keyOf(big(x), big(y), big(z));
    if (!around.has(b)) return;
    let m = cubes.get(b);
    if (!m) cubes.set(b, m = new Map());
    const who = by(i), k = keyOf(at(x), at(y), at(z)) * 64 + who, s = m.get(k);
    if (s) { s[0] += x; s[1] += y; s[2] += z; s[3]++; } else m.set(k, [x, y, z, 1, who]);
  };
  for (let i = 0; i < n; i++) if (!gone[i]) put(i);
  const onSurface = (i) => {
    const me = by(i), x = pos[i * 3], y = pos[i * 3 + 1], z = pos[i * 3 + 2], r2 = (FINE * REACH) ** 2;
    let m = 0, sx = 0, sy = 0, sz = 0, xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
    for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) {
      const cell = cubes.get(keyOf(big(x) + a, big(y) + b, big(z) + c));
      if (cell) for (const s of cell.values()) {
        if (s[4] && s[4] !== me) continue;
        const dx = s[0] / s[3] - x, dy = s[1] / s[3] - y, dz = s[2] / s[3] - z;
        if (dx * dx + dy * dy + dz * dz > r2) continue;
        m++; sx += dx; sy += dy; sz += dz; xx += dx * dx; xy += dx * dy; xz += dx * dz; yy += dy * dy; yz += dy * dz; zz += dz * dz;
      }
    }
    if (m < CELLS) return false;
    sx /= m; sy /= m; sz /= m;
    xx = xx / m - sx * sx; xy = xy / m - sx * sy; xz = xz / m - sx * sz; yy = yy / m - sy * sy; yz = yz / m - sy * sz; zz = zz / m - sz * sz;
    const [a, b, c] = smallest([xx, xy, xz, xy, yy, yz, xz, yz, zz]);
    const thick = a * a * xx + b * b * yy + c * c * zz + 2 * (a * b * xy + a * c * xz + b * c * yz);   // the spread across the surface, squared
    return thick < 0.1 * 0.1 && Math.abs(a * sx + b * sy + c * sz) < ON;
  };
  for (let r = 0; r < ROUNDS && open.length; r++) {
    const back = new Set(open.filter(onSurface));
    if (!back.size) break;
    for (const i of back) { gone[i] = 0; put(i); }
    open = open.filter((i) => !back.has(i));
  }
}
