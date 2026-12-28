// Reflections: points that are not there. A point goes when no other station has a point next to it AND another station
// looked straight through its place at something behind. A side only one station saw stays, and so does a reflection that
// two stations see in the same place. Nothing here touches the page.

import { keyOf } from './align.js';
import { select } from './filter.js';

const BIN = 0.0025;   // the size of a direction bin seen from a camera, in radians: about 0.6 mm at 250 mm

// cloud {pos, w, src, frame, col, n}, cams (6 per frame, mesh.js frameCameras), stations (scanfile.js).
// near: how close another station's point confirms one; margin: how far behind something must lie to be seen through.
export function reflections(cloud, cams, stations, { near = 0.3, margin = 0.6 } = {}) {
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
  const gone = new Uint8Array(n), members = stations.map(() => []);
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
      const nearest = new Map(), bin = (u, v) => (u + 8192) * 16384 + v + 8192;
      for (const i of members[s]) {
        const q = look(i);
        if (!q) continue;
        const key = bin(q[0], q[1]), had = nearest.get(key);
        if (had === undefined || q[2] < had) nearest.set(key, q[2]);
      }
      for (let i = 0; i < n; i++) {
        if (seen[i] || gone[i] || of(i) === s) continue;
        const q = look(i);
        if (!q) continue;
        let first = Infinity;   // the nearest in the bins around too: an edge close by protects the point
        for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) { const d = nearest.get(bin(q[0] + a, q[1] + b)); if (d < first) first = d; }
        if (first !== Infinity && first > q[2] + margin) gone[i] = 1;
      }
    }
  });
  return select(cloud, (i) => !gone[i]);
}
