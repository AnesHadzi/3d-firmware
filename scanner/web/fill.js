// Points between neighboring laser lines, where the lines lie on one surface: an estimate for the eye and the mesh, not a
// measurement. Only the processed cloud gets them. Nothing here touches the page.

import { grid, keyOf, smallest } from './align.js';

const STEP = 0.23;                 // mm: the spacing of the points along a line, and of the added ones
const SAME = Math.cos(20 * Math.PI / 180);   // the surface at both ends points the same way
const ADDED = [40, 120, 255];      // blue: an added point is told apart from a scanned one

// cloud {pos, w, src, frame, col, n}; gap: the widest space in mm that is filled; depth: how far in mm one end may lie
// off the surface at the other. -> the cloud with the new points at its end, each with the values of a point next to it, in blue.
export function fill(cloud, { gap, depth }) {
  if (!cloud.n || !(gap > STEP) || !(depth > 0)) return cloud;
  // one point (the average) per cube of STEP, and a point of the cloud it stands for
  const cubes = grid(cloud.pos.subarray(0, cloud.n * 3), STEP), m = cubes.size;
  const pts = new Float32Array(m * 3), from = new Uint32Array(m);
  let r = 0;
  for (const list of cubes.values()) {
    for (const i of list) for (let a = 0; a < 3; a++) pts[r * 3 + a] += cloud.pos[i * 3 + a] / list.length;
    from[r++] = list[0];
  }
  const nrm = surface(pts, 1.5 * gap, depth / 2, 0.15 * gap);

  const near = grid(pts, gap), taken = new Map(), add = [], values = [];
  const cube = (v) => Math.floor(v / STEP);
  const put = (x, y, z) => {
    const key = keyOf(cube(x), cube(y), cube(z)), c = taken.get(key);
    if (c) c.push(x, y, z); else taken.set(key, [x, y, z]);
  };
  const free = (x, y, z) => {
    for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) {
      const list = taken.get(keyOf(cube(x) + a, cube(y) + b, cube(z) + c));
      if (list) for (let i = 0; i < list.length; i += 3) if (Math.hypot(list[i] - x, list[i + 1] - y, list[i + 2] - z) < 0.75 * STEP) return false;
    }
    return true;
  };
  for (let i = 0; i < m; i++) put(pts[i * 3], pts[i * 3 + 1], pts[i * 3 + 2]);
  for (let i = 0; i < m; i++) {
    if (!nrm[i * 3] && !nrm[i * 3 + 1] && !nrm[i * 3 + 2]) continue;
    const x = pts[i * 3], y = pts[i * 3 + 1], z = pts[i * 3 + 2];
    const ci = Math.floor(x / gap), cj = Math.floor(y / gap), ck = Math.floor(z / gap);
    for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) {
      const cell = near.get(keyOf(ci + a, cj + b, ck + c));
      if (!cell) continue;
      for (const j of cell) {
        if (j <= i) continue;
        const dx = pts[j * 3] - x, dy = pts[j * 3 + 1] - y, dz = pts[j * 3 + 2] - z, d = Math.hypot(dx, dy, dz);
        if (d > gap || d < 1.5 * STEP) continue;
        const same = nrm[i * 3] * nrm[j * 3] + nrm[i * 3 + 1] * nrm[j * 3 + 1] + nrm[i * 3 + 2] * nrm[j * 3 + 2];
        if (Math.abs(same) < SAME) continue;
        if (Math.abs(dx * nrm[i * 3] + dy * nrm[i * 3 + 1] + dz * nrm[i * 3 + 2]) > depth) continue;
        if (Math.abs(dx * nrm[j * 3] + dy * nrm[j * 3 + 1] + dz * nrm[j * 3 + 2]) > depth) continue;
        const parts = Math.ceil(d / STEP);
        for (let k = 1; k < parts; k++) {
          const px = x + dx * k / parts, py = y + dy * k / parts, pz = z + dz * k / parts;
          if (!free(px, py, pz)) continue;
          put(px, py, pz);
          add.push(px, py, pz);
          values.push(from[2 * k < parts ? i : j]);
        }
      }
    }
  }

  const n = cloud.n + values.length;
  const out = { pos: new Float32Array(n * 3), w: new Float32Array(n), src: new Uint8Array(n), frame: new Uint32Array(n), col: cloud.col && new Uint8Array(n * 3), n };
  out.pos.set(cloud.pos.subarray(0, cloud.n * 3)); out.pos.set(add, cloud.n * 3);
  for (const k of ['w', 'src', 'frame']) out[k].set(cloud[k].subarray(0, cloud.n));
  if (out.col) out.col.set(cloud.col.subarray(0, cloud.n * 3));
  values.forEach((i, v) => {
    const o = cloud.n + v;
    out.w[o] = cloud.w[i]; out.src[o] = cloud.src[i]; out.frame[o] = cloud.frame[i];
    if (out.col) out.col.set(ADDED, o * 3);
  });
  return out;
}

// A normal per point where its neighbors are a surface: spread in two directions (more than one line) and flat.
// (0,0,0) elsewhere.
function surface(pts, radius, flat, wide) {
  const g = grid(pts, radius), out = new Float32Array(pts.length), r2 = radius * radius;
  for (let i = 0; i < pts.length / 3; i++) {
    const x = pts[i * 3], y = pts[i * 3 + 1], z = pts[i * 3 + 2];
    const ci = Math.floor(x / radius), cj = Math.floor(y / radius), ck = Math.floor(z / radius);
    let n = 0, sx = 0, sy = 0, sz = 0, xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
    for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) {
      const cell = g.get(keyOf(ci + a, cj + b, ck + c));
      if (!cell) continue;
      for (const j of cell) {
        const dx = pts[j * 3] - x, dy = pts[j * 3 + 1] - y, dz = pts[j * 3 + 2] - z;
        if (dx * dx + dy * dy + dz * dz > r2) continue;
        n++; sx += dx; sy += dy; sz += dz; xx += dx * dx; xy += dx * dy; xz += dx * dz; yy += dy * dy; yz += dy * dz; zz += dz * dz;
      }
    }
    if (n < 6) continue;
    xx -= sx * sx / n; xy -= sx * sy / n; xz -= sx * sz / n; yy -= sy * sy / n; yz -= sy * sz / n; zz -= sz * sz / n;
    const cov = [xx, xy, xz, xy, yy, yz, xz, yz, zz];
    const v = smallest(cov);   // leaves the spreads on the diagonal
    const [low, mid] = [cov[0], cov[4], cov[8]].sort((p, q) => p - q);
    if (low / n <= flat * flat && mid / n >= wide * wide) out.set(v, i * 3);
  }
  return out;
}
