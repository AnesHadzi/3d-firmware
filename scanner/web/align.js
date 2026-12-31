// Where each station's points go. A station is the points of one turntable position; it gets one rigid transform
// applied to its points and its cameras, on top of the dot pose they already have. Points are never edited.
//   dots on:  the dot pose (nothing to do)      dots off: the motor angle about the calibrated axis
//   icp:      then point-to-plane ICP of all stations against each other, each held weakly where it started
// The scanner has the same ICP (src/mesh/align.cpp): change both.
// Nothing here touches the page, so node can test it.

import { movement, anchored } from './moved.js';

const RAD = Math.PI / 180;
// The pull back to the starting pose, against the data's pull (1 = as strong as all points). The shift is held much
// harder than the turn: along flat faces only the edges say where a station is, and a box changes its width there.
// Tuned on two scans: a plate that crept 3.7 deg on the disc (recovered within 0.14 deg) and a box (widths kept).
// Without the dots the starting shift is itself off (up to 2 mm), so it must give way: a box then comes out about
// 0.5 mm wide, but with the dots' pull its stations turn by up to 1.5 deg instead.
const HOLD_TURN = 0.000003, HOLD_SHIFT = 0.002, HOLD_SHIFT_MOTOR = 0.0001;
const LEVELS = [{ voxel: 1.5, dist: 4 }, { voxel: 1, dist: 2 }, { voxel: 0.5, dist: 1 }];   // mm, coarse to fine
const ITERATIONS = 30;       // at most, per level
const SAMPLES = 4000;        // points of a station that look for a partner in one iteration
// A scan's stations start close to right (the motor angle), so fewer points and steps reach the same fit 4 times faster.
const TILTED_DEG = 3;   // a station tilted this much more than station 1 belongs to a tilted turn
const SCAN_SAMPLES = 1000, SCAN_ITERATIONS = 10;
const DISC_Z = 2, DISC_R = 90;   // ICP looks above the disc and inside its rim: the disc is round, it says nothing about the turn
const MARK_DEG = 0.5;

// ---- rigid transforms {R: 3x3 row-major, t} ----
const mul = (A, B) => { const R = new Array(9); for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) R[i * 3 + j] = A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j]; return R; };
const rot = (R, v) => [R[0] * v[0] + R[1] * v[1] + R[2] * v[2], R[3] * v[0] + R[4] * v[1] + R[5] * v[2], R[6] * v[0] + R[7] * v[1] + R[8] * v[2]];
export const apply = (T, v) => { const p = rot(T.R, v); return [p[0] + T.t[0], p[1] + T.t[1], p[2] + T.t[2]]; };
export const compose = (A, B) => ({ R: mul(A.R, B.R), t: apply(A, B.t) });   // B first, then A
export const invert = (T) => { const R = [T.R[0], T.R[3], T.R[6], T.R[1], T.R[4], T.R[7], T.R[2], T.R[5], T.R[8]]; const t = rot(R, T.t); return { R, t: [-t[0], -t[1], -t[2]] }; };
export const between = (a, b) => compose(invert(a), b);   // where b puts a point, seen from a
export function rotExp(w) {
  const a = Math.hypot(w[0], w[1], w[2]);
  if (a < 1e-12) return [1, 0, 0, 0, 1, 0, 0, 0, 1];
  const x = w[0] / a, y = w[1] / a, z = w[2] / a, c = Math.cos(a), s = Math.sin(a), k = 1 - c;
  return [k * x * x + c, k * x * y - s * z, k * x * z + s * y, k * x * y + s * z, k * y * y + c, k * y * z - s * x, k * x * z - s * y, k * y * z + s * x, k * z * z + c];
}
export function rotLog(R) {
  const v = [(R[7] - R[5]) / 2, (R[2] - R[6]) / 2, (R[3] - R[1]) / 2];
  const s = Math.hypot(...v), a = Math.atan2(s, (R[0] + R[4] + R[8] - 1) / 2);
  return s < 1e-12 ? v : v.map((q) => q * a / s);
}
const identity = () => ({ R: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0] });

// Station k as the motor turned it: its angle is station 1's minus k steps, no tilt, no shift.
export function motorTransforms(stations, stepDeg) {
  const out = stations.map((s, k) => {
    const seen = { R: mul(rotExp([s.tilt_x_deg * RAD, s.tilt_y_deg * RAD, 0]), rotExp([0, 0, s.theta_deg * RAD])), t: [s.shift_x_mm, s.shift_y_mm, s.shift_z_mm] };
    const motor = rotExp([0, 0, -(stations[0].theta_deg - k * stepDeg) * RAD]);
    return compose({ R: motor, t: [0, 0, 0] }, seen);
  });
  // A station of a tilted turn does not turn about the level axis: its stored pose stays, moved as station 1 is.
  const tilt = (s) => Math.hypot(s.tilt_x_deg, s.tilt_y_deg);
  return out.map((t, k) => (Math.abs(tilt(stations[k]) - tilt(stations[0])) > TILTED_DEG ? out[0] : t));
}

// ---- grid: the points of a cube of side `cell`, for looking up neighbors ----
export const keyOf = (i, j, k) => ((i + 2048) * 4096 + (j + 2048)) * 4096 + (k + 2048);
export function grid(pts, cell) {
  const map = new Map();
  for (let i = 0; i < pts.length / 3; i++) {
    const key = keyOf(Math.floor(pts[i * 3] / cell), Math.floor(pts[i * 3 + 1] / cell), Math.floor(pts[i * 3 + 2] / cell));
    const c = map.get(key);
    if (c) c.push(i); else map.set(key, [i]);
  }
  return map;
}

// One point (the average) per cube of side `voxel`, and the average of `view` (direction to the camera) if given.
export function thin(pts, voxel, view) {
  const out = [], seen = view ? [] : null;
  for (const c of grid(pts, voxel).values()) {
    let x = 0, y = 0, z = 0, a = 0, b = 0, d = 0;
    for (const i of c) { x += pts[i * 3]; y += pts[i * 3 + 1]; z += pts[i * 3 + 2]; if (view) { a += view[i * 3]; b += view[i * 3 + 1]; d += view[i * 3 + 2]; } }
    out.push(x / c.length, y / c.length, z / c.length);
    if (view) seen.push(a / c.length, b / c.length, d / c.length);
  }
  return { pts: Float32Array.from(out), view: view ? Float32Array.from(seen) : null };
}

// Direction of least spread of a symmetric 3x3 matrix (Jacobi rotations).
export function smallest(a) {
  const v = [1, 0, 0, 0, 1, 0, 0, 0, 1];
  for (let sweep = 0; sweep < 8; sweep++) {
    for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
      const apq = a[p * 3 + q];
      if (Math.abs(apq) < 1e-15) continue;
      const th = (a[q * 3 + q] - a[p * 3 + p]) / (2 * apq);
      const t = Math.sign(th || 1) / (Math.abs(th) + Math.hypot(th, 1)), c = 1 / Math.hypot(t, 1), s = t * c;
      for (let k = 0; k < 3; k++) { const x = a[k * 3 + p], y = a[k * 3 + q]; a[k * 3 + p] = c * x - s * y; a[k * 3 + q] = s * x + c * y; }
      for (let k = 0; k < 3; k++) { const x = a[p * 3 + k], y = a[q * 3 + k]; a[p * 3 + k] = c * x - s * y; a[q * 3 + k] = s * x + c * y; }
      for (let k = 0; k < 3; k++) { const x = v[k * 3 + p], y = v[k * 3 + q]; v[k * 3 + p] = c * x - s * y; v[k * 3 + q] = s * x + c * y; }
    }
  }
  const m = a[0] <= a[4] ? (a[0] <= a[8] ? 0 : 2) : (a[4] <= a[8] ? 1 : 2);
  return [v[m], v[3 + m], v[6 + m]];
}

// A normal per point from its neighbors, toward the camera (one for all points, or a direction per point);
// (0,0,0) where there are too few.
export function normals(pts, radius, cam, view) {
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
    let v = smallest([xx, xy, xz, xy, yy, yz, xz, yz, zz]);
    const to = view ? [view[i * 3], view[i * 3 + 1], view[i * 3 + 2]] : [cam[0] - x, cam[1] - y, cam[2] - z];
    if (v[0] * to[0] + v[1] * to[1] + v[2] * to[2] < 0) v = [-v[0], -v[1], -v[2]];
    out.set(v, i * 3);
  }
  return out;
}

function solve(A, b, n) {   // Gaussian elimination; A is symmetric positive definite
  for (let c = 0; c < n; c++) {
    for (let r = c + 1; r < n; r++) {
      const f = A[r * n + c] / A[c * n + c];
      if (!f) continue;
      for (let k = c; k < n; k++) A[r * n + k] -= f * A[c * n + k];
      b[r] -= f * b[c];
    }
  }
  const x = new Float64Array(n);
  for (let r = n - 1; r >= 0; r--) {
    let s = b[r];
    for (let k = r + 1; k < n; k++) s -= A[r * n + k] * x[k];
    x[r] = s / A[r * n + r];
  }
  return x;
}

// The middle of the object and its size: turns are taken about it, and weighed like moves at that distance.
function middleOf(stations, T) {
  const mid = [0, 0, 0];
  let count = 0, size = 0;
  stations.forEach((s, k) => { for (let i = 0; i < s.pts.length; i += 30) { const q = apply(T[k], [s.pts[i], s.pts[i + 1], s.pts[i + 2]]); for (let a = 0; a < 3; a++) mid[a] += q[a]; size += q[0] * q[0] + q[1] * q[1] + q[2] * q[2]; count++; } });
  if (!count) return null;
  for (let a = 0; a < 3; a++) mid[a] /= count;
  return { mid, L: Math.max(5, Math.sqrt(Math.max(0, size / count - (mid[0] ** 2 + mid[1] ** 2 + mid[2] ** 2)))) };
}

// How far the surface moves along its normals (mm, rms) for the turn or move of 1 mm that shows least: near 0 for a round or
// flat object, whose shape cannot say where it is.
export function gripOf(stations) {
  const m = middleOf(stations, stations.map(identity));
  if (!m) return 0;
  const { mid, L } = m, H = new Float64Array(36);
  let n = 0;
  for (const s of stations) {
    const { pts } = thin(s.pts, LEVELS[0].voxel), nrm = normals(pts, LEVELS[0].voxel * 3, s.cam);
    for (let i = 0; i < pts.length; i += 3) {
      const a = nrm[i], b = nrm[i + 1], c = nrm[i + 2], x = pts[i] - mid[0], y = pts[i + 1] - mid[1], z = pts[i + 2] - mid[2];
      if (!a && !b && !c) continue;
      const J = [(y * c - z * b) / L, (z * a - x * c) / L, (x * b - y * a) / L, a, b, c];
      for (let p = 0; p < 6; p++) for (let q = 0; q < 6; q++) H[p * 6 + q] += J[p] * J[q];
      n++;
    }
  }
  if (n < 6) return 0;
  for (let p = 0; p < 36; p++) H[p] = H[p] / n + (p % 7 ? 0 : 1e-9);
  let x = [1, 0.9, 1.1, 0.8, 1.2, 1], len = 1;
  for (let it = 0; it < 50; it++) { x = solve(H.slice(), x.slice(), 6); len = Math.hypot(...x); x = Array.from(x, (v) => v / len); }   // inverse iteration: 1 / len is the smallest eigenvalue
  return Math.sqrt(1 / len);
}

// Stations [{pts: Float32Array xyz, cam: [x, y, z] or view: direction to the camera per point}] and their starting
// transforms -> the aligned transforms. holdShift: one pull, or [x, y, z].
// All stations are moved together: every iteration solves for all of them at once.
export function icpStations(stations, start, progress = () => {}, holdShift = HOLD_SHIFT, samples = SAMPLES, iterations = ITERATIONS) {
  const n = stations.length, T = start.map((s) => ({ R: s.R.slice(), t: s.t.slice() }));
  if (n < 2) return T;
  const m = middleOf(stations, T);
  if (!m) return T;
  const { mid, L } = m;

  LEVELS.forEach(({ voxel, dist }, level) => {
    const local = stations.map((s) => { const t = thin(s.pts, voxel, s.view); return { pts: t.pts, nrm: normals(t.pts, voxel * 3, s.cam, t.view) }; });
    for (let it = 0; it < iterations; it++) {
      progress('level ' + (level + 1) + '/' + LEVELS.length + ', step ' + (it + 1));
      // every station's thinned points where its transform puts them now, in one grid
      let total = 0;
      for (const l of local) total += l.pts.length / 3;
      const pts = new Float32Array(total * 3), nrm = new Float32Array(total * 3), of = new Uint16Array(total), first = [];
      let at = 0;
      local.forEach((l, k) => {
        first.push(at);
        const { R, t } = T[k];
        for (let i = 0; i < l.pts.length; i += 3, at++) {
          const x = l.pts[i], y = l.pts[i + 1], z = l.pts[i + 2], a = l.nrm[i], b = l.nrm[i + 1], c = l.nrm[i + 2], o = at * 3;
          pts[o] = R[0] * x + R[1] * y + R[2] * z + t[0]; pts[o + 1] = R[3] * x + R[4] * y + R[5] * z + t[1]; pts[o + 2] = R[6] * x + R[7] * y + R[8] * z + t[2];
          nrm[o] = R[0] * a + R[1] * b + R[2] * c; nrm[o + 1] = R[3] * a + R[4] * b + R[5] * c; nrm[o + 2] = R[6] * a + R[7] * b + R[8] * c;
          of[at] = k;
        }
      });
      first.push(at);
      const g = grid(pts, dist), m = n * 6, A = new Float64Array(m * m), b = new Float64Array(m), used = new Float64Array(n);
      const J = new Float64Array(12), ix = new Int32Array(12);
      for (let k = 0; k < n; k++) {
        const size_k = first[k + 1] - first[k], stride = Math.max(1, size_k / samples);
        for (let s = 0; s < size_k; s += stride) {
          const i = first[k] + (s | 0), o = i * 3;
          const x = pts[o], y = pts[o + 1], z = pts[o + 2], a = nrm[o], bb = nrm[o + 1], c = nrm[o + 2];
          if (!a && !bb && !c) continue;
          const ci = Math.floor(x / dist), cj = Math.floor(y / dist), ck = Math.floor(z / dist);
          let best = -1, d2 = dist * dist;
          for (let u = -1; u <= 1; u++) for (let v = -1; v <= 1; v++) for (let w = -1; w <= 1; w++) {
            const cell = g.get(keyOf(ci + u, cj + v, ck + w));
            if (!cell) continue;
            for (const j of cell) {
              if (of[j] === k) continue;
              const dx = pts[j * 3] - x, dy = pts[j * 3 + 1] - y, dz = pts[j * 3 + 2] - z, e = dx * dx + dy * dy + dz * dz;
              if (e < d2 && a * nrm[j * 3] + bb * nrm[j * 3 + 1] + c * nrm[j * 3 + 2] > 0.8) { d2 = e; best = j; }   // the same side of the surface
            }
          }
          if (best < 0) continue;
          const q = best * 3, h = of[best], nx = nrm[q], ny = nrm[q + 1], nz = nrm[q + 2];
          const r = nx * (x - pts[q]) + ny * (y - pts[q + 1]) + nz * (z - pts[q + 2]);
          const cut = dist / 1.5;
          if (Math.abs(r) >= cut) continue;
          const weight = (1 - (r / cut) ** 2) ** 2;   // Tukey: a far pair counts little
          // the residual's change with a small turn (about the middle) and move of station k, and of station h
          const set = (from, station, px, py, pz, sign) => {
            const rx = px - mid[0], ry = py - mid[1], rz = pz - mid[2];
            J[from] = sign * (ry * nz - rz * ny) / L; J[from + 1] = sign * (rz * nx - rx * nz) / L; J[from + 2] = sign * (rx * ny - ry * nx) / L;
            J[from + 3] = sign * nx; J[from + 4] = sign * ny; J[from + 5] = sign * nz;
            for (let p = 0; p < 6; p++) ix[from + p] = station * 6 + p;
          };
          set(0, k, x, y, z, 1);
          set(6, h, pts[q], pts[q + 1], pts[q + 2], -1);
          for (let p = 0; p < 12; p++) {
            const row = ix[p] * m, v = weight * J[p];
            for (let s2 = 0; s2 < 12; s2++) A[row + ix[s2]] += v * J[s2];
            b[ix[p]] -= v * r;
          }
          used[k] += weight; used[h] += weight;
        }
      }
      // the pull back to the start: a turn counts like a move at distance L
      for (let k = 0; k < n; k++) {
        const moved = compose(T[k], invert(start[k])), w = rotLog(moved.R), now = apply(moved, mid);
        const off = [w[0] * L, w[1] * L, w[2] * L, now[0] - mid[0], now[1] - mid[1], now[2] - mid[2]];
        for (let p = 0; p < 6; p++) { const d = k * 6 + p, hold = (p < 3 ? HOLD_TURN : Array.isArray(holdShift) ? holdShift[p - 3] : holdShift) * Math.max(used[k], 1); A[d * m + d] += hold; b[d] -= hold * off[p]; }
      }
      const x = solve(A, b, m);
      let step = 0;
      for (let k = 0; k < n; k++) {
        const w = [x[k * 6] / L, x[k * 6 + 1] / L, x[k * 6 + 2] / L], R = rotExp(w), c = rot(R, mid);
        T[k] = compose({ R, t: [mid[0] - c[0] + x[k * 6 + 3], mid[1] - c[1] + x[k * 6 + 4], mid[2] - c[2] + x[k * 6 + 5]] }, T[k]);
        for (let p = 0; p < 6; p++) step = Math.max(step, Math.abs(x[k * 6 + p]));
      }
      if (step < 0.003) break;   // mm
    }
  });
  return T;
}

const angleDeg = (T) => Math.hypot(...rotLog(T.R)) / RAD;

// cloud {pos, frame, src, n}, cams (per frame, mesh.js frameCameras), stations (scanfile.js) ->
// { pos, cams } moved by the stations' transforms, and a table: how far each station is from its motor angle
// (against station 1) and whether its dot pose differs from the motor by more than MARK_DEG. After ICP also moved: whether the object
// moved on the disc (moved.js). given {moves, grip}: ICP's corrections, made by the scanner already.
export function align(cloud, cams, stations, stepDeg, { dots = true, icp = false, given = null } = {}, progress) {
  const motor = motorTransforms(stations, stepDeg);
  let T = stations.map((s, k) => (dots ? identity() : motor[k]));
  const stationOf = new Int16Array(cams.length / 6).fill(-1);
  stations.forEach((s, k) => stationOf.fill(k, s.first_frame, s.first_frame + s.frames));

  // per station: the object's points (in the dot pose, as they came) and the middle of its cameras
  const sum = stations.map(() => [0, 0, 0, 0]), list = stations.map(() => []);
  for (let f = 0; f < stationOf.length; f++) {
    const k = stationOf[f];
    if (k < 0 || !Number.isFinite(cams[f * 6])) continue;
    for (let a = 0; a < 3; a++) sum[k][a] += (cams[f * 6 + a] + cams[f * 6 + 3 + a]) / 2;
    sum[k][3]++;
  }
  for (let i = 0; i < cloud.n; i++) {
    const k = stationOf[cloud.frame[i]] ?? -1, x = cloud.pos[i * 3], y = cloud.pos[i * 3 + 1], z = cloud.pos[i * 3 + 2];
    if (k >= 0 && z > DISC_Z && x * x + y * y < DISC_R * DISC_R) list[k].push(x, y, z);
  }
  const seen = stations.map((s, k) => ({ pts: Float32Array.from(list[k]), cam: sum[k].slice(0, 3).map((v) => v / Math.max(sum[k][3], 1)) }));
  let fix = given && given.moves, grip = given ? given.grip : 0;
  if (icp && !fix) {
    // each station's points as the start places them, so that ICP's transform is only the correction
    const placed = seen.map((s, k) => {
      const pts = new Float32Array(s.pts.length);
      for (let i = 0; i < pts.length; i += 3) pts.set(apply(T[k], [s.pts[i], s.pts[i + 1], s.pts[i + 2]]), i);
      return { pts, cam: apply(T[k], s.cam) };
    });
    const about = middleOf(placed, placed.map(identity));
    fix = icpStations(placed, placed.map(identity), progress, dots ? HOLD_SHIFT : HOLD_SHIFT_MOTOR, SCAN_SAMPLES, SCAN_ITERATIONS);
    if (about) fix = anchored(fix, stations, about.mid);
    grip = gripOf(placed);
  }
  if (fix) T = T.map((t, k) => compose(fix[k], t));

  const pos = Float32Array.from(cloud.pos.subarray(0, cloud.n * 3)), camsNow = Float32Array.from(cams);
  const still = T.map((t) => t.R.every((v, i) => v === identity().R[i]) && t.t.every((v) => v === 0));
  for (let i = 0; i < cloud.n; i++) {
    const k = stationOf[cloud.frame[i]] ?? -1;
    if (k >= 0 && !still[k]) pos.set(apply(T[k], [pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]]), i * 3);
  }
  for (let f = 0; f < stationOf.length; f++) {
    const k = stationOf[f];
    if (k >= 0 && !still[k]) for (let c = 0; c < 6; c += 3) camsNow.set(apply(T[k], [cams[f * 6 + c], cams[f * 6 + c + 1], cams[f * 6 + c + 2]]), f * 6 + c);
  }

  // against station 1, so a movement of everything together does not count
  const from = (all) => all.map((t, k) => compose(t, invert(motor[k])));
  const used = from(T), dotted = from(T.map(identity));
  const middle = [0, 0, 0];
  let m = 0;
  for (let i = 0; i < seen[0].pts.length; i += 3, m++) { const q = apply(T[0], [seen[0].pts[i], seen[0].pts[i + 1], seen[0].pts[i + 2]]); for (let a = 0; a < 3; a++) middle[a] += q[a]; }
  const at = middle.map((v) => v / Math.max(m, 1));
  const table = stations.map((s, k) => {
    const d = between(used[0], used[k]), q = apply(d, at);
    return { deg: k ? angleDeg(d) : 0, mm: k ? Math.hypot(q[0] - at[0], q[1] - at[1], q[2] - at[2]) : 0, marked: k > 0 && angleDeg(between(dotted[0], dotted[k])) > MARK_DEG };
  });
  return { pos, cams: camsNow, table, T, moved: fix ? movement(fix, stations, at, grip) : null };
}
