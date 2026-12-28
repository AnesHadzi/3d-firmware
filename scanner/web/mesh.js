// Mesh from the scan cloud, in the browser (runs in mesh_worker.js). The same method as app/src/scanapp/tsdf.py:
// every point walks its camera ray +-trunc and adds a weighted signed distance (positive toward the camera) to the
// voxels around the ray; a surface is placed where the distance changes sign (surface nets).
// Nothing here touches the page, so node can test it.

// ---- where the cameras were, per frame, in the turntable's frame (cloud.py does the same in Python) ----
function rotExp(w) {   // rotation vector (rad) -> 3x3 row-major
  const a = Math.hypot(w[0], w[1], w[2]);
  if (a < 1e-12) return [1, 0, 0, 0, 1, 0, 0, 0, 1];
  const x = w[0] / a, y = w[1] / a, z = w[2] / a, c = Math.cos(a), s = Math.sin(a), t = 1 - c;
  return [t * x * x + c, t * x * y - s * z, t * x * z + s * y,
          t * x * y + s * z, t * y * y + c, t * y * z - s * x,
          t * x * z - s * y, t * y * z + s * x, t * z * z + c];
}
const mul = (A, B) => { const R = new Array(9); for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) R[i * 3 + j] = A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j]; return R; };
const mulT = (A, v) => [A[0] * v[0] + A[3] * v[1] + A[6] * v[2], A[1] * v[0] + A[4] * v[1] + A[7] * v[2], A[2] * v[0] + A[5] * v[1] + A[8] * v[2]];   // A^T v

// rig = { stereo: {R, T}, axis: {R, t} } as /api/scan/rig sends it. -> two camera centers in the axis frame.
export function axisCameras(rig) {
  const c1 = mulT(rig.stereo.R, rig.stereo.T).map((v) => -v);   // cam1 center in the rig = -R^T T
  return [[0, 0, 0], c1].map((c) => mulT(rig.axis.R, [c[0] - rig.axis.t[0], c[1] - rig.axis.t[1], c[2] - rig.axis.t[2]]));
}

// poses.csv text -> Float32Array(frames * 6): camera 0 and camera 1 in the disc's frame, NaN for a frame without a pose.
// The last line may be cut off while a scan is running: it is ignored.
export function frameCameras(csv, rig) {
  const lines = csv.split('\n');
  const head = lines[0].split(',');
  const at = (k) => head.indexOf(k);
  const cols = ['frame', 'valid', 'theta_deg', 'tilt_x_deg', 'tilt_y_deg', 'shift_x_mm', 'shift_y_mm', 'shift_z_mm'].map(at);
  if (cols.some((i) => i < 0)) throw new Error('poses.csv: unexpected columns');
  const cam = axisCameras(rig), rows = [];
  let maxFrame = -1;
  for (let i = 1; i < lines.length; i++) {
    const f = lines[i].split(',');
    if (f.length !== head.length) continue;
    const v = cols.map((c) => Number(f[c]));
    rows.push(v); maxFrame = Math.max(maxFrame, v[0]);
  }
  const out = new Float32Array((maxFrame + 1) * 6).fill(NaN);
  const rad = Math.PI / 180;
  for (const [frame, valid, theta, tx, ty, sx, sy, sz] of rows) {
    if (!(valid > 0)) continue;
    const R = mul(rotExp([tx * rad, ty * rad, 0]), rotExp([0, 0, theta * rad]));
    for (let c = 0; c < 2; c++) {
      const p = mulT(R, [cam[c][0] - sx, cam[c][1] - sy, cam[c][2] - sz]);   // R^T (C - shift)
      out.set(p, frame * 6 + c * 3);
    }
  }
  return out;
}

// ---- sparse TSDF in chunks of 16^3 voxels: per voxel W, W*d, W*d*d, N (the trilinear shares: about the number of points) ----
const CH = 16, CHV = CH * CH * CH;
export class Tsdf {
  constructor(voxel, trunc) {
    this.v = voxel; this.trunc = trunc;
    this.m = Math.floor(trunc / voxel + 1e-9);
    this.chunks = new Map();
    this.lastKey = -1; this.last = null;
  }
  chunk(i, j, k, create) {
    const key = ((((i >> 4) + 512) * 1024) + ((j >> 4) + 512)) * 1024 + ((k >> 4) + 512);
    if (key === this.lastKey) return this.last;
    let c = this.chunks.get(key);
    if (!c && create) { c = new Float32Array(CHV * 4); this.chunks.set(key, c); }
    this.lastKey = key; this.last = c;
    return c;
  }
  // pos: x y z per point, org: camera x y z per point, w: weight; only the points in `use` (indices), or all n.
  integrate(pos, org, w, n) {
    const v = this.v, trunc = this.trunc, m = this.m;
    for (let p = 0; p < n; p++) {
      const wt = w[p];
      if (!(wt > 0)) continue;
      const px = pos[p * 3], py = pos[p * 3 + 1], pz = pos[p * 3 + 2];
      let ux = org[p * 3] - px, uy = org[p * 3 + 1] - py, uz = org[p * 3 + 2] - pz;
      const len = Math.hypot(ux, uy, uz);
      if (!(len > 0) || !Number.isFinite(len)) continue;
      ux /= len; uy /= len; uz /= len;
      for (let s = -m; s <= m; s++) {
        const t = s * v;
        const gx = (px + t * ux) / v - 0.5, gy = (py + t * uy) / v - 0.5, gz = (pz + t * uz) / v - 0.5;
        const bx = Math.floor(gx), by = Math.floor(gy), bz = Math.floor(gz);
        const fx = gx - bx, fy = gy - by, fz = gz - bz;
        for (let o = 0; o < 8; o++) {
          const dx = o & 1, dy = (o >> 1) & 1, dz = (o >> 2) & 1;
          const tri = (dx ? fx : 1 - fx) * (dy ? fy : 1 - fy) * (dz ? fz : 1 - fz);
          if (!(tri > 0)) continue;
          const i = bx + dx, j = by + dy, k = bz + dz;
          const d = ((i + 0.5) * v - px) * ux + ((j + 0.5) * v - py) * uy + ((k + 0.5) * v - pz) * uz;   // projective distance
          if (d > trunc || d < -trunc) continue;
          const c = this.chunk(i, j, k, true);
          const a = (((k & 15) * CH + (j & 15)) * CH + (i & 15)) * 4, wv = tri * wt;
          c[a] += wv; c[a + 1] += wv * d; c[a + 2] += wv * d * d; c[a + 3] += tri;
        }
      }
    }
  }
  // Distance at a voxel, NaN where it has too few hits or its distances disagree (same filter as filter_voxels).
  dist(i, j, k, minHits, maxStd) {
    const c = this.chunk(i, j, k, false);
    if (!c) return NaN;
    const a = (((k & 15) * CH + (j & 15)) * CH + (i & 15)) * 4, W = c[a];
    if (!(W > 0) || c[a + 3] < minHits) return NaN;
    const D = c[a + 1] / W;
    if (maxStd != null && Math.sqrt(Math.max(c[a + 2] / W - D * D, 0)) > maxStd) return NaN;
    return D;
  }
}

// ---- surface nets over the voxel centers ----
const key3 = (i, j, k) => ((i + 1024) * 2048 + (j + 1024)) * 2048 + (k + 1024);
const EDGES = [[0, 1], [2, 3], [4, 5], [6, 7], [0, 2], [1, 3], [4, 6], [5, 7], [0, 4], [1, 5], [2, 6], [3, 7]];   // corner bit 0 = x, 1 = y, 2 = z

export function surfaceNets(ts, minHits = 1, maxStd = 0.75) {
  const v = ts.v, verts = [], cell = new Map(), D = new Float64Array(8);
  const keys = [...ts.chunks.keys()];
  const valid = [];   // voxels with a distance
  for (const key of keys) {
    const c = ts.chunks.get(key);
    const ci = Math.floor(key / (1024 * 1024)) - 512, cj = Math.floor(key / 1024) % 1024 - 512, ck = key % 1024 - 512;
    for (let a = 0; a < CHV; a++) {
      if (!(c[a * 4] > 0)) continue;
      const li = a & 15, lj = (a >> 4) & 15, lk = a >> 8;
      valid.push(ci * 16 + li, cj * 16 + lj, ck * 16 + lk);
    }
  }
  // vertices: a cell is the 8 voxels from (i,j,k) up; it needs all 8 and a sign change
  for (let q = 0; q < valid.length; q += 3) {
    const i = valid[q], j = valid[q + 1], k = valid[q + 2];
    let pos = 0, neg = 0, ok = true;
    for (let o = 0; o < 8; o++) {
      const d = ts.dist(i + (o & 1), j + ((o >> 1) & 1), k + ((o >> 2) & 1), minHits, maxStd);
      if (Number.isNaN(d)) { ok = false; break; }
      D[o] = d; if (d > 0) pos++; else neg++;
    }
    if (!ok || !pos || !neg) continue;
    let sx = 0, sy = 0, sz = 0, n = 0;
    for (const [a, b] of EDGES) {
      if ((D[a] > 0) === (D[b] > 0)) continue;
      const t = D[a] / (D[a] - D[b]);
      const ax = a & 1, ay = (a >> 1) & 1, az = (a >> 2) & 1, bx = b & 1, by = (b >> 1) & 1, bz = (b >> 2) & 1;
      sx += ax + t * (bx - ax); sy += ay + t * (by - ay); sz += az + t * (bz - az); n++;
    }
    cell.set(key3(i, j, k), verts.length / 3);
    verts.push((i + 0.5 + sx / n) * v, (j + 0.5 + sy / n) * v, (k + 0.5 + sz / n) * v);
  }
  // faces: one quad across every voxel edge whose ends differ in sign, when the four cells around it have a vertex
  const tris = [];
  const axisB = [[1, 2], [2, 0], [0, 1]];   // for edge axis a: the other two axes (b, c), cyclic so that a = b x c
  for (let q = 0; q < valid.length; q += 3) {
    const p = [valid[q], valid[q + 1], valid[q + 2]];
    const d0 = ts.dist(p[0], p[1], p[2], minHits, maxStd);
    if (Number.isNaN(d0)) continue;
    for (let a = 0; a < 3; a++) {
      const e = [p[0], p[1], p[2]]; e[a]++;
      const d1 = ts.dist(e[0], e[1], e[2], minHits, maxStd);
      if (Number.isNaN(d1) || (d0 > 0) === (d1 > 0)) continue;
      const [b, c] = axisB[a], idx = [];
      for (const [ob, oc] of [[-1, -1], [0, -1], [0, 0], [-1, 0]]) {
        const s = [p[0], p[1], p[2]]; s[b] += ob; s[c] += oc;
        const vi = cell.get(key3(s[0], s[1], s[2]));
        if (vi === undefined) { idx.length = 0; break; }
        idx.push(vi);
      }
      if (idx.length !== 4) continue;
      if (d0 > 0) idx.reverse();   // the positive side (toward the camera) is the outside: normals point there
      tris.push(idx[0], idx[1], idx[2], idx[0], idx[2], idx[3]);
    }
  }
  return { verts: new Float32Array(verts), tris: new Uint32Array(tris) };
}

// Parts with fewer triangles than minTriangles are dropped (stray bits), and unused vertices removed.
export function dropSmallParts(mesh, minTriangles) {
  const nv = mesh.verts.length / 3, parent = new Int32Array(nv).map((_, i) => i);
  const find = (x) => { while (parent[x] !== x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; };
  const t = mesh.tris;
  for (let i = 0; i < t.length; i += 3) { const a = find(t[i]), b = find(t[i + 1]), c = find(t[i + 2]); parent[b] = a; parent[find(c)] = a; }
  const count = new Int32Array(nv);
  for (let i = 0; i < t.length; i += 3) count[find(t[i])]++;
  const map = new Int32Array(nv).fill(-1);
  let n = 0;
  const verts = [], tris = [];
  for (let i = 0; i < t.length; i += 3) {
    if (count[find(t[i])] < minTriangles) continue;
    for (let k = 0; k < 3; k++) {
      const vi = t[i + k];
      if (map[vi] < 0) { map[vi] = n++; verts.push(mesh.verts[vi * 3], mesh.verts[vi * 3 + 1], mesh.verts[vi * 3 + 2]); }
      tris.push(map[vi]);
    }
  }
  return { verts: new Float32Array(verts), tris: new Uint32Array(tris) };
}

// Taubin smoothing: every round pulls each vertex toward the middle of its neighbors and then pushes it back a little
// further, which takes out small bumps without shrinking the shape. -> new vertex positions.
export function smooth(verts, tris, rounds) {
  const n = verts.length, sum = new Float32Array(n), count = new Uint32Array(n / 3);
  let v = Float32Array.from(verts);
  for (let step = 0; step < rounds * 2; step++) {
    const k = step % 2 ? -0.53 : 0.5;
    sum.fill(0); count.fill(0);
    for (let t = 0; t < tris.length; t += 3)
      for (let e = 0; e < 3; e++) {
        const a = tris[t + e], b = tris[t + (e + 1) % 3];
        for (let c = 0; c < 3; c++) { sum[a * 3 + c] += v[b * 3 + c]; sum[b * 3 + c] += v[a * 3 + c]; }
        count[a]++; count[b]++;
      }
    for (let i = 0; i < n; i++) if (count[(i / 3) | 0]) v[i] += k * (sum[i] / count[(i / 3) | 0] - v[i]);
  }
  return v;
}

// Takes the grain out of flat and gently curved faces and keeps edges (bilateral normal filter): the normal of every triangle becomes
// the mean of its neighbors' that point almost the same way (within about `angle` degrees; across an edge they do not), then the
// vertices move until the triangles fit those normals. No vertex moves further than `limit` mm. -> new vertex positions.
export function flatten(verts, tris, { rounds = 5, angle = 20, limit = 0.1 } = {}) {
  const nf = tris.length / 3, nv = verts.length / 3, v = Float32Array.from(verts);
  const start = new Uint32Array(nv + 1), faces = new Uint32Array(tris.length);   // the triangles at each vertex
  for (let i = 0; i < tris.length; i++) start[tris[i] + 1]++;
  for (let i = 0; i < nv; i++) start[i + 1] += start[i];
  const next = start.slice();
  for (let i = 0; i < tris.length; i++) faces[next[tris[i]]++] = (i / 3) | 0;
  const wide = 2 * (angle * Math.PI / 180) ** 2;
  let N = new Float32Array(nf * 3), M = new Float32Array(nf * 3);
  const C = new Float32Array(nf * 3);
  for (let r = 0; r < rounds; r++) {
    for (let f = 0; f < nf; f++) {
      const a = tris[f * 3] * 3, b = tris[f * 3 + 1] * 3, c = tris[f * 3 + 2] * 3;
      const ux = v[b] - v[a], uy = v[b + 1] - v[a + 1], uz = v[b + 2] - v[a + 2], wx = v[c] - v[a], wy = v[c + 1] - v[a + 1], wz = v[c + 2] - v[a + 2];
      const x = uy * wz - uz * wy, y = uz * wx - ux * wz, z = ux * wy - uy * wx, l = Math.hypot(x, y, z) || 1;
      N[f * 3] = x / l; N[f * 3 + 1] = y / l; N[f * 3 + 2] = z / l;
    }
    for (let pass = 0; pass < 6; pass++) {
      for (let f = 0; f < nf; f++) {
        const a = N[f * 3], b = N[f * 3 + 1], c = N[f * 3 + 2];
        let x = 0, y = 0, z = 0;
        for (let k = 0; k < 3; k++) {
          const t = tris[f * 3 + k];
          for (let q = start[t]; q < start[t + 1]; q++) {
            const o = faces[q] * 3, w = Math.exp(-((N[o] - a) ** 2 + (N[o + 1] - b) ** 2 + (N[o + 2] - c) ** 2) / wide);
            x += w * N[o]; y += w * N[o + 1]; z += w * N[o + 2];
          }
        }
        const l = Math.hypot(x, y, z) || 1;
        M[f * 3] = x / l; M[f * 3 + 1] = y / l; M[f * 3 + 2] = z / l;
      }
      [N, M] = [M, N];
    }
    for (let step = 0; step < 8; step++) {
      for (let f = 0; f < nf; f++) for (let k = 0; k < 3; k++) C[f * 3 + k] = (v[tris[f * 3] * 3 + k] + v[tris[f * 3 + 1] * 3 + k] + v[tris[f * 3 + 2] * 3 + k]) / 3;
      for (let i = 0; i < nv; i++) {   // C is from before this step, so the order of the vertices does not matter
        const m = start[i + 1] - start[i], p = i * 3;
        if (!m) continue;
        let x = 0, y = 0, z = 0;
        for (let q = start[i]; q < start[i + 1]; q++) {
          const o = faces[q] * 3, d = N[o] * (C[o] - v[p]) + N[o + 1] * (C[o + 1] - v[p + 1]) + N[o + 2] * (C[o + 2] - v[p + 2]);
          x += N[o] * d; y += N[o + 1] * d; z += N[o + 2] * d;
        }
        x = v[p] + x / m - verts[p]; y = v[p + 1] + y / m - verts[p + 1]; z = v[p + 2] + z / m - verts[p + 2];
        const l = Math.hypot(x, y, z), s = l > limit ? limit / l : 1;
        v[p] = verts[p] + x * s; v[p + 1] = verts[p + 1] + y * s; v[p + 2] = verts[p + 2] + z * s;
      }
    }
  }
  return v;
}

// pos (x y z per point), weight, source (2 = both cameras), frame -> mesh. Points seen by one camera are left out.
export function buildMesh({ pos, w, src, frame, n }, cams, opts = {}) {
  const { voxel = 0.25, trunc = 1.0, minHits = 1, maxStd = 0.75, minTriangles = 100, onlyBoth = true, smooth: rounds = 0, flat = null } = opts;
  // maxStd: a voxel whose distances spread more than this is left out. 0.5 dropped about half of the surface of a 1.4 M point
  // scan (91% of the object's points are within 0.55 mm of the mesh with 0.75, 78% with 0.5; vertices stay within 0.3 mm of a point).
  const org = new Float32Array(n * 3), keep = new Float32Array(n);
  let used = 0;
  for (let p = 0; p < n; p++) {
    const f = frame[p] * 6;
    const a = cams[f], ok = f + 5 < cams.length && Number.isFinite(a) && (!onlyBoth || src[p] === 2);
    if (!ok) continue;
    if (src[p] === 0) org.set(cams.subarray(f, f + 3), p * 3);
    else if (src[p] === 1) org.set(cams.subarray(f + 3, f + 6), p * 3);
    else for (let k = 0; k < 3; k++) org[p * 3 + k] = (cams[f + k] + cams[f + 3 + k]) / 2;
    keep[p] = w[p]; used++;
  }
  const ts = new Tsdf(voxel, trunc);
  ts.integrate(pos, org, keep, n);
  const raw = surfaceNets(ts, minHits, maxStd);
  const mesh = dropSmallParts(raw, minTriangles);
  if (rounds) mesh.verts = smooth(mesh.verts, mesh.tris, rounds);
  if (flat) mesh.verts = flatten(mesh.verts, mesh.tris, flat);
  return { ...mesh, points: used };
}
