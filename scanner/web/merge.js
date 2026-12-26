// A second scan of the same object turned upside down, joined to the first. It finds by itself how the object was
// turned: the second scan is flipped, tried at every angle about the vertical axis with outline and height matched,
// and the best angles are fitted with ICP. Only the sides are in both scans, so a shape that looks the same from
// several sides fits several ways: all good fits are returned, best first.
// Nothing here touches the page, so node can test it.

import { apply, between, icpStations, thin, normals, grid, keyOf } from './align.js';
import { pieces } from './filter.js';

const DISC_Z = 1.5, DISC_R = 90;   // mm: below is the disc
const STEP_DEG = 5;                // angles tried
const TRIES = 6;                   // of them fitted with ICP
const APART_DEG = 20;              // two tries differ at least by this
// ICP's pull back to the try: sideways the try is rough, so hardly any. Its height comes from the two measured tops
// and is good, while upright sides say nothing about height: held, so noise at their edges cannot move it.
const HOLD = [0.00001, 0.00001, 0.05];
const NEAR = 3;                    // mm, how far apart two points may be to count while trying the angles

// The object's own points of one scan {pos, frame, cams, n}: above the disc, thinned, without loose specks, each with
// the direction to its camera.
function object(scan) {
  const pts = [], view = [];
  for (let i = 0; i < scan.n; i++) {
    const x = scan.pos[i * 3], y = scan.pos[i * 3 + 1], z = scan.pos[i * 3 + 2], f = scan.frame[i] * 6;
    if (z <= DISC_Z || x * x + y * y >= DISC_R * DISC_R || !Number.isFinite(scan.cams[f])) continue;
    const d = [(scan.cams[f] + scan.cams[f + 3]) / 2 - x, (scan.cams[f + 1] + scan.cams[f + 4]) / 2 - y, (scan.cams[f + 2] + scan.cams[f + 5]) / 2 - z];
    const l = Math.hypot(...d) || 1;
    pts.push(x, y, z); view.push(d[0] / l, d[1] / l, d[2] / l);
  }
  const small = thin(Float32Array.from(pts), 0.6, Float32Array.from(view));
  return clean(small.pts, small.view);
}

// Without the loose specks (filter.js).
function clean(pts, view) {
  const keep = pieces(pts, pts.length / 3), p = [], v = [];
  for (let i = 0; i < keep.length; i++) {
    if (!keep[i]) continue;
    p.push(pts[i * 3], pts[i * 3 + 1], pts[i * 3 + 2]); v.push(view[i * 3], view[i * 3 + 1], view[i * 3 + 2]);
  }
  return { pts: Float32Array.from(p), view: Float32Array.from(v) };
}

const top = (pts) => { const z = []; for (let i = 2; i < pts.length; i += 3) z.push(pts[i]); z.sort((a, b) => a - b); return z[Math.floor(z.length * 0.995)]; };
const center = (pts) => {
  let lx = Infinity, ly = Infinity, hx = -Infinity, hy = -Infinity;
  for (let i = 0; i < pts.length; i += 3) { lx = Math.min(lx, pts[i]); hx = Math.max(hx, pts[i]); ly = Math.min(ly, pts[i + 1]); hy = Math.max(hy, pts[i + 1]); }
  return [(lx + hx) / 2, (ly + hy) / 2];
};
// turned over (180 deg about x), then about z
const flip = (deg) => { const c = Math.cos(deg * Math.PI / 180), s = Math.sin(deg * Math.PI / 180); return [c, s, 0, s, -c, 0, 0, 0, -1]; };
function moved(o, T) {
  const pts = new Float32Array(o.pts.length), view = new Float32Array(o.view.length), turn = { R: T.R, t: [0, 0, 0] };
  for (let i = 0; i < pts.length; i += 3) {
    pts.set(apply(T, [o.pts[i], o.pts[i + 1], o.pts[i + 2]]), i);
    view.set(apply(turn, [o.view[i], o.view[i + 1], o.view[i + 2]]), i);
  }
  return { pts, view };
}

// How well `b` lies on `a`: per sampled point of b the nearest point of a that faces the same way. -> share of b's points
// that found one (near ones count more), and the rms distance to a's surface of those.
function fit(a, b, dist) {
  const stride = Math.max(1, Math.floor(b.pts.length / 3 / 3000));
  let n = 0, score = 0, sq = 0, found = 0;
  for (let i = 0; i < b.pts.length / 3; i += stride, n++) {
    const o = i * 3, x = b.pts[o], y = b.pts[o + 1], z = b.pts[o + 2], nx = b.nrm[o], ny = b.nrm[o + 1], nz = b.nrm[o + 2];
    const ci = Math.floor(x / dist), cj = Math.floor(y / dist), ck = Math.floor(z / dist);
    let best = -1, d2 = dist * dist;
    for (let u = -1; u <= 1; u++) for (let v = -1; v <= 1; v++) for (let w = -1; w <= 1; w++) {
      const cell = a.grid.get(keyOf(ci + u, cj + v, ck + w));
      if (!cell) continue;
      for (const j of cell) {
        const dx = a.pts[j * 3] - x, dy = a.pts[j * 3 + 1] - y, dz = a.pts[j * 3 + 2] - z, e = dx * dx + dy * dy + dz * dz;
        if (e < d2 && nx * a.nrm[j * 3] + ny * a.nrm[j * 3 + 1] + nz * a.nrm[j * 3 + 2] > 0.7) { d2 = e; best = j; }
      }
    }
    if (best < 0) continue;
    const q = best * 3, r = a.nrm[q] * (x - a.pts[q]) + a.nrm[q + 1] * (y - a.pts[q + 1]) + a.nrm[q + 2] * (z - a.pts[q + 2]);
    score += Math.max(0, 1 - (r / dist) ** 2); sq += r * r; found++;
  }
  return { score: score / Math.max(n, 1), gap: found ? Math.sqrt(sq / found) : Infinity };
}

// a, b: scans {pos, frame, cams, n} (cams per frame, mesh.js frameCameras), b of the object turned upside down.
// -> [{T: b's points into a's frame, score: share of b that lies on a, gap: rms mm where they overlap}], best first.
export function findMatches(a, b, progress = () => {}) {
  const A = object(a), B = object(b);
  if (A.pts.length < 300 || B.pts.length < 300) throw new Error('There is no object above the disc in one of the scans');
  const coarse = (o) => { const t = thin(o.pts, 1.5, o.view); return { pts: t.pts, nrm: normals(t.pts, 4, null, t.view) }; };
  const ca = coarse(A), cb = coarse(B);
  ca.grid = grid(ca.pts, NEAR);
  const height = (top(A.pts) + top(B.pts)) / 2, mid = center(A.pts);
  const tries = [];
  for (let deg = 0; deg < 360; deg += STEP_DEG) {
    progress('trying ' + deg + '°');
    const R = flip(deg), turned = moved({ pts: cb.pts, view: cb.nrm }, { R, t: [0, 0, 0] });
    const c = center(turned.pts), t = [mid[0] - c[0], mid[1] - c[1], height];
    for (let i = 0; i < turned.pts.length; i += 3) for (let k = 0; k < 3; k++) turned.pts[i + k] += t[k];
    tries.push({ deg, T: { R, t }, score: fit(ca, { pts: turned.pts, nrm: turned.view }, NEAR).score });
  }
  tries.sort((p, q) => q.score - p.score);
  const chosen = [];
  for (const t of tries) {
    if (chosen.length === TRIES || t.score < tries[0].score * 0.5) break;
    if (chosen.every((c) => Math.abs(((t.deg - c.deg + 540) % 360) - 180) >= APART_DEG)) chosen.push(t);
  }

  ca.grid = grid(ca.pts, 1);
  const fa = thin(A.pts, 0.8, A.view);
  const fine = { pts: fa.pts, nrm: normals(fa.pts, 2.4, null, fa.view) };
  fine.grid = grid(fine.pts, 1);
  const matches = [];
  chosen.forEach((c, i) => {
    progress('fitting ' + (i + 1) + ' of ' + chosen.length);
    const start = moved(B, c.T);
    const same = { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0] };
    const out = icpStations([A, start], [same, same], () => {}, HOLD, 8000);
    const d = between(out[0], out[1]);   // ICP's correction of the try, seen from scan a
    const T = { R: [0, 1, 2, 3, 4, 5, 6, 7, 8].map((k) => d.R[(k / 3 | 0) * 3] * c.T.R[k % 3] + d.R[(k / 3 | 0) * 3 + 1] * c.T.R[3 + k % 3] + d.R[(k / 3 | 0) * 3 + 2] * c.T.R[6 + k % 3]), t: apply(d, c.T.t) };
    const placed = moved(B, T);
    const fb = thin(placed.pts, 0.8, placed.view);
    matches.push({ T, ...fit(fine, { pts: fb.pts, nrm: normals(fb.pts, 2.4, null, fb.view) }, 1) });
  });
  // the same fit reached from two tries is one match
  matches.sort((p, q) => q.score - p.score);
  const probe = [[30, 0, 10], [0, 30, 10], [0, 0, 30]];
  return matches.filter((m, i) => m.score > matches[0].score * 0.7 &&
    matches.slice(0, i).every((o) => probe.some((p) => { const x = apply(m.T, p), y = apply(o.T, p); return Math.hypot(x[0] - y[0], x[1] - y[1], x[2] - y[2]) > 2; })));
}

// Both scans as one cloud and camera list, in a's frame: each without its own disc (below `cut` mm), b moved by T.
export function combine(a, b, T, cut = DISC_Z) {
  const frames = a.cams.length / 6;
  const n = a.n + b.n, col = new Uint8Array(n * 3), pos = new Float32Array(n * 3), w = new Float32Array(n), src = new Uint8Array(n), frame = new Uint32Array(n);
  let m = 0;
  for (const [s, first, move] of [[a, 0, null], [b, frames, T]]) {
    for (let i = 0; i < s.n; i++) {
      if (s.pos[i * 3 + 2] <= cut) continue;
      const p = [s.pos[i * 3], s.pos[i * 3 + 1], s.pos[i * 3 + 2]];
      pos.set(move ? apply(move, p) : p, m * 3);
      if (s.col) col.set(s.col.subarray(i * 3, i * 3 + 3), m * 3);
      w[m] = s.w[i]; src[m] = s.src[i]; frame[m] = s.frame[i] + first; m++;
    }
  }
  const cams = new Float32Array(frames * 6 + b.cams.length);
  cams.set(a.cams);
  for (let i = 0; i < b.cams.length; i += 3) cams.set(apply(T, [b.cams[i], b.cams[i + 1], b.cams[i + 2]]), frames * 6 + i);
  return { pos: pos.slice(0, m * 3), col: col.slice(0, m * 3), w: w.slice(0, m), src: src.slice(0, m), frame: frame.slice(0, m), cams, n: m };
}
