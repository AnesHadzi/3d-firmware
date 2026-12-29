// What is dropped from the points before the mesh: the disc, stray points, dim points among bright ones and loose specks. The raw cloud is not touched; the result
// is the "processed" cloud that the page shows and the mesh is built from. Nothing here touches the page.

import { grid, keyOf } from './align.js';

const CELL = 2;          // mm: points in touching cubes of this size belong to one piece
const SMALL = 0.05;      // a piece with fewer points than this share of the largest piece is a speck
// A stray point (the fuzz a few mm off a surface) has hardly any others close around it: fewer than NEIGHBORS in the
// 1.5 mm box around it, or, in a thin cloud, fewer than a tenth of what the usual point has.
const BOX = 0.5, NEIGHBORS = 40;

// After the pieces above: what is still no part of the object when only cubes of SCRAP_CELL mm link the points, and has fewer
// than SCRAP points. Three real scans were one piece of 2 M points or more and scraps of 1 to 217 (0.2.107).
const SCRAP_CELL = 1.5, SCRAP = 300;   // 1 mm would take a coarse scan (lines 1.5 mm apart) to pieces
// A point below this weight came from a peak about 5 times dimmer than usual on a bright object: often the glow past the end of a
// line. It goes only when it is alone: no bright point in the cubes of ALONE mm around it. Dim points next to bright ones lie on the
// surface (0.2.107 dropped them too: 44% of a scan of a dark object, 93% of them within 0.3 mm of what other stations saw). Alone and
// dim, 94 to 100% were off the surface on two gears. Where half of the points of a DIM_CELL mm cube are dim, the surface is dark: they stay.
const DIM = 0.0005, ALONE = 0.15, DIM_CELL = 1, DIM_SHARE = 0.5;

// -> Uint8Array(n): 0 for a dim point away from the bright ones.
export function bright(pos, w, n) {
  const keep = new Uint8Array(n).fill(1), key = (i, size) => keyOf(Math.floor(pos[i * 3] / size), Math.floor(pos[i * 3 + 1] / size), Math.floor(pos[i * 3 + 2] / size));
  const lit = new Set(), alone = [];
  let dims = 0;
  for (let i = 0; i < n; i++) if (w[i] < DIM) dims++;
  if (!dims) return keep;
  for (let i = 0; i < n; i++) if (!(w[i] < DIM)) lit.add(key(i, ALONE));
  for (let i = 0; i < n; i++) {
    if (!(w[i] < DIM)) continue;
    const k = key(i, ALONE);
    let near = false;
    for (let a = -1; a <= 1 && !near; a++) for (let b = -1; b <= 1 && !near; b++) for (let c = -1; c <= 1 && !near; c++) near = lit.has(k + (a * 4096 + b) * 4096 + c);
    if (!near) alone.push(i);
  }
  if (!alone.length) return keep;
  const dim = new Map(), all = new Map();
  for (const i of alone) { const k = key(i, DIM_CELL); dim.set(k, 0); all.set(k, 0); }
  for (let i = 0; i < n; i++) { const k = key(i, DIM_CELL); if (dim.has(k)) { all.set(k, all.get(k) + 1); if (w[i] < DIM) dim.set(k, dim.get(k) + 1); } }
  for (const i of alone) { const k = key(i, DIM_CELL); if (dim.get(k) < DIM_SHARE * all.get(k)) keep[i] = 0; }
  return keep;
}

// -> Uint8Array(n): 1 where enough other points are close.
export function supported(pos, n) {
  const key = new Array(n), count = new Map();
  for (let i = 0; i < n; i++) {
    key[i] = keyOf(Math.floor(pos[i * 3] / BOX), Math.floor(pos[i * 3 + 1] / BOX), Math.floor(pos[i * 3 + 2] / BOX));
    count.set(key[i], (count.get(key[i]) || 0) + 1);
  }
  const around = new Map();   // per cube: the points in it and the 26 cubes around it
  for (const k of count.keys()) {
    let sum = 0;
    for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) sum += count.get(k + (a * 4096 + b) * 4096 + c) || 0;
    around.set(k, sum);
  }
  const sample = [];
  for (let i = 0; i < n; i += Math.max(1, Math.floor(n / 10000))) sample.push(around.get(key[i]));
  sample.sort((a, b) => a - b);
  const min = Math.min(NEIGHBORS, Math.round((sample[sample.length >> 1] || 0) / 10));
  const keep = new Uint8Array(n);
  for (let i = 0; i < n; i++) keep[i] = around.get(key[i]) >= min ? 1 : 0;
  return keep;
}

// -> Uint8Array(n): 1 where the point belongs to a piece that is not tiny: SMALL of the largest one, but never more than `most` points.
export function pieces(pos, n, cell = CELL, most = Infinity) {
  const cells = grid(pos.subarray(0, n * 3), cell), piece = new Map(), size = [];
  for (const start of cells.keys()) {
    if (piece.has(start)) continue;
    const id = size.length, stack = [start];
    piece.set(start, id); size.push(0);
    while (stack.length) {
      const key = stack.pop();
      size[id] += cells.get(key).length;
      for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) {
        const next = key + (a * 4096 + b) * 4096 + c;
        if (cells.has(next) && !piece.has(next)) { piece.set(next, id); stack.push(next); }
      }
    }
  }
  let largest = 0;
  for (const s of size) largest = Math.max(largest, s);
  const keep = new Uint8Array(n);
  for (const [key, list] of cells) if (size[piece.get(key)] >= Math.min(largest * SMALL, most)) for (const i of list) keep[i] = 1;
  return keep;
}

// The points of `cloud` where keep(i) is true.
export function select(cloud, keep) {
  let m = 0;
  for (let i = 0; i < cloud.n; i++) m += keep(i) ? 1 : 0;
  const out = { pos: new Float32Array(m * 3), w: new Float32Array(m), src: new Uint8Array(m), frame: new Uint32Array(m), col: cloud.col && new Uint8Array(m * 3), n: m };
  for (let i = 0, j = 0; i < cloud.n; i++) {
    if (!keep(i)) continue;
    for (let a = 0; a < 3; a++) { out.pos[j * 3 + a] = cloud.pos[i * 3 + a]; if (out.col) out.col[j * 3 + a] = cloud.col[i * 3 + a]; }
    out.w[j] = cloud.w[i]; out.src[j] = cloud.src[i]; out.frame[j] = cloud.frame[i]; j++;
  }
  return out;
}

// cloud {pos, w, src, frame, col, n}; cut: height in mm below which is the disc, null when that is cut already.
export function filter(cloud, cut) {
  let above = cut === null ? cloud : select(cloud, (i) => cloud.pos[i * 3 + 2] > cut);
  const close = supported(above.pos, above.n);
  above = select(above, (i) => close[i]);
  const lit = bright(above.pos, above.w, above.n);
  above = select(above, (i) => lit[i]);
  const keep = pieces(above.pos, above.n);
  above = select(above, (i) => keep[i]);
  const whole = pieces(above.pos, above.n, SCRAP_CELL, SCRAP);
  return select(above, (i) => whole[i]);
}
