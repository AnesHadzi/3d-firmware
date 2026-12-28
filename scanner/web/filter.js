// What is dropped from the points before the mesh: the disc, stray points and loose specks. The raw cloud is not touched; the result
// is the "processed" cloud that the page shows and the mesh is built from. Nothing here touches the page.

import { grid, keyOf } from './align.js';

const CELL = 2;          // mm: points in touching cubes of this size belong to one piece
const SMALL = 0.05;      // a piece with fewer points than this share of the largest piece is a speck
// A stray point (the fuzz a few mm off a surface) has hardly any others close around it: fewer than NEIGHBORS in the
// 1.5 mm box around it, or, in a thin cloud, fewer than a tenth of what the usual point has.
const BOX = 0.5, NEIGHBORS = 40;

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

// -> Uint8Array(n): 1 where the point belongs to a piece that is not tiny.
export function pieces(pos, n) {
  const cells = grid(pos.subarray(0, n * 3), CELL), piece = new Map(), size = [];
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
  for (const [key, list] of cells) if (size[piece.get(key)] >= largest * SMALL) for (const i of list) keep[i] = 1;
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
  const keep = pieces(above.pos, above.n);
  return select(above, (i) => keep[i]);
}
