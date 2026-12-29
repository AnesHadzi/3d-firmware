// The scan cloud on the PC. Points arrive one by one and are added as they come.
// First rule: a point at exactly the same place as one already there (same three float32 values) is the same
// point seen again: the two are averaged by their weights, the weights add up and no new point is made. Anything else is a new point.
// To average more (a radius), change only add(); the viewer and the stream do not care.
const f32 = new Float32Array(3);
const u32 = new Uint32Array(f32.buffer);

export class PointCloud {
  constructor() {
    this.n = 0;
    this.pos = new Float32Array(0);   // x y z per point
    this.col = new Uint8Array(0);     // r g b per point (averaged)
    this.w = new Float32Array(0);     // summed weight per point
    this.src = new Uint8Array(0);     // 0 = camera 0 only, 1 = camera 1 only, 2 = both (of the first point there)
    this.frame = new Uint32Array(0);  // the scanner frame it was seen in (the mesh looks up the cameras by it)
    this.table = new Int32Array(1 << 16).fill(-1);   // open addressing: slot -> point index
    this.twice = [];                  // the numbers of the records that were added to an earlier point
  }

  slot(h) { return h & (this.table.length - 1); }

  hash() {
    let h = Math.imul(u32[0], 0x9e3779b1) ^ Math.imul(u32[1], 0x85ebca6b) ^ Math.imul(u32[2], 0xc2b2ae35);
    h ^= h >>> 15; h = Math.imul(h, 0x2c1b3c6d); h ^= h >>> 12;
    return h >>> 0;
  }

  grow() {
    const cap = Math.max(65536, this.n * 2);
    const pos = new Float32Array(cap * 3), col = new Uint8Array(cap * 3), w = new Float32Array(cap);
    const src = new Uint8Array(cap), frame = new Uint32Array(cap);
    pos.set(this.pos.subarray(0, this.n * 3)); col.set(this.col.subarray(0, this.n * 3)); w.set(this.w.subarray(0, this.n));
    src.set(this.src.subarray(0, this.n)); frame.set(this.frame.subarray(0, this.n));
    this.pos = pos; this.col = col; this.w = w; this.src = src; this.frame = frame;
  }

  rehash() {
    this.table = new Int32Array(this.table.length * 2).fill(-1);
    for (let i = 0; i < this.n; i++) {
      f32[0] = this.pos[i * 3]; f32[1] = this.pos[i * 3 + 1]; f32[2] = this.pos[i * 3 + 2];
      let s = this.slot(this.hash());
      while (this.table[s] >= 0) s = (s + 1) & (this.table.length - 1);
      this.table[s] = i;
    }
  }

  // Plain arrays of its own size, for a worker (which takes them over).
  copy() {
    const n = this.n;
    return { pos: this.pos.slice(0, n * 3), col: this.col.slice(0, n * 3), w: this.w.slice(0, n), src: this.src.slice(0, n), frame: this.frame.slice(0, n), n, twice: this.twice.slice() };
  }

  // Returns the index of the new point, or -1 when it was added to an existing one.
  add(x, y, z, w, r, g, b, src = 0, frame = 0) {
    f32[0] = x; f32[1] = y; f32[2] = z;
    let s = this.slot(this.hash());
    for (let i = this.table[s]; i >= 0; i = this.table[s]) {
      if (this.pos[i * 3] === f32[0] && this.pos[i * 3 + 1] === f32[1] && this.pos[i * 3 + 2] === f32[2]) {
        const all = this.w[i] + w, part = all > 0 ? w / all : 0;   // the average by weight: the place is the same, the colors may differ
        [r, g, b].forEach((v, a) => { this.col[i * 3 + a] = Math.round(this.col[i * 3 + a] + part * (v - this.col[i * 3 + a])); });
        this.w[i] = all;
        this.twice.push(this.n + this.twice.length);
        return -1;
      }
      s = (s + 1) & (this.table.length - 1);
    }
    if ((this.n + 1) * 2 > this.table.length) { this.rehash(); return this.add(x, y, z, w, r, g, b, src, frame); }
    if (this.n + 1 > this.w.length) this.grow();
    const i = this.n++, k = i * 3;
    this.pos[k] = f32[0]; this.pos[k + 1] = f32[1]; this.pos[k + 2] = f32[2];
    this.col[k] = r; this.col[k + 1] = g; this.col[k + 2] = b;
    this.w[i] = w; this.src[i] = src; this.frame[i] = frame;
    this.table[s] = i;
    return i;
  }
}

// Adds the scanner's records (the vertices of scan.ply, geometry/ply.hpp: x y z weight, source, frame, u v, r g b) to a
// cloud; fresh(x, y, z) is called for every new point. -> the number of records
export function addRecords(cloud, buffer, recordBytes, fresh = () => {}) {
  const n = Math.floor(buffer.byteLength / recordBytes), dv = new DataView(buffer);
  for (let i = 0, o = 0; i < n; i++, o += recordBytes) {
    const x = dv.getFloat32(o, true), y = dv.getFloat32(o + 4, true), z = dv.getFloat32(o + 8, true), rgb = o + recordBytes - 3;
    const at = cloud.add(x, y, z, dv.getFloat32(o + 12, true), dv.getUint8(rgb), dv.getUint8(rgb + 1), dv.getUint8(rgb + 2),
      dv.getUint8(o + 16), dv.getUint32(o + 17, true));
    if (at >= 0) fresh(x, y, z);
  }
  return n;
}

// Cuts the scan stream into whole records: push() takes a chunk as it arrives and returns the whole records so far as one
// ArrayBuffer (null if none); the rest is kept for the next chunk. start() at the beginning of every stream drops it.
export class RecordStream {
  constructor(recordBytes) { this.rec = recordBytes; this.start(); }
  start() { this.rest = new Uint8Array(0); }
  push(chunk) {
    const all = new Uint8Array(this.rest.length + chunk.length);
    all.set(this.rest); all.set(chunk, this.rest.length);
    const whole = all.length - (all.length % this.rec);
    this.rest = all.slice(whole);
    return whole ? all.buffer.slice(0, whole) : null;
  }
}
