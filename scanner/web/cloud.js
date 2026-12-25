// The scan cloud on the PC. Points arrive one by one and are added as they come.
// First rule: a point at exactly the same place as one already there (same three float32 values) is the same
// point seen again: it adds its weight to that point and no new point is made. Anything else is a new point.
// To average more (a radius), change only add(); the viewer and the stream do not care.
const f32 = new Float32Array(3);
const u32 = new Uint32Array(f32.buffer);

export class PointCloud {
  constructor() {
    this.n = 0;
    this.pos = new Float32Array(0);   // x y z per point
    this.col = new Uint8Array(0);     // r g b per point (from the first point there)
    this.w = new Float32Array(0);     // summed weight per point
    this.src = new Uint8Array(0);     // 0 = camera 0 only, 1 = camera 1 only, 2 = both (of the first point there)
    this.frame = new Uint32Array(0);  // the scanner frame it was seen in (the mesh looks up the cameras by it)
    this.table = new Int32Array(1 << 16).fill(-1);   // open addressing: slot -> point index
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

  // Returns the index of the new point, or -1 when it was added to an existing one.
  add(x, y, z, w, r, g, b, src = 0, frame = 0) {
    f32[0] = x; f32[1] = y; f32[2] = z;
    let s = this.slot(this.hash());
    for (let i = this.table[s]; i >= 0; i = this.table[s]) {
      if (this.pos[i * 3] === f32[0] && this.pos[i * 3 + 1] === f32[1] && this.pos[i * 3 + 2] === f32[2]) {
        this.w[i] += w;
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
