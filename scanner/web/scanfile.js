// A saved scan: the scanner's scan.ply byte for byte plus one header line "comment scanner {json}" with the rig and the
// disc pose of every station, so the file alone gives the points, the cameras and the mesh. Also the STL of a mesh.
// Nothing here touches the page, so node can test it.

const POSE = ['theta_deg', 'tilt_x_deg', 'tilt_y_deg', 'shift_x_mm', 'shift_y_mm', 'shift_z_mm'];
const TAG = 'comment scanner ';
const END = 'end_header\n';
const SIZES = { char: 1, uchar: 1, short: 2, ushort: 2, int: 4, uint: 4, float: 4, double: 8 };

// poses.csv -> one entry per station: the run of frames with the same pose. The last line may be cut off.
export function stationsFromPoses(csv) {
  const lines = csv.split('\n'), head = lines[0].split(',');
  const at = ['frame', 'valid', ...POSE].map((k) => head.indexOf(k));
  if (at.some((i) => i < 0)) throw new Error('poses.csv: unexpected columns');
  const stations = [];
  let last = null;
  for (let i = 1; i < lines.length; i++) {
    const f = lines[i].split(',');
    if (f.length !== head.length) continue;
    const [frame, valid, ...pose] = at.map((c) => Number(f[c]));
    if (!(valid > 0)) continue;
    const s = stations[stations.length - 1];
    if (s && pose.join() === last) { s.frames = frame - s.first_frame + 1; continue; }
    last = pose.join();
    stations.push({ first_frame: frame, frames: 1, ...Object.fromEntries(POSE.map((k, j) => [k, pose[j]])) });
  }
  return stations;
}

// Back to the lines the mesh needs (mesh.js frameCameras).
export function posesCsv(stations) {
  const out = [['frame', 'valid', ...POSE].join(',')];
  for (const s of stations) {
    const pose = POSE.map((k) => s[k]).join(',');
    for (let f = s.first_frame; f < s.first_frame + s.frames; f++) out.push(f + ',1,' + pose);
  }
  return out.join('\n') + '\n';
}

// Reads poses.csv while it grows: every call asks only for what was added since the last one. fetchFrom(n) -> the text from
// byte n on (plain ASCII: one byte a character). Another scan id starts from the beginning.
export function posesReader(fetchFrom) {
  let id = null, text = '';
  return async (scanId) => {
    if (scanId !== id) { id = scanId; text = ''; }
    const from = text.length, more = await fetchFrom(from);
    if (scanId === id && text.length === from) text += more;   // else another call was faster
    return text;
  };
}

// The header of a PLY: its text, its length in bytes, the vertex count and the size of one record. null if none.
function plyHeader(bytes) {
  const text = new TextDecoder('latin1').decode(bytes.subarray(0, 1 << 16));
  const end = text.indexOf(END);
  if (!text.startsWith('ply\n') || end < 0) return null;
  const header = text.slice(0, end + END.length);
  let count = -1, record = 0;
  for (const l of header.split('\n')) {
    const w = l.split(' ');
    if (w[0] === 'element' && w[1] === 'vertex') count = Number(w[2]);
    if (w[0] === 'property') record += SIZES[w[1]] || NaN;
  }
  // the latin1 decoder gives one character per byte
  return count >= 0 && record > 0 ? { header, bytes: header.length, count, record } : null;
}

// scan.ply bytes + info -> the parts of the saved file (for a Blob; the records are not copied).
export function buildScanFile(ply, info) {
  const h = plyHeader(ply);
  if (!h) throw new Error('not a PLY file');
  if (ply.length < h.bytes + h.count * h.record) throw new Error('the scan is cut off');
  const line = TAG + JSON.stringify({ version: 1, ...info }) + '\n';
  return [h.header.slice(0, -END.length) + line + END, ply.subarray(h.bytes, h.bytes + h.count * h.record)];
}

// ArrayBuffer of a saved file -> { meta, records (ArrayBuffer), recordBytes }.
export function parseScanFile(buffer) {
  const h = plyHeader(new Uint8Array(buffer));
  const line = h && h.header.split('\n').find((l) => l.startsWith(TAG));
  if (!line) throw new Error('This is not a saved scan');
  const meta = JSON.parse(line.slice(TAG.length));
  if (meta.version !== 1) throw new Error('This saved scan is from a newer version');
  const size = h.count * h.record;
  if (buffer.byteLength < h.bytes + size) throw new Error('The saved scan is cut off');
  return { meta, records: buffer.slice(h.bytes, h.bytes + size), recordBytes: h.record };
}

// Seconds -> '8 min 12 s'.
export function duration(seconds) {
  const s = Math.round(seconds), h = Math.floor(s / 3600), m = Math.floor(s / 60) % 60;
  return h ? h + ' h ' + m + ' min' : m ? m + ' min ' + (s % 60) + ' s' : s + ' s';
}

// Binary STL (mm) of an indexed triangle mesh.
export function binaryStl(verts, tris) {
  const n = tris.length / 3, out = new ArrayBuffer(84 + n * 50), dv = new DataView(out);
  dv.setUint32(80, n, true);
  for (let t = 0, o = 84; t < n; t++, o += 50) {
    const a = tris[t * 3] * 3, b = tris[t * 3 + 1] * 3, c = tris[t * 3 + 2] * 3;
    const ux = verts[b] - verts[a], uy = verts[b + 1] - verts[a + 1], uz = verts[b + 2] - verts[a + 2];
    const vx = verts[c] - verts[a], vy = verts[c + 1] - verts[a + 1], vz = verts[c + 2] - verts[a + 2];
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz) || 1;
    const vals = [nx / len, ny / len, nz / len];
    for (const i of [a, b, c]) vals.push(verts[i], verts[i + 1], verts[i + 2]);
    for (let k = 0; k < 12; k++) dv.setFloat32(o + k * 4, vals[k], true);
  }
  return out;
}
