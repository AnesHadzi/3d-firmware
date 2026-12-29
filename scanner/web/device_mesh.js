// The mesh file the scanner makes (`scanner mesh`, src/cli/cmd_mesh.cpp): "SCMESH1\n", six uint32 (points of the scan, points kept,
// vertices, triangles, milliseconds, 0), vertices (3 float32), triangles (3 uint32), one bit per point of the scan: kept or not.
// Nothing here touches the page, so node can test it.
const MAGIC = 'SCMESH1\n';

export function parseDeviceMesh(buffer) {
  if (buffer.byteLength < 32 || new TextDecoder('latin1').decode(new Uint8Array(buffer, 0, 8)) !== MAGIC) throw new Error('not a mesh from the scanner');
  const [points, kept, nv, nt, ms] = new Uint32Array(buffer, 8, 6), bits = 32 + nv * 12 + nt * 12;
  if (buffer.byteLength !== bits + Math.ceil(points / 8)) throw new Error('the mesh from the scanner is cut off');
  return { points, kept, ms, verts: new Float32Array(buffer, 32, nv * 3).slice(), tris: new Uint32Array(buffer, 32 + nv * 12, nt * 3).slice(), bits: new Uint8Array(buffer, bits) };
}

// The points of the page's cloud that the scanner kept. The page adds a point that is at exactly the same place as an earlier one to
// that one (cloud.js): `twice` are the numbers of those records, ascending; they have no point of their own.
export function keptPoints(cloud, { points, kept, bits }) {
  const twice = cloud.twice || [];
  if (cloud.n + twice.length !== points) throw new Error('the scanner used ' + points + ' points, the page has ' + (cloud.n + twice.length));
  const pos = new Float32Array(kept * 3), col = new Uint8Array(kept * 3);
  let i = 0, m = 0, t = 0;
  for (let r = 0; r < points; r++) {
    if (r === twice[t]) { t++; continue; }
    if (bits[r >> 3] >> (r & 7) & 1) { for (let a = 0; a < 3; a++) { pos[m * 3 + a] = cloud.pos[i * 3 + a]; col[m * 3 + a] = cloud.col[i * 3 + a]; } m++; }
    i++;
  }
  return m === kept ? { pos, col } : { pos: pos.slice(0, m * 3), col: col.slice(0, m * 3) };
}

// Every step-th point: enough for the table of the stations.
export function every(cloud, step) {
  const n = Math.ceil(cloud.n / step), out = { pos: new Float32Array(n * 3), frame: new Uint32Array(n), src: new Uint8Array(n), n };
  for (let i = 0; i < n; i++) { for (let a = 0; a < 3; a++) out.pos[i * 3 + a] = cloud.pos[i * step * 3 + a]; out.frame[i] = cloud.frame[i * step]; out.src[i] = cloud.src[i * step]; }
  return out;
}
