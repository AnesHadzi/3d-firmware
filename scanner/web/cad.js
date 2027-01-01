// The CAD the scanner makes from its mesh (src/cad). Nothing here touches the page, so node can test it.

// cad.bin (src/cad/solid.cpp): "SCCAD01\n", uint32 vertices and triangles, positions, normals, triangles -> what viewer.meshSet takes.
export function parseCad(buffer) {
  if (buffer.byteLength < 16 || new TextDecoder('latin1').decode(new Uint8Array(buffer, 0, 8)) !== 'SCCAD01\n') throw new Error('not a CAD from the scanner');
  const [nv, nt] = new Uint32Array(buffer, 8, 2);
  if (buffer.byteLength !== 16 + nv * 24 + nt * 12) throw new Error('the CAD from the scanner is cut off');
  return { verts: new Float32Array(buffer, 16, nv * 3), normals: new Float32Array(buffer, 16 + nv * 12, nv * 3), tris: new Uint32Array(buffer, 16 + nv * 24, nt * 3) };
}

// One line about it, from cad.json.
export function cadText(c) {
  const n = c.holes.length;
  return 'Ø ' + c.diameter.toFixed(2) + ' × ' + c.height.toFixed(2) + ' mm' + (c.gear ? ' · ' + c.gear.teeth + ' teeth' : '') + (n ? ' · ' + n + (n === 1 ? ' hole' : ' holes') : '') +
    ' · 90% of the mesh within ' + c.within90.toFixed(2) + ' mm · ' + c.seconds.toFixed(1) + ' s on the scanner';
}
