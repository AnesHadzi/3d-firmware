// Builds the mesh off the page's thread: a few seconds of work for a big scan.
import { frameCameras, buildMesh } from './mesh.js';

self.onmessage = (e) => {
  try {
    const { cloud, poses, rig, opts } = e.data;
    const cams = frameCameras(poses, rig);
    const t0 = performance.now();
    const m = buildMesh(cloud, cams, opts);
    self.postMessage({ verts: m.verts, tris: m.tris, points: m.points, ms: performance.now() - t0 }, [m.verts.buffer, m.tris.buffer]);
  } catch (err) {
    self.postMessage({ error: err.message || String(err) });
  }
};
