// Builds the mesh off the page's thread: a few seconds of work for a big scan.
import { frameCameras, buildMesh } from './mesh.js';
import { align } from './align.js';
import { stationsFromPoses } from './scanfile.js';
import { findMatches, combine } from './merge.js';
import { filter } from './filter.js';

self.onmessage = (e) => {
  try {
    const { cloud, poses, rig, opts, how, add, cut } = e.data;
    const say = (text) => self.postMessage({ progress: text });
    const cams = frameCameras(poses, rig);
    const t0 = performance.now();
    const a = align(cloud, cams, stationsFromPoses(poses), rig.step_deg, how, (text) => say('Aligning the stations: ' + text + '…'));
    let all = { ...cloud, pos: a.pos }, allCams = a.cams, matches = null;
    if (add) {   // a second scan of the object turned over: placed like the first, then fitted onto it
      const b = align(add.cloud, frameCameras(add.poses, add.rig), stationsFromPoses(add.poses), add.rig.step_deg, how, (text) => say('Aligning the second scan: ' + text + '…'));
      const first = { ...all, cams: a.cams }, second = { ...add.cloud, pos: b.pos, cams: b.cams };
      matches = add.matches || findMatches(first, second, (text) => say('Matching the scans: ' + text + '…'));
      const both = combine(first, second, matches[add.index].T, cut);
      all = both; allCams = both.cams;
    }
    say('Filtering the points…');
    const clean = filter(all, add ? null : cut);   // a merged cloud is cut already, each scan above its own disc
    // the processed points are shown as soon as they are ready (a copy: the mesh is still built from them)
    const pos = clean.pos.slice(), col = clean.col.slice();
    self.postMessage({ processed: { pos, col } }, [pos.buffer, col.buffer]);
    say('Building the mesh…');
    const m = buildMesh(clean, allCams, opts);
    self.postMessage({ verts: m.verts, tris: m.tris, points: m.points, table: a.table, matches, ms: performance.now() - t0 }, [m.verts.buffer, m.tris.buffer]);
  } catch (err) {
    self.postMessage({ error: err.message || String(err) });
  }
};
