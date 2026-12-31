// Builds the mesh off the page's thread: a few seconds of work for a big scan.
import { frameCameras, buildMesh, creased } from './mesh.js';
import { align } from './align.js';
import { stationsFromPoses } from './scanfile.js';
import { findMatches, combine } from './merge.js';
import { filter } from './filter.js';
import { reflections } from './reflect.js';
import { parseDeviceMesh, keptPoints, movePoints, every } from './device_mesh.js';

self.onmessage = (e) => {
  try {
    const { cloud, poses, rig, opts, how, add, cut, reflect } = e.data;
    const say = (text) => self.postMessage({ progress: text });
    const cams = frameCameras(poses, rig);
    if (e.data.device) {   // the scanner has built it: only what the page draws is left to do
      const m = parseDeviceMesh(e.data.device), kept = keptPoints(cloud, m), stations = stationsFromPoses(poses);
      if (m.given) movePoints(kept.pos, kept.frame, stations, m.given.moves);
      self.postMessage({ processed: { pos: kept.pos, col: kept.col } }, [kept.pos.buffer, kept.col.buffer]);
      const { table, moved } = align(every(cloud, 20), cams, stations, rig.step_deg, { dots: true, given: m.given }), draw = creased(m.verts, m.tris);
      self.postMessage({ verts: m.verts, tris: m.tris, draw, points: m.kept, table, moved, ms: m.ms }, [m.verts.buffer, m.tris.buffer, draw.verts.buffer, draw.normals.buffer, draw.tris.buffer]);
      return;
    }
    const t0 = performance.now();
    const a = align(cloud, cams, stationsFromPoses(poses), rig.step_deg, how, (text) => say('Aligning the stations: ' + text + '…'));
    // a scan without its reflections, judged where the alignment put the stations
    const real = (c, aligned, stations) => {
      if (!reflect) return c;
      say('Removing reflections…');
      return reflections(c, aligned.cams, stations);
    };
    let all = real({ ...cloud, pos: a.pos }, a, stationsFromPoses(poses)), allCams = a.cams, matches = null;
    if (add) {   // a second scan of the object turned over: placed like the first, then fitted onto it
      const b = align(add.cloud, frameCameras(add.poses, add.rig), stationsFromPoses(add.poses), add.rig.step_deg, how, (text) => say('Aligning the second scan: ' + text + '…'));
      const first = { ...all, cams: a.cams }, second = { ...real({ ...add.cloud, pos: b.pos }, b, stationsFromPoses(add.poses)), cams: b.cams };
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
    const draw = creased(m.verts, m.tris);
    self.postMessage({ verts: m.verts, tris: m.tris, draw, points: m.points, table: a.table, moved: a.moved, matches, ms: performance.now() - t0 }, [m.verts.buffer, m.tris.buffer, draw.verts.buffer, draw.normals.buffer, draw.tris.buffer]);
  } catch (err) {
    self.postMessage({ error: err.message || String(err) });
  }
};
