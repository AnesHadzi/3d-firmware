// The processed cloud while a scan runs: the finished stations aligned and the filters, off the page's thread, without
// building a mesh.
import { filter } from './filter.js';
import { fill } from './fill.js';
import { reflections } from './reflect.js';
import { frameCameras } from './mesh.js';
import { stationsFromPoses } from './scanfile.js';
import { liveAligner } from './live.js';

const place = liveAligner();   // one worker per scan: it keeps the fit of the finished stations

self.onmessage = (e) => {
  try {
    const { cloud, cut, poses, rig, how, still, gaps, reflect } = e.data;
    // the station being scanned is the last one; once the points stop coming it is finished too
    const stations = stationsFromPoses(poses), complete = stations.length - (still ? 0 : 1);
    const cams = frameCameras(poses, rig), pos = place(cloud, cams, stations, rig.step_deg, complete, how);
    let all = { ...cloud, pos };
    // the cameras as the dots put them: while the scan runs, the small ICP correction of a station is within the margin
    if (reflect) all = reflections(all, cams, stations);
    let clean = filter(all, cut);
    if (gaps) clean = fill(clean, gaps);
    self.postMessage({ pos: clean.pos, col: clean.col }, [clean.pos.buffer, clean.col.buffer]);
  } catch (err) {
    self.postMessage({ error: err.message || String(err) });
  }
};
