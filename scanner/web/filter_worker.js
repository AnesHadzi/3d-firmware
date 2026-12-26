// The processed cloud while a scan runs: the finished stations aligned and the filters, off the page's thread, without
// building a mesh.
import { filter } from './filter.js';
import { frameCameras } from './mesh.js';
import { stationsFromPoses } from './scanfile.js';
import { liveAligner } from './live.js';

const place = liveAligner();   // one worker per scan: it keeps the fit of the finished stations

self.onmessage = (e) => {
  try {
    const { cloud, cut, poses, rig, how, still } = e.data;
    // the station being scanned is the last one; once the points stop coming it is finished too
    const stations = stationsFromPoses(poses), complete = stations.length - (still ? 0 : 1);
    const pos = place(cloud, frameCameras(poses, rig), stations, rig.step_deg, complete, how);
    const clean = filter({ ...cloud, pos }, cut);
    self.postMessage({ pos: clean.pos, col: clean.col }, [clean.pos.buffer, clean.col.buffer]);
  } catch (err) {
    self.postMessage({ error: err.message || String(err) });
  }
};
