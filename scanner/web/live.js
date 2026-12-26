// Where the points go while a scan runs: each station is fitted to the ones before it as soon as it is finished (the
// scanner takes the next pose meanwhile), so the live cloud is already aligned. Nothing here touches the page.

import { align, motorTransforms, apply } from './align.js';

// -> place(cloud, cams, stations, stepDeg, complete, {dots, icp}): the points' positions. `complete` stations have all
// their points; the fit is made anew only when that number changes.
export function liveAligner() {
  let done = 0, fit = [];
  return (cloud, cams, stations, stepDeg, complete, { dots, icp }) => {
    const n = Math.min(complete, stations.length);
    if (n !== done) { fit = n ? align(cloud, cams, stations.slice(0, n), stepDeg, { dots, icp }, () => {}).T : []; done = n; }
    const motor = motorTransforms(stations, stepDeg);
    const T = stations.map((s, k) => fit[k] || (dots ? null : motor[k]));
    const pos = Float32Array.from(cloud.pos.subarray(0, cloud.n * 3));
    for (let i = 0; i < cloud.n; i++) {
      let k = stations.length - 1;   // the station of the point's frame (frames newer than the poses belong to the last)
      while (k > 0 && cloud.frame[i] < stations[k].first_frame) k--;
      if (T[k]) pos.set(apply(T[k], [pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]]), i * 3);
    }
    return pos;
  };
}
