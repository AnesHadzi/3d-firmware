// The processed cloud while a scan runs: the filters off the page's thread, without building a mesh.
import { filter } from './filter.js';

self.onmessage = (e) => {
  try {
    const { cloud, cut } = e.data;
    const clean = filter(cloud, cut);
    self.postMessage({ pos: clean.pos, col: clean.col }, [clean.pos.buffer, clean.col.buffer]);
  } catch (err) {
    self.postMessage({ error: err.message || String(err) });
  }
};
