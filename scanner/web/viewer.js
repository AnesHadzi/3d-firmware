// three.js point-cloud view: one Points object per stop PLY, colored by stop.
import * as THREE from '/three/build/three.module.js';
import { OrbitControls } from '/three/examples/jsm/controls/OrbitControls.js';
import { PLYLoader } from '/three/examples/jsm/loaders/PLYLoader.js';
import { getBuffer } from './api.js';

export function createViewer(container) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(window.devicePixelRatio || 1);
  container.insertBefore(renderer.domElement, container.firstChild);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(45, 1, 0.5, 5000);
  camera.up.set(0, 0, 1); // turntable axis is Z

  // Turntable ring (radius is a guess in mm; only a visual reference).
  const ring = new THREE.LineLoop(
    new THREE.BufferGeometry().setFromPoints(
      Array.from({ length: 96 }, (_, i) => new THREE.Vector3(
        100 * Math.cos(i / 96 * 2 * Math.PI), 100 * Math.sin(i / 96 * 2 * Math.PI), 0))),
    new THREE.LineBasicMaterial({ color: 0x2c3442 }));
  scene.add(ring);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = false;

  let home = { target: new THREE.Vector3(0, 0, 50), pos: new THREE.Vector3(0, -330, 230) };
  let pending = false;
  const render = () => { pending = false; renderer.render(scene, camera); };
  const schedule = () => { if (!pending) { pending = true; requestAnimationFrame(render); } };
  controls.addEventListener('change', schedule);

  function goHome() {
    controls.target.copy(home.target);
    camera.position.copy(home.pos);
    controls.update();
    schedule();
  }

  function resize() {
    const w = container.clientWidth, h = container.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    schedule();
  }
  new ResizeObserver(resize).observe(container);
  renderer.domElement.addEventListener('dblclick', goHome);

  const loader = new PLYLoader();
  const cache = new Map();   // url -> Promise<BufferGeometry>
  const objects = new Map(); // url -> THREE.Points
  const materials = [];
  let token = 0;
  let fitted = false; // the camera has been aimed at a non-empty cloud

  function loadGeometry(url) {
    if (!cache.has(url)) {
      const p = getBuffer(url).then((buf) => loader.parse(buf));
      p.catch(() => cache.delete(url));
      cache.set(url, p);
    }
    return cache.get(url);
  }

  // Shows exactly the given stop files. Returns {points, size:[x,y,z]|null}.
  async function setStops(urls, { resetCamera = false, fresh = false } = {}) {
    const mine = ++token;
    if (fresh) for (const url of urls) cache.delete(url); // files that are still growing
    const geoms = await Promise.all(urls.map(loadGeometry));
    if (mine !== token) return null; // a newer call took over
    const wanted = new Set(urls);
    for (const [url, obj] of objects) {
      if (!wanted.has(url)) { scene.remove(obj); obj.material.dispose(); obj.geometry.dispose(); objects.delete(url); }
    }
    for (const url of cache.keys()) if (!wanted.has(url)) cache.delete(url); // no stale clouds for reused names
    const hadNone = objects.size === 0;
    const box = new THREE.Box3();
    let points = 0;
    urls.forEach((url, i) => {
      let obj = objects.get(url);
      if (!obj) {
        const mat = new THREE.PointsMaterial({ size: 0.5, sizeAttenuation: true });
        obj = new THREE.Points(geoms[i], mat);
        objects.set(url, obj);
        scene.add(obj);
      } else if (obj.geometry !== geoms[i]) {
        obj.geometry.dispose();
        obj.geometry = geoms[i];
      }
      const colored = !!geoms[i].attributes.color; // PLY with red/green/blue: the points carry their own color
      obj.material.vertexColors = colored;
      obj.material.needsUpdate = true;
      if (colored) obj.material.color.set(0xffffff);
      else obj.material.color.setHSL((i * 0.13) % 1, 0.7, 0.62);
      geoms[i].computeBoundingBox();
      box.union(geoms[i].boundingBox);
      points += geoms[i].attributes.position.count;
    });
    let size = null;
    if (!box.isEmpty()) {
      const s = box.getSize(new THREE.Vector3());
      size = [s.x, s.y, s.z];
      const dim = Math.max(s.x, s.y, s.z, 1);
      for (const o of objects.values()) o.material.size = dim / 180;   // stop clouds: a size relative to the object
      if (!fitted || resetCamera) {
        fitted = true;
        const c = box.getCenter(new THREE.Vector3());
        home = { target: c, pos: c.clone().add(new THREE.Vector3(0, -1.6 * dim, 1.0 * dim)) };
        goHome();
      }
    }
    if (box.isEmpty()) fitted = false; // aim again once points appear
    schedule();
    return { points, size };
  }


  // ---- the live scan cloud: records appended as they arrive (no reload) ----
  // One point is drawn as large as one camera pixel at the scan's mean depth: depth / focal length in pixels.
  let scan = null; // { obj, pos, col, n, box, zsum }
  let focalPx = 1808; // from calib.json fx (status), this is only the default
  function scanReset() {
    if (scan) { scene.remove(scan.obj); scan.obj.geometry.dispose(); scan.obj.material.dispose(); }
    scan = null;
    schedule();
  }
  function scanAppend(buf, recordBytes, fx) {
    if (fx > 0) focalPx = fx;
    const n = Math.floor(buf.byteLength / recordBytes);
    if (!n) return scan ? scan.n : 0;
    if (!scan) {
      const geom = new THREE.BufferGeometry();
      const obj = new THREE.Points(geom, new THREE.PointsMaterial({ size: 0.25, sizeAttenuation: true, vertexColors: true }));
      obj.frustumCulled = false;
      scene.add(obj);
      scan = { obj, pos: new Float32Array(0), col: new Uint8Array(0), n: 0, box: new THREE.Box3(), zsum: 0 };
    }
    if (scan.n + n > scan.pos.length / 3) { // grow by doubling
      const cap = Math.max(65536, (scan.n + n) * 2);
      const pos = new Float32Array(cap * 3), col = new Uint8Array(cap * 3);
      pos.set(scan.pos.subarray(0, scan.n * 3)); col.set(scan.col.subarray(0, scan.n * 3));
      scan.pos = pos; scan.col = col;
      scan.obj.geometry.setAttribute('position', new THREE.BufferAttribute(pos, 3));
      scan.obj.geometry.setAttribute('color', new THREE.BufferAttribute(col, 3, true));
    }
    const dv = new DataView(buf);
    for (let i = 0; i < n; i++) {
      const o = i * recordBytes, k = (scan.n + i) * 3;
      const x = dv.getFloat32(o, true), y = dv.getFloat32(o + 4, true), z = dv.getFloat32(o + 8, true);
      scan.pos[k] = x; scan.pos[k + 1] = y; scan.pos[k + 2] = z;
      scan.col[k] = dv.getUint8(o + recordBytes - 3); scan.col[k + 1] = dv.getUint8(o + recordBytes - 2); scan.col[k + 2] = dv.getUint8(o + recordBytes - 1);
      scan.box.expandByPoint(new THREE.Vector3(x, y, z));
      scan.zsum += z;
    }
    const first = scan.n === 0;
    scan.n += n;
    const g = scan.obj.geometry;
    g.attributes.position.needsUpdate = true; g.attributes.color.needsUpdate = true;
    g.setDrawRange(0, scan.n);
    scan.obj.material.size = Math.max(0.05, scan.zsum / scan.n / focalPx);
    if (first) fitScan();
    schedule();
    return scan.n;
  }
  // Aims the camera at the whole scan cloud (first points, and once more when the scan has ended).
  function fitScan() {
    if (!scan || !scan.n) return null;
    const s = scan.box.getSize(new THREE.Vector3());
    const dim = Math.max(s.x, s.y, s.z, 1);
    const c = scan.box.getCenter(new THREE.Vector3());
    home = { target: c, pos: c.clone().add(new THREE.Vector3(0, -1.6 * dim, 1.0 * dim)) };
    goHome();
    return [s.x, s.y, s.z];
  }
  const scanSize = () => { if (!scan || !scan.n) return null; const s = scan.box.getSize(new THREE.Vector3()); return [s.x, s.y, s.z]; };

  function rotate(deg) {
    const off = camera.position.clone().sub(controls.target);
    off.applyAxisAngle(new THREE.Vector3(0, 0, 1), deg * Math.PI / 180);
    camera.position.copy(controls.target).add(off);
    controls.update();
    schedule();
  }

  goHome();
  resize();
  return { setStops, scanReset, scanAppend, fitScan, scanSize, rotate, resetView: goHome, resize };
}
