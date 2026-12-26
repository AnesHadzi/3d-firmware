// three.js point-cloud view: one Points object per stop PLY, colored by stop.
import * as THREE from '/three/build/three.module.js';
import { OrbitControls } from '/three/examples/jsm/controls/OrbitControls.js';
import { PLYLoader } from '/three/examples/jsm/loaders/PLYLoader.js';
import { getBuffer } from './api.js';
import { PointCloud } from './cloud.js';

export function createViewer(container) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(window.devicePixelRatio || 1);
  container.insertBefore(renderer.domElement, container.firstChild);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(45, 1, 0.5, 5000);
  camera.up.set(0, 0, 1); // turntable axis is Z

  // Lights for the mesh (points and lines ignore them).
  scene.add(new THREE.HemisphereLight(0xffffff, 0x2a3140, 1.4));
  const key = new THREE.DirectionalLight(0xffffff, 1.6);
  key.position.set(0.4, -1, 1.2);
  camera.add(key);   // the light follows the camera
  scene.add(camera);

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
  // Every record goes into a PointCloud (cloud.js), which decides whether it is a new point. One point is drawn as
  // large as one camera pixel at the scan's mean depth: depth / focal length in pixels.
  let scan = null; // { obj, cloud, bound, received, box, zsum }
  let focalPx = 1808; // from calib.json fx (status), this is only the default
  // ---- the processed cloud: what the mesh is built from; shown instead of the raw one when asked ----
  let proc = null, wantProc = true;
  function processedClear() {
    if (proc) { scene.remove(proc); proc.geometry.dispose(); proc.material.dispose(); proc = null; }
    if (scan) scan.obj.visible = true;
    schedule();
  }
  function showProcessed(on) {
    wantProc = on;
    if (proc) proc.visible = on;
    if (scan) scan.obj.visible = !(on && proc);
    schedule();
  }
  function processedSet(pos, col) {
    processedClear();
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    g.setAttribute('color', new THREE.BufferAttribute(col, 3, true));
    g.computeBoundingBox();
    proc = new THREE.Points(g, new THREE.PointsMaterial({ size: scan ? scan.obj.material.size : 0.25, sizeAttenuation: true, vertexColors: true }));
    proc.frustumCulled = false;
    scene.add(proc);
    showProcessed(wantProc);
  }
  // What is on screen: the number of points and the size of their box, or null.
  function shown() {
    if (proc && proc.visible) {
      const s = proc.geometry.boundingBox.getSize(new THREE.Vector3()), points = proc.geometry.attributes.position.count;
      return points ? { points, size: [s.x, s.y, s.z] } : null;
    }
    return scan && scan.cloud.n ? { points: scan.cloud.n, size: scanSize() } : null;
  }
  function scanReset() {
    processedClear();
    if (scan) { scene.remove(scan.obj); scan.obj.geometry.dispose(); scan.obj.material.dispose(); }
    scan = null;
    schedule();
  }
  // Returns how many records have been received so far (the stream resumes from there), not how many points there are.
  function scanAppend(buf, recordBytes, fx) {
    if (fx > 0) focalPx = fx;
    const n = Math.floor(buf.byteLength / recordBytes);
    if (!n) return scan ? scan.received : 0;
    if (!scan) {
      const geom = new THREE.BufferGeometry();
      const obj = new THREE.Points(geom, new THREE.PointsMaterial({ size: 0.25, sizeAttenuation: true, vertexColors: true }));
      obj.frustumCulled = false;
      scene.add(obj);
      scan = { obj, cloud: new PointCloud(), bound: null, received: 0, box: new THREE.Box3(), zsum: 0 };
    }
    const cloud = scan.cloud, dv = new DataView(buf), p = new THREE.Vector3();
    for (let i = 0; i < n; i++) {
      const o = i * recordBytes;
      const x = dv.getFloat32(o, true), y = dv.getFloat32(o + 4, true), z = dv.getFloat32(o + 8, true), w = dv.getFloat32(o + 12, true);
      const at = cloud.add(x, y, z, w, dv.getUint8(o + recordBytes - 3), dv.getUint8(o + recordBytes - 2), dv.getUint8(o + recordBytes - 1),
        dv.getUint8(o + 16), dv.getUint32(o + 17, true));   // source and frame: after x y z weight
      if (at >= 0) { scan.box.expandByPoint(p.set(x, y, z)); scan.zsum += z; }
    }
    const first = scan.received === 0;
    scan.received += n;
    const g = scan.obj.geometry;
    if (scan.bound !== cloud.pos) { // the cloud grew into new arrays
      g.setAttribute('position', new THREE.BufferAttribute(cloud.pos, 3));
      g.setAttribute('color', new THREE.BufferAttribute(cloud.col, 3, true));
      scan.bound = cloud.pos;
    }
    g.attributes.position.needsUpdate = true; g.attributes.color.needsUpdate = true;
    g.setDrawRange(0, cloud.n);
    scan.obj.material.size = Math.max(0.05, scan.zsum / Math.max(cloud.n, 1) / focalPx);
    if (first) fitScan();
    schedule();
    return scan.received;
  }
  // Aims the camera at the whole scan cloud (first points, and once more when the scan has ended).
  function fitScan() {
    if (!scan || !scan.cloud.n) return null;
    const s = scan.box.getSize(new THREE.Vector3());
    const dim = Math.max(s.x, s.y, s.z, 1);
    const c = scan.box.getCenter(new THREE.Vector3());
    home = { target: c, pos: c.clone().add(new THREE.Vector3(0, -1.6 * dim, 1.0 * dim)) };
    goHome();
    return [s.x, s.y, s.z];
  }
  const scanSize = () => { if (!scan || !scan.cloud.n) return null; const s = scan.box.getSize(new THREE.Vector3()); return [s.x, s.y, s.z]; };

  function rotate(deg) {
    const off = camera.position.clone().sub(controls.target);
    off.applyAxisAngle(new THREE.Vector3(0, 0, 1), deg * Math.PI / 180);
    camera.position.copy(controls.target).add(off);
    controls.update();
    schedule();
  }

  goHome();
  resize();
  const scanPoints = () => (scan ? scan.cloud.n : 0);
  // The cloud as plain arrays, for the mesh worker (copies: the worker takes them over).
  function scanCloud() {
    if (!scan || !scan.cloud.n) return null;
    const c = scan.cloud, n = c.n;
    return { pos: c.pos.slice(0, n * 3), col: c.col.slice(0, n * 3), w: c.w.slice(0, n), src: c.src.slice(0, n), frame: c.frame.slice(0, n), n };
  }
  // ---- the mesh ----
  let meshObj = null;
  function meshClear() {
    if (meshObj) { scene.remove(meshObj); meshObj.geometry.dispose(); meshObj.material.dispose(); meshObj = null; }
    schedule();
  }
  function meshSet(verts, tris) {
    meshClear();
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(verts, 3));
    g.setIndex(new THREE.BufferAttribute(tris, 1));
    g.computeVertexNormals();
    g.computeBoundingBox();
    meshObj = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color: 0xb9c4d6, roughness: 0.55, metalness: 0.05, side: THREE.DoubleSide }));
    scene.add(meshObj);
    const box = g.boundingBox, s = box.getSize(new THREE.Vector3()), dim = Math.max(s.x, s.y, s.z, 1), c = box.getCenter(new THREE.Vector3());
    home = { target: c, pos: c.clone().add(new THREE.Vector3(0, -1.6 * dim, 1.0 * dim)) };
    goHome();
    schedule();
    return [s.x, s.y, s.z];
  }
  return { setStops, scanReset, scanAppend, fitScan, scanSize, scanPoints, scanCloud, processedSet, processedClear, showProcessed, shown, meshSet, meshClear, rotate, resetView: goHome, resize };
}
