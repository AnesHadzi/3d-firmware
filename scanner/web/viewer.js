// three.js point-cloud view: one Points object per stop PLY, colored by stop.
import * as THREE from '/three/build/three.module.js';
import { OrbitControls } from '/three/examples/jsm/controls/OrbitControls.js';
import { PLYLoader } from '/three/examples/jsm/loaders/PLYLoader.js';
import { getBuffer } from './api.js';
import { PointCloud } from './cloud.js';

const MESH_COLOR = 0xb4b8be;    // grey
const POINT_COLOR = 0xb9bdc4;   // points without a color of their own

// Points with their own colors. The mono cameras know none and write plain white: those points are drawn in POINT_COLOR.
function pointMaterial(size) {
  const m = new THREE.PointsMaterial({ size, sizeAttenuation: true, vertexColors: true });
  m.onBeforeCompile = (shader) => {
    shader.uniforms.plain = { value: new THREE.Color(POINT_COLOR) };
    shader.fragmentShader = 'uniform vec3 plain;\n' + shader.fragmentShader.replace('#include <color_fragment>',
      'diffuseColor.rgb *= min(vColor.r, min(vColor.g, vColor.b)) > 0.999 ? plain : vColor;');
  };
  return m;
}

// Shading for points, which have no normals to light: a pixel gets darker the more its neighbors lie in front of it ("eye-dome
// lighting"), so edges, teeth and holes show. Without depth textures the picture is drawn plainly.
function createDepthShade(renderer) {
  if (!renderer.capabilities.isWebGL2 && !renderer.extensions.get('WEBGL_depth_texture')) return { render: (s, c) => renderer.render(s, c), resize() {} };
  const target = new THREE.WebGLRenderTarget(1, 1, { minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter });
  target.depthTexture = new THREE.DepthTexture(1, 1, THREE.UnsignedIntType);
  const material = new THREE.ShaderMaterial({
    uniforms: { color: { value: target.texture }, depth: { value: target.depthTexture }, px: { value: new THREE.Vector2() }, near: { value: 1 }, far: { value: 1 } },
    vertexShader: 'varying vec2 at; void main() { at = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }',
    fragmentShader: `
      uniform sampler2D color, depth; uniform vec2 px; uniform float near, far; varying vec2 at;
      float dist(vec2 p) { float d = texture2D(depth, p).x; return d >= 1.0 ? -1.0 : log2(near * far / (far - d * (far - near))); }
      void main() {
        vec4 c = texture2D(color, at);
        float d = dist(at);
        if (d >= 0.0) {
          float sum = 0.0;
          for (int i = 0; i < 8; i++) {
            float a = float(i) * 0.785398;
            for (int ring = 1; ring <= 2; ring++) {
              float o = dist(at + px * vec2(cos(a), sin(a)) * float(ring) * 1.5);
              if (o >= 0.0) sum += clamp(d - o, 0.0, 0.02);   // no more than a step of about 1.4% of the distance
            }
          }
          c.rgb *= exp(-sum * 9.0);
        }
        gl_FragColor = c;
      }`,
    depthTest: false, depthWrite: false, transparent: true, blending: THREE.NoBlending,
  });
  const quad = new THREE.Mesh(new THREE.PlaneBufferGeometry(2, 2), material), scene = new THREE.Scene(), camera = new THREE.Camera();
  quad.frustumCulled = false;
  scene.add(quad);
  const size = new THREE.Vector2();
  return {
    resize() {
      renderer.getDrawingBufferSize(size);
      target.setSize(size.x, size.y);
      const ratio = renderer.getPixelRatio();
      material.uniforms.px.value.set(ratio / size.x, ratio / size.y);
    },
    render(what, eye) {
      material.uniforms.near.value = eye.near; material.uniforms.far.value = eye.far;
      renderer.setRenderTarget(target);
      renderer.render(what, eye);
      renderer.setRenderTarget(null);
      renderer.render(scene, camera);
    },
  };
}

export function createViewer(container) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(window.devicePixelRatio || 1);
  container.insertBefore(renderer.domElement, container.firstChild);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(45, 1, 0.5, 5000);
  camera.up.set(0, 0, 1); // turntable axis is Z

  // Lights for the mesh (points and lines ignore them): a warm one from the upper left, a weak cool one from the right. They
  // follow the camera. Together they stay just below full brightness, so no face turns plain white.
  const sky = new THREE.HemisphereLight(0xe8eef8, 0xa89e96, 0.55);
  sky.position.set(0, 0, 1);   // up is Z
  scene.add(sky);
  for (const [color, strength, x, y, z] of [[0xfff1de, 0.55, -0.7, 0.45, 0.9], [0xb9cdf0, 0.22, 1, -0.4, 0.5]]) {
    const light = new THREE.DirectionalLight(color, strength);
    light.position.set(x, y, z);
    camera.add(light, light.target);   // the target too: the direction is fixed to the camera
  }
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

  let meshObj = null;
  let home = { target: new THREE.Vector3(0, 0, 50), pos: new THREE.Vector3(0, -330, 230) };
  let pending = false;
  const depthShade = createDepthShade(renderer);
  const render = () => { pending = false; if (meshObj) renderer.render(scene, camera); else depthShade.render(scene, camera); };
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
    depthShade.resize();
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
    proc = new THREE.Points(g, pointMaterial(scan ? scan.obj.material.size : 0.25));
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
      const obj = new THREE.Points(geom, pointMaterial(0.25));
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
  function meshClear() {
    if (meshObj) { scene.remove(meshObj); meshObj.geometry.dispose(); meshObj.material.dispose(); meshObj = null; }
    schedule();
  }
  // {verts, normals, tris} (mesh.js creased)
  function meshSet({ verts, normals, tris }) {
    meshClear();
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(verts, 3));
    g.setIndex(new THREE.BufferAttribute(tris, 1));
    g.setAttribute('normal', new THREE.BufferAttribute(normals, 3));
    g.computeBoundingBox();
    meshObj = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color: MESH_COLOR, roughness: 0.6, metalness: 0, side: THREE.DoubleSide }));
    scene.add(meshObj);
    const box = g.boundingBox, s = box.getSize(new THREE.Vector3()), dim = Math.max(s.x, s.y, s.z, 1), c = box.getCenter(new THREE.Vector3());
    home = { target: c, pos: c.clone().add(new THREE.Vector3(0, -1.6 * dim, 1.0 * dim)) };
    goHome();
    schedule();
    return [s.x, s.y, s.z];
  }
  return { setStops, scanReset, scanAppend, fitScan, scanSize, scanPoints, scanCloud, processedSet, processedClear, showProcessed, shown, meshSet, meshClear, rotate, resetView: goHome, resize };
}
