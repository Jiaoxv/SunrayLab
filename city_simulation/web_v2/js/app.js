// LyonCity_V2 ground station front end — Vue 3 (global build) + Three.js r160 (ES module).
// Coordinates: backend/API = city local ENU metres (x=East, y=North, z=Up).
//              three.js = glTF Y-up (X=East, Y=Up, Z=-North)  → helper P().
import * as THREE from 'three';
import { OrbitControls } from '/static/vendor/OrbitControls.js';
import { GLTFLoader } from '/static/vendor/GLTFLoader.js';

const { createApp, reactive, ref, computed, watch, nextTick, onMounted } = Vue;
const $ = (s) => document.querySelector(s);
const P = (x, y, z) => new THREE.Vector3(x, z, -y);
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const fmt = (n) => (n == null ? '—' : Number(n).toLocaleString('en-US'));
const lin = (v) => (v <= 0.04045 ? v / 12.92 : Math.pow((v + 0.055) / 1.055, 2.4));
const srgb = (v) => (v <= 0.0031308 ? v * 12.92 : 1.055 * Math.pow(v, 1 / 2.4) - 0.055);
const COL = { primary: 0x22d3ee, ok: 0x2ecc71, warn: 0xf5b301, danger: 0xff4d4f, info: 0x6ea8ff, violet: 0xa78bfa, tracer: 0xffb347 };
const PT_COLORS = { 0: [140, 140, 142], 1: [220, 225, 232], 2: [255, 180, 20], 3: [90, 220, 160] };
const errors = [];
window.addEventListener('error', (e) => errors.push(String((e && e.message) || e)));
window.addEventListener('unhandledrejection', (e) => errors.push('unhandledrejection: ' + String((e && e.reason) || e)));

// ════════════════════════════════════════════════════════════════════ 3-D scene
class CityScene {
  constructor(el, hooks) {
    this.el = el; this.h = hooks; this.pickables = []; this.glbNodes = {}; this.buildingNodes = {}; this.origMat = new Map(); this.modeMats = new Map();
    this.labels = []; this.anchor = new THREE.Vector3(); this.measurePts = []; this.selected = null;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x06101c);
    this.scene.fog = new THREE.Fog(0x06101c, 420, 900);
    this.persp = new THREE.PerspectiveCamera(46, 1, 0.1, 2000);
    this.ortho = new THREE.OrthographicCamera(-200, 200, 120, -120, 0.1, 2000);
    this.cam = this.persp; this.isOrtho = false;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true, powerPreference: 'high-performance' });
    // software GL (headless / no GPU): keep the framebuffer small so the UI stays responsive
    let soft = false;
    try { const gl = this.renderer.getContext(); const ext = gl.getExtension('WEBGL_debug_renderer_info'); const name = ext ? String(gl.getParameter(ext.UNMASKED_RENDERER_WEBGL)) : ''; soft = /swiftshader|llvmpipe|software|mesa/i.test(name); } catch (e) { /* ignore */ }
    this.soft = soft;
    this.renderer.setPixelRatio(soft ? 1 : Math.min(devicePixelRatio, 1.75));
    el.prepend(this.renderer.domElement);
    this.controls = new OrbitControls(this.persp, this.renderer.domElement);
    this.controls.enableDamping = true; this.controls.dampingFactor = 0.12; this.controls.maxPolarAngle = Math.PI * 0.495; this.controls.minDistance = 3; this.controls.maxDistance = 900;
    this.controls.addEventListener('start', () => { this.userOrbit = true; });
    this.controls.addEventListener('change', () => this.needsRender());
    this._dirtyAt = performance.now();
    this.scene.add(new THREE.HemisphereLight(0x9fc4ff, 0x1a2a3a, 0.75));
    const sun = new THREE.DirectionalLight(0xffffff, 1.1); sun.position.set(120, 220, 80); this.scene.add(sun);
    const g = this.groups = {};
    ['city', 'synth', 'grdf', 'labels', 'cloud', 'sunray', 'traj', 'drone', 'leaks', 'defects', 'patches', 'gas', 'truth', 'measure', 'outline', 'grid', 'wind'].forEach((k) => { g[k] = new THREE.Group(); this.scene.add(g[k]); });
    const grid = new THREE.GridHelper(600, 60, 0x1e3a52, 0x14283a); grid.position.y = 0.05; g.grid.add(grid);
    this.buildDrone();    this.cloud = null; this.sunrayObj = null; this.meshObj = null;
    this.ray = new THREE.Raycaster(); this.ray.params.Points.threshold = 0.25;
    this.fps = 0; this._fc = 0; this._ft = performance.now(); this.azimuth = 0; this.scalePx = 80; this.scaleLabel = '20 m';
    this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(el);
    this.bindPointer();
    this.clock = new THREE.Clock();
    this.loop = this.loop.bind(this); requestAnimationFrame(this.loop);
    this.resize();
  }
  // ---------------------------------------------------------------- city model
  async loadCity(city) {
    this.city = city;
    const gltf = await new GLTFLoader().loadAsync('/assets/City.glb');
    const root = gltf.scene; this.groups.city.add(root);
    root.traverse((o) => {
      if (!o.isMesh) return;
      const m = o.material;
      if (m && m.name === 'window_glass') { m.roughness = 0.16; m.metalness = 0.25; m.color = new THREE.Color(0x17324d); m.emissive = new THREE.Color(0x0a1a2c); m.emissiveIntensity = 0.6; }
      if (m && m.name === 'pipe_gas_yellow') { m.emissive = new THREE.Color(0xffa000); m.emissiveIntensity = 0.5; }
      if (m && m.name === 'grdf_orange') { m.emissive = new THREE.Color(0xff5a00); m.emissiveIntensity = 0.35; }
      if (m) { m.side = THREE.FrontSide; this.origMat.set(o, m); }
      o.userData.origVisible = true;
    });
    root.children.forEach((o) => {
      if (!o.name) return;
      this.glbNodes[o.name] = o;
      if (/^B\d\d$/.test(o.name)) {
        this.buildingNodes[o.name] = o;
        o.traverse((m) => { if (m.isMesh) { m.userData.building = o.name; this.pickables.push(m); } });
      }
    });
    this.buildOverlays();
    this.needsRender();
    return root;
  }
  terrainZ(x, y) {
    const t = (this.city && this.city.terrain) || {}; const gr = t.grid; if (!gr) return 0;
    const z = t.z; const fx = clamp((x - gr.x_min) / (gr.x_max - gr.x_min) * (gr.nx - 1), 0, gr.nx - 1);
    const fy = clamp((y - gr.y_min) / (gr.y_max - gr.y_min) * (gr.ny - 1), 0, gr.ny - 1);
    const i = Math.min(gr.nx - 2, Math.floor(fx)), j = Math.min(gr.ny - 2, Math.floor(fy)); const u = fx - i, v = fy - j;
    const a = z[j][i] + (z[j][i + 1] - z[j][i]) * u; const b = z[j + 1][i] + (z[j + 1][i + 1] - z[j + 1][i]) * v;
    return a + (b - a) * v - ((this.city.meta || {}).origin || {}).altitude_m;
  }
  buildOverlays() {
    const c = this.city; const g = this.groups;
    const els = (c.network && c.network.elements) || []; const segPos = [];
    els.forEach((el) => { const gm = el.geometry; if (!gm || gm.kind !== 'polyline') return;
      for (let i = 0; i < gm.coords.length - 1; i++) { const a = P(...gm.coords[i]), b = P(...gm.coords[i + 1]); segPos.push(a.x, a.y, a.z, b.x, b.y, b.z); } });
    const lg = new THREE.BufferGeometry(); lg.setAttribute('position', new THREE.Float32BufferAttribute(segPos, 3));
    g.synth.add(new THREE.LineSegments(lg, new THREE.LineBasicMaterial({ color: COL.warn, transparent: true, opacity: 0.9, depthWrite: false })));
    const mkMat = { meter: new THREE.MeshBasicMaterial({ color: 0xffd257 }), valve: new THREE.MeshBasicMaterial({ color: COL.danger }), tee: new THREE.MeshBasicMaterial({ color: 0xffe28a }) };
    const mkGeo = new THREE.SphereGeometry(1, 10, 8);
    els.forEach((el) => { if (!['meter', 'valve', 'tee'].includes(el.type)) return; const cc = el.geometry && el.geometry.coords && el.geometry.coords[0]; if (!cc) return;
      const m = new THREE.Mesh(mkGeo, mkMat[el.type]); m.position.copy(P(...cc)); m.scale.setScalar(el.type === 'meter' ? 0.45 : 0.36); m.userData.el = el; g.synth.add(m); });
    const gp = []; (c.grdf || []).forEach((s) => { const cs = s.coords; for (let i = 0; i < cs.length - 1; i++) { const a = cs[i], b = cs[i + 1];
      const pa = P(a[0], a[1], this.terrainZ(a[0], a[1]) + 0.35), pb = P(b[0], b[1], this.terrainZ(b[0], b[1]) + 0.35); gp.push(pa.x, pa.y, pa.z, pb.x, pb.y, pb.z); } });
    const gg = new THREE.BufferGeometry(); gg.setAttribute('position', new THREE.Float32BufferAttribute(gp, 3));
    g.grdf.add(new THREE.LineSegments(gg, new THREE.LineBasicMaterial({ color: 0xff8a3d, transparent: true, opacity: 0.85, depthWrite: false })));
    c.buildings.forEach((b) => { if (!b.is_residential || !b.inside) return; const s = this.label(b.id + ' · ' + b.height_m.toFixed(1) + ' m'); s.position.copy(P(b.centroid[0], b.centroid[1], b.z_top_local + 5.2)); g.labels.add(s); this.labels.push({ id: b.id, spr: s }); });
  }
  label(text, color = '#eaf4ff', bg = 'rgba(8,16,30,0.78)') {
    const fs = 40, pad = 16, cv = document.createElement('canvas'), c0 = cv.getContext('2d'); const font = '600 ' + fs + 'px "Segoe UI","Microsoft YaHei",sans-serif';
    c0.font = font; cv.width = Math.ceil(c0.measureText(text).width) + pad * 2; cv.height = fs + pad * 2; const c = cv.getContext('2d'); c.font = font;
    const r = 14, W = cv.width, H = cv.height; c.beginPath(); c.moveTo(r, 0); c.lineTo(W - r, 0); c.quadraticCurveTo(W, 0, W, r); c.lineTo(W, H - r); c.quadraticCurveTo(W, H, W - r, H); c.lineTo(r, H); c.quadraticCurveTo(0, H, 0, H - r); c.lineTo(0, r); c.quadraticCurveTo(0, 0, r, 0); c.closePath();
    c.fillStyle = bg; c.fill(); c.strokeStyle = 'rgba(93,231,211,0.45)'; c.lineWidth = 2.5; c.stroke(); c.fillStyle = color; c.textBaseline = 'middle'; c.fillText(text, pad, H / 2 + 2);
    const tex = new THREE.CanvasTexture(cv); tex.colorSpace = THREE.SRGBColorSpace; tex.minFilter = THREE.LinearFilter; tex.generateMipmaps = false;
    const spr = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true, depthWrite: false })); spr.scale.set(4.4 * cv.width / cv.height, 4.4, 1); return spr;
  }
  // ---------------------------------------------------------------- layers
  setLayers(on) {
    const g = this.groups; const n = this.glbNodes;
    const ctx = ['Terrain', 'River_Saone_WaterPlane', 'Roads', 'Vegetation_Ground', 'Trees'];
    Object.keys(n).forEach((k) => {
      const isB = /^B\d\d$/.test(k); const isRoad = k === 'Roads'; const isCtx = ctx.includes(k) && !isRoad; const isSynth = k.startsWith('Gas_Synthetic'); const isGrdf = k.startsWith('GRDF');
      let v = true;
      if (isB) v = !!on.buildings; else if (isRoad) v = !!on.roads; else if (isCtx) v = !!on.roads || !!on.buildings; else if (isSynth) v = !!on.pipes; else if (isGrdf) v = !!on.grdf;
      n[k].visible = v;
    });
    g.synth.visible = !!on.pipes; g.grdf.visible = !!on.grdf; g.labels.visible = !!on.buildings && !!on.labels;
    g.cloud.visible = !!on.cloud; g.sunray.visible = !!on.cloud; this.meshObj && (this.meshObj.visible = !!on.mesh);
    g.traj.visible = !!on.trajectory; g.drone.visible = !!on.trajectory; g.patches.visible = !!on.coverage;
    g.gas.visible = !!on.gas; g.leaks.visible = !!on.leaks; g.defects.visible = !!on.defects; g.truth.visible = !!on.truth; g.wind.visible = !!on.gas && !!on.wind;
    this.needsRender();
  }
  setColorMode(mode) {
    const cache = this.modeMats; const get = (hex, e = 0) => { const k = hex + ':' + e; if (!cache.has(k)) cache.set(k, new THREE.MeshStandardMaterial({ color: hex, roughness: 0.8, metalness: 0, emissive: hex, emissiveIntensity: e })); return cache.get(k); };
    const t = (v, a, b) => clamp((v - a) / (b - a), 0, 1); const lerpC = (c1, c2, u) => new THREE.Color(c1).lerp(new THREE.Color(c2), u).getHex();
    const USAGE = { 'Résidentiel': COL.ok, 'Commercial et services': COL.info, 'Industriel': COL.violet, 'Public': COL.warn };
    Object.entries(this.buildingNodes).forEach(([id, node]) => {
      const b = this.city.buildings.find((x) => x.id === id);
      let mat = null;
      if (mode === 'height' && b) mat = get(lerpC(0x1e3a8a, 0x22d3ee, t(b.height_m, 8, 42)), 0.25);
      if (mode === 'usage' && b) mat = b.usage && USAGE[b.usage] ? get(USAGE[b.usage], 0.2) : get(0x5a6672, 0);
      if (mode === 'year' && b) { const y = parseInt(b.date_apparition, 10); mat = isNaN(y) ? get(0x5a6672, 0) : get(lerpC(0xf5b301, 0x2ecc71, t(y, 1800, 2020)), 0.2); }
      node.traverse((m) => { if (!m.isMesh) return; m.material = (mode === 'none' || !mat) ? this.origMat.get(m) : mat; });
    });
    this.needsRender();
  }
  select(id) {
    const g = this.groups.outline; g.clear(); this.selected = id; this.needsRender();
    if (!id || !this.buildingNodes[id]) return;
    const box = new THREE.Box3().setFromObject(this.buildingNodes[id]); const size = box.getSize(new THREE.Vector3()); const c = box.getCenter(new THREE.Vector3());
    const eg = new THREE.EdgesGeometry(new THREE.BoxGeometry(size.x, size.y, size.z)); const e = new THREE.LineSegments(eg, new THREE.LineBasicMaterial({ color: COL.primary })); e.position.copy(c); g.add(e);
    const base = new THREE.Mesh(new THREE.PlaneGeometry(size.x + 2, size.z + 2), new THREE.MeshBasicMaterial({ color: COL.primary, transparent: true, opacity: 0.12, depthWrite: false })); base.rotation.x = -Math.PI / 2; base.position.set(c.x, 0.3, c.z); g.add(base);
  }
  // ---------------------------------------------------------------- dynamic point cloud (protocol v1 xyzrgb)
  resetCloud(count) {
    const g = this.groups.cloud; if (this.cloud) { g.remove(this.cloud); this.cloud.geometry.dispose(); }
    this.cap = Math.max(65536, count * 2); this.count = count;
    this.xyz = new Float32Array(this.cap * 3); this.col = new Float32Array(this.cap * 3); this.idx = new Uint32Array(this.cap); for (let i = 0; i < this.cap; i++) this.idx[i] = i;
    const geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(this.xyz, 3)); geo.setAttribute('color', new THREE.BufferAttribute(this.col, 3));
    geo.setIndex(new THREE.BufferAttribute(this.idx, 1)); geo.setDrawRange(0, count);
    this.cloud = new THREE.Points(geo, new THREE.PointsMaterial({ size: 0.12, vertexColors: true, sizeAttenuation: true, depthWrite: false }));
    this.cloud.frustumCulled = false; g.add(this.cloud); this.applyDensity();
  }
  writeCloud(start, n, xyz, rgb) {
    if (!this.cloud || start + n > this.cap) this.resetCloud(Math.max(this.count || 0, start + n));
    for (let i = 0; i < n; i++) { const s = (start + i) * 3, q = i * 3; this.xyz[s] = xyz[q] + this.anchor.x; this.xyz[s + 1] = xyz[q + 2]; this.xyz[s + 2] = -(xyz[q + 1] + this.anchor.z); for (let k = 0; k < 3; k++) this.col[s + k] = lin(rgb[q + k] / 255); }
    this.count = Math.max(this.count, start + n); this.cloud.geometry.setDrawRange(0, this.count); this.cloud.geometry.attributes.position.needsUpdate = true; this.cloud.geometry.attributes.color.needsUpdate = true; this.applyDensity();
  }
  applyDensity() {
    if (!this.cloud) return; const st = Math.max(1, Math.round(100 / (this.h.ui.density || 100))); const [z0, z1] = this.h.ui.zClip || [-5, 80];
    let m = 0; for (let i = 0; i < this.count; i += st) { const y = this.xyz[i * 3 + 1]; if (y >= z0 && y <= z1) this.idx[m++] = i; }
    this.cloud.geometry.index.needsUpdate = true; this.cloud.geometry.setDrawRange(0, m);
    if (this.cloud) this.cloud.material.size = this.h.ui.pointSize || 0.12;
    this.needsRender();
  }
  // ---------------------------------------------------------------- legacy archive (sunray-incremental: xyz + rgba + triangles)
  resetSunray(count, faces) {
    const g = this.groups.sunray; if (this.sunrayObj) { g.remove(this.sunrayObj); }
    this.sCap = Math.max(65536, count * 2); this.fCap = Math.max(65536, faces * 2); this.sCount = 0; this.fCount = 0;
    this.sxyz = new Float32Array(this.sCap * 3); this.scol = new Float32Array(this.sCap * 3); this.ssrc = new Uint8Array(this.sCap); this.sfaces = new Uint32Array(this.fCap * 3);
    const geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(this.sxyz, 3)); geo.setAttribute('color', new THREE.BufferAttribute(this.scol, 3)); geo.setIndex(new THREE.BufferAttribute(this.sfaces, 1));
    geo.setDrawRange(0, 0);
    const mesh = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 }));
    const pts = new THREE.Points(geo, new THREE.PointsMaterial({ size: 0.05, vertexColors: true, depthWrite: false })); mesh.frustumCulled = pts.frustumCulled = false; pts.visible = false;
    this.sunrayObj = new THREE.Group(); this.sunrayObj.add(mesh, pts); this.sunrayMesh = mesh; this.sunrayPts = pts; g.add(this.sunrayObj); this.applySunrayRange();
  }
  writeSunray(h, buf, off) {
    if (!this.sunrayObj) this.resetSunray(h.count || 4096, h.faces || 4096);
    const base = h.count - h.n, n = h.n, nf = h.nf;
    const xyz = new Float32Array(buf, off, n * 3), rgba = new Uint8Array(buf, off + n * 12, n * 4);
    for (let i = 0; i < n; i++) { const s = (base + i) * 3, q = i * 3; this.sxyz[s] = xyz[q] + this.anchor.x; this.sxyz[s + 1] = xyz[q + 2]; this.sxyz[s + 2] = -(xyz[q + 1] + this.anchor.z);
      for (let k = 0; k < 3; k++) this.scol[s + k] = lin(rgba[i * 4 + k] / 255); this.ssrc[base + i] = rgba[i * 4 + 3]; }
    if (nf) { const tri = new Uint32Array(buf, off + n * 16, nf * 3); const fb = h.faces - nf; for (let i = 0; i < nf * 3; i++) this.sfaces[fb * 3 + i] = tri[i]; this.fCount = h.faces; this.sunrayMesh.geometry.index.needsUpdate = true; }
    this.sCount = h.count; this.sunrayMesh.geometry.attributes.position.needsUpdate = true; this.sunrayMesh.geometry.attributes.color.needsUpdate = true; this.applySunrayRange();
  }
  applySunrayRange() {
    if (!this.sunrayObj) return; const m = this.h.ui.mapMode === 'points' ? 0 : this.fCount * 3;
    this.sunrayMesh.geometry.setDrawRange(0, m); this.sunrayMesh.visible = this.h.ui.mapMode !== 'points'; this.sunrayPts.visible = this.h.ui.mapMode === 'points';
    this.sunrayPts.geometry.setDrawRange(0, this.sCount); this.sunrayPts.material.size = this.h.ui.pointSize || 0.05;
    this.needsRender();
  }
  // ---------------------------------------------------------------- trajectory, drone, markers
  buildDrone() {
    const body = new THREE.Group(); const mB = new THREE.MeshStandardMaterial({ color: 0x33455c, metalness: 0.35, roughness: 0.45 }); const mD = new THREE.MeshStandardMaterial({ color: 0x161f2c });
    const mA = new THREE.MeshStandardMaterial({ color: 0x5de7d3, emissive: 0x2a8f82, emissiveIntensity: 0.9 });
    body.add(new THREE.Mesh(new THREE.BoxGeometry(1.9, 0.55, 2.3), mB)); const nose = new THREE.Mesh(new THREE.BoxGeometry(0.9, 0.3, 0.8), mA); nose.position.set(0, 0.38, -0.95); body.add(nose);
    const beacon = new THREE.Mesh(new THREE.SphereGeometry(0.17, 8, 6), new THREE.MeshBasicMaterial({ color: COL.danger })); beacon.position.set(0, 0.76, 0.9); body.add(beacon);
    const rotorGeo = new THREE.CylinderGeometry(0.85, 0.85, 0.04, 18), rotorMat = new THREE.MeshBasicMaterial({ color: 0xbfe9ff, transparent: true, opacity: 0.32, depthWrite: false }), armGeo = new THREE.BoxGeometry(0.16, 0.12, 1.55);
    this.rotors = []; [[1, 1], [1, -1], [-1, 1], [-1, -1]].forEach(([sx, sz]) => { const arm = new THREE.Mesh(armGeo, mD); arm.position.set(sx * 0.58, 0.05, sz * 0.58); arm.rotation.y = Math.atan2(sx, sz); body.add(arm);
      const rotor = new THREE.Mesh(rotorGeo, rotorMat); rotor.position.set(sx * 1.05, 0.28, sz * 1.05); rotor.userData.dir = sx * sz; body.add(rotor); this.rotors.push(rotor); });
    this.drone = body; body.visible = false; this.groups.drone.add(body);
    const tg = new THREE.BufferGeometry(); this.trajPos = new Float32Array(3 * 40000); tg.setAttribute('position', new THREE.BufferAttribute(this.trajPos, 3)); tg.setDrawRange(0, 0);
    this.trajObj = new THREE.Line(tg, new THREE.LineBasicMaterial({ color: 0x5de7d3, transparent: true, opacity: 0.95 })); this.trajObj.frustumCulled = false; this.groups.traj.add(this.trajObj); this.trajN = 0; this.trajLast = null;
  }
  pushTraj(p) {
    if (!p) return; this._lastDataAt = performance.now(); if (this.trajLast && Math.hypot(p[0] - this.trajLast[0], p[1] - this.trajLast[1], p[2] - this.trajLast[2]) < 0.05) return;
    if (this.trajN >= 40000) return; const v = P(p[0] + this.anchor.x, p[1] + this.anchor.z, p[2]); this.trajPos.set([v.x, v.y, v.z], this.trajN * 3); this.trajN++; this.trajLast = p;
    this.trajObj.geometry.setDrawRange(0, this.trajN); this.trajObj.geometry.attributes.position.needsUpdate = true;
    this.drone.position.copy(v); const yaw = ((this.h.tel.yaw_deg || 0) * Math.PI) / 180; this.drone.rotation.y = -yaw; this.drone.visible = true;
  }
  resetTraj() { this.trajN = 0; this.trajLast = null; this.trajObj.geometry.setDrawRange(0, 0); this.drone.visible = false; this.needsRender(); }
  clearDynamic() {
    ['leaks', 'defects', 'patches', 'gas', 'truth', 'measure', 'wind'].forEach((k) => this.disposeGroup(this.groups[k]));
    if (this.cloud) { this.groups.cloud.remove(this.cloud); this.cloud = null; this.count = 0; }
    if (this.sunrayObj) { this.groups.sunray.remove(this.sunrayObj); this.sunrayObj = null; }
    if (this.meshObj) { this.scene.remove(this.meshObj); this.meshObj.geometry.dispose(); this.meshObj.material.dispose(); this.meshObj = null; }
    this.resetTraj(); this.measurePts = [];
  }
  disposeGroup(g) { [...g.children].forEach((o) => { o.traverse((c) => { c.geometry && c.geometry.dispose(); c.material && c.material.dispose && c.material.dispose(); }); g.remove(o); }); this.needsRender(); }
  marker(p, color, r = 1.2, kind = 'sphere') {
    const geo = kind === 'oct' ? new THREE.OctahedronGeometry(r) : new THREE.SphereGeometry(r, 16, 12);
    const m = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.85 })); m.position.copy(P(p[0] + this.anchor.x, p[1] + this.anchor.z, p[2]));
    const ring = new THREE.Mesh(new THREE.TorusGeometry(r * 2.2, 0.09, 6, 40), new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.9 })); ring.rotation.x = Math.PI / 2; ring.position.copy(m.position); ring.position.y = 0.5;
    const grp = new THREE.Group(); grp.add(m, ring); return grp;
  }
  setLeaks(leaks) {
    const g = this.groups.leaks; this.disposeGroup(g);
    leaks.forEach((l, i) => { if (!l.position) return; const c = l.status === 'confirmed' ? COL.danger : l.status === 'candidate' ? COL.warn : COL.info; const m = this.marker(l.position, c, 1.1, 'oct');
      const s = this.label((l.id || '泄漏点 ' + (i + 1)) + (l.source === 'demo_proxy' ? ' · 演示代理' : ''), l.status === 'confirmed' ? '#ffb3b3' : '#ffe9b3', 'rgba(40,8,8,0.85)'); s.position.copy(m.position).add(new THREE.Vector3(0, 4, 0)); s.scale.multiplyScalar(0.7); m.add(s); g.add(m); });
    g.visible = this.h.layerOn.leaks;
  }
  setDefects(defects) {
    const g = this.groups.defects; this.disposeGroup(g);
    defects.forEach((d) => { if (!d.position) return; const m = this.marker(d.position, COL.violet, 0.8); const s = this.label(d.kind || '缺陷', '#e6dcff'); s.position.copy(m.position).add(new THREE.Vector3(0, 2.5, 0)); s.scale.multiplyScalar(0.55); m.add(s); g.add(m); });
    g.visible = this.h.layerOn.defects;
  }
  setPatches(quads) {
    const g = this.groups.patches; const mat = new THREE.MeshBasicMaterial({ color: COL.ok, transparent: true, opacity: 0.35, side: THREE.DoubleSide, depthWrite: false });
    quads.forEach((q) => { const b = this.city.buildings.find((x) => x.id === q[0]); if (!b) return; const bb = b.bbox; const edge = q[1] || 0; const h = q[5] - q[4]; const w = Math.abs(q[3] - q[2]);
      let pos, rotY; if (edge === 0) { pos = P(bb[0], bb[2], 0); rotY = -Math.PI / 2; } else if (edge === 1) { pos = P(bb[1], bb[3], 0); rotY = Math.PI / 2; } else if (edge === 2) { pos = P(bb[1], bb[2], 0); rotY = 0; } else { pos = P(bb[0], bb[3], 0); rotY = Math.PI; }
      const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), mat); m.position.set(pos.x, (q[4] + q[5]) / 2, pos.z); m.rotation.y = rotY; m.translateZ(0.08); g.add(m); });
    g.visible = this.h.layerOn.coverage;
  }
  // ---------------------------------------------------------------- gas visualisation
  setGas(samples) {
    const g = this.groups.gas; this.disposeGroup(g); const ui = this.h.ui; if (!samples.length) return;
    const max = Math.max(0.02, ...samples.map((s) => s.signal || 0));
    const pos = new Float32Array(samples.length * 3), col = new Float32Array(samples.length * 3); const idx = [];
    samples.forEach((s, i) => { const p = s.position || this.h.tel.position || [0, 0, 0]; pos.set([p[0] + this.anchor.x, p[2], -(p[1] + this.anchor.z)], i * 3); const u = (s.signal || 0) / max; const c = new THREE.Color().setHSL(0.12 - 0.12 * u, 0.95, 0.35 + 0.3 * u); col.set([lin(c.r), lin(c.g), lin(c.b)], i * 3); if (ui.gasScatter) idx.push(i); });
    const geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(pos, 3)); geo.setAttribute('color', new THREE.BufferAttribute(col, 3)); geo.setIndex(idx);
    const pts = new THREE.Points(geo, new THREE.PointsMaterial({ size: 1.1, vertexColors: true, transparent: true, opacity: 0.75, depthWrite: false })); pts.frustumCulled = false; g.add(pts);
    if (ui.gasSlice) {
      // inverse-distance-weighted estimate on a coarse grid; plain (non-reactive) arrays + sub-sampling keep this < 50 ms
      const N = 96, span = 300;
      let near = samples.filter((s) => s.position && Math.abs(s.position[2] - ui.sliceZ) < 1.5).map((s) => [s.position[0], s.position[1], s.signal || 0]);
      const step = Math.max(1, Math.ceil(near.length / 400)); if (step > 1) near = near.filter((_, i) => i % step === 0);
      const cv = document.createElement('canvas'); cv.width = cv.height = N; const ctx = cv.getContext('2d'); const img = ctx.createImageData(N, N);
      const data = img.data; const cell = span / N;
      for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) { const x = -span / 2 + (i / N) * span, y = -span / 2 + (j / N) * span; let num = 0, den = 0;
        for (let q = 0; q < near.length; q++) { const p = near[q]; const dx = p[0] - x, dy = p[1] - y; const w = 1 / (dx * dx + dy * dy + 0.5); num += w * p[2]; den += w; }
        const v = den > 0 ? num / den / max : 0; const k = (j * N + i) * 4; const hh = (0.12 - 0.12 * v) * 6, ii = 0.95, ll = 0.5; const zz = 1 - Math.abs(2 * ll - 1), cc = zz * ii, xx = cc * (1 - Math.abs((hh % 2) - 1)), mm = ll - cc / 2;
        const r = [cc, xx, 0, xx, cc, 0][Math.floor(hh) % 6] + mm, g = [xx, cc, cc, 0, xx, 0][Math.floor(hh) % 6] + mm, b = [0, 0, xx, cc, cc, xx][Math.floor(hh) % 6] + mm;
        data[k] = 255 * r; data[k + 1] = 255 * g; data[k + 2] = 255 * b; data[k + 3] = den > 0 ? Math.min(200, 40 + 220 * v) : 0; }
      ctx.putImageData(img, 0, 0); const tex = new THREE.CanvasTexture(cv); tex.colorSpace = THREE.SRGBColorSpace;
      const plane = new THREE.Mesh(new THREE.PlaneGeometry(span, span), new THREE.MeshBasicMaterial({ map: tex, transparent: true, depthWrite: false, side: THREE.DoubleSide })); plane.rotation.x = -Math.PI / 2; plane.position.y = ui.sliceZ; plane.name = 'gas-slice-estimate'; g.add(plane);
    }
    if (ui.windArrow && this.h.wind) { const [wx, wy] = this.h.wind; const len = 6 + 10 * Math.hypot(wx, wy); const dir = P(wx, wy, 0).normalize(); const org = P(0, 0, 20);
      const arr = new THREE.ArrowHelper(dir, org, len, COL.info, 3, 1.6); g.add(arr); const s = this.label('风 ' + Math.hypot(wx, wy).toFixed(2) + ' m/s', '#cfe3ff'); s.position.copy(org).add(new THREE.Vector3(0, 2, 0)); g.add(s); }
    g.visible = this.h.layerOn.gas;
  }
  setTruth(truth) {
    const g = this.groups.truth; this.disposeGroup(g); const srcs = (truth && truth.sources) || [];
    srcs.forEach((s) => { const p = s.position || s.pos || s; const m = this.marker(p, COL.danger, 2.2); const s2 = this.label((s.id || '真值') + ' 仿真真值', '#ffb3b3', 'rgba(40,8,8,0.85)'); s2.position.copy(m.position).add(new THREE.Vector3(0, 6, 0)); m.add(s2); g.add(m); });
    g.visible = this.h.layerOn.truth;
  }
  setMesh(vertices, faces, colors) {
    if (this.meshObj) { this.scene.remove(this.meshObj); this.meshObj.geometry.dispose(); this.meshObj.material.dispose(); this.meshObj = null; }
    const n = vertices.length / 3; const pos = new Float32Array(n * 3), col = new Float32Array(n * 3);
    for (let i = 0; i < n; i++) { pos[i * 3] = vertices[i * 3] + this.anchor.x; pos[i * 3 + 1] = vertices[i * 3 + 2]; pos[i * 3 + 2] = -(vertices[i * 3 + 1] + this.anchor.z); for (let k = 0; k < 3; k++) col[i * 3 + k] = colors ? lin(colors[i * 3 + k] / 255) : 0.7; }
    const geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(pos, 3)); geo.setAttribute('color', new THREE.BufferAttribute(col, 3)); geo.setIndex(new THREE.BufferAttribute(faces, 1)); geo.computeVertexNormals();
    this.meshObj = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.9, metalness: 0, side: THREE.DoubleSide, flatShading: true })); this.scene.add(this.meshObj); this.meshObj.visible = this.h.layerOn.mesh;
    this.needsRender();
    return n;
  }
  // ---------------------------------------------------------------- camera
  setOrtho(on) {
    const c = this.cam; const d = c.position.distanceTo(this.controls.target);
    this.isOrtho = on; this.cam = on ? this.ortho : this.persp; this.controls.object = this.cam; this.controls.update(); this.needsRender();
    if (on) { const h = (d * Math.tan((this.persp.fov * Math.PI) / 360)); this.ortho.top = h; this.ortho.bottom = -h; this.ortho.left = -h * this.persp.aspect; this.ortho.right = h * this.persp.aspect; this.ortho.zoom = 1; this.ortho.updateProjectionMatrix(); }
    this.cam.position.copy(c.position); this.cam.quaternion.copy(c.quaternion);
  }
  setView(v, sel, tel) {
    this.view = v; this.controls.enabled = v !== 'fpv' && v !== 'follow'; const c = this.cam; const t = this.controls.target;
    if (v === 'free') { c.position.set(190, 150, 190); t.set(0, 8, 0); }
    else if (v === 'top') { c.position.set(0, 420, 0.1); t.set(0, 0, 0); }
    else if (v === 'local' && tel && tel.position) { const p = P(tel.position[0] + this.anchor.x, tel.position[1] + this.anchor.z, tel.position[2]); t.copy(p); c.position.copy(p).add(new THREE.Vector3(22, 16, 22)); }
    else if (v === 'facade' && sel) { const b = this.city.buildings.find((x) => x.id === sel); if (b) { const cxy = P(b.centroid[0], b.centroid[1], b.height_m * 0.55); t.copy(cxy); c.position.copy(cxy).add(new THREE.Vector3(0, 4, Math.max(30, b.height_m * 1.4))); } }
    else if (v === 'fpv' || v === 'follow') { this.controls.enabled = false; }
    this.controls.update(); this.needsRender();
  }
  resize() {
    const w = this.el.clientWidth || 1, h = this.el.clientHeight || 1; this.renderer.setSize(w, h, false); this.persp.aspect = w / h; this.persp.updateProjectionMatrix();
    if (this.isOrtho) { const hh = this.ortho.top; this.ortho.left = -hh * (w / h); this.ortho.right = hh * (w / h); this.ortho.updateProjectionMatrix(); }
    this.needsRender();
  }
  // ---------------------------------------------------------------- interaction
  bindPointer() {
    const el = this.renderer.domElement; let down = null;
    el.addEventListener('pointerdown', (e) => { down = [e.clientX, e.clientY, e.button]; });
    el.addEventListener('pointerup', (e) => { if (!down) return; const moved = Math.hypot(e.clientX - down[0], e.clientY - down[1]); const btn = down[2]; down = null; if (moved > 5 || btn !== 0) return; this.pick(e); });
    el.addEventListener('dblclick', (e) => { const b = this.pickBuilding(e); if (b) this.h.onDblBuilding(b); });
  }
  ndc(e) { const r = this.renderer.domElement.getBoundingClientRect(); return { x: ((e.clientX - r.left) / r.width) * 2 - 1, y: -((e.clientY - r.top) / r.height) * 2 + 1 }; }
  pickBuilding(e) { this.ray.setFromCamera(this.ndc(e), this.cam); const hits = this.ray.intersectObjects(this.pickables.filter((m) => m.parent && m.visible && this.isShown(m)), false); return hits.length ? hits[0].object.userData.building : null; }
  isShown(o) { let p = o; while (p) { if (!p.visible) return false; p = p.parent; } return true; }
  pick(e) {
    const b = this.pickBuilding(e);
    if (this.h.measuring) { this.ray.setFromCamera(this.ndc(e), this.cam); const targets = [this.cloud, this.sunrayMesh, this.meshObj, ...this.pickables].filter((o) => o && this.isShown(o)); const hits = this.ray.intersectObjects(targets, false);
      if (hits.length) { const g = this.groups.measure; this.measurePts.push(hits[0].point.clone());
        const dot = new THREE.Mesh(new THREE.SphereGeometry(0.5, 10, 8), new THREE.MeshBasicMaterial({ color: COL.warn })); dot.position.copy(hits[0].point); g.add(dot);
        if (this.measurePts.length === 2) { const [a, c] = this.measurePts; g.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([a, c]), new THREE.LineBasicMaterial({ color: COL.warn }))); this.h.onMeasure({ dist: a.distanceTo(c), dh: Math.abs(a.y - c.y) }); }
        else if (this.measurePts.length > 2) { const p = this.measurePts[this.measurePts.length - 1]; this.measurePts = [p]; this.disposeGroup(g); const m = new THREE.Mesh(new THREE.SphereGeometry(0.5, 10, 8), new THREE.MeshBasicMaterial({ color: COL.warn })); m.position.copy(p); g.add(m); this.h.onMeasure(null); } }
      return;
    }
    this.h.onPick(b);
  }
  toggleMeasure(on) { this.measurePts = []; this.disposeGroup(this.groups.measure); this.needsRender(); }
  /** Mark the scene changed; the render loop only draws while dirty or in a tracking view (GPU idles when static). */
  needsRender() { this._dirtyAt = performance.now(); }
  loop() {
    requestAnimationFrame(this.loop); const dt = this.clock.getDelta();
    const tracking = (this.view === 'follow' || this.view === 'fpv' || this.view === 'local') && this.drone.visible && performance.now() - (this._lastDataAt || 0) < 1500;
    const bobbing = this.groups.drone.children[0] && this.drone.visible && tracking && this.view !== 'free' && this.view !== 'top';
    if (!tracking && !bobbing && performance.now() - this._dirtyAt > 400) { this._fc = 0; this.h.onFps && this.h.onFps(0); return; }
    if (this.view === 'follow' && this.drone.visible) { const yaw = ((this.h.tel.yaw_deg || 0) * Math.PI) / 180; const fwd = new THREE.Vector3(Math.sin(yaw), 0, -Math.cos(yaw)); const p = this.drone.position; this.cam.position.lerp(p.clone().addScaledVector(fwd, -16).add(new THREE.Vector3(0, 7, 0)), 0.08); this.cam.lookAt(p.clone().addScaledVector(fwd, 6)); }
    else if (this.view === 'fpv' && this.drone.visible) { const yaw = ((this.h.tel.yaw_deg || 0) * Math.PI) / 180; const fwd = new THREE.Vector3(Math.sin(yaw), 0, -Math.cos(yaw)); this.cam.position.copy(this.drone.position).addScaledVector(fwd, 0.8).add(new THREE.Vector3(0, 0.25, 0)); this.cam.lookAt(this.drone.position.clone().addScaledVector(fwd, 30).add(new THREE.Vector3(0, -0.8, 0))); }
    else if (this.view === 'local' && this.drone.visible) { const p = this.drone.position; this.controls.target.lerp(p, 0.1); this.needsRender(); }
    this.controls.enabled && this.controls.update();
    this.rotors.forEach((r) => (r.rotation.y += dt * 40 * r.userData.dir)); this.groups.drone.children[0] && (this.groups.drone.children[0].position.y += Math.sin(performance.now() / 300) * 0.0005);
    this.renderer.render(this.scene, this.cam);
    const dir = new THREE.Vector3(); this.cam.getWorldDirection(dir); this.azimuth = ((Math.atan2(dir.x, -dir.z) * 180) / Math.PI + 360) % 360;
    const dist = this.cam.position.distanceTo(this.controls.target); const h = this.el.clientHeight || 1; const wpp = this.isOrtho ? ((this.ortho.top - this.ortho.bottom) / this.ortho.zoom) / h : (2 * dist * Math.tan((this.persp.fov * Math.PI) / 360)) / h;
    const target = ((this.el.clientWidth || 800) * 0.18) * wpp; const nice = [1, 2, 5, 10, 20, 50, 100, 200, 500].filter((v) => v <= target).pop() || 1; this.scalePx = nice / wpp; this.scaleLabel = nice >= 1000 ? nice / 1000 + ' km' : nice + ' m';
    this._fc++; const now = performance.now(); if (now - this._ft > 1000) { this.fps = this._fc; this._fc = 0; this._ft = now; this.h.onFps && this.h.onFps(this.fps); }
  }
  mark() { this.needsRender(); return this; }
}

// ════════════════════════════════════════════════════════════════════ stream client
class Stream {
  constructor(h) { this.h = h; this.ws = null; this.n = 0; this.kind = null; this.retry = 0; this.closedByUser = false; this.connected = false; }
  open(kind, mid, speed, after) {
    this.close(); this.kind = kind; this.mid = mid; this.speed = speed; this.after = after || 0; this.retry = 0; this.closedByUser = false; this._open();
  }
  _open() {
    const h = this.h; const base = location.host; const after = this.kind === 'live' ? '&after=' + this.n : '&after=' + this.after;
    const url = 'ws://' + base + (this.kind === 'live' ? '/ws/v1/live?mission_id=' + this.mid : '/ws/v1/replay?mission_id=' + this.mid + '&speed=' + this.speed) + after;
    let ws; try { ws = new WebSocket(url); } catch (e) { h.log('bad', 'WebSocket 创建失败 ' + e.message); return; }
    ws.binaryType = 'arraybuffer'; this.ws = ws;
    ws.onopen = () => { if (ws !== this.ws) return; this.connected = true; this.retry = 0; h.onOpen(this.kind, this.mid); };
    ws.onmessage = (e) => { if (ws !== this.ws) return;
      const msg = typeof e.data === 'string' ? JSON.parse(e.data) : null;
      if (msg) h.onJson(msg); else this.onBinary(e.data);
      if (this.kind === 'live' && msg?.type !== 'meta') this.n++; };
    ws.onclose = () => { if (ws !== this.ws) return; const was = this.connected; this.connected = false; h.onClose(this.kind, was); if (this.kind === 'live' && !this.closedByUser && !this.done) { const wait = Math.min(3000, 250 * Math.pow(2, this.retry++)); h.log('warn', '数据流中断，' + wait + ' ms 后重连（after=' + this.n + '）'); setTimeout(() => ws === this.ws && !this.closedByUser && this._open(), wait); } };
    ws.onerror = () => {};
  }
  onBinary(buf) {
    const n = new DataView(buf, 0, 4).getUint32(0, true); let h; try { h = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 4, n))); } catch (e) { return; }
    this.h.onCloud(h, buf, 4 + n);
  }
  close() { this.closedByUser = true; this.done = false; if (this.ws) { try { this.ws.close(); } catch (e) {} } this.ws = null; this.connected = false; }
}

// ════════════════════════════════════════════════════════════════════ Vue application
const PAGES = [
  { id: 'overview', name: '系统总览', key: '1', left: 'mission', icon: '<rect x="3" y="3" width="7" height="7"/><rect x="14" y="3" width="7" height="7"/><rect x="3" y="14" width="7" height="7"/><rect x="14" y="14" width="7" height="7"/>' },
  { id: 'flight', name: '飞行监控', key: '2', left: 'devices', icon: '<path d="M12 2 4 20l8-4 8 4z"/>' },
  { id: 'twin', name: '三维数字孪生', key: '3', left: 'layers', icon: '<path d="M12 3 3 8l9 5 9-5zM3 12l9 5 9-5M3 16l9 5 9-5"/>' },
  { id: 'patrol', name: '自主巡检', key: '4', left: 'alerts', icon: '<circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="3"/><path d="M12 3v3M12 18v3M3 12h3M18 12h3"/>' },
  { id: 'mapping', name: '实时建图', key: '5', left: 'mapping', icon: '<path d="M3 6l6-3 6 3 6-3v15l-6 3-6-3-6 3zM9 3v15M15 6v15"/>' },
  { id: 'gas', name: '燃气监测', key: '6', left: 'gas', icon: '<path d="M12 3c4 4 6 7 6 10a6 6 0 0 1-12 0c0-3 2-6 6-10z"/>' },
  { id: 'defects', name: '缺陷检测', key: '7', left: 'defects', icon: '<path d="M4 4h16v12H4zM8 20h8M12 16v4M8 9l2 2 4-4"/>' },
  { id: 'devices', name: '设备管理', key: '8', left: 'devices', data: true, icon: '<rect x="3" y="4" width="18" height="12" rx="1"/><path d="M8 20h8M12 16v4"/>' },
  { id: 'history', name: '历史任务', key: '9', left: 'mission', data: true, icon: '<circle cx="12" cy="12" r="9"/><path d="M12 7v5l3 3"/>' },
  { id: 'analytics', name: '数据分析', key: '0', left: 'mission', data: true, icon: '<path d="M4 20V10M10 20V4M16 20v-7M22 20H2"/>' },
  { id: 'reports', name: '报告中心', key: '-', left: 'mission', data: true, icon: '<path d="M6 2h9l5 5v15H6zM15 2v5h5M9 12h6M9 16h6"/>' },
  { id: 'settings', name: '系统设置', key: '=', left: 'mission', data: true, icon: '<circle cx="12" cy="12" r="3"/><path d="M12 2v3M12 19v3M2 12h3M19 12h3M4.9 4.9l2.1 2.1M17 17l2.1 2.1M4.9 19.1 7 17M17 7l2.1-2.1"/>' },
];
const LEFT_TITLES = { mission: '任务管理', devices: '设备列表', layers: '图层管理', buildings: '建筑列表', alerts: '告警 / 任务阶段', mapping: '建图控制', defects: '缺陷列表', gas: '气体图层' };
const STATES = ['pending', 'init', 'explore', 'building_id', 'wall_patrol', 'pipe_id', 'recheck', 'return', 'finished'];

createApp({
  setup() {
    const S = reactive({
      page: 'overview', ui: Object.assign({ left: true, right: true, dock: true, dockTab: 'log', view: 'free', ortho: false, map2d: false, mapMax: false, pointSize: 0.12, density: 100, zClip: [-5, 80], mapScope: 'global', mapMode: 'mesh', speed: 20, gasScatter: true, gasSlice: false, sliceZ: 3, windArrow: true, maxPoints: 2000000 }, JSON.parse(localStorage.getItem('lyoncity_v2_ui') || '{}')),
      layerOn: { buildings: true, roads: true, height: false, usage: false, year: false, grdf: true, pipes: true, cloud: true, slam: false, mesh: true, trajectory: true, coverage: true, gas: true, leaks: true, defects: true, truth: false, labels: true },
      colorMode: 'none', layers: [], missions: [], mission: null, meta: {}, recon: {}, tel: {}, gas: [], leaks: [], defects: [], events: [], segments: [], patches: [], alerts: [], logLines: [], vehicles: [], health: {}, city: null, wind: null,
      ws: { connected: false }, mode: 'REPLAY', evaluation: false, measuring: false, measure: null, selected: null, bQuery: '', report: null, reportUrl: '', compareList: [], framesCfg: { frames: {} },
      loading: true, loadingText: '加载城市模型…', fps: 0, cloudCount: 0, memText: '', imageUrl: '', azimuth: 0, scalePx: 80, scaleLabel: '20 m', tMax: 1, lastRowCount: 0, isReplaying: false, done: false, lastImage: 0,
    });
    let scene = null, stream = null, traj = [];
    const api = async (method, url, body) => { const r = await fetch(url, { method, headers: body ? { 'Content-Type': 'application/json' } : {}, body: body ? JSON.stringify(body) : undefined }); if (!r.ok) throw new Error(method + ' ' + url + ' → ' + r.status); const ct = r.headers.get('content-type') || ''; return ct.includes('json') ? r.json() : r.text(); };
    const log = (level, text) => { S.logLines.push({ time: new Date().toLocaleTimeString('zh-CN', { hour12: false }), level, text }); if (S.logLines.length > 300) S.logLines.splice(0, S.logLines.length - 300); if (S.ui.dockTab === 'log') nextTick(() => { const el = $('.dbody'); el && (el.scrollTop = el.scrollHeight); }); };

    // ------------------------------------------------------------ data
    const refresh = async () => {
      try {
        const [h, ms, ly, ve] = await Promise.all([api('GET', '/api/v1/health'), api('GET', '/api/v1/missions'), api('GET', '/api/v1/layers'), api('GET', '/api/v1/vehicles')]);
        S.health = h; S.missions = ms; S.layers = ly; S.vehicles = ve; S.evaluation = h.mode === 'evaluation';
      } catch (e) { log('bad', '读取接口失败：' + e.message); }
    };
    const loadStatic = async () => {
      S.city = await api('GET', '/api/city'); S.framesCfg = await api('GET', '/api/v1/config/frames'); scene.loadCity(S.city); S.loading = false;
    };
    const selectMission = async (m) => {
      if (S.mission?.id !== m.id) { stream.close(); resetRun(); S.layerOn.truth = false; } S.mission = m; S.report = null; S.reportUrl = ''; const ms = S.missions.find((x) => x.id === m.id); if (ms) Object.assign(ms, await api('GET', '/api/v1/missions/' + m.id));
      try { const r = await api('GET', '/api/v1/missions/' + m.id); S.recon = (r.live && r.live.recon) || {}; } catch (e) {}
      const fr = (S.framesCfg.frames || {})[m.frame_id]; scene.anchor.set(fr ? fr.translation_m[0] : 0, 0, fr ? fr.translation_m[1] : 0);
    };
    const resetRun = () => { S.tel = {}; S.gas = []; S.leaks = []; S.defects = []; S.events = []; S.segments = []; S.patches = []; S.alerts = []; S.meta = {}; S.recon = {}; S.meshReady = false; S.cloudCount = 0; S.imageUrl = ''; S.done = false; S.tMax = 1; traj = []; scene.clearDynamic(); scene.setGas([]); };
    const replay = () => { if (!S.mission) return; resetRun(); S.isReplaying = true; S.mode = 'REPLAY'; stream.open('replay', S.mission.id, S.ui.speed); log('ok', '开始回放 ' + S.mission.id + ' ×' + S.ui.speed); };
    const live = () => { if (!S.mission) return; S.isReplaying = false; stream.n = 0; S.mode = 'SIMULATED'; stream.open('live', S.mission.id); log('ok', '连接实时流 ' + S.mission.id); };
    const setView = (v) => { S.ui.view = v; scene.setView(v, S.selected, S.tel); if (v === 'top') scene.setOrtho(true), (S.ui.ortho = true); };
    const setOrtho = (on) => { scene.setOrtho(on); S.ui.ortho = on; };
    const go = (p) => { S.page = p; nextTick(() => scene.resize()); };
    const hotkey = (e) => { if (e.target.tagName === 'INPUT' && e.target.type !== 'range') return; const k = e.key; const pg = PAGES.find((x) => x.key === k); if (pg) { go(pg.id); e.preventDefault(); return; }
      if (k === '[') { S.ui.left = !S.ui.left; e.preventDefault(); } if (k === ']') { S.ui.right = !S.ui.right; e.preventDefault(); } if (k === 'f' || k === 'F') fullscreen(); if (k === 'm' || k === 'M') { S.ui.mapMax = !S.ui.mapMax; e.preventDefault(); } if (k === 'Escape') { selectBuilding(null); } };
    const fullscreen = () => { document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen(); };
    const openWindow = () => { window.open(location.href, 'lyoncity_v2_window', 'width=1366,height=800'); };
    const resetLayout = () => { localStorage.removeItem('lyoncity_v2_ui'); location.reload(); };
    const toggleEvaluation = async () => { S.evaluation = !S.evaluation; await api('POST', '/api/v1/mode', { mode: S.evaluation ? 'evaluation' : 'inspection' }); log('warn', S.evaluation ? '已进入评估模式：仿真真值层可读' : '已回到巡检模式：真值层关闭'); if (!S.evaluation) { S.layerOn.truth = false; } await refresh(); };
    const setColorMode = (m) => { S.colorMode = m; scene.setColorMode(m); };
    const selectBuilding = (id) => { S.selected = id ? S.city.buildings.find((b) => b.id === id) : null; scene.select(id); };
    const focusBuilding = (id) => { selectBuilding(id); setView('facade'); };
    const focusPoint = (p) => { if (!p) return; scene.controls.target.copy(P(p[0] + scene.anchor.x, p[1] + scene.anchor.z, p[2])); scene.cam.position.copy(scene.controls.target).add(new THREE.Vector3(18, 12, 18)); scene.controls.update(); };
    const followVehicle = (v) => { S.page = 'flight'; nextTick(() => scene.resize()); setView('follow'); };
    const toggleMeasure = () => { S.measuring = !S.measuring; hooks.measuring = S.measuring; scene.toggleMeasure(); S.measure = null; };
    const onMeasure = (r) => { S.measure = r; };
    const setScope = (s) => { S.ui.mapScope = s; if (s === 'local') setView('local'); else setView('free'); };
    const exportUrl = (f) => { const layer = f === 'obj' ? 'mesh' : 'cloud'; return '/api/v1/export?mission_id=' + S.mission.id + '&format=' + f + '&layer=' + layer; };
    const exportCloud = f => { const a = document.createElement('a'); a.href = exportUrl(f); a.download = S.mission.id + '.' + f; a.click(); };
    const buildMesh = async () => { try { S.loading = true; S.loadingText = '生成表面（体素表面网）…'; const r = await api('POST', '/api/v1/maps/' + S.mission.id + '/mesh', { method: 'occupancy', voxel: 0.15 }); log('ok', '表面生成：' + r.stats.vertices + ' 顶点 / ' + r.stats.triangles + ' 三角形 / ' + r.stats.seconds + ' s'); await loadMesh(); } catch (e) { log('bad', '表面生成失败：' + e.message); } finally { S.loading = false; } };
    const loadMesh = async () => { try { const r = await fetch('/api/v1/maps/' + S.mission.id + '/mesh?format=bin'); if (!r.ok) throw new Error(r.status); const b = await r.arrayBuffer(); const nv = +r.headers.get('X-Vertices'), nf = +r.headers.get('X-Faces'); scene.setMesh(new Float32Array(b, 0, nv * 3), new Uint32Array(b, nv * 12, nf * 3), null); S.meshReady = true; S.layerOn.mesh = true; log('ok', '已加载表面 ' + nv + ' 顶点'); } catch (e) { log('warn', '加载表面失败：' + e.message); } };
    const refreshMap = async (r) => { log('ok', '离线重建完成：' + fmt(r.recon.alive) + ' 点'); await selectMission(S.mission); };
    const newMission = async () => { const id = 'mission_' + new Date().toISOString().slice(0, 16).replace(/[-:T]/g, '').slice(0, 12); try { const m = await api('POST', '/api/v1/missions', { id, name: '新建巡检任务', source: 'simulated', vehicle_id: 'SUNRAY-150' }); log('ok', '已创建任务 ' + id + '（待执行）'); await refresh(); S.mission = m; } catch (e) { log('bad', '创建失败：' + e.message); } };
    const finishMission = async () => { try { const r = await api('POST', '/api/v1/missions/' + S.mission.id + '/finish', { success: true }); log(r.complete ? 'ok' : 'warn', '任务结束，完整性：' + (r.complete ? '通过' : '缺口 ' + r.gaps + ' / 重复 ' + r.duplicates)); await refresh(); } catch (e) { log('bad', e.message); } };
    const genReport = async () => { try { const r = await api('POST', '/api/v1/reports/' + S.mission.id); S.reportUrl = r.html.replace('?format=html', ''); const j = await api('GET', S.reportUrl + '?format=json'); S.report = j.sections; log('ok', '报告已生成（仿真巡检报告）'); } catch (e) { log('bad', '报告生成失败：' + e.message); } };
    const compare = async (m) => { if (S.compareList.find((x) => x.id === m.id)) S.compareList = S.compareList.filter((x) => x.id !== m.id); else { const full = await api('GET', '/api/v1/missions/' + m.id); S.compareList.push(full); } };
    const seek = (t) => { if (!S.isReplaying || !S.mission) return; const total = (S.mission && S.mission.frames) || S.lastRowCount || 1; const frac = clamp(t / S.tMax, 0, 1); const after = Math.round(frac * total); stream.close(); resetRun(); stream.open('replay', S.mission.id, S.ui.speed, after); log('info', '跳转到约 ' + (+t).toFixed(1) + ' s（第 ' + after + ' 帧起）'); };
    const durText = (s) => (s == null ? '—' : typeof s === 'number' ? s.toFixed(0) + ' s' : s);
    const srcLabel = (s) => ({ live: 'LIVE', simulated: 'SIMULATED', simulated_history: '历史仿真记录', replay: 'REPLAY' }[s] || s || 'SIMULATED');
    const pct = (v) => (v == null ? '—' : (v * 100).toFixed(0) + ' %');
    const fmtNum = fmt;
    const statusName = (s) => ({ confirmed: '已确认', candidate: '候选', low_confidence: '低置信' }[s] || s || '候选');
    const levelName = (l) => ({ high: '严重', medium: '预警', low: '提示' }[l] || l);
    const showVal = (v) => (v == null || v === '' ? '未知（未提供）' : typeof v === 'object' ? JSON.stringify(v) : v);

    // ------------------------------------------------------------ stream handlers
    const hooks = {
      ui: S.ui, tel: S.tel, layerOn: S.layerOn, wind: null, measuring: false, log,
      onFps: (f) => { S.fps = f; const mem = performance.memory; S.memText = mem ? ' · JS 堆 ' + (mem.usedJSHeapSize / 1048576).toFixed(0) + ' MB' : ''; },
      onPick: (b) => selectBuilding(b), onDblBuilding: (b) => focusBuilding(b), onMeasure,
      onOpen: (kind, mid) => { S.ws.connected = true; log('ok', (kind === 'live' ? '实时流已连接 ' : '回放已连接 ') + mid); },
      onClose: (kind, was) => { S.ws.connected = false; if (kind === 'live' && !stream.closedByUser) log('warn', '实时流断开'); else if (was) log('info', '数据流结束'); },
      onJson: (o) => {
        if (o.type === 'meta') { S.meta = o; S.recon = o.recon || {}; S.cloudCount = o.points || 0; if (o.source) S.mode = stream.kind === 'replay' ? 'REPLAY' : o.source === 'live' ? 'LIVE' : 'SIMULATED'; if (o.done) S.done = true; }
        else if (o.type === 'telemetry') { Object.assign(S.tel, o); traj.push(o); if (traj.length > 3000) traj.shift(); scene.pushTraj(o.position); S.tMax = Math.max(S.tMax, o.t || 0); }
        else if (o.type === 'gas') { S.gas.push({ t: o.t, signal: o.signal, position: o.position }); if (S.gas.length % 20 === 0 || S.gas.length < 50) scene.setGas(S.gas); if ((o.signal || 0) > 0.085 && (!S.gasPrev || S.gasPrev <= 0.085)) { S.alerts.push({ id: 'g' + o.t, label: '示踪读数超过阈值 ' + o.signal.toFixed(3), level: 'medium', time: o.t.toFixed(1) + ' s', position: o.position }); } S.gasPrev = o.signal; }
        else if (o.type === 'event') { S.events.push(o); if (['anomaly', 'localized', 'candidate', 'uncertain'].includes(o.kind)) S.alerts.push({ id: 'e' + o.t + o.kind, label: o.label || o.kind, level: o.kind === 'localized' ? 'high' : o.kind === 'uncertain' ? 'low' : 'medium', time: o.t.toFixed(1) + ' s', position: o.position }); if (o.kind === 'anomaly') S.alerts.push({ id: 'r' + o.t, label: '主动复检', level: 'low', time: o.t.toFixed(1) + ' s', position: o.position }); log(o.kind === 'localized' ? 'bad' : 'info', 't=' + o.t.toFixed(1) + 's ' + (o.label || o.kind)); }
        else if (o.type === 'leak') { S.leaks = (o.points || []).map((p) => ({ ...p, t: o.t, source: o.source })); scene.setLeaks(S.leaks); }
        else if (o.type === 'defect') { S.defects.push(o); scene.setDefects(S.defects); }
        else if (o.type === 'pipeline') { S.segments = o.segments || []; }
        else if (o.type === 'surface_patch') { S.patches.push(...(o.quads || [])); if (S.patches.length % 500 < 50) scene.setPatches(S.patches); }
        else if (o.type === 'mission_state') { S.meta.state = o.state; log('info', '任务阶段 → ' + o.state); }
        else if (o.type === 'slam') { S.tel.slam = o; }
        else if (o.type === 'wind') { S.wind = o.wind; hooks.wind = o.wind; if (S.gas.length) scene.setGas(S.gas); }
        else if (o.type === 'progress') { S.lastRowCount = o.i; }
        else if (o.type === 'end') { S.done = true; stream.done = true; S.lastRowCount = o.last_row || o.frames || S.lastRowCount; log('ok', '数据流结束：' + (o.frames != null ? o.frames + ' 帧' : '') + (o.accepted != null ? '，接收 ' + o.accepted + '，重复 ' + (o.duplicates || 0) : '')); if (S.mission) { refresh(); if (!S.mission.provider || S.mission.provider !== 'lyoncity_file') selectMission(S.mission); } }
        else if (o.type === 'error') { log('bad', o.error); }
      },
      onCloud: (h, buf, off) => {
        if (h.type === 'image' || h.data_type === 'image') { const now = performance.now(); if (now - S.lastImage > 150) { S.lastImage = now; const bytes = new Uint8Array(buf, off); let s = ''; for (let i = 0; i < bytes.length; i += 0x8000) s += String.fromCharCode.apply(null, bytes.subarray(i, i + 0x8000)); S.imageUrl = 'data:image/jpeg;base64,' + btoa(s); } return; }
        if (h.encoding === 'sunray-incremental') { scene.writeSunray(h, buf, off); S.cloudCount = h.count; return; }
        if (h.reset) scene.resetCloud(h.count); const xyz = new Float32Array(buf, off, h.n * 3), rgb = new Uint8Array(buf, off + h.n * 12, h.n * 3);
        scene.writeCloud(h.start, h.n, xyz, rgb); S.cloudCount = h.count;
      },
    };
    // keep hook references in sync
    watch(() => [S.ui.density, S.ui.zClip[0], S.ui.zClip[1]], () => scene.applyDensity());
    watch(() => S.ui.pointSize, () => { scene.applyDensity(); scene.applySunrayRange(); });
    watch(() => S.ui.mapMode, () => scene.applySunrayRange());
    watch(() => S.layerOn, () => scene.setLayers(S.layerOn), { deep: true });
    watch(() => [S.ui.gasScatter, S.ui.gasSlice, S.ui.sliceZ, S.ui.windArrow], () => scene.setGas(S.gas));
    watch(() => S.layerOn.truth, async (on) => { if (on && S.mission) { try { const r = await api('GET', '/api/v1/truth/' + S.mission.id); scene.setTruth(r.truth); } catch (e) { log('warn', '真值层不可用：' + e.message); } } });
    watch(() => S.ui, () => localStorage.setItem('lyoncity_v2_ui', JSON.stringify(S.ui)), { deep: true });
    watch(() => S.ui.view, (v) => scene.setView(v, S.selected, S.tel));
    watch(() => S.ui.map2d, (on) => { if (on) { setView('top'); setColorMode('height'); S.layerOn.labels = true; } else { setColorMode(S.colorMode === 'height' ? 'none' : S.colorMode); } });
    watch(() => S.ui.speed, () => { if (S.isReplaying && S.ws.connected) replay(); });
    watch(() => S.ui.mapMax, () => nextTick(() => scene.resize()));
    ['left', 'right', 'dock'].forEach((k) => watch(() => S.ui[k], () => nextTick(() => scene.resize())));

    // ------------------------------------------------------------ computed
    const computed_ = {
      pages: () => PAGES, leftTitle: () => LEFT_TITLES[(PAGES.find((p) => p.id === S.page) || {}).left] || '任务管理', leftKind: () => (PAGES.find((p) => p.id === S.page) || {}).left,
      isMapPage: () => !(PAGES.find((p) => p.id === S.page) || {}).data, colorModes: () => [{ id: 'none', name: '原色' }, { id: 'height', name: '高度' }, { id: 'usage', name: '功能' }, { id: 'year', name: '年代' }], views: () => [{ id: 'free', name: '自由' }, { id: 'top', name: '俯视' }, { id: 'follow', name: '跟随' }, { id: 'fpv', name: '第一人称' }, { id: 'local', name: '局部' }, { id: 'facade', name: '立面' }],
      layerGroups: () => [{ id: 'reference', name: 'Reference · 城市公开参考数据', note: 'BD TOPO / GRDF / 合成' }, { id: 'measured', name: 'Measured · 无人机观测与重建', note: '来自数据流' }, { id: 'truth', name: 'Ground Truth · 仿真真值', note: '默认关闭' }],
      dockTabs: () => [{ id: 'curve', name: '实时曲线' }, { id: 'progress', name: '巡检进度' }, { id: 'timeline', name: '时间轴' }, { id: 'log', name: '事件日志' }],
      bKeys: () => [{ key: 'id', label: '编号' }, { key: 'usage', label: '用途' }, { key: 'height_m', label: '高度' }, { key: 'date_apparition', label: '年代' }, { key: 'etages_attr', label: '层数' }, { key: 'logements_attr', label: '住宅套数' }, { key: 'materiau_murs_code', label: '墙体材料' }, { key: 'materiau_toit_code', label: '屋顶材料' }, { key: 'area_m2', label: '底面积' }, { key: 'cleabs', label: 'BD TOPO 标识' }],
      filteredBuildings: () => (S.city ? S.city.buildings : []).filter((b) => !S.bQuery || b.id.toLowerCase().includes(S.bQuery.toLowerCase()) || (b.usage || '').toLowerCase().includes(S.bQuery.toLowerCase())),
      states: () => STATES, onlineVehicle: () => { const v = S.vehicles.find((x) => x.online); return v ? v.vehicle_id : ''; }, okClass: () => (S.onlineVehicle ? 'ok' : S.ws.connected ? 'warn' : 'bad'),
      batteryClass: () => { const r = S.tel.battery && S.tel.battery.remaining; return r == null ? '' : r > 0.3 ? 'ok' : r > 0.15 ? 'warn' : 'bad'; },
      clock: () => { const d = new Date(); return d.toLocaleTimeString('zh-CN', { hour12: false }) + ' · T+' + (S.tel.t != null ? S.tel.t.toFixed(1) : '0.0') + ' s'; },
      modeLabel: () => ({ LIVE: 'LIVE 实时连接', REPLAY: 'REPLAY 历史回放', SIMULATED: 'SIMULATED 模拟数据' }[S.mode] || S.mode), wsStatus: () => (S.ws.connected ? 'WS 已连接' : S.done ? '数据流已结束' : 'WS 未连接'),
      canReplay: () => !!S.mission && S.mission.provider !== 'none', canFinish: () => !!S.mission && S.mission.provider !== 'lyoncity_file' && !S.done && !S.isReplaying,
      headingName: () => ['北', '东北', '东', '东南', '南', '西南', '西', '西北'][Math.round((S.tel.yaw_deg || 0) / 45) % 8],
      gasNow: () => (S.gas.length ? S.gas[S.gas.length - 1].signal : null), gasPeak: () => (S.gas.length ? Math.max(...S.gas.map((g) => g.signal || 0)).toFixed(3) : '—'),
      windText: () => (S.wind ? Math.hypot(S.wind[0], S.wind[1]).toFixed(2) + ' m/s · ' + ((Math.atan2(S.wind[0], S.wind[1]) * 180) / Math.PI + 360).toFixed(0) % 360 + '°' : '未接入'),
      alertsSorted: () => S.alerts.slice().sort((a, b) => parseFloat(b.time) - parseFloat(a.time)),
      sparkPoints: () => spark(S.gas.map((g) => g.signal), 300, 70), sparkPoints600: () => spark(S.gas.map((g) => g.signal), 600, 70), altPoints: () => spark(traj.map((t) => t.altitude_agl), 600, 70), spdPoints: () => spark(traj.map((t) => t.speed_h), 600, 70),
      measureText: () => (S.measure ? '距离 ' + S.measure.dist.toFixed(2) + ' m · 高差 ' + S.measure.dh.toFixed(2) + ' m' : '请在表面选择两点'), coverage: () => { const t = S.tel; return t.coverage != null ? t.coverage : S.meta.coverage; },
      mid: () => (S.mission ? S.mission.id : ''),
      eventBars: () => bars(S.events.map((e) => e.kind)), gasBars: () => bars(S.gas.map((g) => (g.signal || 0) < 0.05 ? '<0.05' : (g.signal || 0) < 0.1 ? '0.05–0.1' : (g.signal || 0) < 0.3 ? '0.1–0.3' : '≥0.3'), true),
      compareKeys: () => [{ key: 'source', label: '数据来源', f: (m) => srcLabel(m.source) }, { key: 'frames', label: '帧数', f: (m) => m.frames != null ? m.frames : (m.live && m.live.accepted) || '—' }, { key: 'leaks', label: '泄漏估计', f: (m) => (m.stats && m.stats.leaks) != null ? m.stats.leaks : (m.live && m.live.leaks) || '—' }, { key: 'points', label: '点云', f: (m) => fmt((m.stats && m.stats.points) || (m.live && m.live.points) || null) }, { key: 'duration', label: '时长', f: (m) => durText(m.duration_s || (m.stats && m.stats.duration_s)) }],
    };
    const layersOf = (g) => S.layers.filter((l) => l.group === g).map(l =>
      l.id === 'cloud' ? {...l, available: S.cloudCount > 0 || S.recon.alive > 0} :
      l.id === 'mesh' ? {...l, available: !!S.meshReady} : l);
    const compareValue = (c, k) => { try { return k.f(c); } catch (e) { return '—'; } };
    const spark = (arr, w, h) => { if (!arr.length) return ''; const n = Math.min(arr.length, 1500); const a = arr.slice(-n); const max = Math.max(0.1, ...a.filter((v) => v != null)); const min = Math.min(0, ...a.filter((v) => v != null)); const s = max - min || 1;
      return a.map((v, i) => ((i / (a.length - 1 || 1)) * w).toFixed(1) + ',' + (h - 3 - ((v - min) / s) * (h - 6)).toFixed(1)).join(' '); };
    const bars = (arr, sorted) => { const c = {}; arr.forEach((k) => (c[k] = (c[k] || 0) + 1)); let e = Object.entries(c); if (sorted) e.sort((a, b) => a[0].localeCompare(b[0])); const m = Math.max(1, ...e.map((x) => x[1])); return e.map(([k, n]) => ({ k, n, pct: (n / m) * 100 })); };

    onMounted(async () => {
      scene = new CityScene($('#view3d'), hooks); stream = new Stream(hooks);
      document.addEventListener('keydown', hotkey);
      await refresh();
      try { await loadStatic(); } catch (e) { S.loading = false; log('bad', '城市模型加载失败：' + e.message); }
      window.__LYON = { S, scene, stream, errors, PAGES, api, replay, live, seek, selectMission, go, setColorMode, selectBuilding, setView, setOrtho, toggleMeasure, toggleEvaluation, newMission, finishMission, genReport, compare, buildMesh, loadMesh, exportUrl, refreshMap, hooks };
      await refresh(); setInterval(refresh, 5000);
      const def = S.missions.find(m => m.id === new URLSearchParams(location.search).get('mission')) || S.missions.find((m) => m.id === 'sunray_next_multi2') || S.missions[0];
      if (def) { await selectMission(def); if (S.ui.view === 'free') setView('local'); replay(); }
      S.__ready = true; window.__LYON_READY = true;
    });
    const C = {};
    Object.entries(computed_).forEach(([k, f]) => { C[k] = computed(f); });
    return { ...Vue.toRefs(S), ...C, layersOf, compareValue, pages: PAGES, states: STATES, pct, srcLabel, durText, levelName, showVal, fmtNum, statusName,
      go, hotkey, fullscreen, openWindow, resetLayout, toggleEvaluation, setColorMode, selectBuilding, focusBuilding, focusPoint, followVehicle, toggleMeasure, setScope,
      exportCloud, buildMesh, loadMesh, refreshMap, newMission, finishMission, genReport, compare, seek, selectMission, replay, live, refresh, setView, setOrtho, api };
  },
}).mount('#root');
