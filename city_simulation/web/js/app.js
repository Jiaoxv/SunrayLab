// Lyon Vaise digital-twin ground station — Three.js front end.
// Coordinate convention:
//   backend / API frames : local ENU metres (x = East, y = North, z = Up, origin EPSG:2154 840710,6521090, alt 170.34 m NGF-IGN69)
//   three.js scene       : glTF Y-up, i.e. three (X, Y, Z) = (east, up, -north)  → helper P(x, y, z)
//   City.glb             : exported from Blender Z-up to glTF Y-up with exactly that mapping, no runtime transforms.
// All mission / tracer / coverage contents are deterministic SIMULATION data, not a real flight.

import * as THREE from 'three';
import { OrbitControls } from '/static/vendor/OrbitControls.js';
import { GLTFLoader } from '/static/vendor/GLTFLoader.js';

const MISSION_ID = 'city_patrol_demo';
const TRACER_THRESHOLD = 0.085;
const SPARK_MAX = 1.5;
const $ = (id) => document.getElementById(id);

const errors = [];
window.addEventListener('error', (e) => { errors.push(String((e && e.message) || e)); });
window.addEventListener('unhandledrejection', (e) => { errors.push('unhandledrejection: ' + String((e && e.reason) || e)); });

function P(x, y, z) { return new THREE.Vector3(x, z, -y); }
function clamp(v, a, b) { return Math.max(a, Math.min(b, v)); }

function signedArea(ring) {
  let a = 0; const n = ring.length;
  for (let i = 0; i < n; i++) { const p = ring[i], q = ring[(i + 1) % n]; a += p[0] * q[1] - q[0] * p[1]; }
  return a / 2;
}
function ccwRing(ring) { return signedArea(ring) > 0 ? ring.slice() : ring.slice().reverse(); }

const CN_USAGE = { 'Résidentiel': '住宅', 'Commercial et services': '商业/服务', 'Annexe': '附属', 'Indifférencié': '未分类', 'Religieux': '宗教' };
function cnUsage(u) { return CN_USAGE[u] || u || '—'; }
function usageColor(b) {
  if (b.is_residential) return '#d6455d';
  if (/Commercial|Service|Industriel/i.test(b.usage || '')) return '#5b8def';
  return '#b8bcc2';
}

const LAYER_DEFS = [
  { key: 'buildings', name: '建筑（BD TOPO 轮廓 / 高度）', color: '#d6455d', on: true },
  { key: 'context', name: '地形 / 道路 / 绿化 / 索恩河', color: '#5b8def', on: true },
  { key: 'labels', name: '住宅楼栋编号标签', color: '#cfe0f4', on: true },
  { key: 'synth', name: '合成燃气支管（模拟）', color: '#ffb300', on: true },
  { key: 'grdf', name: 'GRDF 公开参考管网（无埋深）', color: '#f26b05', on: true },
  { key: 'trail', name: '巡检轨迹与无人机（模拟）', color: '#5de7d3', on: true },
  { key: 'points', name: '实测点云（模拟射线投射）', color: '#8fd3ff', on: true },
  { key: 'quads', name: '重建面片（观测立面）', color: '#5de7d3', on: true },
  { key: 'tracer', name: '示踪读数光球（无量纲模拟）', color: '#ff8a3d', on: true },
  { key: 'candidates', name: '示踪候选标记 C01–C05', color: '#ff7b54', on: true },
  { key: 'truth', name: '仿真真值源（默认关闭，不下发流）', color: '#ff4d4f', on: false, cls: 'truth', tag: '离线' },
];

const CTX_NODES = ['Terrain', 'River_Saone_WaterPlane', 'Roads', 'Vegetation_Ground', 'Trees'];

const VIEW_DEFS = {
  overview: { label: '总览', pos: [-205, 185, 250], target: [0, 6, -6] },
  top: { label: '俯视', pos: [0.5, 470, 58], target: [0, 0, 0] },
  street: { label: '街区', pos: [-104, 36, 148], target: [12, 10, -24] },
  follow: { label: '跟随', follow: true },
  facade: { label: '燃气立面', facade: true },
};

const state = {
  city: null, meta: null, frames: [], localFrames: [], events: [], candidates: [],
  idx: 0, playing: false, speed: 12, mode: 'local', acc: 0, view: 'overview',
  usage: 'all', search: '', selected: null, lastHover: 0,
  layers: {}, glbLoaded: false, truthLoaded: false, ready: false, error: null,
  totals: { pts: 0, quads: 0, prefixPts: null, prefixQuads: null },
  ws: { sock: null, gen: 0, mode: null, lastIdx: -1, received: 0, retries: 0, after: 0, ended: false, timer: null },
};

// ---------------------------------------------------------------- three.js core
const canvas = $('gl');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.22;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x081120);
scene.fog = new THREE.Fog(0x081120, 560, 1500);

const camera = new THREE.PerspectiveCamera(46, 1, 0.3, 3200);
camera.position.set(-205, 185, 250);

const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.495;
controls.minDistance = 4;
controls.maxDistance = 950;
controls.target.set(0, 6, -6);

scene.add(new THREE.HemisphereLight(0xc7dcff, 0x25324a, 1.25));
const sun = new THREE.DirectionalLight(0xfff2df, 2.5); sun.position.set(-160, 280, 190); scene.add(sun);
const fill = new THREE.DirectionalLight(0x86b8ff, 0.6); fill.position.set(180, 90, -210); scene.add(fill);

const g = {
  glb: new THREE.Group(), synth: new THREE.Group(), grdf: new THREE.Group(), labels: new THREE.Group(),
  trail: new THREE.Group(), points: new THREE.Group(), quads: new THREE.Group(),
  tracer: new THREE.Group(), cands: new THREE.Group(), truth: new THREE.Group(), sel: new THREE.Group(),
  drone: new THREE.Group(),
};
Object.values(g).forEach((grp) => scene.add(grp));

const glbNodes = {};
const pickables = [];
const labelsByB = new Map();
const synthNodes = [];
const grdfNodes = [];
let bById = {};
let trailLine, trailPos, trailGeo, trailTube, trailTubeSegs = 0;
let cloudPoints, cloudPos, cloudCol, cloudGeo, cloudN = 0;
let quadMesh, quadGeo, quadList = [];
let drNeeded = false; // (unused) reserved
let tracerOrb, tracerHalo;
let truthHalos = [];
const candMeshes = {};
const candEls = {};
let covOrder = [];
const covEls = {};
let rotors = [];
const FOLLOW_OFFSET = new THREE.Vector3(22, 10, 26);
let fallbackInfo = false;

// ---------------------------------------------------------------- helpers: UI text
function setLoading(txt) { const el = $('loadingTxt'); if (el) el.textContent = txt; }

// ---------------------------------------------------------------- layer UI
function buildLayerUI() {
  const box = $('layers'); box.innerHTML = '';
  LAYER_DEFS.forEach((def) => {
    state.layers[def.key] = !!def.on;
    const row = document.createElement('label');
    row.className = 'layer' + (def.cls ? ' ' + def.cls : '');
    const cb = document.createElement('input');
    cb.type = 'checkbox'; cb.checked = !!def.on; cb.dataset.layer = def.key;
    cb.addEventListener('change', () => {
      state.layers[def.key] = cb.checked;
      if (def.key === 'truth' && cb.checked) loadTruth();
      applyLayers();
    });
    const dot = document.createElement('i'); dot.className = 'dot'; dot.style.background = def.color;
    const txt = document.createElement('span'); txt.textContent = def.name;
    row.append(cb, dot, txt);
    if (def.tag) { const tag = document.createElement('span'); tag.className = 'tag'; tag.textContent = def.tag; row.append(tag); }
    box.appendChild(row);
  });
}

function syncLayerUI() {
  document.querySelectorAll('#layers input[data-layer]').forEach((cb) => { cb.checked = !!state.layers[cb.dataset.layer]; });
}

function bldMatch(id) {
  const b = bById[id]; if (!b) return true;
  if (state.usage === 'all') return true;
  return state.usage === 'res' ? !!b.is_residential : !b.is_residential;
}

function applyLayers() {
  const L = state.layers;
  for (const [id, node] of Object.entries(glbNodes)) {
    if (/^B\d\d$/.test(id)) node.visible = !!L.buildings && bldMatch(id);
    else if (CTX_NODES.includes(id)) node.visible = !!L.context;
  }
  synthNodes.forEach((n) => { n.visible = !!L.synth; });
  grdfNodes.forEach((n) => { n.visible = !!L.grdf; });
  g.synth.visible = !!L.synth;
  g.grdf.visible = !!L.grdf;
  g.labels.visible = !!L.labels && !!L.buildings;
  g.trail.visible = !!L.trail;
  g.points.visible = !!L.points;
  g.quads.visible = !!L.quads;
  g.tracer.visible = !!L.tracer;
  g.cands.visible = !!L.candidates;
  g.truth.visible = !!L.truth;
  labelsByB.forEach((spr, id) => { spr.visible = !!L.labels && !!L.buildings && bldMatch(id); });
  if (L.truth && !state.truthLoaded) loadTruth();
  syncLayerUI();
}

// ---------------------------------------------------------------- buildings: list / filter / selection / card
function buildBuildingUI() {
  const blds = state.city.buildings;
  bById = {}; blds.forEach((b) => { bById[b.id] = b; });
  const seg = $('usageFilter'); seg.innerHTML = '';
  const nRes = blds.filter((b) => b.is_residential).length;
  [['all', '全部 ' + blds.length], ['res', '住宅 ' + nRes], ['other', '其他 ' + (blds.length - nRes)]].forEach(([k, label]) => {
    const btn = document.createElement('button');
    btn.dataset.usage = k; btn.textContent = label; if (k === 'all') btn.classList.add('on');
    btn.addEventListener('click', () => setUsage(k));
    seg.appendChild(btn);
  });
  const list = $('buildingList'); list.innerHTML = '';
  blds.forEach((b) => {
    const row = document.createElement('div'); row.className = 'bld'; row.dataset.id = b.id;
    const dot = document.createElement('i'); dot.style.background = usageColor(b);
    const id = document.createElement('b'); id.textContent = b.id;
    const name = document.createElement('span'); name.textContent = cnUsage(b.usage);
    const h = document.createElement('em'); h.textContent = b.height_m != null ? b.height_m.toFixed(1) + ' m' : '—';
    row.append(dot, id, name, h);
    row.title = b.id + ' · ' + (b.usage || '—') + ' · 高 ' + b.height_m + ' m · ' + (b.is_residential ? '住宅' : '非住宅') + ' · ' + (b.inside ? '300 m 窗口内' : '仅相交/窗口外');
    row.addEventListener('click', () => selectBuilding(b.id));
    list.appendChild(row);
  });
  $('searchInput').addEventListener('input', (e) => { state.search = e.target.value.trim().toLowerCase(); filterBuildingList(); });
  $('searchInput').addEventListener('keydown', (e) => {
    if (e.key === 'Enter') {
      const rows = Array.from(document.querySelectorAll('#buildingList .bld')).filter((r) => !r.classList.contains('hidden'));
      if (rows.length) selectBuilding(rows[0].dataset.id);
    }
  });
  filterBuildingList();
}

function filterBuildingList() {
  const q = state.search;
  document.querySelectorAll('#buildingList .bld').forEach((row) => {
    const b = bById[row.dataset.id];
    const matchUsage = bldMatch(row.dataset.id);
    const hay = (row.dataset.id + ' ' + (b ? b.usage : '') + ' ' + (b ? b.usage2 || '' : '')).toLowerCase();
    const matchSearch = !q || hay.includes(q);
    row.classList.toggle('hidden', !(matchUsage && matchSearch));
    row.classList.toggle('on', row.dataset.id === state.selected);
  });
}

function setUsage(u) {
  state.usage = u;
  document.querySelectorAll('#usageFilter button').forEach((b) => b.classList.toggle('on', b.dataset.usage === u));
  applyLayers();
  filterBuildingList();
}

function nearestOutward(b, x, y) {
  const ring = ccwRing(b.ring); const n = ring.length;
  let best = null;
  for (let i = 0; i < n; i++) {
    const a = ring[i], c = ring[(i + 1) % n];
    const dx = c[0] - a[0], dy = c[1] - a[1]; const L2 = dx * dx + dy * dy; if (L2 < 1e-9) continue;
    const t = clamp(((x - a[0]) * dx + (y - a[1]) * dy) / L2, 0, 1);
    const px = a[0] + t * dx, py = a[1] + t * dy;
    const d = Math.hypot(x - px, y - py);
    if (!best || d < best.d) {
      const L = Math.sqrt(L2);
      best = { d, a, b: c, ux: dx / L, uy: dy / L, nx: dy / L, ny: -dx / L };
    }
  }
  return best;
}

function buildHighlight(b) {
  g.sel.clear();
  if (!b) return;
  const ring = ccwRing(b.ring);
  const cx = b.centroid[0], cy = b.centroid[1];
  const expand = (p, off) => { const dx = p[0] - cx, dy = p[1] - cy, L = Math.hypot(dx, dy) || 1; return [p[0] + dx / L * off, p[1] + dy / L * off]; };
  const ex = ring.map((p) => expand(p, 0.16));
  const zt = b.z_top_local + 0.22, zb = Math.max(b.z_base_local + 0.4, zt - 0.8);
  // top cap
  const shape = new THREE.Shape(ex.map((p) => new THREE.Vector2(p[0], p[1])));
  const capGeo = new THREE.ShapeGeometry(shape);
  capGeo.rotateX(-Math.PI / 2);
  capGeo.translate(0, zt, 0);
  g.sel.add(new THREE.Mesh(capGeo, new THREE.MeshBasicMaterial({ color: 0x5de7d3, transparent: true, opacity: 0.2, side: THREE.DoubleSide, depthWrite: false })));
  // outline segments
  const pos = [];
  const push = (a, c, z) => { pos.push(a[0], z, -a[1], c[0], z, -c[1]); };
  for (let i = 0; i < ex.length; i++) {
    const a = ex[i], c = ex[(i + 1) % ex.length];
    push(a, c, zt); push(a, c, zb);
    pos.push(a[0], zb, -a[1], a[0], zt, -a[1]);
  }
  const lg = new THREE.BufferGeometry();
  lg.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.sel.add(new THREE.LineSegments(lg, new THREE.LineBasicMaterial({ color: 0x7ff5e4, transparent: true, opacity: 0.95 })));
}

function rowHtml(k, v) { return '<tr><td>' + k + '</td><td>' + v + '</td></tr>'; }

function renderBuildingCard(b) {
  const card = $('buildingCard');
  const sv = (state.city.network.served || []).find((s) => s.building_id === b.id);
  const nc = (state.city.network.stats.type_counts || {});
  const cand = state.candidates.find((c) => c.building_id === b.id);
  const year = b.date_apparition ? String(b.date_apparition).slice(0, 4) : '未知（BD TOPO 未提供）';
  let rows = '';
  rows += rowHtml('编号 / CLEABS', b.id + ' · ' + (b.cleabs || '—'));
  rows += rowHtml('用途', cnUsage(b.usage) + (b.usage2 ? ' / ' + cnUsage(b.usage2) : '') + '（' + (b.nature || '—') + '）');
  rows += rowHtml('高度', (b.height_m != null ? b.height_m.toFixed(1) + ' m' : '未知') + ' · 来源 ' + (b.height_source || '—') + (b.etages_attr != null ? ' · ' + b.etages_attr + ' 层' : ''));
  rows += rowHtml('住宅套数', b.logements_attr != null ? String(b.logements_attr) : '未知');
  rows += rowHtml('建成年份', year);
  rows += rowHtml('占地 / 墙 / 屋顶', b.area_m2 + ' m² · 墙 ' + (b.materiau_murs_code || '—') + ' · 顶 ' + (b.materiau_toit_code || '—'));
  rows += rowHtml('局部坐标', '质心 [' + b.centroid[0].toFixed(1) + ', ' + b.centroid[1].toFixed(1) + '] · z 基/顶 ' + b.z_base_local.toFixed(2) + ' / ' + b.z_top_local.toFixed(2) + ' m');
  rows += rowHtml('窗口位置', b.inside ? '300 m 窗口内' : '仅窗口边界相交 / 窗口外');
  rows += rowHtml('合成燃气（模拟）', sv ? ('已接入 · 表箱 meter-' + b.id + '-1 · 引入 ' + sv.distance_building_to_main_m + ' m · 绕楼 ' + sv.wrap_total_m + ' m · ' + sv.elements + ' 个元素') : '无（GRDF 公开参考层仅同图展示，不代表真实接入）');
  if (cand) rows += rowHtml('示踪候选', cand.id + ' · 置信 ' + cand.conf.toFixed(3) + ' · 峰值 ' + cand.peak + '（演示候选，非泄漏搜索算法）');
  rows += rowHtml('数据来源', b.source || '—');
  card.innerHTML = '<h3><i style="background:' + usageColor(b) + '"></i>楼栋 ' + b.id + ' <small>' + cnUsage(b.usage) + '</small><button class="close" id="bcClose" title="关闭">×</button></h3><table>' + rows + '</table>';
  $('bcClose').addEventListener('click', () => deselectBuilding());
  card.classList.remove('hidden');
}

function selectBuilding(id) {
  const b = bById[id]; if (!b) return;
  state.selected = id;
  buildHighlight(b);
  renderBuildingCard(b);
  document.querySelectorAll('#buildingList .bld').forEach((el) => el.classList.toggle('on', el.dataset.id === id));
  document.body.dataset.selected = id;
}
function deselectBuilding() {
  state.selected = null;
  g.sel.clear();
  $('buildingCard').classList.add('hidden');
  document.querySelectorAll('#buildingList .bld').forEach((el) => el.classList.remove('on'));
  document.body.dataset.selected = '';
}

// ---------------------------------------------------------------- timeline, events, candidates, coverage
function buildTimeline() {
  const dur = state.meta.duration_s || ((state.frames.length - 1) * (state.meta.dt || 0.2));
  const strip = $('eventStrip'); strip.innerHTML = '';
  const labels = $('eventStripLabels'); labels.innerHTML = '';
  state.events.forEach((ev) => {
    const pct = clamp(ev.t / dur * 100, 0, 100);
    const tick = document.createElement('i');
    if (ev.type === 'candidate') tick.className = 'cand';
    tick.style.left = pct.toFixed(2) + '%';
    tick.title = ev.t.toFixed(1) + ' s · ' + ev.label;
    strip.appendChild(tick);
    if (ev.type === 'candidate') {
      const s = document.createElement('span');
      s.textContent = ev.candidate || '•';
      s.style.left = pct.toFixed(2) + '%';
      s.title = ev.t.toFixed(1) + ' s · ' + ev.label;
      s.addEventListener('click', () => seekTime(ev.t));
      labels.appendChild(s);
    }
  });
  const slider = $('slider');
  slider.min = 0; slider.max = Math.max(0, state.frames.length - 1); slider.value = 0;
  slider.addEventListener('input', () => {
    const v = parseInt(slider.value, 10) || 0;
    if (state.mode === 'local') { state.playing = false; state.acc = 0; syncPlayUI(); }
    applyFrame(v, true);
  });
  $('playBtn').addEventListener('click', togglePlay);
  $('speedSel').addEventListener('change', (e) => setSpeed(parseFloat(e.target.value)));
  $('prevEvt').addEventListener('click', () => jumpEvent(-1));
  $('nextEvt').addEventListener('click', () => jumpEvent(1));
}

function buildCandidatesUI() {
  const box = $('candList'); box.innerHTML = '';
  state.candidates.forEach((c) => {
    const el = document.createElement('div');
    el.className = 'cand'; el.dataset.cid = c.id;
    el.title = c.id + ' · ' + c.building_id + ' · 峰值 ' + c.peak + ' · 命中 ' + c.hits + ' 帧 · t=' + c.t_first + '–' + c.t_last + ' s · ' + c.note;
    el.innerHTML = '<b>' + c.id + '</b><span>' + c.building_id + '</span><span class="conf"><i style="width:' + Math.round(clamp(c.conf, 0, 1) * 100) + '%"></i></span><em>' + c.conf.toFixed(2) + '</em>';
    el.addEventListener('click', () => {
      selectBuilding(c.building_id);
      seekTime(c.t_first);
    });
    box.appendChild(el);
    candEls[c.id] = el;
  });
}

function buildCovBars() {
  const counts = {};
  quadList.forEach((q) => { counts[q[0]] = (counts[q[0]] || 0) + 1; });
  const res = state.city.buildings.filter((b) => b.is_residential && b.inside).map((b) => b.id);
  covOrder = res.sort((a, b) => (counts[b] || 0) - (counts[a] || 0) || a.localeCompare(b)).slice(0, 8);
  const box = $('covBars'); box.innerHTML = '';
  covOrder.forEach((id) => {
    const row = document.createElement('div'); row.className = 'cb';
    row.innerHTML = '<span>' + id + '</span><div class="bar"><i style="width:0%"></i></div><em>0</em>';
    box.appendChild(row);
    covEls[id] = { bar: row.querySelector('i'), em: row.querySelector('em') };
  });
}

function buildViewButtons() {
  const box = $('viewBtns'); box.innerHTML = '';
  Object.entries(VIEW_DEFS).forEach(([k, d]) => {
    const btn = document.createElement('button');
    btn.dataset.view = k; btn.textContent = d.label; btn.title = '相机视角：' + d.label;
    btn.addEventListener('click', () => setView(k));
    box.appendChild(btn);
  });
}

// ---------------------------------------------------------------- GLB city model
function loadGLB() {
  return new Promise((resolve, reject) => {
    const loader = new GLTFLoader();
    loader.load('/assets/City.glb', (gltf) => {
      try {
        const root = gltf.scene;
        g.glb.add(root);
        root.traverse((o) => {
          if (!o.isMesh) return;
          const m = o.material;
          if (m && m.name) {
            if (m.name === 'window_glass') { m.roughness = 0.16; m.metalness = 0.25; m.color = new THREE.Color(0x17324d); m.emissive = new THREE.Color(0x0a1a2c); m.emissiveIntensity = 0.6; }
            else if (m.name === 'ground_water') { m.transparent = true; m.opacity = 0.86; m.roughness = 0.15; m.metalness = 0.05; }
            else if (m.name === 'pipe_gas_yellow') { m.emissive = new THREE.Color(0xffa000); m.emissiveIntensity = 0.5; }
            else if (m.name === 'grdf_orange') { m.emissive = new THREE.Color(0xff5a00); m.emissiveIntensity = 0.35; }
            else if (m.name.startsWith('wall_')) { m.roughness = 0.85; m.metalness = 0.0; }
            else if (m.name === 'roof_terracotta' || m.name === 'roof_zinc' || m.name === 'roof_flat') { m.roughness = 0.72; }
          }
          if (m && m.emissive) m.needsUpdate = true;
        });
        root.children.forEach((o) => {
          if (!o.name) return;
          glbNodes[o.name] = o;
          if (/^B\d\d$/.test(o.name)) {
            o.traverse((m) => { if (m.isMesh) { m.userData.building = o.name; pickables.push(m); } });
          } else if (CTX_NODES.includes(o.name)) {
            // context nodes stay inside glbNodes for layer toggling
          } else if (o.name.startsWith('Gas_Synthetic')) {
            synthNodes.push(o);
          } else if (o.name.startsWith('GRDF')) {
            grdfNodes.push(o);
          }
        });
        state.glbLoaded = true;
        resolve();
      } catch (err) { reject(err); }
    }, undefined, (err) => reject(new Error('City.glb 加载失败：' + ((err && err.message) || err))));
  });
}

function makeLabelSprite(text, color, bg) {
  const fs = 40, pad = 16;
  const cv = document.createElement('canvas');
  const c0 = cv.getContext('2d');
  const font = '600 ' + fs + 'px "Segoe UI","Microsoft YaHei",sans-serif';
  c0.font = font;
  const w = Math.ceil(c0.measureText(text).width) + pad * 2;
  cv.width = w; cv.height = fs + pad * 2;
  const c = cv.getContext('2d');
  c.font = font;
  const r = 14, W = cv.width, H = cv.height;
  c.beginPath();
  c.moveTo(r, 0); c.lineTo(W - r, 0); c.quadraticCurveTo(W, 0, W, r); c.lineTo(W, H - r); c.quadraticCurveTo(W, H, W - r, H);
  c.lineTo(r, H); c.quadraticCurveTo(0, H, 0, H - r); c.lineTo(0, r); c.quadraticCurveTo(0, 0, r, 0); c.closePath();
  c.fillStyle = bg || 'rgba(8,16,30,0.78)'; c.fill();
  c.strokeStyle = 'rgba(93,231,211,0.45)'; c.lineWidth = 2.5; c.stroke();
  c.fillStyle = color || '#e6f1ff'; c.textBaseline = 'middle'; c.fillText(text, pad, H / 2 + 2);
  const tex = new THREE.CanvasTexture(cv);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.minFilter = THREE.LinearFilter;
  tex.generateMipmaps = false;
  const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthWrite: false, depthTest: true });
  const spr = new THREE.Sprite(mat);
  const hWorld = 4.4;
  spr.scale.set(hWorld * cv.width / cv.height, hWorld, 1);
  return spr;
}

function terrainZ(x, y) {
  const t = state.city.terrain, gr = t.grid, z = t.z, alt0 = state.meta.origin.altitude_m;
  const fx = clamp((x - gr.x_min) / (gr.x_max - gr.x_min) * (gr.nx - 1), 0, gr.nx - 1);
  const fy = clamp((y - gr.y_min) / (gr.y_max - gr.y_min) * (gr.ny - 1), 0, gr.ny - 1);
  const i = Math.min(gr.nx - 2, Math.floor(fx)), j = Math.min(gr.ny - 2, Math.floor(fy));
  const u = fx - i, v = fy - j;
  const a = z[j][i] + (z[j][i + 1] - z[j][i]) * u;
  const b = z[j + 1][i] + (z[j + 1][i + 1] - z[j + 1][i]) * u;
  return a + (b - a) * v - alt0;
}

// ---------------------------------------------------------------- overlays (independent of GLB)
function buildOverlays() {
  // --- synthetic gas network vector overlay (pipes as glowing lines + meter/valve/tee anchors)
  const els = state.city.network.elements || [];
  const segPos = [];
  els.forEach((el) => {
    const gm = el.geometry; if (!gm) return;
    if (gm.kind === 'polyline') {
      for (let i = 0; i < gm.coords.length - 1; i++) {
        const a = P(gm.coords[i][0], gm.coords[i][1], gm.coords[i][2]);
        const b = P(gm.coords[i + 1][0], gm.coords[i + 1][1], gm.coords[i + 1][2]);
        segPos.push(a.x, a.y, a.z, b.x, b.y, b.z);
      }
    }
  });
  const lgeo = new THREE.BufferGeometry();
  lgeo.setAttribute('position', new THREE.Float32BufferAttribute(segPos, 3));
  g.synth.add(new THREE.LineSegments(lgeo, new THREE.LineBasicMaterial({ color: 0xffc233, transparent: true, opacity: 0.9, depthWrite: false })));
  const mkMat = { meter: new THREE.MeshBasicMaterial({ color: 0xffd257 }), valve: new THREE.MeshBasicMaterial({ color: 0xff4d4f }), tee: new THREE.MeshBasicMaterial({ color: 0xffe28a }), riser: null };
  const mkGeo = new THREE.SphereGeometry(1, 10, 8);
  els.forEach((el) => {
    if (!['meter', 'valve', 'tee'].includes(el.type)) return;
    const gm = el.geometry; if (!gm || !gm.coords || !gm.coords[0]) return;
    const c = gm.coords[0];
    const mesh = new THREE.Mesh(mkGeo, mkMat[el.type]);
    const r = el.type === 'meter' ? 0.42 : (el.type === 'valve' ? 0.34 : 0.3);
    mesh.position.copy(P(c[0], c[1], c[2]));
    mesh.scale.setScalar(r);
    g.synth.add(mesh);
  });

  // --- GRDF public reference network: thin lines draped on terrain + GLB tube
  const gp = [];
  (state.city.grdf || []).forEach((seg) => {
    const cs = seg.coords;
    for (let i = 0; i < cs.length - 1; i++) {
      const a = cs[i], b = cs[i + 1];
      const az = terrainZ(a[0], a[1]) + 0.35, bz = terrainZ(b[0], b[1]) + 0.35;
      const pa = P(a[0], a[1], az), pb = P(b[0], b[1], bz);
      gp.push(pa.x, pa.y, pa.z, pb.x, pb.y, pb.z);
    }
  });
  const ggeo = new THREE.BufferGeometry();
  ggeo.setAttribute('position', new THREE.Float32BufferAttribute(gp, 3));
  g.grdf.add(new THREE.LineSegments(ggeo, new THREE.LineBasicMaterial({ color: 0xff8a3d, transparent: true, opacity: 0.78, depthWrite: false })));

  // --- residential building labels
  state.city.buildings.forEach((b) => {
    if (!b.is_residential || !b.inside) return;
    const spr = makeLabelSprite(b.id + ' · ' + b.height_m.toFixed(1) + ' m', '#eaf4ff');
    spr.position.copy(P(b.centroid[0], b.centroid[1], b.z_top_local + 5.2));
    g.labels.add(spr);
    labelsByB.set(b.id, spr);
  });

  // --- tracer orb (simulated reading visual)
  tracerOrb = new THREE.Mesh(new THREE.SphereGeometry(1, 20, 14), new THREE.MeshBasicMaterial({ color: 0xff9a3d, transparent: true, opacity: 0.24, blending: THREE.AdditiveBlending, depthWrite: false }));
  tracerHalo = new THREE.Mesh(new THREE.SphereGeometry(1, 14, 10), new THREE.MeshBasicMaterial({ color: 0xffb347, wireframe: true, transparent: true, opacity: 0.28, depthWrite: false }));
  g.tracer.add(tracerOrb, tracerHalo);

  // --- candidate markers (discovered when frame time reaches t_first)
  const octGeo = new THREE.OctahedronGeometry(1.35, 0);
  state.candidates.forEach((c) => {
    const mat = new THREE.MeshBasicMaterial({ color: 0xff7b54, transparent: true, opacity: 0.25 });
    const mesh = new THREE.Mesh(octGeo, mat);
    mesh.position.copy(P(c.pos[0], c.pos[1], c.pos[2]));
    mesh.scale.setScalar(0.55);
    const lbl = makeLabelSprite(c.id + ' · ' + c.building_id, '#ffd6a8', 'rgba(34,14,10,0.8)');
    lbl.position.copy(mesh.position).add(new THREE.Vector3(0, 3.6, 0));
    lbl.scale.multiplyScalar(0.64);
    lbl.visible = false;
    mesh.userData.label = lbl;
    mesh.userData.cand = c;
    g.cands.add(mesh, lbl);
    candMeshes[c.id] = mesh;
  });
}

function loadTruth() {
  if (state.truthLoaded) return;
  state.truthLoaded = true;
  fetch('/api/truth/' + MISSION_ID)
    .then((r) => { if (!r.ok) throw new Error('GET /api/truth ' + r.status); return r.json(); })
    .then((js) => {
      const srcs = (js.truth && js.truth.sources) || [];
      srcs.forEach((s) => {
        const pos = P(s.pos[0], s.pos[1], s.pos[2]);
        const ball = new THREE.Mesh(new THREE.SphereGeometry(3.0, 18, 12), new THREE.MeshBasicMaterial({ color: 0xff4d4f }));
        ball.position.copy(pos); g.truth.add(ball);
        const halo = new THREE.Mesh(new THREE.SphereGeometry(5.2, 16, 10), new THREE.MeshBasicMaterial({ color: 0xff4d4f, wireframe: true, transparent: true, opacity: 0.6 }));
        halo.position.copy(pos); g.truth.add(halo); truthHalos.push(halo);
        const ring = new THREE.Mesh(new THREE.TorusGeometry(7.0, 0.22, 6, 36), new THREE.MeshBasicMaterial({ color: 0xff7777, transparent: true, opacity: 0.9 }));
        ring.rotation.x = Math.PI / 2; ring.position.copy(pos); ring.position.y = 0.4; g.truth.add(ring);
        const lbl = makeLabelSprite(s.id + ' 仿真真值 · ' + s.building_id, '#ffb3b3', 'rgba(40,8,8,0.85)');
        lbl.position.copy(pos).add(new THREE.Vector3(0, 8.6, 0)); lbl.scale.multiplyScalar(0.95);
        g.truth.add(lbl);
      });
      g.truth.visible = !!state.layers.truth;
    })
    .catch((e) => { errors.push('truth: ' + String(e)); state.truthLoaded = false; });
}

// ---------------------------------------------------------------- drone model
function buildDrone() {
  const body = new THREE.Group();
  const mBody = new THREE.MeshStandardMaterial({ color: 0x33455c, metalness: 0.35, roughness: 0.45 });
  const mDark = new THREE.MeshStandardMaterial({ color: 0x161f2c, roughness: 0.6 });
  const mAccent = new THREE.MeshStandardMaterial({ color: 0x5de7d3, emissive: 0x2a8f82, emissiveIntensity: 0.9, roughness: 0.4 });
  const fus = new THREE.Mesh(new THREE.BoxGeometry(1.9, 0.55, 2.3), mBody); body.add(fus);
  const nose = new THREE.Mesh(new THREE.BoxGeometry(0.9, 0.3, 0.8), mAccent); nose.position.set(0, 0.38, -0.95); body.add(nose);
  const canopy = new THREE.Mesh(new THREE.SphereGeometry(0.55, 12, 8), new THREE.MeshStandardMaterial({ color: 0x0e2238, roughness: 0.15, metalness: 0.3 }));
  canopy.scale.set(1, 0.5, 1.2); canopy.position.set(0, 0.42, 0.1); body.add(canopy);
  const beacon = new THREE.Mesh(new THREE.SphereGeometry(0.17, 8, 6), new THREE.MeshBasicMaterial({ color: 0xff5b5b })); beacon.position.set(0, 0.76, 0.9); body.add(beacon);
  const rotorGeo = new THREE.CylinderGeometry(0.85, 0.85, 0.04, 18);
  const rotorMat = new THREE.MeshBasicMaterial({ color: 0xbfe9ff, transparent: true, opacity: 0.32, depthWrite: false });
  const hubGeo = new THREE.CylinderGeometry(0.16, 0.2, 0.22, 10);
  const armGeo = new THREE.BoxGeometry(0.16, 0.12, 1.55);
  [[1, 1], [1, -1], [-1, 1], [-1, -1]].forEach(([sx, sz]) => {
    const arm = new THREE.Mesh(armGeo, mDark);
    arm.position.set(sx * 0.58, 0.05, sz * 0.58);
    arm.rotation.y = Math.atan2(sx, sz);
    body.add(arm);
    const hub = new THREE.Mesh(hubGeo, mDark); hub.position.set(sx * 1.05, 0.14, sz * 1.05); body.add(hub);
    const rotor = new THREE.Mesh(rotorGeo, rotorMat); rotor.position.set(sx * 1.05, 0.28, sz * 1.05); rotor.userData.dir = sx * sz;
    body.add(rotor); rotors.push(rotor);
  });
  const scan = new THREE.Mesh(new THREE.ConeGeometry(2.4, 6.0, 18, 1, true), new THREE.MeshBasicMaterial({ color: 0x5de7d3, transparent: true, opacity: 0.07, side: THREE.DoubleSide, depthWrite: false }));
  scan.position.set(0, -3.1, 0); body.add(scan);
  body.scale.setScalar(1.5);
  g.drone.add(body);
  g.trail.add(g.drone);
  g.drone.position.set(0, 30, 0);
}

// ---------------------------------------------------------------- frame buffers
function prepFrames() {
  const fr = state.localFrames, n = fr.length, T = state.totals;
  // trail
  trailPos = new Float32Array(Math.max(1, n) * 3);
  trailGeo = new THREE.BufferGeometry();
  const tAttr = new THREE.BufferAttribute(trailPos, 3); tAttr.setUsage(THREE.DynamicDrawUsage);
  trailGeo.setAttribute('position', tAttr);
  trailGeo.setDrawRange(0, 0);
  trailLine = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0x5de7d3, transparent: true, opacity: 0.95 }));
  trailLine.frustumCulled = false;
  g.trail.add(trailLine);

  // cloud
  cloudPos = new Float32Array(Math.max(1, T.pts) * 3);
  cloudCol = new Float32Array(Math.max(1, T.pts) * 3);
  cloudGeo = new THREE.BufferGeometry();
  const pAttr = new THREE.BufferAttribute(cloudPos, 3); pAttr.setUsage(THREE.DynamicDrawUsage);
  const cAttr = new THREE.BufferAttribute(cloudCol, 3); cAttr.setUsage(THREE.DynamicDrawUsage);
  cloudGeo.setAttribute('position', pAttr);
  cloudGeo.setAttribute('color', cAttr);
  cloudGeo.setDrawRange(0, 0);
  cloudPoints = new THREE.Points(cloudGeo, new THREE.PointsMaterial({ size: 0.78, vertexColors: true, sizeAttenuation: true, transparent: true, opacity: 0.95, depthWrite: false }));
  cloudPoints.frustumCulled = false;
  g.points.add(cloudPoints);
  cloudN = 0;

  // reconstructed facade tube (thick 3D trail; the 1px line stays for exact frame head)
  {
    const pts = [];
    const stride = Math.max(1, Math.ceil(n / 900));
    for (let i = 0; i < n; i += stride) { const f = fr[i]; if (f) pts.push(P(f.p[0], f.p[1], f.p[2])); }
    const last = fr[n - 1]; if (last) pts.push(P(last.p[0], last.p[1], last.p[2]));
    const curve = new THREE.CatmullRomCurve3(pts, false, 'centripetal', 0.5);
    trailTubeSegs = Math.max(32, Math.min(1400, pts.length * 2));
    const tubeGeo = new THREE.TubeGeometry(curve, trailTubeSegs, 0.36, 5, false);
    tubeGeo.setDrawRange(0, 0);
    trailTube = new THREE.Mesh(tubeGeo, new THREE.MeshBasicMaterial({ color: 0x45e0cc, transparent: true, opacity: 0.9 }));
    trailTube.frustumCulled = false;
    g.trail.add(trailTube);
  }

  // quads
  quadList = [];
  fr.forEach((f) => { if (f.quads) f.quads.forEach((q) => quadList.push(q)); });
  const qPos = new Float32Array(Math.max(1, quadList.length) * 18);
  const bmap = bById;
  quadList.forEach((q, qi) => {
    const b = bmap[q[0]]; if (!b) return;
    const ring = ccwRing(b.ring); const nR = ring.length;
    const edge = q[1] % nR;
    const A = ring[edge], B = ring[(edge + 1) % nR];
    const dx = B[0] - A[0], dy = B[1] - A[1];
    const L = Math.hypot(dx, dy) || 1;
    const ux = dx / L, uy = dy / L;
    const nx = uy, ny = -ux; // outward normal for CCW ring
    const off = 0.09;
    const pt = (u, z) => [A[0] + ux * u + nx * off, A[1] + uy * u + ny * off, z];
    const c00 = pt(q[2], q[4]), c10 = pt(q[3], q[4]), c11 = pt(q[3], q[5]), c01 = pt(q[2], q[5]);
    [c00, c10, c11, c00, c11, c01].forEach((c, k) => {
      qPos[qi * 18 + k * 3] = c[0]; qPos[qi * 18 + k * 3 + 1] = c[2]; qPos[qi * 18 + k * 3 + 2] = -c[1];
    });
  });
  quadGeo = new THREE.BufferGeometry();
  quadGeo.setAttribute('position', new THREE.BufferAttribute(qPos, 3));
  quadGeo.setDrawRange(0, 0);
  quadMesh = new THREE.Mesh(quadGeo, new THREE.MeshBasicMaterial({ color: 0x5de7d3, transparent: true, opacity: 0.34, side: THREE.DoubleSide, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }));
  quadMesh.frustumCulled = false;
  g.quads.add(quadMesh);
}

function writeTrailPoint(i, f) {
  if (!f || i < 0 || i * 3 + 2 >= trailPos.length) return;
  trailPos[i * 3] = f.p[0]; trailPos[i * 3 + 1] = f.p[2]; trailPos[i * 3 + 2] = -f.p[1];
  trailGeo.attributes.position.needsUpdate = true;
  trailGeo.setDrawRange(0, i + 1);
}

function writePointsRange(fromFrames, toFrame) {
  // append points of frames [fromFrames..toFrame] at cloudN (used only when appending forward)
  const col = { 0: [0.55, 0.56, 0.58], 1: [0.86, 0.88, 0.92], 2: [1.0, 0.72, 0.1] };
  for (let i = fromFrames; i <= toFrame; i++) {
    const f = state.frames[i]; if (!f || !f.pts) continue;
    for (const pt of f.pts) {
      if (cloudN * 3 + 2 >= cloudPos.length) return;
      cloudPos[cloudN * 3] = pt[0]; cloudPos[cloudN * 3 + 1] = pt[2]; cloudPos[cloudN * 3 + 2] = -pt[1];
      const c = col[pt[3]] || col[1];
      cloudCol[cloudN * 3] = c[0]; cloudCol[cloudN * 3 + 1] = c[1]; cloudCol[cloudN * 3 + 2] = c[2];
      cloudN++;
    }
  }
  cloudGeo.attributes.position.needsUpdate = true;
  cloudGeo.attributes.color.needsUpdate = true;
  cloudGeo.setDrawRange(0, cloudN);
}

function rebuildPoints(toIdx) {
  cloudN = 0;
  writePointsRange(0, toIdx);
}

function resetDynamic() {
  cloudN = 0;
  cloudGeo.setDrawRange(0, 0);
  trailGeo.setDrawRange(0, 0);
  if (trailTube) trailTube.geometry.setDrawRange(0, 0);
  if (quadMesh) quadGeo.setDrawRange(0, 0);
}

// ---------------------------------------------------------------- views / camera
function pointInRing(x, y, ring) {
  let inside = false; const n = ring.length;
  for (let i = 0, j = n - 1; i < n; j = i++) {
    const xi = ring[i][0], yi = ring[i][1], xj = ring[j][0], yj = ring[j][1];
    if (((yi > y) !== (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) inside = !inside;
  }
  return inside;
}

function posInsideBuilding(v) {
  if (!state.city || !state.layers.buildings) return false;
  const x = v.x, y = -v.z, z = v.y;
  for (const b of state.city.buildings) {
    if (!bldMatch(b.id)) continue;
    if (z > b.z_top_local + 3.0 || z < b.z_base_local - 1.0) continue;
    if (x < b.bbox[0] - 1 || x > b.bbox[2] + 1 || y < b.bbox[1] - 1 || y > b.bbox[3] + 1) continue;
    if (pointInRing(x, y, b.ring)) return true;
  }
  return false;
}

function followPosition() {
  const p = g.drone.position;
  const dirs = [[22, 26], [-24, 26], [26, -22], [-26, -22], [32, 2], [-32, 2], [2, 32], [2, -32]];
  const heights = [9, 15, 22, 32, 44, 58];
  for (const h of heights) {
    for (const [ox, oz] of dirs) {
      const c = p.clone().add(new THREE.Vector3(ox, h, oz));
      if (posInsideBuilding(c)) continue;
      let clear = true;
      for (let k = 1; k <= 7; k++) {
        if (posInsideBuilding(p.clone().lerp(c, k / 8))) { clear = false; break; }
      }
      if (clear) return c;
    }
  }
  return p.clone().add(new THREE.Vector3(0, 64, 0));
}

function facadeCam() {
  const meter = (state.city.network.elements || []).find((e) => e.type === 'meter' && e.building_id === 'B07');
  const b = bById['B07'];
  if (!meter || !b) return { pos: [90, 24, -34], target: [96, 2, -60] };
  const [mx, my, mz] = meter.geometry.coords[0];
  const e = nearestOutward(b, mx, my);
  const nx = e.nx, ny = e.ny;
  const dist = 24;
  const camLocal = [mx + nx * dist, my + ny * dist, mz + 7.5];
  const tgtLocal = [mx + nx * 0.5, my + ny * 0.5, mz + 2.2];
  return { pos: [P(camLocal[0], camLocal[1], camLocal[2]).x, P(camLocal[0], camLocal[1], camLocal[2]).y, P(camLocal[0], camLocal[1], camLocal[2]).z], target: [tgtLocal[0], tgtLocal[2], -tgtLocal[1]] };
}

function setView(name) {
  const d = VIEW_DEFS[name]; if (!d) return;
  state.view = name;
  document.querySelectorAll('#viewBtns button').forEach((b) => b.classList.toggle('on', b.dataset.view === name));
  if (d.follow) {
    controls.enabled = false;
    const p = g.drone.position;
    camera.position.copy(followPosition());
    controls.target.copy(p);
    camera.lookAt(p);
    return;
  }
  controls.enabled = true;
  let pos = d.pos, target = d.target;
  if (d.facade) { const fc = facadeCam(); pos = fc.pos; target = fc.target; }
  camera.position.set(pos[0], pos[1], pos[2]);
  controls.target.set(target[0], target[1], target[2]);
  controls.update();
}

// ---------------------------------------------------------------- frame application
function applyFrame(idx, force) {
  const n = state.frames.length;
  if (!n) return;
  idx = clamp(Math.round(idx), 0, n - 1);
  const f = state.frames[idx];
  if (!f) return;
  const prev = state.idx;
  const same = (idx === prev) && !force;
  const forward = idx > prev;
  state.idx = idx;

  if (!same) {
    // drone pose
    g.drone.position.set(f.p[0], f.p[2], -f.p[1]);
    g.drone.rotation.y = THREE.MathUtils.degToRad(f.yaw) - Math.PI / 2;

    // trail (dense frames guaranteed)
    if (force || !forward || idx <= prev) {
      for (let i = 0; i <= idx; i++) {
        const fi = state.frames[i]; if (!fi) continue;
        trailPos[i * 3] = fi.p[0]; trailPos[i * 3 + 1] = fi.p[2]; trailPos[i * 3 + 2] = -fi.p[1];
      }
      trailGeo.attributes.position.needsUpdate = true;
      trailGeo.setDrawRange(0, idx + 1);
    } else {
      for (let i = prev + 1; i <= idx; i++) writeTrailPoint(i, state.frames[i]);
    }

    // point cloud
    if (force || !forward || idx <= prev) rebuildPoints(idx);
    else writePointsRange(Math.max(0, prev + 1), idx);

    // reconstruction quads (prefix index equals cumulative quads in frame order)
    const qn = state.totals.prefixQuads[idx] || 0;
    quadGeo.setDrawRange(0, Math.min(qn, quadList.length) * 6);

    // thick trail tube (sampled every stride frames; revealed proportionally to progress)
    if (trailTube) {
      const frac = n > 1 ? idx / (n - 1) : 1;
      trailTube.geometry.setDrawRange(0, Math.floor(frac * trailTubeSegs) * 5 * 6);
    }
  }

  // tracer orb
  const tv = f.tracer;
  const over = tv >= TRACER_THRESHOLD;
  const colA = new THREE.Color(0xffb347), colB = new THREE.Color(0xff3b30);
  const mix = clamp((tv - TRACER_THRESHOLD) / 0.9, 0, 1);
  tracerOrb.position.set(f.p[0], f.p[2], -f.p[1]);
  tracerHalo.position.copy(tracerOrb.position);
  const sOrb = 0.9 + tv * 1.7, sHalo = 1.3 + tv * 2.3;
  tracerOrb.scale.setScalar(sOrb);
  tracerHalo.scale.setScalar(sHalo);
  tracerOrb.material.color.copy(colA).lerp(colB, mix);
  tracerOrb.material.opacity = clamp(0.06 + tv * 0.16, 0.06, 0.32);
  tracerHalo.material.color.copy(tracerOrb.material.color);
  tracerHalo.material.opacity = clamp(0.12 + tv * 0.12, 0.12, 0.3);

  // candidates
  state.candidates.forEach((c) => {
    const disc = f.t >= c.t_first - 1e-6;
    const mk = candMeshes[c.id];
    if (mk) {
      mk.scale.setScalar(disc ? 1.0 : 0.55);
      mk.material.opacity = disc ? 1.0 : 0.22;
      if (mk.userData.label) mk.userData.label.visible = disc;
    }
    const el = candEls[c.id];
    if (el) el.classList.toggle('on', f.t >= c.t_first - 1e-6 && f.t <= c.t_last + 2.0);
  });

  // telemetry DOM
  $('tX').textContent = f.p[0].toFixed(1);
  $('tY').textContent = f.p[1].toFixed(1);
  $('tZ').textContent = f.p[2].toFixed(1);
  $('tAgl').textContent = f.agl.toFixed(1);
  $('tYaw').textContent = f.yaw.toFixed(0) + '°';
  $('tVel').textContent = Math.hypot(f.v[0], f.v[1]).toFixed(1);
  $('tHits').textContent = f.hits;
  $('tPts').textContent = state.totals.prefixPts[idx] || 0;

  // tracer card
  $('tracerVal').textContent = tv.toFixed(3);
  const st = $('tracerState');
  st.textContent = over ? '超阈值' : '低于阈值';
  st.className = over ? 'bad' : 'ok';
  updateSpark(idx);

  // coverage card
  $('covVal').textContent = (f.cov * 100).toFixed(1) + '%';
  $('covBar').style.width = (f.cov * 100).toFixed(1) + '%';
  $('covObs').textContent = f.obs;
  $('covTot').textContent = f.tot;
  const qc = state.totals.prefixQuads[idx] || 0;
  $('quadCnt').textContent = qc;
  const counts = {};
  for (let i = 0; i < Math.min(qc, quadList.length); i++) { const bid = quadList[i][0]; counts[bid] = (counts[bid] || 0) + 1; }
  let mx = 1; covOrder.forEach((id) => { if ((counts[id] || 0) > mx) mx = counts[id]; });
  covOrder.forEach((id) => {
    const c = counts[id] || 0; const e = covEls[id];
    if (!e) return;
    e.bar.style.width = (c / mx * 100).toFixed(0) + '%';
    e.em.textContent = c;
  });

  // export links
  $('exPly').href = '/api/export/ply?mid=' + MISSION_ID + '&frame=' + idx;
  $('exGeo').href = '/api/export/geojson?frame=' + idx + '&layer=all';
  $('exCsv').href = '/api/export/csv?mid=' + MISSION_ID + '&frame=' + idx;
  $('exNav').href = '/api/export/nav?mid=' + MISSION_ID;
  $('exMis').href = '/api/mission/' + MISSION_ID;

  // timeline DOM
  const slider = $('slider');
  slider.max = String(Math.max(0, n - 1)); slider.value = String(idx);
  $('timeLabel').textContent = 't = ' + f.t.toFixed(1) + ' s';
  const tt = Math.floor(f.t); const hh = Math.floor(tt / 3600), mm = Math.floor((tt % 3600) / 60), ss = tt % 60;
  const p2 = (v) => String(v).padStart(2, '0');
  $('clockT').textContent = 'T+' + p2(hh) + ':' + p2(mm) + ':' + p2(ss);
  $('frameChip').textContent = 'FRAME ' + (idx + 1) + ' / ' + n;
  document.body.dataset.frame = String(idx);

  if (state.view === 'follow') {
    const p = g.drone.position;
    camera.position.copy(followPosition());
    controls.target.copy(p);
    camera.lookAt(p);
  }
}

function valY(v) { return 58 - clamp(v / SPARK_MAX, 0, 1) * 52; }

function updateSpark(idx) {
  const f = state.frames[idx]; if (!f) return;
  const t = f.t; const dt = state.meta.dt || 0.2;
  const step = Math.max(1, Math.round(1 / dt));
  const startIdx = Math.max(0, idx - Math.round(300 / dt));
  let pts = [];
  let lastI = -1;
  for (let i = startIdx; i <= idx; i += step) {
    const q = state.frames[i]; if (!q) continue;
    const x = clamp(300 - (t - q.t), 0, 300);
    pts.push(x.toFixed(1) + ',' + valY(q.tracer).toFixed(1));
    lastI = i;
  }
  if (lastI !== idx) pts.push('300.0,' + valY(f.tracer).toFixed(1));
  $('sparkLine').setAttribute('points', pts.join(' '));
  $('sparkDot').setAttribute('cx', '300');
  $('sparkDot').setAttribute('cy', valY(f.tracer).toFixed(1));
}

// ---------------------------------------------------------------- local playback / seeking / events
function syncPlayUI() { $('playBtn').textContent = state.playing ? '⏸' : '▶'; $('playBtn').title = state.playing ? '暂停（空格）' : '播放（空格）'; }

function seekTime(t) {
  const dt = state.meta.dt || 0.2;
  const idx = clamp(Math.round(t / dt), 0, Math.max(0, state.frames.length - 1));
  state.acc = 0;
  applyFrame(idx, true);
}

function jumpEvent(dir) {
  const evs = state.events.filter((e) => e.type === 'candidate').sort((a, b) => a.t - b.t);
  if (!evs.length) return;
  const cur = state.frames[state.idx] ? state.frames[state.idx].t : 0;
  let target = null;
  if (dir > 0) target = evs.find((e) => e.t > cur + 0.05) || evs[0];
  else { const prev = evs.filter((e) => e.t < cur - 0.05); target = prev.length ? prev[prev.length - 1] : evs[evs.length - 1]; }
  if (state.mode === 'local') { state.playing = false; syncPlayUI(); }
  if (target.candidate && state.candidates.some((c) => c.id === target.candidate)) {
    const c = state.candidates.find((x) => x.id === target.candidate);
    if (c) selectBuilding(c.building_id);
  }
  seekTime(target.t);
}

function togglePlay() {
  if (state.mode !== 'local') {
    // switch to local playback continuing from the current frame
    const cur = state.idx;
    setMode('local', cur);
    state.playing = true;
  } else {
    if (!state.playing && state.idx >= state.frames.length - 1) { state.idx = 0; applyFrame(0, true); }
    state.playing = !state.playing;
  }
  state.acc = 0;
  syncPlayUI();
}

function tickPlayback(dt) {
  if (!state.playing || state.mode !== 'local') return;
  state.acc += dt * state.speed;
  const step = state.meta.dt || 0.2;
  let target = state.idx;
  while (state.acc >= step && target < state.frames.length - 1) { state.acc -= step; target++; }
  if (target !== state.idx) applyFrame(target);
  if (state.idx >= state.frames.length - 1) { state.playing = false; state.acc = 0; syncPlayUI(); }
}

function setSpeed(v) {
  state.speed = Math.max(0.25, v || 1);
  $('speedSel').value = String(state.speed);
  if (state.mode !== 'local') {
    // restart stream at the new pacing from the next frame
    const after = Math.max(0, state.ws.lastIdx + 1);
    closeWS();
    openWS(state.mode, after);
  }
  updateStreamUI();
}

// ---------------------------------------------------------------- WebSocket stream (live / replay / resume)
function wsUrl(mode, speed, after) {
  const proto = location.protocol === 'https:' ? 'wss' : 'ws';
  return proto + '://' + location.host + '/ws/stream?mode=' + encodeURIComponent(mode) + '&mission=' + encodeURIComponent(MISSION_ID) + '&speed=' + speed + '&after=' + after;
}

function setStreamStatus(text, cls) {
  const el = $('wsStatus'); el.textContent = text; el.className = cls || '';
}

function updateStreamUI() {
  $('wsFrames').textContent = state.ws.received;
  $('wsRetry').textContent = state.ws.retries;
  $('wsAfter').textContent = state.ws.after;
  $('wsChip').textContent = state.mode === 'local' ? '本地回放' : (state.mode === 'live' ? 'WS 模拟实时流' : 'WS 回放流');
  $('mLocal').classList.toggle('on', state.mode === 'local');
  $('mLive').classList.toggle('on', state.mode === 'live');
  $('mReplay').classList.toggle('on', state.mode === 'replay');
  const tag = state.mode === 'local'
    ? '本地回放 · 浏览器内帧推进 · ' + state.speed + '×'
    : (state.mode === 'live' ? 'WS 模拟实时流 · mode=live' : 'WS 回放流 · mode=replay') + ' · ' + state.speed + '×';
  $('modeTag').textContent = tag;
  document.body.dataset.mode = state.mode;
  document.body.dataset.wsFrames = String(state.ws.received);
  document.body.dataset.wsRetries = String(state.ws.retries);
  document.body.dataset.wsAfter = String(state.ws.after);
  document.body.dataset.wsLastIdx = String(state.ws.lastIdx);
}

function closeWS() {
  state.ws.gen++;
  clearTimeout(state.ws.timer); state.ws.timer = null;
  if (state.ws.sock) {
    const s = state.ws.sock; state.ws.sock = null;
    try { s.onclose = null; s.onmessage = null; s.onerror = null; s.close(); } catch (e) { /* ignore */ }
  }
}

function onStreamFrame(fr) {
  const i = fr.i | 0;
  while (state.frames.length <= i) state.frames.push(null);
  state.frames[i] = fr;
  if (i > state.ws.lastIdx) state.ws.lastIdx = i;
  state.ws.received++;
  updateStreamUI();
  applyFrame(i);
}

function onStreamEnd(msg) {
  state.ws.ended = true;
  state.playing = false; syncPlayUI();
  setStreamStatus('流结束 · 已接收 ' + state.ws.received + ' 帧', 'ok');
  updateStreamUI();
  const sock = state.ws.sock;
  closeWS();
  if (sock) { try { sock.close(); } catch (e) { /* ignore */ } }
}

function onStreamClose() {
  state.ws.sock = null;
  if (state.mode === 'local') return;
  if (state.ws.ended) return;
  state.ws.retries++;
  const after = Math.max(0, state.ws.lastIdx + 1);
  state.ws.after = after;
  setStreamStatus('连接断开 · 1.2 s 后以 after=' + after + ' 续传 …', 'err');
  updateStreamUI();
  const mode = state.mode;
  state.ws.timer = setTimeout(() => {
    if (state.mode === mode && state.mode !== 'local') openWS(mode, after);
  }, 1200);
}

function openWS(mode, after) {
  closeWS();
  const gen = state.ws.gen;
  let sock;
  try { sock = new WebSocket(wsUrl(mode, state.speed, after)); }
  catch (e) { errors.push('ws: ' + String(e)); onStreamClose(); return; }
  state.ws.sock = sock;
  state.ws.mode = mode;
  state.ws.after = after;
  state.ws.ended = false;
  setStreamStatus('连接中 · after=' + after + ' …', '');
  updateStreamUI();
  sock.onopen = () => { if (gen !== state.ws.gen) return; setStreamStatus('已连接 · 等待数据 …', 'ok'); };
  sock.onmessage = (ev) => {
    if (gen !== state.ws.gen) return;
    let msg; try { msg = JSON.parse(ev.data); } catch (e) { return; }
    if (msg.type === 'meta') {
      state.ws.after = (typeof msg.after === 'number') ? msg.after : after;
      setStreamStatus('已连接 · ' + (mode === 'live' ? '模拟实时流' : 'WS 回放流'), 'ok');
      updateStreamUI();
    } else if (msg.type === 'frame') {
      onStreamFrame(msg);
    } else if (msg.type === 'end') {
      onStreamEnd(msg);
    }
  };
  sock.onerror = () => { if (gen !== state.ws.gen) return; setStreamStatus('WebSocket 错误（等待重连）', 'err'); };
  sock.onclose = () => { if (gen !== state.ws.gen) return; onStreamClose(); };
}

function setMode(mode, keepIdx) {
  const prevMode = state.mode;
  closeWS();
  clearTimeout(state.ws.timer); state.ws.timer = null;
  state.playing = false; state.acc = 0;
  if (mode === 'local') {
    state.mode = 'local';
    const hadStream = prevMode !== 'local';
    state.frames = state.localFrames;
    if (hadStream) {
      state.idx = clamp(typeof keepIdx === 'number' ? keepIdx : state.idx, 0, Math.max(0, state.frames.length - 1));
      setStreamStatus('未连接（本地回放）', '');
      applyFrame(state.idx, true);
    } else {
      setStreamStatus('未连接（本地回放）', '');
    }
    syncPlayUI(); updateStreamUI();
    return;
  }
  // WS modes: reset stream state, frames arrive from after=0
  state.mode = mode;
  state.frames = [];
  state.idx = 0;
  state.ws.lastIdx = -1; state.ws.received = 0; state.ws.retries = 0; state.ws.after = 0; state.ws.ended = false;
  resetDynamic();
  $('slider').max = '0'; $('slider').value = '0';
  $('timeLabel').textContent = 't = — s';
  $('frameChip').textContent = 'FRAME 0 / 0';
  $('clockT').textContent = 'T+00:00:00';
  document.body.dataset.frame = '0';
  syncPlayUI();
  openWS(mode, 0);
}

// ---------------------------------------------------------------- compass / scale bar
function updateCompassScale() {
  const dir = new THREE.Vector3();
  camera.getWorldDirection(dir);
  const heading = Math.atan2(dir.x, -dir.z) * 180 / Math.PI;
  const needle = $('compassNeedle');
  if (needle) needle.setAttribute('transform', 'rotate(' + (-heading).toFixed(1) + ' 32 32)');
  const rect = canvas.getBoundingClientRect();
  const w = rect.width, h = rect.height;
  if (!w || !h) return;
  const t = controls.target;
  const right = new THREE.Vector3().setFromMatrixColumn(camera.matrixWorld, 0).normalize();
  const p0 = t.clone(), p1 = t.clone().addScaledVector(right, 10);
  const a = p0.project(camera), b = p1.project(camera);
  const pxPerM = Math.abs(b.x - a.x) * w / 2 / 10;
  if (!(pxPerM > 0.005)) return;
  const nice = [1, 2, 5, 10, 20, 50, 100, 200, 500];
  let pick = nice[0];
  nice.forEach((n) => { if (n * pxPerM <= 132) pick = n; });
  const width = clamp(pick * pxPerM, 16, 150);
  $('scaleTxt').textContent = pick + ' m';
  const bar = document.querySelector('#scalebar i');
  if (bar) bar.style.width = width.toFixed(1) + 'px';
}

// ---------------------------------------------------------------- picking (click / hover)
const raycaster = new THREE.Raycaster();
const ndc = new THREE.Vector2();
let down = { x: 0, y: 0, t: 0 };

function isShown(obj) {
  let o = obj;
  while (o) { if (o.visible === false) return false; o = o.parent; }
  return true;
}
function pickAt(clientX, clientY) {
  const rect = canvas.getBoundingClientRect();
  if (!rect.width || !rect.height) return null;
  ndc.x = ((clientX - rect.left) / rect.width) * 2 - 1;
  ndc.y = -((clientY - rect.top) / rect.height) * 2 + 1;
  raycaster.setFromCamera(ndc, camera);
  const hits = raycaster.intersectObjects(pickables, false);
  for (const h of hits) {
    if (!isShown(h.object)) continue;
    const bid = h.object.userData.building;
    if (bid) return { id: bid, point: h.point };
  }
  return null;
}

function distanceScale() {
  // ground distance from camera to the picked/hovered point (for pickInfo)
  return '';
}

function bindPointer() {
  canvas.addEventListener('pointerdown', (e) => { down = { x: e.clientX, y: e.clientY, t: performance.now() }; });
  canvas.addEventListener('pointerup', (e) => {
    const moved = Math.hypot(e.clientX - down.x, e.clientY - down.y);
    if (moved > 5 || performance.now() - down.t > 600) return;
    const hit = pickAt(e.clientX, e.clientY);
    if (hit) selectBuilding(hit.id); else deselectBuilding();
  });
  canvas.addEventListener('pointermove', (e) => {
    const now = performance.now();
    if (now - state.lastHover < 90) return;
    state.lastHover = now;
    const hit = pickAt(e.clientX, e.clientY);
    const info = $('pickInfo');
    if (hit) {
      const b = bById[hit.id];
      canvas.style.cursor = 'pointer';
      info.textContent = hit.id + ' · ' + cnUsage(b.usage) + ' · 高 ' + b.height_m + ' m' + (b.is_residential ? ' · 住宅' : '') + '（点击查看）';
      info.classList.remove('hidden');
    } else {
      canvas.style.cursor = '';
      info.classList.add('hidden');
    }
  });
  canvas.addEventListener('pointerleave', () => { $('pickInfo').classList.add('hidden'); });
  window.addEventListener('keydown', (e) => {
    const tag = (e.target && e.target.tagName) || '';
    if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
    if (e.code === 'Space') { e.preventDefault(); togglePlay(); }
    else if (e.code === 'ArrowRight') { e.preventDefault(); if (state.idx < state.frames.length - 1) { if (state.mode === 'local') { state.playing = false; syncPlayUI(); } applyFrame(state.idx + (e.shiftKey ? 10 : 1), true); } }
    else if (e.code === 'ArrowLeft') { e.preventDefault(); if (state.idx > 0) { if (state.mode === 'local') { state.playing = false; syncPlayUI(); } applyFrame(state.idx - (e.shiftKey ? 10 : 1), true); } }
  });
}

// ---------------------------------------------------------------- resize / loop
function resize() {
  const w = canvas.clientWidth || window.innerWidth;
  const h = canvas.clientHeight || window.innerHeight;
  if (!w || !h) return;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}

let lastNow = performance.now();
let spin = 0;
let frameCount = 0;

function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min(0.12, Math.max(0, (now - lastNow) / 1000));
  lastNow = now;
  tickPlayback(dt);
  spin += dt * 34;
  for (const r of rotors) r.rotation.y = spin * (r.userData.dir || 1) + (r.userData.dir || 1) * 0.3;
  if (state.layers.candidates) Object.values(candMeshes).forEach((m) => { m.rotation.y += dt * 0.9; });
  if (state.layers.truth) truthHalos.forEach((h) => { h.scale.setScalar(1 + 0.12 * Math.sin(now / 240)); });
  if (state.view === 'follow' && state.frames.length) {
    const p = g.drone.position;
    camera.position.copy(followPosition());
    controls.target.copy(p);
    camera.lookAt(p);
  } else {
    controls.update();
  }
  renderer.render(scene, camera);
  updateCompassScale();
  frameCount++;
  document.body.dataset.frames = String(frameCount);
}

// ---------------------------------------------------------------- init
function buildMetaDerived() {
  const fr = state.localFrames, n = fr.length;
  const prefixPts = new Int32Array(n), prefixQuads = new Int32Array(n);
  let c = 0, q = 0;
  for (let i = 0; i < n; i++) {
    const f = fr[i];
    if (f.pts) c += f.pts.length;
    if (f.quads) q += f.quads.length;
    prefixPts[i] = c; prefixQuads[i] = q;
  }
  state.totals = { pts: c, quads: q, prefixPts, prefixQuads };
}

async function init() {
  try {
    setLoading('正在读取街区与任务数据 …');
    const [cityRes, missionRes] = await Promise.all([fetch('/api/city'), fetch('/api/mission/' + MISSION_ID)]);
    if (!cityRes.ok) throw new Error('GET /api/city → HTTP ' + cityRes.status);
    if (!missionRes.ok) throw new Error('GET /api/mission → HTTP ' + missionRes.status);
    state.city = await cityRes.json();
    const mj = await missionRes.json();
    state.meta = mj.meta;
    state.localFrames = mj.frames;
    state.frames = state.localFrames;
    state.events = (mj.meta && mj.meta.events) || [];
    state.candidates = (mj.meta && mj.meta.candidates_final) || [];
    buildMetaDerived();

    setLoading('正在构建界面与图层 …');
    buildLayerUI();
    buildBuildingUI();
    buildCandidatesUI();
    buildViewButtons();
    buildTimeline();
    buildCovBars();
    buildDrone();
    bindPointer();

    setLoading('正在加载城市模型 City.glb …');
    await loadGLB();

    setLoading('正在准备模拟巡检帧与点云缓冲 …');
    prepFrames();
    buildOverlays();
    resize();

    applyLayers();
    setView('overview');
    applyFrame(0, true);
    setMode('local');
    setStreamStatus('未连接（本地回放）', '');
    updateStreamUI();
    syncPlayUI();

    state.ready = true;
    window.__twin.ready = true;
    document.body.dataset.ready = '1';
    $('loading').classList.add('hidden');
    requestAnimationFrame((t) => { lastNow = t; animate(t); });
  } catch (e) {
    state.error = String((e && e.stack) || e);
    errors.push(state.error);
    window.__twin.error = state.error;
    setLoading('加载失败：' + ((e && e.message) || e));
    document.body.dataset.ready = 'error';
    console.error(e);
  }
}

// ---------------------------------------------------------------- debug / automation hooks
window.__twin = {
  state, errors, ready: false, error: null,
  setFrame(n) { state.playing = false; syncPlayUI(); applyFrame(n, true); return state.idx; },
  seekTime(t) { if (state.mode === 'local') { state.playing = false; syncPlayUI(); } seekTime(t); return state.idx; },
  play() { if (state.mode !== 'local') setMode('local'); state.playing = true; state.acc = 0; syncPlayUI(); },
  pause() { state.playing = false; syncPlayUI(); },
  setSpeed(v) { setSpeed(v); },
  setMode(m) { setMode(m); },
  setLayer(k, v) { state.layers[k] = !!v; if (k === 'truth' && v) loadTruth(); applyLayers(); return state.layers[k]; },
  setUsage(u) { setUsage(u); },
  selectBuilding(id) { selectBuilding(id); },
  deselect() { deselectBuilding(); },
  setView(n) { setView(n); },
  disconnect() { if (state.ws.sock) { try { state.ws.sock.close(); } catch (e) { /* ignore */ } } },
  nodeVisible(id) { return !!(glbNodes[id] && glbNodes[id].visible); },
  selChildren() { return g.sel.children.length; },
  truthChildren() { return g.truth.children.length; },
  wsFramesNow() { return state.ws.received; },
  info() {
    return {
      ready: state.ready, error: state.error, errors: errors.slice(),
      idx: state.idx, t: state.frames[state.idx] ? state.frames[state.idx].t : null,
      mode: state.mode, playing: state.playing, speed: state.speed, view: state.view,
      frames: state.frames.length, localFrames: state.localFrames.length, missionFrames: state.meta && state.meta.frames,
      totals: { pts: state.totals.pts, quads: state.totals.quads },
      ws: { lastIdx: state.ws.lastIdx, received: state.ws.received, retries: state.ws.retries, after: state.ws.after, ended: state.ws.ended, status: $('wsStatus').textContent },
      selected: state.selected, usage: state.usage, layers: Object.assign({}, state.layers),
      glbNodes: Object.keys(glbNodes), glbLoaded: state.glbLoaded, truthLoaded: state.truthLoaded,
      camera: camera.position.toArray().map((v) => +v.toFixed(2)), target: controls.target.toArray().map((v) => +v.toFixed(2)),
      dom: {
        frameChip: $('frameChip').textContent, timeLabel: $('timeLabel').textContent, clockT: $('clockT').textContent,
        tracerVal: $('tracerVal').textContent, tracerState: $('tracerState').textContent,
        covVal: $('covVal').textContent, quadCnt: $('quadCnt').textContent,
        exPly: $('exPly').getAttribute('href'), wsChip: $('wsChip').textContent, modeTag: $('modeTag').textContent,
        scaleTxt: $('scaleTxt').textContent, compass: $('compassNeedle').getAttribute('transform'),
        cardHidden: $('buildingCard').classList.contains('hidden'), loadingHidden: $('loading').classList.contains('hidden'),
        frameData: document.body.dataset.frame, framesRendered: document.body.dataset.frames,
        candOn: Object.keys(candEls).filter((k) => candEls[k].classList.contains('on')),
      },
    };
  },
};

window.addEventListener('resize', resize);
init();
