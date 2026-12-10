import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { CSS2DRenderer, CSS2DObject } from 'three/examples/jsm/renderers/CSS2DRenderer.js';

// ---------- data (names from docs/diagrams/*.mmd, CLAUDE.md, topics.yaml) ----------
const GAP = 16;
const SX = 1.75, SZ = 1.4;
const LAYERS = [
  { id: 'sim', y: 0,       c: 0xb08968, w: 46, d: 17, title: 'HOST: CoppeliaSim 4.10, House scene' },
  { id: 'brg', y: GAP,     c: 0xe0a82e, w: 46, d: 17, title: 'SIM BRIDGES: vacuum_sim_bridge' },
  { id: 'ctl', y: 2 * GAP, c: 0x34c38f, w: 46, d: 23, title: 'ROBOT (ROS 2 Jazzy container): control, safety, motion' },
  { id: 'per', y: 3 * GAP, c: 0x22b8cf, w: 46, d: 23, title: 'ROBOT: mapping, perception, cloud sync' },
  { id: 'cld', y: 4 * GAP, c: 0x4c8dff, w: 46, d: 23, title: 'KUBERNETES CLOUD: local k3d, namespace vacuum-cloud' },
];
// kind: box | db | actor
const N = [
  // host
  ['scene', 'sim', -6, 0, 'CoppeliaSim', 'House scene + myRobot', 'box'],
  ['zmq', 'sim', 6, 0, 'ZeroMQ Remote API', 'port 23000 (no simROS2)', 'box'],
  // bridges
  ['b_sens', 'brg', -9, -2, 'sensor bridges', '/scan /camera /camera_depth', 'box'],
  ['b_odom', 'brg', -3, -2, 'odom + TF bridge', '/myrobot/odom', 'box'],
  ['b_beacon', 'brg', 3, -2, 'charging-base beacon', 'dock signal', 'box'],
  ['b_wheel', 'brg', 9, -2, 'wheel bridge', '/myRobot/cmd_vel to wheels', 'box'],
  // control & motion
  ['behav', 'ctl', -10, -4, 'behaviour_server', 'IA368II, mode 0.2 s', 'box'],
  ['sup', 'ctl', -5, -4, 'supervisor', 'state machine, submodes', 'box'],
  ['stuck', 'ctl', -10, 3, 'stuck_detector', 'emits StuckEvent', 'box'],
  ['cover', 'ctl', -0.5, -6, 'coverage_server', 'CoverRoom action', 'box'],
  ['esc', 'ctl', -0.5, -1, 'escape_server', 'Escape; scripted default', 'box'],
  ['dock', 'ctl', -0.5, 4, 'dock server', 'opennav_docking dock/undock', 'box'],
  ['nav2', 'ctl', 5, -6, 'Nav2', 'planner + controller', 'box'],
  ['mux', 'ctl', 10, -1, 'twist_mux', 'only publisher of cmd_vel', 'box'],
  ['guard', 'ctl', 10, 5, 'stop_guard', 'zero Twist, prio 250', 'box'],
  // mapping, perception, sync
  ['slam', 'per', -10, -4, 'slam_toolbox', 'loop closing off', 'box'],
  ['explore', 'per', -10, 1, 'exploration_server', '+ room_segmenter', 'box'],
  ['thr', 'per', -4, -5, 'image_throttle', 'JPEG 2 Hz, RGB only', 'box'],
  ['sel', 'per', 1.5, -5, 'detection_selector', 'circuit breaker', 'box'],
  ['proj', 'per', 7, -5, 'projector', '2D + depth + TF', 'box'],
  ['dloc', 'per', -4, 0, 'detector_local', 'yolo11n, hot standby', 'box'],
  ['spool', 'per', -4, 5, 'cloud_sync spool', 'StuckEvent queue', 'box'],
  ['gate', 'per', 2, 5, 'SyncGate', 'network only in CHARGED', 'box'],
  ['pfile', 'per', 8.5, 5, 'policy_path', 'weights + sha256', 'db'],
  // cloud
  ['dcld', 'cld', -10, -5, 'detector (cloud)', 'yolo11x configured', 'box'],
  ['mqtt', 'cld', -10, 3, 'Mosquitto MQTT', 'QoS 1, ACL per robot', 'box'],
  ['ing', 'cld', -5, 3, 'ingestion', 'schema check, dedup', 'box'],
  ['ddb', 'cld', -5, -2, 'DynamoDB Local', 'stuck_events, approvals', 'db'],
  ['s3', 'cld', 0, 3, 'MinIO', 'raw, traps, candidates', 'db'],
  ['trap', 'cld', 0, -2, 'trap generator', 'CronJob, run by hand', 'box'],
  ['train', 'cld', 5, -5, 'training Job', 'PPO then ES', 'box'],
  ['twin', 'cld', 10, -5, 'twin Job', '2D eval, held-out traps', 'box'],
  ['appr', 'cld', 10, 0, 'approval page', 'Approve / Override', 'box'],
  ['human', 'cld', 10, 5.5, 'human', 'operator', 'actor'],
  ['store', 'cld', 5, 3, 'policy store', 'policies/approved/', 'db'],
];
// group: motion | sense | perc | sync | policy | dock | ctl
const E = [
  ['scene', 'zmq', 'ZeroMQ', 'sense', 0],
  ['zmq', 'b_sens', 'sensor data', 'sense', 0],
  ['zmq', 'b_odom', 'pose', 'sense', 0],
  ['b_wheel', 'zmq', 'wheel commands', 'motion', 0],
  ['b_beacon', 'dock', 'beacon pose', 'dock', 0],
  ['b_sens', 'stuck', '/scan', 'sense', 1],
  ['b_sens', 'slam', '/scan', 'sense', 1],
  ['b_odom', 'stuck', 'odom', 'sense', 1],
  ['b_sens', 'thr', '/camera RGB', 'perc', 1],
  ['b_sens', 'proj', '/camera_depth', 'perc', 1],
  ['behav', 'sup', 'mode', 'ctl', 0],
  ['stuck', 'sup', 'StuckEvent', 'ctl', 0],
  ['sup', 'cover', 'CoverRoom', 'ctl', 0],
  ['sup', 'esc', 'Escape', 'ctl', 0],
  ['sup', 'dock', 'dock / undock', 'dock', 0],
  ['cover', 'nav2', 'NavigateToPose', 'motion', 0],
  ['nav2', 'mux', 'mux/nav 60', 'motion', 0],
  ['esc', 'mux', 'mux/escape 80', 'motion', 0],
  ['dock', 'mux', 'mux/docking 40', 'dock', 0],
  ['guard', 'mux', 'mux/stop 250', 'motion', 0],
  ['mux', 'b_wheel', '/myRobot/cmd_vel', 'motion', 1],
  ['slam', 'explore', 'map', 'perc', 0],
  ['thr', 'dcld', 'rgb compressed', 'perc', 1],
  ['dcld', 'sel', 'detections', 'perc', 1],
  ['thr', 'dloc', 'RGB', 'perc', 0],
  ['dloc', 'sel', 'fallback', 'perc', 0],
  ['sel', 'proj', 'Detection2DArray', 'perc', 0],
  ['stuck', 'spool', 'StuckEvent', 'sync', 1],
  ['spool', 'gate', 'drain', 'sync', 0],
  ['gate', 'mqtt', 'MQTT QoS 1', 'sync', 1],
  ['mqtt', 'ing', 'events', 'sync', 0],
  ['ing', 's3', 'raw', 'sync', 0],
  ['ing', 'ddb', 'index', 'sync', 0],
  ['s3', 'trap', 'traps', 'policy', 0],
  ['trap', 's3', 'traps/stuck', 'policy', 0],
  ['s3', 'train', 'train traps', 'policy', 0],
  ['train', 'twin', 'candidate', 'policy', 0],
  ['twin', 'appr', 'eval.json', 'policy', 0],
  ['human', 'appr', 'approves', 'policy', 0],
  ['appr', 'store', 'copy approved', 'policy', 0],
  ['store', 'gate', 'GET policies/approved (ETag)', 'policy', 1],
  ['gate', 'pfile', 'atomic drop', 'policy', 0],
  ['pfile', 'esc', 'load only in CHARGED, else scripted', 'policy', 1],
];
const GROUPS = {
  all: ['All flows', null],
  motion: ['Motion: cmd_vel via mux', ['motion']],
  sense: ['Sensors from simulator', ['sense']],
  perc: ['Perception offload', ['perc']],
  sync: ['StuckEvent to cloud', ['sync']],
  policy: ['Training to approved policy', ['policy']],
  dock: ['Docking', ['dock']],
};
const COL = { motion: 0xffb454, sense: 0xb8c0cc, perc: 0x5ee0ff, sync: 0xff7ab6, policy: 0xa6f06b, dock: 0xc89bff, ctl: 0xffffff };

// ---------- scene ----------
const root = document.getElementById('stage');
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0b1020);
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
root.appendChild(renderer.domElement);
const lr = new CSS2DRenderer();
lr.domElement.style.cssText = 'position:absolute;top:0;left:0;pointer-events:none';
root.appendChild(lr.domElement);
const camera = new THREE.PerspectiveCamera(40, 1, 0.1, 600);
camera.position.set(52, 100, 110);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 34, 0);
controls.enableDamping = true;
controls.autoRotateSpeed = 0.8;
scene.add(new THREE.AmbientLight(0xffffff, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 1.4);
sun.position.set(30, 60, 40);
scene.add(sun);

const nodeObj = {};
const edgeObj = [];
const pos = {};
const layerOf = {};

function label(text, cls, y = 0) {
  const d = document.createElement('div');
  d.className = cls;
  d.innerHTML = text;
  const o = new CSS2DObject(d);
  o.position.set(0, y, 0);
  return o;
}

for (const L of LAYERS) {
  const g = new THREE.Mesh(new THREE.BoxGeometry(L.w, 0.25, L.d),
    new THREE.MeshStandardMaterial({ color: L.c, transparent: true, opacity: 0.16, roughness: 1 }));
  g.position.set(0, L.y - 0.2, 0);
  scene.add(g);
  const edges = new THREE.LineSegments(new THREE.EdgesGeometry(g.geometry),
    new THREE.LineBasicMaterial({ color: L.c }));
  edges.position.copy(g.position);
  scene.add(edges);
  const t = label(L.title, 'layer');
  t.element.style.color = '#' + L.c.toString(16).padStart(6, '0');
  t.position.set(-L.w / 2 + 0.3, L.y + 0.3, L.d / 2 + 0.6);
  scene.add(t);
  L.obj = g;
}
for (const n of N) {
  const [id, lid, x, z, name, sub, kind] = n;
  const L = LAYERS.find(l => l.id === lid);
  layerOf[id] = L;
  const col = new THREE.Color(L.c).lerp(new THREE.Color(0xffffff), 0.15);
  let mesh;
  if (kind === 'db') {
    mesh = new THREE.Mesh(new THREE.CylinderGeometry(1.5, 1.5, 1.5, 28),
      new THREE.MeshStandardMaterial({ color: col, roughness: 0.5 }));
  } else if (kind === 'actor') {
    mesh = new THREE.Mesh(new THREE.SphereGeometry(1.1, 24, 16),
      new THREE.MeshStandardMaterial({ color: 0xffd166, roughness: 0.4 }));
  } else {
    mesh = new THREE.Mesh(new THREE.BoxGeometry(4.6, 1.5, 2.6),
      new THREE.MeshStandardMaterial({ color: col, roughness: 0.5 }));
  }
  mesh.position.set(x * SX, L.y + 0.8, z * SZ);
  mesh.userData.id = id;
  scene.add(mesh);
  const lab = label(`<b>${name}</b><span>${sub}</span>`, 'node', 1.6);
  mesh.add(lab);
  pos[id] = mesh.position.clone();
  nodeObj[id] = { mesh, lab, base: col.clone() };
}

// edges: arcs between nodes, with flowing dots
const dotGeo = new THREE.SphereGeometry(0.22, 10, 8);
for (const [a, b, text, grp, bend] of E) {
  const A = pos[a].clone(), B = pos[b].clone();
  A.y += 0.4; B.y += 0.4;
  const mid = A.clone().lerp(B, 0.5);
  const dy = Math.abs(B.y - A.y);
  mid.y += dy > 1 ? 0 : 2.6;
  if (dy > 1) { mid.x += bend ? 0 : 0; mid.z += bend ? 5 : 0; }
  else if (bend) mid.z += 4;
  const curve = new THREE.QuadraticBezierCurve3(A, mid, B);
  const color = COL[grp];
  const line = new THREE.Mesh(new THREE.TubeGeometry(curve, 40, 0.07, 6, false),
    new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.85 }));
  scene.add(line);
  // arrow head
  const tip = curve.getPoint(0.97), dir = curve.getTangent(0.97).normalize();
  const cone = new THREE.Mesh(new THREE.ConeGeometry(0.32, 0.9, 10),
    new THREE.MeshBasicMaterial({ color }));
  cone.position.copy(tip);
  cone.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
  scene.add(cone);
  const dots = [];
  for (let i = 0; i < 3; i++) {
    const d = new THREE.Mesh(dotGeo, new THREE.MeshBasicMaterial({ color: 0xffffff }));
    scene.add(d); dots.push(d);
  }
  const lab = label(text, 'edge');
  lab.element.style.borderColor = '#' + color.toString(16).padStart(6, '0');
  lab.position.copy(curve.getPoint(0.5));
  scene.add(lab);
  edgeObj.push({ a, b, grp, curve, line, cone, dots, lab, color });
}

// ---------- UI ----------
let active = 'all', focusNode = null, labelsOn = false, flow = true;
const bar = document.getElementById('filters');
for (const [k, [name]] of Object.entries(GROUPS)) {
  const b = document.createElement('button');
  b.textContent = name; b.dataset.k = k;
  if (k === 'all') b.classList.add('on');
  b.onclick = () => { active = k; focusNode = null; refresh(); };
  bar.appendChild(b);
}
document.getElementById('rot').onclick = e => { controls.autoRotate = !controls.autoRotate; e.target.classList.toggle('on', controls.autoRotate); };
document.getElementById('lbl').onclick = e => { labelsOn = !labelsOn; e.target.classList.toggle('on', labelsOn); refresh(); };
document.getElementById('flw').onclick = e => { flow = !flow; e.target.classList.toggle('on', flow); };
document.getElementById('reset').onclick = () => { camera.position.set(52, 100, 110); controls.target.set(0, 14, 0); };
document.getElementById('side').onclick = () => { camera.position.set(0, 32, 110); controls.target.set(0, 32, 0); };
document.getElementById('top').onclick = () => { camera.position.set(0, 150, 0.01); controls.target.set(0, 34, 0); };

function edgeVisible(e) {
  if (focusNode) return e.a === focusNode || e.b === focusNode;
  const g = GROUPS[active][1];
  return !g || g.includes(e.grp);
}
function refresh() {
  [...bar.children].forEach(b => b.classList.toggle('on', b.dataset.k === active && !focusNode));
  const touched = new Set();
  const dimAllE = active !== 'all' || !!focusNode;
  for (const e of edgeObj) {
    const v = edgeVisible(e);
    e.vis = v;
    e.line.material.opacity = v ? 0.9 : 0.06;
    e.cone.visible = v;
    e.lab.visible = v && (labelsOn || dimAllE);
    if (v) { touched.add(e.a); touched.add(e.b); }
  }
  const dimAll = active !== 'all' || focusNode;
  for (const [id, o] of Object.entries(nodeObj)) {
    const on = !dimAll || touched.has(id);
    o.mesh.material.transparent = true;
    o.mesh.material.opacity = on ? 1 : 0.18;
    o.lab.element.style.opacity = on ? 1 : 0.15;
  }
  document.getElementById('hint').textContent = focusNode
    ? `Focus: ${focusNode}. Click empty space or a filter to clear.`
    : 'Drag: rotate. Right-drag: pan. Wheel: zoom. Click a block or a filter to see its flows with labels.';
}
const ray = new THREE.Raycaster(), mouse = new THREE.Vector2();
let down = null;
renderer.domElement.addEventListener('pointerdown', e => { down = [e.clientX, e.clientY]; });
renderer.domElement.addEventListener('pointerup', e => {
  if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
  const r = renderer.domElement.getBoundingClientRect();
  mouse.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(mouse, camera);
  const hit = ray.intersectObjects(Object.values(nodeObj).map(o => o.mesh))[0];
  focusNode = hit ? hit.object.userData.id : null;
  if (!hit) active = 'all';
  refresh();
});

function resize() {
  const w = root.clientWidth, h = root.clientHeight;
  renderer.setSize(w, h); lr.setSize(w, h);
  camera.aspect = w / h; camera.updateProjectionMatrix();
}
addEventListener('resize', resize); resize();
const hf = location.hash.replace('#', '');
if (GROUPS[hf]) active = hf;
refresh();

const clock = new THREE.Clock();
function tick() {
  const t = clock.getElapsedTime();
  controls.update();
  for (const e of edgeObj) {
    e.dots.forEach((d, i) => {
      d.visible = flow && e.vis;
      if (d.visible) d.position.copy(e.curve.getPoint(((t * 0.22) + i / 3) % 1));
    });
  }
  renderer.render(scene, camera);
  lr.render(scene, camera);
  requestAnimationFrame(tick);
}
tick();
window.__ready = true;
