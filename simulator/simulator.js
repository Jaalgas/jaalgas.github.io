import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import { BASE, LINKS, HOME, HOME_TARGET, BOUNDS, DEG, forward, step, errors, converged, norm, subtract } from './kinematics.mjs';
import { DEMO_SPEED, heartTarget, stepDemo } from './demo-path.mjs';

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const viewport = document.getElementById('viewport');
const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: 'low-power' });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.setClearColor(0xf8fafc);
renderer.outputColorSpace = THREE.SRGBColorSpace;
viewport.appendChild(renderer.domElement);
renderer.domElement.tabIndex = 0;
renderer.domElement.setAttribute('aria-label', '3D robot arm. Drag the amber target or use the labelled Cartesian controls. Drag empty space to rotate the camera.');

const scene = new THREE.Scene();
scene.add(new THREE.HemisphereLight(0xffffff, 0x7c8b97, 2.6));
const light = new THREE.DirectionalLight(0xffffff, 3.1);
light.position.set(2, -3, 5);
scene.add(light);
const fill = new THREE.DirectionalLight(0xe0edf2, 1.2);
fill.position.set(-2, 2, 2);
scene.add(fill);
const camera = new THREE.PerspectiveCamera(39, 1, 0.01, 25);
camera.position.set(1.85, -2.25, 1.55);
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.target.set(0.36, 0, 0.4);
orbit.enableDamping = true;
orbit.minDistance = 0.75;
orbit.maxDistance = 5;
orbit.maxPolarAngle = Math.PI * 0.49;
orbit.enablePan = true;
orbit.update();

const grid = new THREE.GridHelper(3, 30, 0xc7d4dd, 0xe2e8ee);
grid.rotation.x = Math.PI / 2;
grid.position.z = 0.001;
scene.add(grid);
const axesHelper = new THREE.AxesHelper(0.24);
axesHelper.position.z = 0.004;
scene.add(axesHelper);

const material = color => new THREE.MeshStandardMaterial({ color, metalness: 0.24, roughness: 0.43 });
const teal = material(0x087b8b), silver = material(0xc6d3dd), dark = material(0x354454), lightMetal = material(0xe0e7ed);
const linkGeometry = new THREE.CylinderGeometry(1, 1, 1, 20);
const jointGeometry = new THREE.SphereGeometry(1, 24, 16);
const up = new THREE.Vector3(0, 1, 0);

function cylinderBetween(mesh, a, b, radius) {
  const start = new THREE.Vector3(...a), end = new THREE.Vector3(...b);
  const vector = end.clone().sub(start);
  mesh.position.copy(start).add(end).multiplyScalar(0.5);
  mesh.scale.set(radius, Math.max(vector.length(), 0.0001), radius);
  mesh.quaternion.setFromUnitVectors(up, vector.normalize());
}

const base = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.17, 0.085, 40), dark);
base.rotation.x = Math.PI / 2;
base.position.z = 0.0425;
scene.add(base);
const pedestal = new THREE.Mesh(linkGeometry, silver);
cylinderBetween(pedestal, [0, 0, 0.08], BASE, 0.09);
scene.add(pedestal);
const robot = new THREE.Group();
scene.add(robot);
const links = [], joints = [], axles = [];
for (let i = 0; i < 6; i++) {
  const link = new THREE.Mesh(linkGeometry, i % 2 ? lightMetal : silver);
  const joint = new THREE.Mesh(jointGeometry, i % 2 ? teal : dark);
  const axle = new THREE.Mesh(linkGeometry, i % 2 ? dark : teal);
  joint.scale.setScalar(i < 3 ? 0.055 : 0.038);
  robot.add(link, joint, axle);
  links.push(link); joints.push(joint); axles.push(axle);
}
const tool = new THREE.Group();
const flange = new THREE.Mesh(new THREE.BoxGeometry(0.045, 0.09, 0.065), dark);
tool.add(flange);
for (const side of [-1, 1]) {
  const finger = new THREE.Mesh(new THREE.BoxGeometry(0.075, 0.012, 0.023), teal);
  finger.position.set(0.04, side * 0.037, 0);
  tool.add(finger);
}
robot.add(tool);
const actualMarker = new THREE.Mesh(new THREE.SphereGeometry(0.014, 16, 12), new THREE.MeshBasicMaterial({ color: 0x087b8b }));
scene.add(actualMarker);
const target = new THREE.Group();
target.position.set(...HOME_TARGET);
const targetBall = new THREE.Mesh(new THREE.SphereGeometry(0.032, 24, 18), new THREE.MeshStandardMaterial({ color: 0xc47c27, transparent: true, opacity: 0.7, roughness: 0.35 }));
target.add(targetBall);
const ring = new THREE.Mesh(new THREE.TorusGeometry(0.044, 0.003, 8, 32), new THREE.MeshBasicMaterial({ color: 0xc47c27, depthTest: false }));
ring.renderOrder = 2;
target.add(ring);
scene.add(target);

const transform = new TransformControls(camera, renderer.domElement);
transform.setMode('translate');
transform.setSpace('world');
transform.setSize(0.8);
transform.minX = BOUNDS[0][0]; transform.maxX = BOUNDS[0][1];
transform.minY = BOUNDS[1][0]; transform.maxY = BOUNDS[1][1];
transform.minZ = BOUNDS[2][0]; transform.maxZ = BOUNDS[2][1];
transform.attach(target);
scene.add(transform.getHelper());

const MAX_TRAIL = 2500;
const trailData = new Float32Array(MAX_TRAIL * 3);
const trailGeometry = new THREE.BufferGeometry();
trailGeometry.setAttribute('position', new THREE.BufferAttribute(trailData, 3).setUsage(THREE.DynamicDrawUsage));
trailGeometry.setDrawRange(0, 0);
const trail = new THREE.Line(trailGeometry, new THREE.LineBasicMaterial({ color: 0x64748b, transparent: true, opacity: 0.72 }));
trail.frustumCulled = false;
scene.add(trail);
const errorGeometry = new THREE.BufferGeometry();
errorGeometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(6), 3));
const errorLine = new THREE.Line(errorGeometry, new THREE.LineDashedMaterial({ color: 0xc47c27, dashSize: 0.018, gapSize: 0.012 }));
errorLine.frustumCulled = false;
scene.add(errorLine);

let q = HOME.slice(), state = forward(q), mode = 'target', stalled = 0;
let collisionBlocked = null;
let trailSize = 0, lastTrailPoint = null, demoTime = 0, previousTime = performance.now(), needsDraw = true;
let demoReady = false;
let sceneVisible = true, lastReadout = 0, directDrag = null;
const status = document.getElementById('status');
const demoButton = document.getElementById('demo');
const sliders = ['x', 'y', 'z'].map(a => document.getElementById(`target-${a}`));
const numbers = ['x', 'y', 'z'].map(a => document.getElementById(`number-${a}`));
const targetArray = () => target.position.toArray();
const maximumReach = LINKS.reduce((sum, link) => sum + norm(link), 0);
const clampTarget = () => target.position.fromArray(targetArray().map((v, i) => Math.min(BOUNDS[i][1], Math.max(BOUNDS[i][0], v))));

function setStatus(text, style = '') {
  if (status.textContent !== text) status.textContent = text;
  status.dataset.state = style;
}
function syncInputs() {
  targetArray().forEach((v, i) => {
    sliders[i].value = v;
    if (document.activeElement !== numbers[i]) numbers[i].value = v.toFixed(3);
  });
}
function wakeTarget() {
  clampTarget();
  mode = 'target'; stalled = 0; needsDraw = true;
  collisionBlocked = null;
  trail.material.color.setHex(0x64748b);
  demoButton.setAttribute('aria-pressed', 'false');
  syncInputs();
}

function clearTrail() {
  trailSize = 0; lastTrailPoint = null;
  trailGeometry.setDrawRange(0, 0);
  needsDraw = true;
}
function addTrail(point) {
  if (lastTrailPoint && norm(subtract(point, lastTrailPoint)) < 0.002) return;
  if (trailSize === MAX_TRAIL) {
    trailData.copyWithin(0, 3);
    trailSize--;
  }
  trailData.set(point, trailSize * 3);
  trailSize++;
  lastTrailPoint = point.slice();
  trailGeometry.attributes.position.needsUpdate = true;
  trailGeometry.setDrawRange(0, trailSize);
}
function updateRobot() {
  for (let i = 0; i < 6; i++) {
    cylinderBetween(links[i], state.points[i], state.points[i + 1], i < 3 ? 0.027 : 0.019);
    joints[i].position.set(...state.origins[i]);
    const half = i < 3 ? 0.072 : 0.047;
    cylinderBetween(axles[i], state.origins[i].map((v, k) => v - state.axes[i][k] * half), state.origins[i].map((v, k) => v + state.axes[i][k] * half), i < 3 ? 0.039 : 0.027);
  }
  const r = state.orientation;
  tool.quaternion.setFromRotationMatrix(new THREE.Matrix4().set(r[0],r[1],r[2],0, r[3],r[4],r[5],0, r[6],r[7],r[8],0, 0,0,0,1));
  tool.position.set(...state.position);
  actualMarker.position.set(...state.position);
  errorGeometry.attributes.position.array.set([...state.position, ...targetArray()]);
  errorGeometry.attributes.position.needsUpdate = true;
  errorLine.computeLineDistances();
}
const formatPosition = p => p.map(v => (Math.abs(v) < 0.0005 ? 0 : v).toFixed(3)).join(' / ');
function updateReadouts() {
  const error = errors(state, targetArray());
  document.getElementById('target-readout').textContent = formatPosition(targetArray());
  document.getElementById('actual-readout').textContent = formatPosition(state.position);
  document.getElementById('error-readout').textContent = `${(error.position * 1000).toFixed(2)} mm`;
  q.forEach((v, i) => { document.getElementById(`joint-${i}`).textContent = `${(v / DEG).toFixed(1)}°`; });
  if (mode === 'stopped') setStatus('Stopped · change target to resume', 'stopped');
  else if (collisionBlocked) setStatus(`${{ self: 'Self-collision', base: 'Base clearance', ground: 'Ground clearance' }[collisionBlocked]} limit · move target away`, 'warning');
  else if (mode === 'demo') setStatus(demoReady ? 'Demo · drawing a heart' : 'Demo · moving to heart start');
  else if (converged(error)) setStatus('Target reached');
  else if (norm(subtract(targetArray(), BASE)) > maximumReach) setStatus('Outside reach · move target closer', 'warning');
  else if (stalled > 75) setStatus('Reach / joint limit · move target closer', 'warning');
  else setStatus('Solving target…');
}

sliders.forEach((slider, i) => slider.addEventListener('input', () => {
  const value = Number(slider.value);
  target.position.setComponent(i, value);
  numbers[i].value = value.toFixed(3);
  wakeTarget();
}));
numbers.forEach((input, i) => {
  const commit = () => {
    if (input.value === '' || !Number.isFinite(input.valueAsNumber)) {
      input.setAttribute('aria-invalid', 'true'); return;
    }
    input.removeAttribute('aria-invalid');
    const value = Math.max(BOUNDS[i][0], Math.min(BOUNDS[i][1], input.valueAsNumber));
    input.value = value.toFixed(3);
    target.position.setComponent(i, value);
    wakeTarget();
  };
  input.addEventListener('change', commit);
  input.addEventListener('keydown', e => { if (e.key === 'Enter') { commit(); input.blur(); } });
});
transform.addEventListener('dragging-changed', e => { orbit.enabled = !e.value; if (e.value) wakeTarget(); });
transform.addEventListener('objectChange', wakeTarget);
orbit.addEventListener('change', () => { needsDraw = true; });
transform.addEventListener('change', () => { needsDraw = true; });

// Dragging the amber ball itself translates it in the camera plane. The gizmo
// additionally provides axis-constrained and world-plane dragging on touch/mouse.
const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();
function setRay(event) {
  const rect = renderer.domElement.getBoundingClientRect();
  pointer.set((event.clientX - rect.left) / rect.width * 2 - 1, -(event.clientY - rect.top) / rect.height * 2 + 1);
  raycaster.setFromCamera(pointer, camera);
}
renderer.domElement.addEventListener('pointerdown', event => {
  if (event.button !== 0) return;
  setRay(event);
  if (!raycaster.intersectObject(targetBall).length) return;
  const plane = new THREE.Plane().setFromNormalAndCoplanarPoint(camera.getWorldDirection(new THREE.Vector3()), target.position);
  const hit = raycaster.ray.intersectPlane(plane, new THREE.Vector3());
  if (!hit) return;
  directDrag = { id: event.pointerId, plane, offset: hit.clone().sub(target.position) };
  orbit.enabled = false; transform.enabled = false;
  renderer.domElement.setPointerCapture(event.pointerId);
  event.preventDefault(); event.stopImmediatePropagation();
  wakeTarget();
}, { capture: true });
renderer.domElement.addEventListener('pointermove', event => {
  if (!directDrag || event.pointerId !== directDrag.id) return;
  setRay(event);
  const hit = raycaster.ray.intersectPlane(directDrag.plane, new THREE.Vector3());
  if (hit) { target.position.copy(hit.sub(directDrag.offset)); wakeTarget(); }
  event.preventDefault(); event.stopImmediatePropagation();
}, { capture: true });
function endDrag(event) {
  if (!directDrag || event.pointerId !== directDrag.id) return;
  directDrag = null; orbit.enabled = true; transform.enabled = true;
  if (renderer.domElement.hasPointerCapture(event.pointerId)) renderer.domElement.releasePointerCapture(event.pointerId);
  event.stopImmediatePropagation();
}
for (const event of ['pointerup', 'pointercancel', 'lostpointercapture']) renderer.domElement.addEventListener(event, endDrag, { capture: true });

document.getElementById('home').addEventListener('click', () => {
  q = HOME.slice(); state = forward(q); target.position.set(...HOME_TARGET);
  clearTrail(); wakeTarget(); updateRobot(); updateReadouts();
});
demoButton.addEventListener('click', () => {
  mode = 'demo'; demoTime = 0; stalled = 0; demoReady = false; collisionBlocked = null;
  clearTrail();
  trail.material.color.setHex(0xe05270);
  target.position.fromArray(heartTarget(0));
  syncInputs(); needsDraw = true;
  demoButton.setAttribute('aria-pressed', 'true');
});
document.getElementById('stop').addEventListener('click', () => {
  mode = 'stopped'; demoButton.setAttribute('aria-pressed', 'false');
  updateReadouts(); needsDraw = true;
});
document.getElementById('clear').addEventListener('click', clearTrail);
document.getElementById('target-controls').disabled = false;
document.querySelectorAll('.toolbar button').forEach(button => { button.disabled = false; });
demoButton.setAttribute('aria-pressed', 'false');
syncInputs(); updateRobot(); updateReadouts();

function resize() {
  const { width, height } = viewport.getBoundingClientRect();
  if (!width || !height) return;
  renderer.setSize(width, height, false);
  camera.aspect = width / height;
  camera.updateProjectionMatrix(); needsDraw = true;
}
new ResizeObserver(resize).observe(viewport);
new IntersectionObserver(entries => { sceneVisible = entries[0].isIntersecting; }, { rootMargin: '100px' }).observe(viewport);
renderer.domElement.addEventListener('webglcontextlost', event => {
  event.preventDefault(); mode = 'stopped';
  setStatus('3D context lost · reload to resume', 'warning');
  const fallback = document.getElementById('fallback');
  fallback.hidden = false; fallback.textContent = 'The browser released the 3D context. Reload the simulator to continue.';
});

function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min((now - previousTime) / 1000, 0.04);
  previousTime = now;
  if (document.hidden || !sceneVisible) return;
  if (mode === 'demo' && !transform.dragging && !directDrag) {
    if (!demoReady && converged(errors(state, targetArray()))) {
      demoReady = true;
      clearTrail(); addTrail(state.position);
    }
    if (demoReady && !collisionBlocked) demoTime += dt * DEMO_SPEED;
    target.position.fromArray(heartTarget(demoTime));
    syncInputs(); needsDraw = true;
  }
  if (mode !== 'stopped') {
    const result = mode === 'demo' ? stepDemo(q, targetArray()) : step(q, targetArray());
    q = result.q; state = result.state;
    collisionBlocked = result.blocked || null;
    if (result.moved) {
      stalled = 0;
      if (mode !== 'demo' || demoReady) addTrail(state.position);
      updateRobot(); needsDraw = true;
    } else if (!converged(result.error)) { stalled++; }
    // Refresh the error segment even when the best available pose cannot move.
    if (needsDraw) updateRobot();
  }
  if (now - lastReadout > 100) { updateReadouts(); lastReadout = now; }
  orbit.update();
  if (needsDraw) { renderer.render(scene, camera); needsDraw = false; }
}
resize();
requestAnimationFrame(animate);

// Read-only inspection hook for reproducible browser checks; no mutable state.
window.roverSimulator = Object.freeze({
  snapshot: () => ({ joints: q.slice(), target: targetArray(), actual: state.position.slice(), error: errors(state, targetArray()).position, mode, collisionBlocked, trailPoints: trailSize, camera: camera.position.toArray() }),
  targetOnScreen: () => {
    const point = target.position.clone().project(camera), rect = renderer.domElement.getBoundingClientRect();
    return { x: rect.left + (point.x + 1) * rect.width / 2, y: rect.top + (1 - point.y) * rect.height / 2 };
  }
});
