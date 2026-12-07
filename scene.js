// 3D station: platform, markers, cubes, the Niryo One with Gripper 1, and the station camera.
import * as THREE from 'three';
import * as ARM from './arm.js?v=20261207-133647';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// ---------------------------------------------------------------- geometry (metres, robot base frame)
// The lab board (Juan's measurements): 388 mm back to front, 259 mm across, 6 mm thick. Measured on a real station
// (30 Nov 2026): hole centres 335 mm from the board's back edge and 153.5 mm from the front of the robot's base (the
// NIRYO ONE label, 71.5 mm in front of the base axis in Niryo's model), so 225 mm from the axis, which is 110 mm
// from the back edge. Holes A, B, C 25 x 25 mm, 6 mm deep, 47 mm apart. ArUco markers (DICT_4X4_50, 24 mm) on 29 mm paper, the far pair flush
// with the board's front edge; centres 140 mm back to front and 230 mm across (centred on the board),
// as printed and measured in the lab (MARKER_LAYOUT_MM in config.py).
const BOARD_X = [-0.110, 0.278], BOARD_Y = [-0.1425, 0.1165], PAPER = 0.029;
const MX1 = BOARD_X[1] - PAPER / 2, MX0 = MX1 - 0.140, MYC = (BOARD_Y[0] + BOARD_Y[1]) / 2, MY0 = MYC - 0.115, MY1 = MYC + 0.115;
export const GEO = {
  sheet: { xmin: BOARD_X[0], xmax: BOARD_X[1], ymin: BOARD_Y[0], ymax: BOARD_Y[1] },
  markers: { 3: [MX0, MY0], 2: [MX0, MY1], 0: [MX1, MY0], 1: [MX1, MY1] },
  markerMm: 24, paperMm: PAPER * 1000,
  squares: { A: [0.225, -0.063], B: [0.225, -0.016], C: [0.225, 0.031] },
  squareMm: 25, holeDepth: 0.006,   // holes cut through the 6 mm board
  circles: [],
  cube: 0.02,
  zone: { xmin: MX0 + 0.03, xmax: MX1 - 0.02, ymin: MY0 + 0.02, ymax: MY1 - 0.02 },   // where random cubes are placed: the pick zone (markers and A, B, C left out below)
  camera: { pos: [0.418, -0.02, 0.47], look: [0.191, -0.013, 0.0], fov: 30 },   // stand in front of the board (moves with it)
};
const ARUCO = { 0: [[0,0,0,0,0,0],[0,1,0,1,1,0],[0,0,1,0,1,0],[0,0,0,1,1,0],[0,0,0,1,0,0],[0,0,0,0,0,0]],
  1: [[0,0,0,0,0,0],[0,0,0,0,0,0],[0,1,1,1,1,0],[0,1,0,0,1,0],[0,1,0,1,0,0],[0,0,0,0,0,0]],
  2: [[0,0,0,0,0,0],[0,0,0,1,1,0],[0,0,0,1,1,0],[0,0,0,1,0,0],[0,1,1,0,1,0],[0,0,0,0,0,0]],
  3: [[0,0,0,0,0,0],[0,1,0,0,1,0],[0,1,0,0,1,0],[0,0,1,0,0,0],[0,0,1,1,0,0],[0,0,0,0,0,0]] };
export const COLOURS = { red: '#d42f27', orange: '#f0812a', yellow: '#f3d23c', green: '#7f9c82',
  blue: '#3b6fd0', purple: '#8b5bb5', pink: '#f1a6b8', white: '#f1f0ea',
  // not one of the sorting colours: cubes of these colours are labelled "other" (key 0) in step 2
  black: '#2a2a2c', brown: '#7a4b2c' };
export const OTHER_COLOURS = ['black', 'brown'];
// Green cubes: 'pale' (the first simulator green) or 'foam' (darker and more saturated, like the real foam cubes;
// the default colour rule in step 3b recognises it). The page keeps 'pale' for a student who already has green
// images in a dataset, so their trained model still sees the green it learned (app.js, chooseGreen).
export const GREEN_SHADES = { pale: '#7f9c82', foam: '#4a8a55' };
export let greenShade = 'pale';
export function setGreenShade(name) {
  if (!GREEN_SHADES[name]) return;
  greenShade = name; COLOURS.green = GREEN_SHADES[name];
  for (const c of cubes) if (c.colour === 'green' && c.mesh) {
    c.mesh.material.color.set(COLOURS.green);
    for (const ch of c.mesh.children) if (ch.isLineSegments) ch.material.color.set(new THREE.Color(COLOURS.green).multiplyScalar(0.22));
  }
  const chip = document.querySelector('#chips .chip[title^="Add a green"]'); if (chip) chip.style.background = COLOURS.green;
}

// Niryo One: Niryo's joint chain and meshes (arm.js). Poses are those of tool_link, as on the real robot.
// Gripper 1: the grip point is 85 mm along the tool axis and 7.5 mm off it; fingers open to 27 mm.
const OPEN = ARM.OPEN_MAX, FINGER_T = ARM.FINGER.t, FINGER_W = ARM.FINGER.w;

let renderer, scene, userCam, controls, stationCam, target, previewCanvas, previewCtx;
let lights = {}, hand = null;
const arm = {};
export const robot = { joints: [0, 0.55, -1.2, 0, 0, 0], open: OPEN, held: null, connected: false,
  learning: false, heldUntil: 0, speed: 1, anim: null, problems: true, log: () => {} };
export const cubes = [];
let cubeId = 0;
const listeners = { change: [] };
export function on(ev, fn) { listeners[ev].push(fn); }
function changed(msg) { listeners.change.forEach(f => f(msg)); }

// ---------------------------------------------------------------- maths
const rx = a => [[1,0,0],[0,Math.cos(a),-Math.sin(a)],[0,Math.sin(a),Math.cos(a)]];
const ry = a => [[Math.cos(a),0,Math.sin(a)],[0,1,0],[-Math.sin(a),0,Math.cos(a)]];
const rz = a => [[Math.cos(a),-Math.sin(a),0],[Math.sin(a),Math.cos(a),0],[0,0,1]];
const mul = (A, B) => A.map((r, i) => [0,1,2].map(j => r[0]*B[0][j] + r[1]*B[1][j] + r[2]*B[2][j]));
const T = A => [[A[0][0],A[1][0],A[2][0]],[A[0][1],A[1][1],A[2][1]],[A[0][2],A[1][2],A[2][2]]];
const col = (A, j) => [A[0][j], A[1][j], A[2][j]];
const add = (a, b, s = 1) => [a[0] + s*b[0], a[1] + s*b[1], a[2] + s*b[2]];
export const rpyToMat = (r, p, y) => mul(rz(y), mul(ry(p), rx(r)));
export function matToRpy(R) {
  const p = Math.asin(Math.max(-1, Math.min(1, -R[2][0])));
  if (Math.abs(Math.cos(p)) > 1e-4) return [Math.atan2(R[2][1], R[2][2]), p, Math.atan2(R[1][0], R[0][0])];
  return [0, p, Math.atan2(-R[0][1], R[1][1])];
}
const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));

const toArr = M => { const e = M.elements; return [[e[0], e[4], e[8]], [e[1], e[5], e[9]], [e[2], e[6], e[10]]]; };
export function fk(j) {
  const M = ARM.fkTool(j), e = M.elements;
  return { P: [e[12], e[13], e[14]], R: toArr(M) };
}
export function ik(P, R, seed) { return ARM.ik(P, R, seed || robot.joints); }
export function currentPose() {
  const { P, R } = fk(robot.joints);
  return [P[0], P[1], P[2], ...matToRpy(R)];
}

// ---------------------------------------------------------------- textures
function platformTexture() {
  const s = GEO.sheet, k = 4000;              // pixels per metre (4 per mm)
  const W = Math.round((s.ymax - s.ymin) * k), H = Math.round((s.xmax - s.xmin) * k);
  const c = document.createElement('canvas'); c.width = W; c.height = H;
  const g = c.getContext('2d');
  const P = (x, y) => [(y - s.ymin) * k, (x - s.xmin) * k];
  g.fillStyle = '#2a9fd8'; g.fillRect(0, 0, W, H);       // Niryo board blue
  // painted-board texture
  const img = g.getImageData(0, 0, W, H);
  for (let i = 0; i < img.data.length; i += 4) { const n = (Math.random() - 0.5) * 8; img.data[i] += n; img.data[i+1] += n; img.data[i+2] += n; }
  g.putImageData(img, 0, 0);
  // holes A, B, C: cut out of the picture (the board below has real holes)
  for (const [name, [x, y]] of Object.entries(GEO.squares)) {
    const [cx, cy] = P(x, y), h = GEO.squareMm * 2;
    g.clearRect(cx - h, cy - h, 2 * h, 2 * h);
    g.fillStyle = '#123'; g.font = '64px sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
    const [lx, ly] = P(x + GEO.squareMm / 2000 + 0.010, y); g.save(); g.translate(lx, ly); g.fillText(name, 0, 0); g.restore();
  }
  // white label behind the holes, as on the lab boards
  { const sq = Object.values(GEO.squares), cy0 = sq.reduce((a, q) => a + q[1], 0) / sq.length;
    const [lx, ly] = P(Math.min(...sq.map(q => q[0])) - GEO.squareMm / 2000 - 0.016, cy0);
    g.fillStyle = '#fff'; g.fillRect(lx - 128, ly - 28, 256, 56); g.strokeStyle = '#c9c9c9'; g.lineWidth = 4; g.strokeRect(lx - 128, ly - 28, 256, 56);
    g.fillStyle = '#111'; g.font = 'bold 34px Arial'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText('SIMULATOR', lx, ly + 2); }
  // ArUco markers on white paper
  for (const [id, [x, y]] of Object.entries(GEO.markers)) {
    const [cx, cy] = P(x, y), paper = GEO.paperMm * 2, cell = GEO.markerMm * 4 / 6;
    g.fillStyle = '#fbfbf6'; g.fillRect(cx - paper, cy - paper, 2 * paper, 2 * paper);
    const bits = ARUCO[id], half = GEO.markerMm * 2;
    for (let r = 0; r < 6; r++) for (let q = 0; q < 6; q++) {
      g.fillStyle = bits[r][q] ? '#fbfbf6' : '#111111';
      g.fillRect(cx - half + q * cell, cy - half + r * cell, Math.ceil(cell), Math.ceil(cell));
    }
  }
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8;
  return t;
}
let foamTex = null;
function foam() {
  if (foamTex) return foamTex;
  const c = document.createElement('canvas'); c.width = c.height = 64; const g = c.getContext('2d');
  const im = g.createImageData(64, 64);
  for (let i = 0; i < im.data.length; i += 4) { const v = 215 + Math.random() * 40; im.data[i] = im.data[i+1] = im.data[i+2] = v; im.data[i+3] = 255; }
  g.putImageData(im, 0, 0); foamTex = new THREE.CanvasTexture(c); foamTex.colorSpace = THREE.SRGBColorSpace;
  return foamTex;
}

// ---------------------------------------------------------------- scene
export function initScene(container, preview) {
  renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  container.appendChild(renderer.domElement);
  scene = new THREE.Scene(); scene.background = new THREE.Color('#d9dde2');

  userCam = new THREE.PerspectiveCamera(45, 1, 0.01, 10); userCam.up.set(0, 0, 1); userCam.layers.enable(1);   // also sees the camera model
  userCam.position.set(0.95, -0.62, 0.72);
  controls = new OrbitControls(userCam, renderer.domElement); controls.target.set(0.13, 0, 0.12);
  controls.minDistance = 0.05; controls.maxDistance = 3;      // zooming can no longer lose the robot
  controls.enableZoom = false;      // the wheel zooms in even steps (setupPointer), whatever the mouse or touchpad sends
  controls.mouseButtons = { LEFT: THREE.MOUSE.PAN, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.ROTATE };   // right-drag turns, left-drag pans (a left-drag that starts on a cube moves the cube)
  controls.update();

  const g = GEO.camera;
  stationCam = new THREE.PerspectiveCamera(g.fov, 16 / 9, 0.01, 5); stationCam.up.set(0, 0, 1);
  stationCam.position.set(...g.pos); stationCam.lookAt(...g.look);
  target = new THREE.WebGLRenderTarget(1280, 720, { colorSpace: THREE.SRGBColorSpace });
  // The USB camera itself, on its stand, so you can see where the pictures come from. It is drawn in the 3D view
  // only (layer 1), not in the camera's own picture.
  {
    const dark = new THREE.MeshStandardMaterial({ color: '#222831', roughness: 0.5 }), metal = new THREE.MeshStandardMaterial({ color: '#8a929c', metalness: 0.6, roughness: 0.35 });
    const cam = new THREE.Group();
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.095, 0.03, 0.03), dark); cam.add(body);
    const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, 0.006, 24), new THREE.MeshStandardMaterial({ color: '#0b0d10', roughness: 0.1, metalness: 0.3 }));
    lens.rotation.x = Math.PI / 2; lens.position.set(0, 0, -0.017); cam.add(lens);       // the camera looks along its -z
    cam.position.set(...g.pos); cam.up.set(0, 0, 1); cam.lookAt(...g.look); cam.rotateY(Math.PI);   // Object3D.lookAt points +z: turn the lens to the target
    const baseZ = -GEO.holeDepth, poleH = g.pos[2] - 0.03 - baseZ;
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.006, 0.006, poleH, 16), metal);
    pole.rotation.x = Math.PI / 2; pole.position.set(g.pos[0] + 0.03, g.pos[1], baseZ + poleH / 2);
    const foot = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 0.008, 32), dark);
    foot.rotation.x = Math.PI / 2; foot.position.set(g.pos[0] + 0.03, g.pos[1], baseZ + 0.004);
    const arm = new THREE.Mesh(new THREE.BoxGeometry(0.035, 0.012, 0.012), metal); arm.position.set(g.pos[0] + 0.015, g.pos[1], g.pos[2] - 0.022);
    for (const m of [cam, pole, foot, arm]) { m.traverse(o => { o.castShadow = true; o.layers.set(1); }); scene.add(m); camModel.push(m); }
  }

  // table, mat, platform
  const table = new THREE.Mesh(new THREE.PlaneGeometry(1.6, 1.2), new THREE.MeshStandardMaterial({ color: '#b9a98c', roughness: 0.9 }));
  table.position.set(0.2, 0, -GEO.holeDepth - 0.0001); table.receiveShadow = true; scene.add(table);
  benchLabel(-GEO.holeDepth);
  rulers(-GEO.holeDepth);
    const s = GEO.sheet;
  const sheet = new THREE.Mesh(new THREE.PlaneGeometry(s.ymax - s.ymin, s.xmax - s.xmin),
    new THREE.MeshStandardMaterial({ map: platformTexture(), roughness: 0.85, alphaTest: 0.5 }));
  sheet.rotation.z = Math.PI / 2; sheet.position.set((s.xmin + s.xmax) / 2, (s.ymin + s.ymax) / 2, 0);
  sheet.receiveShadow = true; scene.add(sheet);
  // the board itself, 6 mm thick, with the square holes cut through it (the bench shows at the bottom)
  const shape = new THREE.Shape(), T = GEO.holeDepth, h = GEO.squareMm / 2000;
  shape.moveTo(s.xmin, s.ymin); shape.lineTo(s.xmax, s.ymin); shape.lineTo(s.xmax, s.ymax); shape.lineTo(s.xmin, s.ymax); shape.lineTo(s.xmin, s.ymin);
  for (const [x, y] of Object.values(GEO.squares)) {
    const p = new THREE.Path(); p.moveTo(x - h, y - h); p.lineTo(x - h, y + h); p.lineTo(x + h, y + h); p.lineTo(x + h, y - h); p.lineTo(x - h, y - h); shape.holes.push(p);
  }
  const board = new THREE.Mesh(new THREE.ExtrudeGeometry(shape, { depth: T - 0.0003, bevelEnabled: false }),
    new THREE.MeshStandardMaterial({ color: '#2384b4', roughness: 0.8 }));
  board.position.z = -T; board.receiveShadow = true; board.castShadow = true; scene.add(board);
  setLighting('closed');
  buildArm();
  hand = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.075, 0.025), new THREE.MeshStandardMaterial({ color: '#d9a07a', roughness: 0.7 }));
  hand.position.set(0.27, -0.14, 0.09); hand.rotation.z = 0.5; hand.castShadow = true; hand.visible = false; scene.add(hand);

  previewCanvas = preview; previewCtx = preview.getContext('2d');
  const resize = () => { const w = container.clientWidth, h = container.clientHeight; renderer.setSize(w, h); userCam.aspect = w / h; userCam.updateProjectionMatrix(); };
  new ResizeObserver(resize).observe(container); resize();
  setupPointer(container);
  const loop = () => { stepAnim(); stepShadow(); stepHints(); controls.update(); renderer.render(scene, userCam); requestAnimationFrame(loop); };
  loop();
  setInterval(drawPreview, 250);
}

export function setLighting(kind) {
  for (const l of Object.values(lights)) scene.remove(l);
  lights = {};
  if (kind === 'open') {          // blinds open: brighter, bluer daylight from the window side
    lights.h = new THREE.HemisphereLight('#e4eeff', '#5a5a5a', 2.2);
    lights.d = new THREE.DirectionalLight('#f2f6ff', 3.2); lights.d.position.set(-0.3, 0.9, 1.0);
  } else if (kind === 'lamp') {   // desk lamp: warm light from one side
    lights.h = new THREE.HemisphereLight('#fff1dc', '#3c3428', 0.7);
    lights.d = new THREE.SpotLight('#ffbf7a', 9, 2.0, 0.9, 0.5, 1.2); lights.d.position.set(0.32, -0.42, 0.42);
    lights.d.target.position.set(0.17, 0, 0); scene.add(lights.d.target);
  } else {                        // blinds closed: ceiling lights
    lights.h = new THREE.HemisphereLight('#ffffff', '#555555', 1.6);
    lights.d = new THREE.DirectionalLight('#fffaf0', 2.2); lights.d.position.set(0.35, -0.15, 1.0);
  }
  lights.d.castShadow = true; lights.d.shadow.mapSize.set(2048, 2048);
  if (lights.d.shadow.camera.isOrthographicCamera) Object.assign(lights.d.shadow.camera, { left: -0.4, right: 0.4, top: 0.4, bottom: -0.4 });
  lights.d.shadow.bias = -0.0005;
  scene.add(lights.h); scene.add(lights.d);
}
// "Centre robot": back to the starting view of the station.
// LSBU logo and lab name printed on the bench, in front of the platform. Layer 1: the 3D view sees it,
// the station camera does not, so it never changes what the vision programs see.
function benchLabel(z) {
  const W = 1200, H = 620, c = document.createElement('canvas'); c.width = W; c.height = H;
  const tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 8;
  const img = new Image();
  img.onload = () => {
    const g = c.getContext('2d'), lw = 760, lh = lw * img.height / img.width;
    g.globalAlpha = 0.9; g.drawImage(img, (W - lw) / 2, 10, lw, lh); g.globalAlpha = 1;
    g.fillStyle = '#1e1e1e'; g.textAlign = 'center'; g.textBaseline = 'top';
    g.font = '600 64px Arial, Helvetica, sans-serif'; g.fillText('Electronics Laboratory', W / 2, lh + 50);
    g.font = '54px Arial, Helvetica, sans-serif'; g.fillText('Juan Felipe Proaño Vasconez MEng', W / 2, lh + 145);
    g.fillText('proanovj@lsbu.ac.uk', W / 2, lh + 215);
    tex.needsUpdate = true;
  };
  img.src = new URL('./img/lsbu_logo.png', import.meta.url).href;
  const w = 0.34, label = new THREE.Mesh(new THREE.PlaneGeometry(w, w * H / W),
    new THREE.MeshStandardMaterial({ map: tex, transparent: true, roughness: 0.9, depthWrite: false }));
  label.position.set(-0.36, -0.29, z + 0.0003); label.rotation.z = Math.PI / 2;   // top left of the bench, square to its edges (reads along y)
  label.receiveShadow = true; label.layers.set(1); scene.add(label);
}
export function resetView() {
  userCam.position.set(0.95, -0.62, 0.72); userCam.up.set(0, 0, 1); controls.target.set(0.13, 0, 0.12); controls.update();
}
export function viewDistance() { return userCam.position.distanceTo(controls.target); }
export function projectView(x, y, z) {      // a point's position on the screen (CSS pixels, for tests)
  const v = new THREE.Vector3(x, y, z || 0).project(userCam), r = renderer.domElement.getBoundingClientRect();
  return [r.left + (v.x + 1) / 2 * r.width, r.top + (1 - v.y) / 2 * r.height];
}
export function viewState() { return { pos: userCam.position.toArray(), target: controls.target.toArray() }; }
// The board seen from above, robot at the top, rulers readable (height fitted to the window's shape)
export function boardView() {
  const s = GEO.sheet, cx = (s.xmin + s.xmax) / 2 + 0.01, cy = (s.ymin + s.ymax) / 2 - 0.035;
  const aspect = userCam.aspect || 1.5, half = Math.max(0.27, 0.22 / Math.min(aspect, 1.6) * 1.6);
  const h = half / Math.tan(userCam.fov * Math.PI / 360);
  viewFrom([cx + 0.001, cy, Math.min(2.5, h)], [cx, cy, 0]);
}
export function viewFrom(pos, look) { userCam.position.set(...pos); controls.target.set(...look); controls.update(); }
export function setHand(on) { hand.visible = on; }

// ---------------------------------------------------------------- arm
let drawArm = null;
function buildArm() { drawArm = ARM.buildArmMeshes(scene); updateArm(); }
function updateArm() {
  drawArm(robot.joints, robot.open);
  if (robot.held) placeHeld();
}
function toolFrame() {
  const k = fk(robot.joints);
  const a = col(k.R, 0), fz = col(k.R, 2);
  return { P: k.P, a, fy: col(k.R, 1), fz, G: add(add(k.P, a, ARM.GRIP[0]), fz, ARM.GRIP[2]), T: add(add(k.P, a, ARM.FINGER.tip), fz, ARM.FINGER.z) };
}
const fingerYaw = () => { const f = toolFrame(); return Math.atan2(f.fy[1], f.fy[0]); };
// For tests and the page: where the grip point (between the fingertips) is, and which way the fingers face.
export function gripInfo() { const f = toolFrame(); return { G: f.G, T: f.T, yaw: fingerYaw(), open: robot.open, held: robot.held ? robot.held.id : null }; }

// ---------------------------------------------------------------- cubes
export function addCube(colour, x, y, yaw) {
  const c = { id: ++cubeId, colour, x, y, z: GEO.cube / 2, yaw: yaw || 0, tilt: 0, slot: null };
  const m = new THREE.Mesh(new THREE.BoxGeometry(GEO.cube, GEO.cube, GEO.cube),
    new THREE.MeshStandardMaterial({ color: COLOURS[colour] || colour, map: foam(), roughness: 0.95 }));
  m.castShadow = true; m.receiveShadow = true; m.userData.cube = c; c.mesh = m; scene.add(m);
  // a thin darker outline on the edges, so stacked cubes read as separate cubes. Layer 1: only the 3D view
  // shows it; the station camera (and so the vision programs) sees the cubes as before.
  const edgeCol = new THREE.Color(COLOURS[colour] || colour).multiplyScalar(0.22);
  const edges = new THREE.LineSegments(new THREE.EdgesGeometry(m.geometry), new THREE.LineBasicMaterial({ color: edgeCol }));
  edges.scale.setScalar(1.002); edges.layers.set(1); edges.raycast = () => {}; m.add(edges);
  cubes.push(c); placeCube(c); return c;
}
function placeCube(c) { c.mesh.position.set(c.x, c.y, c.z); c.mesh.rotation.order = 'ZYX'; c.mesh.rotation.set(c.tilt, 0, c.yaw); }
function placeHeld() {
  const c = robot.held, f = toolFrame(), ha = c.heldA || 0, hy = c.heldY || 0;
  c.x = f.G[0] + f.a[0] * ha + f.fy[0] * hy; c.y = f.G[1] + f.a[1] * ha + f.fy[1] * hy; c.z = f.G[2] + f.a[2] * ha + f.fy[2] * hy;
  c.yaw = fingerYaw() + c.heldYaw; c.tilt = 0; placeCube(c);
}
export function removeCube(c) { if (selected === c) selected = null; scene.remove(c.mesh); cubes.splice(cubes.indexOf(c), 1); if (robot.held === c) robot.held = null; }
const angleErr = (a, b) => { let d = ((a - b) % (Math.PI / 2) + Math.PI / 2) % (Math.PI / 2); if (d > Math.PI / 4) d -= Math.PI / 2; return d; };
function freeSpot(margin) {
  const z = GEO.zone;
  for (let t = 0; t < 200; t++) {
    const x = z.xmin + Math.random() * (z.xmax - z.xmin), y = z.ymin + Math.random() * (z.ymax - z.ymin);
    if (GEO.circles.some(([cx, cy]) => Math.hypot(cx - x, cy - y) < 0.026)) continue;          // not in a round hole
    if (Object.values(GEO.squares).some(([sx, sy]) => Math.hypot(sx - x, sy - y) < 0.04)) continue;  // away from A, B, C
    if (Object.values(GEO.markers).some(([mx, my]) => Math.hypot(mx - x, my - y) < 0.045)) continue; // off the markers (and not hiding them from the camera)
    if (cubes.every(c => c.slot || Math.hypot(c.x - x, c.y - y) > (margin || 0.042))) return [x, y];
  }
  return null;
}
// Objects that are not cubes, about the size of one (for the "other" class): a ball, a bottle cap,
// a toy brick with studs, a roll of tape. Flat or thin things are ignored by the cube finder anyway.
export function addObjectRandom(kind) {
  const kinds = ['ball', 'cap', 'brick', 'tape'];
  kind = kind || kinds[Math.floor(Math.random() * kinds.length)];
  const p = freeSpot(0.04); if (!p) return null;
  const pick = a => a[Math.floor(Math.random() * a.length)];
  let obj, h;
  if (kind === 'ball') {
    obj = new THREE.Mesh(new THREE.SphereGeometry(0.011, 24, 16), new THREE.MeshStandardMaterial({ color: pick(['#e8e3d4', '#e04a3a', '#3d8f4a', '#2a63c4']), roughness: 0.6 })); h = 0.011;
  } else if (kind === 'cap') {
    obj = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.012, 32), new THREE.MeshStandardMaterial({ color: pick(['#f2f2f2', '#d8342c', '#1f5fae', '#f0c419']), roughness: 0.5 })); h = 0.006;
  } else if (kind === 'brick') {
    obj = new THREE.Group();
    const m = new THREE.MeshStandardMaterial({ color: pick(['#d8342c', '#f0c419', '#2a63c4', '#2f9e44', '#f2f2f2']), roughness: 0.35 });
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.016, 0.0115), m); obj.add(body);
    for (const dx of [-0.012, -0.004, 0.004, 0.012]) { const st = new THREE.Mesh(new THREE.CylinderGeometry(0.0024, 0.0024, 0.0018, 12), m); st.rotation.x = Math.PI / 2; st.position.set(dx, 0, 0.0066); obj.add(st); }
    h = 0.00575;
  } else {
    obj = new THREE.Mesh(new THREE.TorusGeometry(0.014, 0.0065, 12, 32), new THREE.MeshStandardMaterial({ color: '#c9a46a', roughness: 0.8 })); h = 0.0065;
  }
  obj.traverse(o => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
  const c = { id: ++cubeId, colour: kind, shape: kind, x: p[0], y: p[1], z: h, yaw: Math.random() * Math.PI, tilt: kind === 'cap' ? Math.PI / 2 : 0, slot: null, mesh: obj };
  obj.userData.cube = c; obj.traverse(o => o.userData.cube = c); scene.add(obj); cubes.push(c); placeCube(c);
  return c;
}
// grip point (x, y) seen from above, tool_link at height z, fingers pointing down
function toolForGrip(x, y, z, R) { const o = add(col(R, 0), col(R, 2), ARM.GRIP[2] / ARM.GRIP[0]); return [x - ARM.GRIP[0] * o[0], y - ARM.GRIP[0] * o[1], z]; }
export function placeGripper(x, y, z, yaw) {
  const R = rpyToMat(0, Math.PI / 2, yaw || 0);
  const j = ik(toolForGrip(x, y, z, R), R); if (j) { robot.joints = j; updateArm(); } return !!j;
}
export function project(x, y, z) {
  const v = new THREE.Vector3(x, y, z || 0).project(stationCam);
  return [(v.x + 1) / 2 * target.width, (1 - v.y) / 2 * target.height];
}
// New cubes stand square to the board unless "turned cubes" is on (as students place them)
export const options = { turned: false };
export function addCubeRandom(colour) { const p = freeSpot(); if (!p) return null; return addCube(colour, p[0], p[1], options.turned ? (Math.random() - 0.5) * Math.PI / 2 : 0); }
// Put a cube straight into hole A, B or C (stacks of up to 3)
function placeOnSquare(c, sq) {
  const level = stackCount(sq) + 1; if (level > 3) return false;
  const [x, y] = GEO.squares[sq];
  c.slot = { sq, level }; c.x = x; c.y = y; c.yaw = 0; c.tilt = 0;
  c.z = -GEO.holeDepth + GEO.cube / 2 + (level - 1) * GEO.cube; placeCube(c);
  return true;
}
export function addCubeTo(colour, where) {
  if (!where || where === 'zone') return addCubeRandom(colour);
  const c = addCube(colour, 0, 0, 0);
  if (!placeOnSquare(c, where)) { removeCube(c); changed(`Square ${where} already has 3 cubes.`); return null; }
  changed(`A ${colour} cube is on square ${where}, level ${c.slot.level}.`); return c;
}
let selected = null;
function select(c) {
  if (selected && selected.mesh.material && selected.mesh.material.emissive) selected.mesh.material.emissive.setHex(0);
  selected = c;
  if (c && c.mesh.material && c.mesh.material.emissive) c.mesh.material.emissive.setHex(0x222222);
}
export function turnSelected(deg) {
  const c = selected; if (!c || c.slot || !cubes.includes(c)) { changed('Click a cube in the zone first, then turn it.'); return; }
  c.yaw += deg * Math.PI / 180; placeCube(c);
}
const topOfStack = c => !c.slot || stackCount(c.slot.sq) === c.slot.level;
export function randomScene(n, colours) {
  clearZone(); for (let i = 0; i < n; i++) addCubeRandom(colours[Math.floor(Math.random() * colours.length)]);
}
export function clearZone() { for (const c of cubes.filter(c => !c.slot && c !== robot.held)) removeCube(c); }
export function emptySquares() { for (const c of cubes.filter(c => c.slot)) removeCube(c); }
function stackCount(sq) { return cubes.filter(c => c.slot && c.slot.sq === sq).length; }

// ---------------------------------------------------------------- robot motion
const sleep = ms => new Promise(r => setTimeout(r, ms));
function stepAnim() {
  const a = robot.anim; if (!a) return;
  const t = Math.min(1, (performance.now() - a.t0) / a.dur);
  const s = t * t * (3 - 2 * t);
  robot.joints = a.joint ? a.from.map((v, i) => v + (a.to[i] - v) * s) : (a.path(s) || robot.joints);
  const stopped = a.check ? a.check() : null;
  updateArm();
  if (stopped) { robot.anim = null; changed(stopped); a.done({ error: COLLISION }); return; }   // the robot stops where it is
  if (t >= 1) { robot.anim = null; a.done(); }
}
function animate(spec) {
  // rAF stops when the tab is hidden: a timer finishes the move anyway, so Python never waits for ever.
  return new Promise(done => { const a = { ...spec, t0: performance.now(), done }; robot.anim = a;
    setTimeout(() => { if (robot.anim === a) { a.t0 = -1e9; stepAnim(); } }, spec.dur + 60); });
}

async function movePose(target) {
  const [x, y, z, r, p, yw] = target;
  const R1 = rpyToMat(r, p, yw), P1 = [x, y, z];
  const j1 = ik(P1, R1); if (!j1) return { ok: false, data: 'Goal has been rejected : no inverse kinematics solution (position out of reach)' };
  const k0 = fk(robot.joints);
  const q0 = new THREE.Quaternion().setFromRotationMatrix(m4(k0.R)), q1 = new THREE.Quaternion().setFromRotationMatrix(m4(R1));
  const dist = Math.hypot(x - k0.P[0], y - k0.P[1], z - k0.P[2]);
  const turn = q0.angleTo(q1);
  const dur = Math.max(350, 1000 * Math.max(dist / 0.12, turn / 1.4)) / robot.speed;
  const hit = new Set();
  const res = await animate({ dur, path: s => {
      const q = q0.clone().slerp(q1, s), m = new THREE.Matrix4().makeRotationFromQuaternion(q).elements;
      const R = [[m[0], m[4], m[8]], [m[1], m[5], m[9]], [m[2], m[6], m[10]]];
      return ik([k0.P[0] + (x - k0.P[0]) * s, k0.P[1] + (y - k0.P[1]) * s, k0.P[2] + (z - k0.P[2]) * s], R);
    }, check: () => fingerCollisions(hit) });
  if (res && res.error) return { ok: false, data: res.error };
  robot.joints = j1; updateArm();
  return { ok: true, data: null };
}
const m4 = R => new THREE.Matrix4().set(R[0][0], R[0][1], R[0][2], 0, R[1][0], R[1][1], R[1][2], 0, R[2][0], R[2][1], R[2][2], 0, 0, 0, 0, 1);

async function moveJoints(j) {
  const d = Math.max(...j.map((v, i) => Math.abs(v - robot.joints[i])));
  const r = await animate({ joint: true, from: robot.joints.slice(), to: j.slice(), dur: Math.max(300, 1000 * d / 1.2) / robot.speed, check: () => fingerCollisions(new Set()) });
  if (r && r.error) return { ok: false, data: r.error };
  return { ok: true, data: null };
}

// The real Niryo One stops a move when a motor cannot follow it, e.g. the gripper pressing on something.
const COLLISION = 'Command has been aborted due to a collision or a motor not able to follow the given command';
const inHole = (x, y) => Object.values(GEO.squares).some(([sx, sy]) => Math.abs(x - sx) < GEO.squareMm / 2000 && Math.abs(y - sy) < GEO.squareMm / 2000);
// A finger coming down on a cube. Foam and the finger's rounded edge forgive a small overlap
// (up to 2 mm): the cube is nudged into the gap. More than that and the finger lands on top of the cube:
// pressed 3 mm into the foam, the robot stops (collision). A fingertip pressed into the platform also stops it.
// Returns a message when the robot stops, otherwise nothing.
function fingerCollisions(hit) {
  const f = toolFrame();
  const goingDown = robot.lastTz === undefined || f.T[2] < robot.lastTz - 1e-5; robot.lastTz = f.T[2];
  if (!goingDown) return;                                                            // only a finger coming down lands on something
  if (robot.connected && f.T[2] < (inHole(f.T[0], f.T[1]) ? -GEO.holeDepth : 0) - 0.001)
    return 'The gripper pressed on the platform: the robot STOPPED (collision).';
  const hy = [f.fy[0], f.fy[1]], hl = Math.hypot(...hy); if (hl < 0.5) return;     // fingers not pointing down
  const ey = [hy[0] / hl, hy[1] / hl], ez = [-ey[1], ey[0]];
  for (const c of cubes) {
    if (c === robot.held || c.slot || c.shape || hit.has(c.id)) continue;
    if (f.T[2] > c.z + GEO.cube / 2 - 0.002 || f.T[2] < c.z - GEO.cube / 2) continue;
    // cube corners in the fingers' frame (y across the gap, z along the finger width), centred on the fingertips
    const h = GEO.cube / 2, co = Math.cos(c.yaw), si = Math.sin(c.yaw);
    const pts = [[h, h], [h, -h], [-h, h], [-h, -h]].map(([u, v]) => {
      const x = c.x + u * co - v * si - f.T[0], y = c.y + u * si + v * co - f.T[1];
      return [x * ey[0] + y * ey[1], x * ez[0] + y * ez[1]];
    });
    const zmin = Math.min(...pts.map(p => p[1])), zmax = Math.max(...pts.map(p => p[1]));
    if (zmax < -FINGER_W / 2 || zmin > FINGER_W / 2) continue;
    const gap = robot.open / 2;
    const ymax = Math.max(...pts.map(p => p[0])), ymin = Math.min(...pts.map(p => p[0]));
    const over = Math.max(ymax - gap, -gap - ymin);
    if (over <= 0 || ymin > gap + FINGER_T || ymax < -gap - FINGER_T) continue;
    hit.add(c.id); robot.debug = { over, yaw: c.yaw, fyaw: Math.atan2(ey[1], ey[0]), dG: [c.x - f.G[0], c.y - f.G[1]] };
    if (over <= 0.002) {
      const s = ymax - gap > 0 ? -over : over;
      c.x += s * ey[0]; c.y += s * ey[1]; placeCube(c); continue;
    }
    if (robot.connected && f.T[2] < c.z + GEO.cube / 2 - 0.003)
      return `The gripper pressed on the ${c.colour} cube: the robot STOPPED (collision).`;
    if (robot.connected) { hit.delete(c.id); continue; }   // only touching the top so far: it stops if it goes further
    const away = Math.atan2(c.y - f.G[1], c.x - f.G[0]);
    c.x += 0.007 * Math.cos(away); c.y += 0.007 * Math.sin(away); c.yaw += 0.35 * (Math.random() < 0.5 ? 1 : -1);
    placeCube(c); changed(`A finger landed on the ${c.colour} cube and pushed it.` + (robot.debugOn ? ' ' + JSON.stringify(robot.debug) : ''));
    return;
  }
}

async function gripper(open) {
  const f = toolFrame();
  if (open) {
    const c = robot.held; robot.held = null;
    await animate({ joint: true, from: robot.joints, to: robot.joints, dur: 350 / robot.speed, check: () => { robot.open = Math.min(OPEN, robot.open + 0.004); } });
    robot.open = OPEN; updateArm();
    if (c) drop(c);
    return { ok: true };
  }
  // closing: is a cube between the fingers, centred and square to them?
  let best = null;
  for (const c of cubes) {
    if (c.shape) continue;                                               // only cubes can be gripped
    if (c.slot && stackCount(c.slot.sq) !== c.slot.level) continue;     // only the top of a stack
    const dxy = Math.hypot(c.x - f.G[0], c.y - f.G[1]), dz = Math.abs(c.z - f.G[2]);
    if (dxy < 0.016 && dz < 0.012 && (!best || dxy < best.dxy)) best = { c, dxy, dz };
  }
  let width = 0.006, msg = null;
  if (best) {
    // Closing fingers slide the cube to the middle of the gap, so an offset across the gap is fine.
    // Along the fingers' width (21.5 mm wide, cube 20 mm) the cube must be within 8 mm, and turned
    // no more than 12 degrees to the fingers, or it twists out as they close.
    const { c } = best, err = angleErr(c.yaw, fingerYaw());
    const hl = Math.hypot(f.fy[0], f.fy[1]) || 1, ey = [f.fy[0] / hl, f.fy[1] / hl];
    const dx = c.x - f.G[0], dy = c.y - f.G[1], along = dx * ey[0] + dy * ey[1], across = -dx * ey[1] + dy * ey[0];
    if (Math.abs(across) <= 0.008 && Math.abs(along) <= 0.008 && Math.abs(err) <= 12 * Math.PI / 180 && best.dz <= 0.008) {
      robot.held = c; c.slot = null; c.heldYaw = c.yaw - fingerYaw() - err; width = GEO.cube;
      // The cube stays where the fingers close on it: only the gap closing centres it between the fingers.
      // Its offset along the tool axis (height) and along the fingers' width is kept while it is carried.
      const d = [c.x - f.G[0], c.y - f.G[1], c.z - f.G[2]], dot = (u, v) => u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
      c.heldA = dot(d, f.a); c.heldY = dot(d, f.fy);
      msg = `Gripped the ${c.colour} cube` + (Math.abs(across) > 0.004 ? ` (${Math.round(Math.abs(across) * 1000)} mm off the middle of the fingers).` : '.');
    } else {
      // squeezed but not held: the fingers push it into line and it slips out
      c.yaw -= err; c.x -= along * ey[0]; c.y -= along * ey[1];
      if (!c.slot) c.z = GEO.cube / 2;
      placeCube(c);
      msg = Math.abs(err) > 12 * Math.PI / 180 ? `The ${c.colour} cube was turned ${Math.round(Math.abs(err) * 180 / Math.PI)}° to the fingers: it slipped out.`
        : best.dz > 0.008 ? `The fingers closed ${Math.round(best.dz * 1000)} mm ${c.z < f.G[2] ? 'above' : 'below'} the middle of the ${c.colour} cube: it slipped out.`
        : `The ${c.colour} cube was ${Math.round(Math.hypot(along, across) * 1000)} mm off the middle of the fingers: it slipped out.`;
    }
  }
  const w0 = robot.open;
  await animate({ joint: true, from: robot.joints, to: robot.joints, dur: 450 / robot.speed, check: () => { robot.open = Math.max(width, robot.open - 0.004); } });
  robot.open = width; updateArm();
  if (msg) changed(msg);
  return { ok: true };
}

function drop(c) {
  // which square is under it?
  let where = null;
  for (const [sq, [x, y]] of Object.entries(GEO.squares)) {
    const d = Math.hypot(c.x - x, c.y - y); if (d < 0.02 && (!where || d < where.d)) where = { sq, x, y, d };
  }
  const yawErr = Math.abs(angleErr(c.yaw, 0));
  if (where) {
    const level = stackCount(where.sq) + 1;
    const fits = level === 1 ? where.d <= 0.004 && yawErr <= 16 * Math.PI / 180 : where.d <= 0.008;
    if (fits && level <= 3) {
      c.slot = { sq: where.sq, level };
      if (level === 1) { c.x = where.x; c.y = where.y; c.yaw = 0; }
      c.z = -GEO.holeDepth + GEO.cube / 2 + (level - 1) * GEO.cube; c.tilt = 0; placeCube(c);
      changed(`The ${c.colour} cube is on square ${where.sq}, level ${level}.`);
      return;
    }
    if (level === 1 && where.d <= 0.012) {     // on the rim of the hole, tilted
      c.z = GEO.cube / 2 + 0.002; c.tilt = 0.35; placeCube(c);
      changed(`The ${c.colour} cube landed on the rim of square ${where.sq} (${yawErr > 16 * Math.PI / 180 ? 'turned' : 'off centre'}).`);
      return;
    }
    if (level > 1) {                           // fell off the stack
      const away = Math.atan2(c.y - where.y, c.x - where.x) || 0;
      c.x = where.x + 0.03 * Math.cos(away) - 0.02; c.y = where.y + 0.03 * Math.sin(away); c.z = GEO.cube / 2; c.tilt = 0;
      placeCube(c); changed(`The ${c.colour} cube fell off the stack on ${where.sq}.`); return;
    }
  }
  c.z = GEO.cube / 2; c.tilt = 0;
  for (const o of cubes) if (o !== c && Math.hypot(o.x - c.x, o.y - c.y) < GEO.cube) { c.x += 0.022; }
  placeCube(c); changed(`The ${c.colour} cube was put down on the platform.`);
}

// Shadow mode (real.js): the 3D arm shows a real Niryo One's joints; programs cannot use the simulated robot.
export function setShadow(on) {
  robot.shadow = on; shadowBuf = []; shadowShown = null; shadowLastT = 0; shadowLate = []; shadowOffset = null;
  if (on) { robot.anim = null; robot.learning = false; if (robot.held) robot.held = null; }
  changed(on ? 'SHADOW: the 3D arm follows the real robot.' : 'Shadow stopped: the simulated robot is back.');
}
// Shadow playback: joint readings arrive over Wi-Fi unevenly (bursts, then gaps), so drawing each one as it
// arrives makes a smooth move look shaky. Each reading is placed at the time the ROBOT measured it (its ROS
// timestamp, moved onto this computer's clock), and the arm is drawn a little behind (just longer than the
// recent network delay variation, 40 to 400 ms), blending between the readings either side of that moment.
// Only the drawing is delayed; programs read the robot directly.
const SHADOW_TAU = 25;
let shadowBuf = [], shadowShown = null, shadowLastT = 0, shadowLate = [], shadowOffset = null;
export function shadowJoints(j, gripperOpen, stampMs) {
  if (!robot.shadow) return;
  const now = performance.now();
  let t = now;
  if (stampMs) {
    // offset = smallest (arrival - stamp) seen recently: the robot clock moved onto this one, least delayed reading
    const off = now - stampMs;
    if (shadowOffset === null || off < shadowOffset || shadowLate.length === 0) shadowOffset = off;
    t = stampMs + shadowOffset;
    shadowLate.push({ at: now, late: now - t });
    while (shadowLate.length && shadowLate[0].at < now - 3000) shadowLate.shift();
    if (shadowLate.length > 20 && Math.min(...shadowLate.map(x => x.late)) > 30) {  // clocks drifted: start again
      shadowOffset = null; shadowLate = []; shadowBuf = []; t = now;
    }
  } else {
    const last = shadowBuf.length ? shadowBuf[shadowBuf.length - 1].t : null;
    if (last !== null) { shadowLate.push({ at: now, late: now - last }); while (shadowLate[0].at < now - 3000) shadowLate.shift(); }
  }
  if (shadowBuf.length && t <= shadowBuf[shadowBuf.length - 1].t) t = shadowBuf[shadowBuf.length - 1].t + 0.1;
  shadowBuf.push({ t, j: j.slice(0, 6) });
  while (shadowBuf.length > 2 && shadowBuf[1].t < now - 2000) shadowBuf.shift();
  if (gripperOpen !== undefined && gripperOpen !== null) robot.open = gripperOpen ? OPEN : 0;
  if (!shadowShown) { shadowShown = j.slice(0, 6); robot.joints = shadowShown.slice(); updateArm(); }
}
export function stepShadow() {
  if (!robot.shadow || !shadowBuf.length) return;
  const now = performance.now(), b = shadowBuf;
  const late = shadowLate.length ? Math.max(...shadowLate.map(x => x.late)) : 0;
  const td = now - Math.min(400, Math.max(40, 1.1 * late + 20));
  let target;
  if (td <= b[0].t) target = b[0].j;
  else if (td >= b[b.length - 1].t) target = b[b.length - 1].j;
  else {
    let k = 1; while (b[k].t < td) k++;
    const a = b[k - 1], c = b[k], f = (td - a.t) / Math.max(c.t - a.t, 0.1);
    target = a.j.map((v, i) => v + (c.j[i] - v) * f);
  }
  const dt = Math.min(now - (shadowLastT || now), 100); shadowLastT = now;
  const k = 1 - Math.exp(-dt / SHADOW_TAU);
  shadowShown = shadowShown ? shadowShown.map((v, i) => v + (target[i] - v) * k) : target.slice();
  robot.joints = shadowShown.slice(); updateArm();
}
// Control mode (real.js): the programs' robot commands go to a real Niryo One instead of the simulated one.
let realControl = null;
export function setRealControl(fn) {
  realControl = fn; robot.realControl = !!fn;
  changed(fn ? 'DIGITAL TWIN: the programs now move the REAL robot. Keep at least 30 cm away.' : 'Digital twin stopped: the programs use the simulated robot again.');
}
export async function robotCommand(cmd, args) {
  const ok = { ok: true, data: null };
  if (cmd.startsWith('sim:')) {      // the simulated scene only (demo set-up); nothing for real robots
    if (robot.shadow || realControl) return { ok: false, data: 'the 3D view shows a real robot (shadow)' };
    if (cmd === 'sim:clear_cubes') { clearZone(); emptySquares(); return { ok: true, data: null }; }
    if (cmd === 'sim:green_shade') { setGreenShade(String(args[0])); return { ok: true, data: greenShade }; }
    if (cmd === 'sim:put_cube') { addCube(String(args[0]), Number(args[1]), Number(args[2]), 0); return { ok: true, data: null }; }
    if (cmd === 'sim:put_cube_under') {   // a cube exactly where the fingers close for this tool pose (colour, x, y, z, roll, pitch, yaw)
      const [x, y, , r, p, yw] = args.slice(1).map(Number), R = rpyToMat(r, p, yw);
      const o = add(col(R, 0), col(R, 2), ARM.GRIP[2] / ARM.GRIP[0]);
      addCube(String(args[0]), x + ARM.GRIP[0] * o[0], y + ARM.GRIP[0] * o[1], yw || 0); return { ok: true, data: null };
    }
    return { ok: false, data: 'unknown ' + cmd };
  }
  if (realControl) {
    const r = await realControl(cmd, args || []);
    if (r.ok && (cmd === 'open_gripper' || cmd === 'close_gripper')) { robot.open = cmd === 'open_gripper' ? OPEN : 0; updateArm(); }
    if (r.ok && cmd === 'set_learning_mode') robot.learning = !!args[0];
    return r;
  }
  if (leadHook && !robot.shadow) {
    // SIMULATION LEADS: real robots (Also move) copy the 3D robot
    if (cmd === 'followers:list') return { ok: true, data: leadHook.list() };
    if (cmd.startsWith('followers:')) {
      const bad = await leadHook.send(cmd.slice(10), args || []);
      return bad.length ? { ok: false, data: bad.join('; ') } : { ok: true, data: null };
    }
    if (cmd.startsWith('master:')) return simCommand(cmd.slice(7), args);
    if (leadHook.shared(cmd) && robot.connected) {
      const [r, bad] = await Promise.all([simCommand(cmd, args), leadHook.send(cmd, args || [])]);
      if (bad.length) changed('Real robots: ' + bad.join('; '));
      return r;
    }
    const r = await simCommand(cmd, args);
    if (cmd === 'connect' && r.ok) r.data += ' + real robots ' + leadHook.list().join(', ') + ' copying it';
    return r;
  }
  if (cmd === 'followers:list') return { ok: true, data: [] };
  if (cmd.startsWith('followers:')) return { ok: false, data: 'no other robots: tick them under "Also move" (Real robot and camera) and connect them' };
  if (cmd.startsWith('master:')) cmd = cmd.slice(7);
  return simCommand(cmd, args);
}
// Simulation leads (real.js): { list(), shared(cmd), send(cmd, args) -> failures }, or null.
let leadHook = null;
export function setLeadFollowers(h) { leadHook = h; }
async function simCommand(cmd, args) {
  const ok = { ok: true, data: null };
  if (robot.shadow && cmd === 'connect')
    return { ok: false, data: 'the page is in SHADOW mode (the 3D arm shows a real robot). Press Stop shadow under "Real robot and camera" to use the simulated robot.' };
  if (cmd === 'connect') {
    if (robot.connected) return { ok: false, data: 'the robot is already connected to another program' };
    if (performance.now() < robot.heldUntil) return { ok: false, data: 'the robot still holds the connection of a program that was stopped without closing it' };
    robot.connected = true; changed('Robot connected.'); return { ok: true, data: 'the 3D robot on this page (simulator)' };
  }
  if (cmd === 'quit') { robot.connected = false; return ok; }
  if (!robot.connected) return { ok: false, data: 'not connected' };
  switch (cmd) {
    case 'calibrate': return calibrate();
    case 'change_tool': case 'set_arm_max_velocity': return ok;
    case 'open_gripper': return gripper(true);
    case 'close_gripper': return gripper(false);
    case 'move_pose': {
      const names = ['rot.x (roll)', 'rot.y (pitch)', 'rot.z (yaw)'];
      for (let i = 3; i < 6; i++) if (Math.abs(args[i]) > Math.PI + 1e-6)
        return { ok: false, data: `Goal has been rejected : ${names[i - 3]} not in range ( -3.14159 , 3.14159 )` };
      robot.learning = false; return movePose(args);
    }
    case 'shift_pose': { const p = currentPose(); p[args[0]] += args[1]; return movePose(p); }
    case 'move_joints': robot.learning = false; return moveJoints(args);
    case 'get_pose': return { ok: true, data: currentPose() };
    case 'get_joints': return { ok: true, data: robot.joints.slice() };
    case 'get_learning_mode': return { ok: true, data: robot.learning };
    case 'set_learning_mode': robot.learning = !!args[0]; changed(robot.learning ? 'Learning mode ON: move the robot with "Move the joints by hand" (top left).' : 'Learning mode OFF.'); return ok;
  }
  return { ok: false, data: 'unknown command ' + cmd };
}
export function programEnded() {
  if (robot.connected) {
    robot.connected = false;
    if (robot.problems) { robot.heldUntil = performance.now() + 15000; changed('The program ended without closing its robot connection: the robot holds it for 15 s, as a real one does.'); }
  }
  robot.anim = null;
}

// ---------------------------------------------------------------- learning mode: move the gripper by hand
// Joint sliders (teach by hand): like moving the arm in learning mode, one joint at a time.
// Allowed when learning mode is on or no program is connected, and never while the arm is moving.
export const JOINT_LIMITS = ARM.CHAIN.map(c => c[3]);
export function canJog() { return !robot.shadow && !robot.anim && (robot.learning || !robot.connected); }
// Auto calibration, as on the real arm: the first calibrate() after the page opens (the robot was "switched on")
// runs the sequence; later calls return at once, as the real robot does once it is calibrated.
// Axes 1, 2 and 3 (the stepper motors) each turn until they reach their limit, back off, go to the limit again
// (where the zero is set), then the arm returns to its resting position. Axes 4 to 6 need no calibration.
async function calibrate() {
  if (robot.calibrated) return { ok: true, data: null };
  changed('Auto calibration: axes 1, 2 and 3 move to their limits, then the arm rests (about 25 s at real speed). Keep clear.');
  const L = JOINT_LIMITS, ends = [L[0][1] - 0.05, L[1][1] - 0.02, L[2][0] + 0.02];
  const go = async (j, rate) => {
    const d = Math.max(...j.map((q, i) => Math.abs(q - robot.joints[i])));
    await animate({ joint: true, from: robot.joints.slice(), to: j, dur: Math.max(250, 1000 * d / rate) / robot.speed });
    robot.joints = j; updateArm();
  };
  // start from a safe, folded pose: arm up and back over the base
  await go([robot.joints[0], 0.3, -1.0, 0, 0, 0], 0.8);
  for (let i = 0; i < 3; i++) {
    const back = robot.joints.slice(); const lim = robot.joints.slice(); lim[i] = ends[i];
    await go(lim, 0.6);                                         // to the limit
    const off = lim.slice(); off[i] += i === 2 ? 0.12 : -0.12; await go(off, 0.4);   // back off
    await go(lim, 0.15);                                        // slowly to the limit again: the zero is set here
    await sleep(300 / robot.speed);
    if (i === 0) await go(back, 0.8);                           // axis 1 back to the middle
  }
  await go([0, 0.55, -1.2, 0, 0, 0], 0.8);                     // resting position
  robot.calibrated = true;
  changed('Calibration done.');
  return { ok: true, data: null };
}
// Moving the arm by hand (sliders, Go near): like the real arm, it cannot pass through the platform or its own base.
// Points along the forearm, wrist and gripper must stay above the platform (or inside a hole, no deeper than its
// floor) and outside the base column. Returns a reason when the pose is not allowed, otherwise null.
const P3 = (M, x, y, z) => new THREE.Vector3(x, y, z).applyMatrix4(M);
function blocked(j) {
  const { links, tool } = ARM.fkAll(j);
  const pts = [];
  const elbow = P3(links[3], 0, 0, 0), wrist = P3(links[4], 0, 0, 0);
  for (let k = 0; k <= 4; k++) pts.push(elbow.clone().lerp(wrist, k / 4));                 // forearm
  pts.push(P3(links[5], 0, 0, 0));                                                          // hand
  for (const f of [0, 0.03, 0.06, ARM.FINGER.tip])                                          // gripper body and fingers
    for (const side of [-0.016, 0, 0.016]) pts.push(P3(tool, f, side, ARM.FINGER.z));
  for (const p of pts) {
    const floor = inHoleXY(p.x, p.y) ? -GEO.holeDepth : 0;
    if (p.z < floor + 0.001) return 'the gripper would go into the platform';
    if (Math.hypot(p.x, p.y) < 0.075 && p.z < 0.20) return 'the arm would hit the robot\'s own base';
  }
  return null;
}
const inHoleXY = (x, y) => Object.values(GEO.squares).some(([sx, sy]) => Math.abs(x - sx) < GEO.squareMm / 2000 && Math.abs(y - sy) < GEO.squareMm / 2000);
export function setJoint(i, v) {
  if (!canJog()) return false;
  const [lo, hi] = JOINT_LIMITS[i], j = robot.joints.slice(); j[i] = Math.max(lo, Math.min(hi, v));
  const why = blocked(j);
  if (why && !blocked(robot.joints)) { changed(`Not moved: ${why}.`); return false; }
  robot.joints = j; updateArm(); return true;
}
// "Go near A / B / C" (joint panel): the gripper, pointing down, moves 20 mm above the level-1 pick-up height of
// that square, centred over it. From there the student lowers and centres it with the sliders, then reads the position.
const NEAR_TOOL_Z = 0.089 + 0.020;     // tool height of a level-1 pick in a hole, plus 20 mm
export async function goNear(sq) {
  if (!canJog()) return false;
  const [x, y] = GEO.squares[sq], R = rpyToMat(0, Math.PI / 2, 0);
  const j = ik(toolForGrip(x, y, NEAR_TOOL_Z, R), R);
  if (!j || blocked(j)) { changed(`Cannot reach square ${sq} from here.`); return false; }
  await animate({ joint: true, from: robot.joints.slice(), to: j, dur: 1200 / robot.speed, check: () => fingerCollisions(new Set()) });
  changed(`Gripper 20 mm above square ${sq}: lower and centre it with the sliders, then read the position.`);
  return true;
}
export async function handGripper(open) { if (!canJog()) return false; await gripper(open); return true; }
// Straight-line moves by hand (joint panel X / Y / Z / turn): the gripper keeps its orientation.
export function jog(dx, dy, dz, dyaw) {
  if (!canJog()) return false;
  const p = currentPose(), R = mul(rz(dyaw || 0), rpyToMat(p[3], p[4], p[5]));
  const j = ik([p[0] + dx, p[1] + dy, p[2] + dz], R);
  if (!j) { changed('Not moved: the robot cannot reach there.'); return false; }
  const why = blocked(j);
  if (why && !blocked(robot.joints)) { changed(`Not moved: ${why}.`); return false; }
  robot.joints = j; updateArm(); return true;
}
export function toolPose() { return currentPose(); }
// The grip point (between the finger tips) in robot coordinates and in board millimetres (from the back and right edges)
export function gripPoint() {
  const G = toolFrame().G, s = GEO.sheet;
  return { x: G[0], y: G[1], z: G[2], back: (G[0] - s.xmin) * 1000, right: (G[1] - s.ymin) * 1000 };
}
function moveGripperTo(x, y) {
  const p = currentPose(), R = rpyToMat(0, Math.PI / 2, matToRpy(rpyToMat(p[3], p[4], p[5]))[2] || 0);
  const k = fk(robot.joints), down = rpyToMat(p[3], p[4], p[5]);
  const tilt = Math.acos(Math.max(-1, Math.min(1, -col(down, 0)[2])));
  const Rg = tilt < 0.2 ? down : R;
  const j = ik(toolForGrip(x, y, Math.max(p[2], 0.1), Rg), Rg); if (j) { robot.joints = j; updateArm(); }
}

// ---------------------------------------------------------------- mouse in the 3D view
function setupPointer(el) {
  const ray = new THREE.Raycaster(), ndc = new THREE.Vector2(), plane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
  let drag = null;
  const pick = e => { const r = el.getBoundingClientRect(); ndc.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1); ray.setFromCamera(ndc, userCam); };
  const onPlane = (z = 0) => { plane.constant = -z; const p = new THREE.Vector3(); return ray.ray.intersectPlane(plane, p) ? p : null; };
  el.addEventListener('pointerdown', e => {
    if (e.button !== 0) return; pick(e);
    const hits = ray.intersectObjects(cubes.filter(c => topOfStack(c) && c !== robot.held).map(c => c.mesh), true);
    if (hits.length) { const c = hits[0].object.userData.cube; select(c); drag = { kind: 'cube', c }; controls.enabled = false; }
  });
  el.addEventListener('pointermove', e => {
    if (!drag) return; pick(e); const p = onPlane(drag.kind === 'cube' ? 0.01 : 0); if (!p) return;
    { const c = drag.c; c.slot = null; c.x = p.x; c.y = p.y; if (!c.shape) { c.z = GEO.cube / 2; c.tilt = 0; } else c.z = Math.max(c.z, 0.005); placeCube(c); drag.moved = true; }
  });
  window.addEventListener('pointerup', () => {
    if (drag && drag.kind === 'cube' && drag.moved && !drag.c.shape) {
      // let go over hole A, B or C: it drops in, or onto the stack there
      const c = drag.c;
      for (const [sq, [x, y]] of Object.entries(GEO.squares)) {
        if (Math.hypot(c.x - x, c.y - y) < 0.018) {
          if (placeOnSquare(c, sq)) changed(`The ${c.colour} cube is on square ${sq}, level ${c.slot.level}.`);
          else { c.x = x - 0.04; placeCube(c); changed(`Square ${sq} already has 3 cubes.`); }
          break;
        }
      }
    }
    drag = null; controls.enabled = true;
  });
  // Wheel: zoom in or out by the same step every time (10 %), between 5 cm and 3 m from the point looked at.
  // Shift + wheel over a cube turns the cube 15° instead.
  el.addEventListener('wheel', e => {
    e.preventDefault();
    if (e.shiftKey) {
      pick(e); const hits = ray.intersectObjects(cubes.filter(c => !c.slot).map(c => c.mesh), true);
      if (hits.length) { const c = hits[0].object.userData.cube; select(c); c.yaw += (e.deltaY + e.deltaX > 0 ? 1 : -1) * 15 * Math.PI / 180; placeCube(c); }
      return;
    }
    if (!e.deltaY) return;
    const now = performance.now(); if (now - (el._lastZoom || 0) < 40) return; el._lastZoom = now;   // one step per notch
    const off = userCam.position.clone().sub(controls.target), d = off.length();
    const nd = Math.min(controls.maxDistance, Math.max(controls.minDistance, d * (e.deltaY > 0 ? 1.1 : 1 / 1.1)));
    userCam.position.copy(controls.target).add(off.multiplyScalar(nd / d)); controls.update();
  }, { passive: false });
  el.addEventListener('dblclick', e => { pick(e); const hits = ray.intersectObjects(cubes.filter(c => topOfStack(c)).map(c => c.mesh), true); if (hits.length) removeCube(hits[0].object.userData.cube); });
  el.tabIndex = 0;
}

// ---------------------------------------------------------------- station camera
// The camera on its stand in the 3D view can be hidden (it is never in the camera's own picture).
const camModel = [];
// Rulers on the bench beside the board, to compare the simulated board with the real one. 0 is the board's
// back right corner (the robot's right, as in the board measurements above): one ruler along the length
// (back to front), one along the width (right to left). Layer 1: only the 3D view shows them.
const rulerParts = [];
function rulerTexture(lengthMm, title) {
  const PX = 4, W = Math.round(lengthMm * PX) + 40, H = 150, c = document.createElement('canvas'); c.width = W; c.height = H;
  const g = c.getContext('2d'), x0 = 20;
  g.fillStyle = 'rgba(255,253,240,0.92)'; g.fillRect(0, 0, W, H);
  g.strokeStyle = '#222'; g.fillStyle = '#222'; g.lineWidth = 2; g.textAlign = 'center'; g.textBaseline = 'top';
  for (let mm = 0; mm <= lengthMm + 0.01; mm++) {
    const x = x0 + mm * PX, len = mm % 50 === 0 ? 46 : mm % 10 === 0 ? 34 : mm % 5 === 0 ? 22 : 12;
    g.lineWidth = mm % 10 === 0 ? 2.5 : 1.2; g.beginPath(); g.moveTo(x, 0); g.lineTo(x, len); g.stroke();
    if (mm % 10 === 0) { g.font = (mm % 50 === 0 ? 'bold 30px' : '22px') + ' Arial'; g.fillText(String(mm), x, 50); }
  }
  const end = x0 + lengthMm * PX;          // the exact end (388 / 259 mm) marked in red
  g.strokeStyle = '#c0392b'; g.lineWidth = 3; g.beginPath(); g.moveTo(end, 0); g.lineTo(end, 60); g.stroke();
  g.fillStyle = '#c0392b'; g.font = 'bold 26px Arial'; g.textAlign = 'right'; g.fillText(lengthMm.toFixed(1).replace('.0', '') + ' mm', end - 8, 112);
  g.fillStyle = '#222'; g.textAlign = 'left'; g.font = '24px Arial'; g.fillText(title, x0 + 4, 112);
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8;
  return { tex: t, w: W / PX / 1000, h: H / PX / 1000, x0: x0 / PX / 1000 };
}
function rulers(z) {
  const s = GEO.sheet, Lmm = (s.xmax - s.xmin) * 1000, Wmm = (s.ymax - s.ymin) * 1000;
  const mat = r => new THREE.MeshBasicMaterial({ map: r.tex, transparent: true, depthWrite: false });
  // length: along the robot's right edge, 0 at the back
  const a = rulerTexture(Lmm, 'Length: from the BACK edge (robot side) to the front');
  const ma = new THREE.Mesh(new THREE.PlaneGeometry(a.w, a.h), mat(a));
  ma.position.set(s.xmin - a.x0 + a.w / 2, s.ymin - 0.002 - a.h / 2, z + 0.0004);
  // (canvas top = +y: the ticks start at the board edge)
  // width: along the front edge, 0 at the robot's right
  const b = rulerTexture(Wmm, 'Width: from the RIGHT edge (robot’s right) to the left');
  const mb = new THREE.Mesh(new THREE.PlaneGeometry(b.w, b.h), mat(b));
  mb.rotation.z = Math.PI / 2; mb.position.set(s.xmax + 0.002 + b.h / 2, s.ymin - b.x0 + b.w / 2, z + 0.0004);
  // where things are, in the same board millimetres
  const c = document.createElement('canvas'); c.width = 1100; c.height = 330;
  const g = c.getContext('2d'); g.fillStyle = 'rgba(255,253,240,0.92)'; g.fillRect(0, 0, c.width, c.height);
  const back = x => ((x - s.xmin) * 1000).toFixed(1).replace('.0', ''), right = y => ((y - s.ymin) * 1000).toFixed(1).replace('.0', '');
  const lines = ['Simulated board, in mm from its BACK RIGHT corner (0, 0):', 'from the back / from the right',
    `Robot base centre:  ${back(0)} / ${right(0)}`]
    .concat(Object.entries(GEO.squares).map(([k, [x, y]]) => `Hole ${k} centre:  ${back(x)} / ${right(y)}   (${GEO.squareMm} mm square)`))
    .concat([`Board ${Lmm.toFixed(0)} x ${Wmm.toFixed(0)} mm, ${(GEO.holeDepth * 1000).toFixed(0)} mm thick`]);
  g.fillStyle = '#222'; g.textBaseline = 'top';
  lines.forEach((l, i) => { g.font = i === 0 ? 'bold 34px Arial' : i === 1 ? 'italic 26px Arial' : '32px Arial'; g.fillText(l, 22, 14 + i * 44 + (i > 1 ? 8 : 0)); });
  const tc = new THREE.CanvasTexture(c); tc.colorSpace = THREE.SRGBColorSpace; tc.anisotropy = 8;
  const W = 0.20, mc = new THREE.Mesh(new THREE.PlaneGeometry(W, W * c.height / c.width), new THREE.MeshBasicMaterial({ map: tc, transparent: true, depthWrite: false }));
  mc.rotation.z = Math.PI / 2;   // reads across, seen from above with the robot at the top (Board from above)
  mc.position.set(s.xmin + 0.05 + W * c.height / c.width / 2, s.ymin - a.h - 0.015 - W / 2, z + 0.0004);
  for (const m of [ma, mb, mc]) { m.layers.set(1); scene.add(m); rulerParts.push(m); }
  axesMarker(z);
}
// The robot's X, Y, Z directions (as used by move_pose, Straight line and the Grip point), drawn on the bench
// beside the board: X forward (red), Y to the robot's left (green), Z up (blue). The origin of the robot's
// coordinates is the centre of its base, on the board.
function axesMarker(z) {
  const o = new THREE.Vector3(0.12, GEO.sheet.ymin - 0.135, z + 0.002), L = 0.08;
  const arrow = (dir, col) => {      // a solid arrow (shaft and head), from o along dir
    const g = new THREE.Group(), m = new THREE.MeshStandardMaterial({ color: col, roughness: 0.5 });
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.0025, 0.0025, L - 0.018, 16), m); shaft.position.y = (L - 0.018) / 2;
    const head = new THREE.Mesh(new THREE.ConeGeometry(0.007, 0.018, 20), m); head.position.y = L - 0.009;
    g.add(shaft, head); g.position.copy(o);
    g.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir); return g;
  };
  const label = (text, col, pos) => {
    const c = document.createElement('canvas'); c.width = 128; c.height = 128;
    const g = c.getContext('2d'); g.fillStyle = 'rgba(255,255,255,0.9)'; g.beginPath(); g.arc(64, 64, 54, 0, 7); g.fill();
    g.fillStyle = col; g.font = 'bold 84px Arial'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(text, 64, 69);
    const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace;
    const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: t, depthTest: false })); sp.scale.setScalar(0.026); sp.position.copy(pos); sp.renderOrder = 5;
    return sp;
  };
  const c = document.createElement('canvas'); c.width = 560; c.height = 96;
  const g = c.getContext('2d'); g.fillStyle = '#333'; g.font = '30px Arial'; g.textBaseline = 'top';
  g.fillText('Robot axes: X forward, Y left, Z up', 6, 6); g.font = '24px Arial'; g.fillText('(0, 0, 0) = centre of the robot base', 6, 50);
  const tc = new THREE.CanvasTexture(c); tc.colorSpace = THREE.SRGBColorSpace;
  const note = new THREE.Mesh(new THREE.PlaneGeometry(0.14, 0.024), new THREE.MeshBasicMaterial({ map: tc, transparent: true, depthWrite: false }));
  note.position.set(o.x + 0.03, o.y - 0.08, z + 0.0005);
  const parts = [arrow(new THREE.Vector3(1, 0, 0), 0xd62728), arrow(new THREE.Vector3(0, 1, 0), 0x2ca02c), arrow(new THREE.Vector3(0, 0, 1), 0x1f77b4),
    label('X', '#d62728', o.clone().add(new THREE.Vector3(L + 0.016, 0, 0.004))),
    label('Y', '#2ca02c', o.clone().add(new THREE.Vector3(0, L + 0.016, 0.004))),
    label('Z', '#1f77b4', o.clone().add(new THREE.Vector3(0, 0, L + 0.016))), note];
  for (const p of parts) { p.traverse(q => q.layers.set(1)); scene.add(p); rulerParts.push(p); }
}
// ---------------------------------------------------------------- grip hints (3D view only)
// Near a cube: a line round it at its middle height and an arrow pointing at it (where the fingers should close),
// and a note: how far the fingers are from the middle. Carrying a cube over A, B or C: an outline where it should
// be let go and the gap to the cube (or hole bottom) below. Layer 1: the station camera never sees them.
// Not shown when the 3D arm is a real robot (shadow, digital twin).
let hintsOn = true, hint = null;
export function setGripHints(on) { hintsOn = on; }
function makeHint() {
  const g = new THREE.Group(), h = GEO.cube / 2 + 0.0025;
  const ring = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints([[-h, -h], [h, -h], [h, h], [-h, h]].map(([x, y]) => new THREE.Vector3(x, y, 0))),
    new THREE.LineBasicMaterial({ color: 0x22c55e }));
  const arrow = new THREE.ArrowHelper(new THREE.Vector3(-1, 0, 0), new THREE.Vector3(0, 0, 0), 0.03, 0x22c55e, 0.011, 0.008);
  const ghost = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(GEO.cube, GEO.cube, GEO.cube)),
    new THREE.LineBasicMaterial({ color: 0x22c55e }));
  for (const o of [ring, arrow, ghost]) { o.traverse(q => { q.layers.set(1); q.renderOrder = 6; if (q.material) { q.material.depthTest = false; q.material.transparent = true; } }); g.add(o); }
  scene.add(g); hint = { ring, arrow, ghost, el: document.getElementById('griphint'), last: '' };
}
const HINT_COL = { ok: 0x22c55e, warn: 0xf59e0b, bad: 0xdc2626 };
function stepHints() {
  if (!hint) makeHint();
  hint.ring.visible = hint.arrow.visible = hint.ghost.visible = false;
  let text = '', col = 'ok';
  if (hintsOn && !robot.shadow) {
    const G = toolFrame().G;
    if (robot.held) {
      const c = robot.held;
      let where = null;
      for (const [sq, [x, y]] of Object.entries(GEO.squares)) { const d = Math.hypot(c.x - x, c.y - y); if (d < 0.03 && (!where || d < where.d)) where = { sq, x, y, d }; }
      const level = where ? stackCount(where.sq) + 1 : 0;
      if (where && level <= 3) {
        const rest = -GEO.holeDepth + GEO.cube / 2 + (level - 1) * GEO.cube, gap = (c.z - rest) * 1000;
        const below = level === 1 ? 'the bottom of the hole' : 'the cube below';
        hint.ghost.position.set(where.x, where.y, rest + 0.003); hint.ghost.visible = true;
        if (gap < -0.5) { text = `${(-gap).toFixed(0)} mm INTO ${below}: too low, a real cube would be squashed`; col = 'bad'; }
        else if (gap < 1.5) { text = `touching ${below}: let go 2 to 4 mm higher`; col = 'warn'; }
        else if (gap <= 6) { text = `let go here: ${gap.toFixed(0)} mm above ${below}`; col = 'ok'; }
        else { text = `${gap.toFixed(0)} mm above ${below}: go down to 2 to 4 mm above it before letting go`; col = 'warn'; }
        text = `Square ${where.sq}, level ${level}: ` + text;
        if (where.d > 0.004) { text += ` · ${(where.d * 1000).toFixed(0)} mm off the middle of ${where.sq}`; if (col === 'ok') col = 'warn'; }
      }
    } else {
      let best = null;
      for (const c of cubes) {
        if (c.shape || (c.slot && stackCount(c.slot.sq) !== c.slot.level)) continue;      // cubes only, top of a stack only
        const dxy = Math.hypot(c.x - G[0], c.y - G[1]), dz = G[2] - c.z;
        if (dxy < 0.03 && dz > -0.02 && dz < 0.06 && (!best || dxy < best.dxy)) best = { c, dxy, dz };
      }
      if (best) {
        const c = best.c, off = best.dz * 1000;
        hint.ring.position.set(c.x, c.y, c.z); hint.ring.rotation.set(0, 0, c.yaw); hint.ring.visible = true;
        hint.arrow.position.set(c.x + 0.045, c.y, c.z); hint.arrow.visible = true;
        if (Math.abs(off) <= 2) { text = 'Fingers at the middle of the cube: grip here'; col = 'ok'; }
        else if (off > 0) { text = `Fingers ${off.toFixed(0)} mm above the middle of the cube (the arrow)` + (off <= 10 ? ': the cube would hang lower and be let go lower' : ''); col = 'warn'; }
        else { text = `Fingers ${(-off).toFixed(0)} mm below the middle of the cube`; col = 'warn'; }
        if (best.dxy > 0.005) text += ` · ${(best.dxy * 1000).toFixed(0)} mm off its centre`;
      }
    }
  }
  const c3 = HINT_COL[col];
  hint.ring.material.color.setHex(c3); hint.ghost.material.color.setHex(c3); hint.arrow.setColor(c3);
  if (hint.el && (text + col) !== hint.last) { hint.last = text + col; hint.el.textContent = text; hint.el.className = text ? col : ''; }
}

export function showRulers(on) { for (const m of rulerParts) m.visible = on; }
export function showCameraModel(on) { for (const m of camModel) m.visible = on; }
// A real USB camera (real.js) can replace the station camera: frames then come from it.
let externalCamera = null;
export function setExternalCamera(fn) { externalCamera = fn; }
export function renderCameraFrame(w, h) {
  if (externalCamera) { const buf = externalCamera(w, h); if (buf) return buf; }
  if (target.width !== w || target.height !== h) target.setSize(w, h);
  renderer.setRenderTarget(target); renderer.render(scene, stationCam); renderer.setRenderTarget(null);
  const buf = new Uint8Array(w * h * 4); renderer.readRenderTargetPixels(target, 0, 0, w, h, buf);
  return buf;
}
export let previewPaused = false;
export function pausePreview(on) { previewPaused = on; }
function drawPreview() {
  if (previewPaused || !previewCanvas || previewCanvas.offsetParent === null) return;
  const w = 320, h = 180, buf = renderCameraFrame(w, h), img = previewCtx.createImageData(w, h);
  for (let r = 0; r < h; r++) img.data.set(buf.subarray((h - 1 - r) * w * 4, (h - r) * w * 4), r * w * 4);
  previewCtx.putImageData(img, 0, 0);
}
export function stationCameraPosition() { return GEO.camera.pos; }
export const armBlocked = j => blocked(j);
