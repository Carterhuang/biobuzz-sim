// BIOBUZZ web client: renders the server's MuJoCo state with three.js and sends key state.
import * as THREE from "./vendor/three.module.js";
import { OrbitControls } from "./vendor/OrbitControls.js";

const $ = (id) => document.getElementById(id);
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);              // MuJoCo is Z-up

// ---------------------------------------------------------------- renderer
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
$("view").appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x1b1f24);
const camera = new THREE.PerspectiveCamera(50, 1, 0.02, 80);
const FIELD_CAM = { pos: [0, -5.2, 4.6], target: [0, 0, 0.3] };
camera.position.set(...FIELD_CAM.pos);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(...FIELD_CAM.target);
scene.add(new THREE.HemisphereLight(0xdfe7f0, 0x30343a, 1.3));
const sun = new THREE.DirectionalLight(0xffffff, 1.6);
sun.position.set(2.5, -3.5, 7);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -3.2, right: 3.2, top: 3.2, bottom: -3.2, near: 1, far: 15 });
scene.add(sun);

function resize() {
  renderer.setSize(window.innerWidth, window.innerHeight);
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
}
window.addEventListener("resize", resize);
resize();

// ---------------------------------------------------------------- scene from the MuJoCo model
const bodies = [];
let robotId = -1;
const DESIGNS = ["rev", "andymark", "gobilda"];
let design = DESIGNS.includes(localStorage.getItem("robot")) ? localStorage.getItem("robot") : "rev";
let loadedDesign = null, loadingDesign = null;

function clearScene() {
  for (const o of bodies) {
    o.traverse((c) => { if (c.isMesh && c.geometry && !c.geometry.userData.shared) c.geometry.dispose(); });
    scene.remove(o);
  }
  bodies.length = 0; robotId = -1;
}

const ASSET_V = new URL(import.meta.url).search;     // "?v=<content hash>" from the page: new deploy, fresh scenes
async function loadScene(key) {
  loadingDesign = key;
  const [meta, bin] = await Promise.all([
    fetch(new URL(`/static/scene_${key}.json${ASSET_V}`, location.origin)).then((r) => r.json()),   // origin never carries user:pass@
    fetch(new URL(`/static/scene_${key}.bin${ASSET_V}`, location.origin)).then((r) => r.arrayBuffer()),
  ]);
  clearScene();
  const geoms = meta.meshes.map((mm) => {
    const v = new Float32Array(bin, mm.offset, mm.nvert * 3);
    const f = new Uint32Array(bin, mm.offset + mm.nvert * 12, mm.nface * 3);
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(v, 3));
    g.setIndex(new THREE.BufferAttribute(f, 1));
    g.computeVertexNormals();
    return g;
  });
  for (const b of meta.bodies) {
    const o = new THREE.Group();
    o.name = b.name;
    if (b.name === "robot") robotId = b.id;
    scene.add(o);
    bodies.push(o);
  }
  const mats = new Map();
  for (const g of meta.geoms) {
    let geo;
    const s = g.size;
    if (g.type === "box") geo = new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]);
    else if (g.type === "sphere") geo = new THREE.SphereGeometry(s[0], 20, 14);
    else if (g.type === "cylinder") geo = new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 24).rotateX(Math.PI / 2);
    else geo = geoms[g.mesh];
    const key = g.rgba.join(",");
    if (!mats.has(key)) {
      const transparent = g.rgba[3] < 0.99;
      mats.set(key, new THREE.MeshStandardMaterial({
        color: new THREE.Color(g.rgba[0], g.rgba[1], g.rgba[2]), roughness: 0.65, metalness: 0.05,
        transparent, opacity: g.rgba[3], depthWrite: !transparent, side: transparent ? THREE.DoubleSide : THREE.FrontSide,
      }));
    }
    const mesh = new THREE.Mesh(geo, mats.get(key));
    mesh.position.set(...g.pos);
    mesh.quaternion.set(g.quat[1], g.quat[2], g.quat[3], g.quat[0]);
    mesh.castShadow = g.body !== 0 || g.type !== "box" || s[2] > 0.01;
    mesh.receiveShadow = true;
    bodies[g.body].add(mesh);
  }
  loadedDesign = key; loadingDesign = null;
  for (const b of document.querySelectorAll("[data-robot]")) b.classList.toggle("on", b.dataset.robot === key);
}

// ---------------------------------------------------------------- connection
let ws, lastHud = null;
const keys = {};
const KEYMAP = { KeyW: "w", KeyS: "s", KeyA: "a", KeyD: "d", Space: "space", KeyG: "g", KeyQ: "q",
                 ShiftLeft: "shift", ShiftRight: "shift" };
const ACTIONS = { KeyE: "intake", KeyF: "autorange", ArrowUp: "rpm_up", ArrowDown: "rpm_down", KeyM: "start", KeyR: "reset" };

function send(obj) { if (ws && ws.readyState === 1) ws.send(JSON.stringify(obj)); }
function sendKeys() { send({ type: "keys", keys }); }

function banner(text) {
  $("banner").textContent = text;
  $("banner").style.display = text ? "block" : "none";
}

function connect() {
  ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws?robot=${design}`);
  ws.binaryType = "arraybuffer";
  ws.onopen = () => banner("");
  ws.onmessage = (ev) => {
    if (typeof ev.data !== "string") return applyPoses(new Float32Array(ev.data));
    const msg = JSON.parse(ev.data);
    if (msg.type === "hud") updateHud(msg);
    else if (msg.type === "error") banner(msg.message);
  };
  ws.onclose = (ev) => {
    if (ev.code === 4429 || ev.code === 4401) return;
    banner("Disconnected. Reconnecting…");
    setTimeout(connect, 2000);
  };
}

function applyPoses(a) {
  if (a.length !== bodies.length * 7) return;          // mid-switch between robot designs
  for (let i = 0; i < bodies.length; i++) {
    const k = i * 7;
    bodies[i].position.set(a[k], a[k + 1], a[k + 2]);
    bodies[i].quaternion.set(a[k + 4], a[k + 5], a[k + 6], a[k + 3]);
  }
}

window.addEventListener("keydown", (e) => {
  if (e.repeat) { if (KEYMAP[e.code] || e.code === "Space") e.preventDefault(); return; }
  if (KEYMAP[e.code]) { keys[KEYMAP[e.code]] = true; sendKeys(); e.preventDefault(); }
  else if (ACTIONS[e.code]) { send({ type: "action", name: ACTIONS[e.code] }); e.preventDefault(); }
  else if (e.code === "KeyC") cycleCamera();
  else if (e.code === "KeyH") $("help").style.display = $("help").style.display === "none" ? "" : "none";
});
window.addEventListener("keyup", (e) => {
  if (KEYMAP[e.code]) { keys[KEYMAP[e.code]] = false; sendKeys(); }
});
window.addEventListener("blur", () => { for (const k in keys) keys[k] = false; sendKeys(); });

$("b-start").onclick = () => send({ type: "action", name: "start" });
$("b-reset").onclick = () => send({ type: "action", name: "reset" });
$("b-demo").onclick = () => send({ type: "action", name: "demo" });
$("b-cam").onclick = () => cycleCamera();
for (const b of document.querySelectorAll("[data-robot]")) b.onclick = () => {
  if (b.dataset.robot === design) return;
  design = b.dataset.robot; localStorage.setItem("robot", design);
  banner("Loading robot…");
  send({ type: "action", name: `robot:${design}` });
};
for (const b of document.querySelectorAll("[data-scn]")) b.onclick = () => send({ type: "action", name: `scenario:${b.dataset.scn}` });
for (const b of document.querySelectorAll("button")) b.addEventListener("mouseup", () => b.blur());

// ---------------------------------------------------------------- HUD
const fmtTime = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, "0")}`;
function updateHud(h) {
  lastHud = h;
  if (h.design !== loadedDesign && h.design !== loadingDesign) {
    loadScene(h.design).then(() => banner("")).catch((e) => banner("Failed to load the robot: " + e));
  }
  $("robotname").textContent = h.design_label;
  $("robotnotes").textContent = h.design_notes;
  $("robotsrc").textContent = h.design_source;
  $("clock").textContent = h.remaining == null ? "--:--" : fmtTime(h.remaining);
  $("period").textContent = h.demo ? `${h.period} · demo` : h.period;
  $("red").textContent = h.red; $("blue").textContent = h.blue;
  const live = h.remaining != null && !h.final;
  for (const c of ["red", "blue"]) {
    const r = h.rp[c];
    const res = r.result === "win" ? "WIN" : r.result === "tie" ? "TIE" : "LOSS";
    const chip = (on, txt, tip) => `<span class="chip${on ? " on" : ""}" title="${tip}">${txt}</span>`;
    $(`rp-${c}`).innerHTML = `<b>${r.total}</b> RP${live ? " (live)" : ""}<div class="chips">` +
      chip(r.result_rp > 0, res, "WIN 3 RP, TIE 1 RP") + chip(r.swarm, "SWARM", `LEAVE + PARK points ≥ ${h.thresholds.swarm}`) +
      chip(r.pollinator1, "P1", `POLLINATOR 1: ≥ ${h.thresholds.p1} TIPS`) + chip(r.pollinator2, "P2", `POLLINATOR 2: ≥ ${h.thresholds.p2} TIPS`) + "</div>";
  }
  const rr = h.rp.red, t = h.thresholds;
  $("rpprog").textContent = `swarm ${rr.swarm_points}/${t.swarm} pts · tips ${rr.tips}/${rr.tips >= t.p1 ? t.p2 : t.p1}`;
  $("stored").textContent = `${h.stored}/4 pollen · intake ${h.intake ? "ON" : "off"}`;
  const aim = `aim ${h.aim > 0 ? "+" : ""}${h.aim}°`;
  if (h.launcher === "catapult") {
    $("flylabel").textContent = "Catapult";
    $("fly").innerHTML = `wind ${h.wind}% ${h.ready ? '<span class="ready">LOADED</span>' : ""}`;
    $("range").innerHTML = `fixed · ${h.dist.toFixed(2)} m (sweet spot ${h.best_dist.toFixed(2)}) · ${aim}`;
  } else {
    $("flylabel").textContent = "Flywheel";
    $("fly").innerHTML = `${h.fly} / ${h.fly_target} rpm ${h.ready ? '<span class="ready">READY</span>' : ""}`;
    $("range").textContent = `${h.auto_range ? "auto" : "manual"} · ${h.dist.toFixed(2)} m · ${aim}`;
  }
  $("up").textContent = h.up;
  $("tips").textContent = `${h.tips} tips · ${h.nectar_left} nectar left`;
  $("speed").textContent = `${h.speed.toFixed(2)} m/s · ${h.shots} shots`;
  $("rtf").textContent = `${h.rtf.toFixed(2)}× real time`;
  $("b-demo").classList.toggle("on", h.demo);
  for (const b of document.querySelectorAll("[data-scn]")) b.classList.toggle("on", b.dataset.scn === h.scenario_key);
  const cap = $("caption");
  if (h.scenario) {
    cap.innerHTML = `<div class="t">Scoring demo · ${h.scenario}</div>${h.caption}<div class="hint">Drive (W A S D) or press Reset to stop.</div>`;
    cap.style.display = "block";
  } else cap.style.display = "none";
  const fk = JSON.stringify(h.focus);
  if (h.focus && fk !== lastFocus && camMode !== 0) {
    const f = new THREE.Vector3(...h.focus);
    camGoal = { target: f, pos: f.clone().add(new THREE.Vector3(0.7, -1.9, 1.35)), until: performance.now() + 3000 };
  }
  lastFocus = fk;
  const f = $("final");
  if (h.final) {
    const b = h.breakdown;
    f.innerHTML = `<h2>Final · red ${h.red} – blue ${h.blue}</h2>
      <dl><dt>Auto</dt><dd>${b.auto_points} (leave ${b.leave * 3}, park ${b.park_auto * 5}, tips ${b.tips_auto}×20)</dd>
      <dt>Teleop tips</dt><dd>${b.tips_teleop} × 20</dd><dt>In cell</dt><dd>${b.cell_pieces} × 2</dd>
      <dt>Garden</dt><dd>${b.garden_pieces} × 1</dd><dt>Flowers</dt><dd>${b.flower_points + b.bottom_nectar_bonus}</dd>
      <dt>Park</dt><dd>${b.park_teleop * 5}</dd></dl>
      <h3>Ranking points</h3>
      <dl>${["red", "blue"].map((c) => { const r = h.rp[c];
        return `<dt>${c}</dt><dd><b>${r.total}</b> = ${r.result} ${r.result_rp} + swarm ${r.swarm} (${r.swarm_points}/${h.thresholds.swarm} pts)` +
               ` + pollinator ${r.pollinator1 + r.pollinator2} (${r.tips} tip${r.tips === 1 ? "" : "s"})</dd>`; }).join("")}</dl>
      <div class="buttons"><button onclick="this.closest('#final').style.display='none'">Close</button></div>`;
    if (!f.dataset.shown) { f.style.display = "block"; f.dataset.shown = "1"; }
  } else { f.style.display = "none"; delete f.dataset.shown; }
}

// ---------------------------------------------------------------- cameras
let camMode = 1;   // 0 chase, 1 field (start here), 2 free orbit. Every mode except chase can be dragged/zoomed; C cycles
let camGoal = null, lastFocus = "null";   // a scoring demo glides the camera to what it shows
const CAM_NAMES = ["chase", "field", "free"];
function cycleCamera() {
  camMode = (camMode + 1) % 3;
  camGoal = null;
  if (camMode === 1) { camera.position.set(...FIELD_CAM.pos); controls.target.set(...FIELD_CAM.target); }
  banner(`Camera: ${CAM_NAMES[camMode]}`); setTimeout(() => banner(""), 900);
}
const tmp = new THREE.Vector3();
function updateCamera() {
  if (camGoal) {
    if (performance.now() > camGoal.until) camGoal = null;
    else {                                   // frame-rate independent glide, ~90% there after 1.2 s
      const now = performance.now(), dt = Math.min(0.2, (now - (camGoal.last || now)) / 1000); camGoal.last = now;
      const k = 1 - Math.exp(-dt / 0.5);
      camera.position.lerp(camGoal.pos, k); controls.target.lerp(camGoal.target, k); return;
    }
  }
  if (camMode !== 0 || robotId < 0) return;
  const r = bodies[robotId];
  const fwd = new THREE.Vector3(1, 0, 0).applyQuaternion(r.quaternion);   // robot front = intake end (W direction)
  fwd.z = 0; fwd.normalize();
  // Trail behind the robot so W drives away from the camera. While aiming/shooting (Space or G held),
  // swing round to look over the launcher, which fires out of the rear, toward the hive.
  const look = (keys.space || keys.g) ? fwd.clone().negate() : fwd;
  const want = tmp.copy(r.position).addScaledVector(look, -1.5).add(new THREE.Vector3(0, 0, 1.05));
  camera.position.lerp(want, 0.08);
  controls.target.lerp(new THREE.Vector3().copy(r.position).addScaledVector(look, 0.7).add(new THREE.Vector3(0, 0, 0.35)), 0.12);
}

function frame() {
  updateCamera();
  controls.update();
  renderer.render(scene, camera);
  requestAnimationFrame(frame);
}

loadScene(design).then(() => { $("loading").remove(); connect(); frame(); })
  .catch((e) => { $("loading").textContent = "Failed to load the scene: " + e; });
