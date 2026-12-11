"""Writes cephalo2_site/: index.html (three.js viewer) + the Cephalo-2 GLBs as base64 JS it loads by relative path.
Rev 2026-12-03b: hand picker per arm (hand3 S3 / revolver tool hand / wheel hand / none), the belly rotor with the accepted drives
in its four modes, coupler rev B.7 on every tip.  Run python3 cephalo2_hands.py first (it writes the GLBs and cephalo2_tips.json)."""
import os, json, base64

REV = "2026-12-11"
HTML = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Cephalo-2 3D model</title>
<link rel="artifact-thumbnail" href="thumb.jpg">
<style>
 :root{--bg:#e9edf1;--panel:rgba(255,255,255,.92);--ink:#15171a;--mute:#4a5058;--line:#c5ccd4;--btn:#fff}
 @media (prefers-color-scheme: dark){:root:not([data-theme="light"]){--bg:#1b1e22;--panel:rgba(36,40,46,.94);--ink:#eef1f4;--mute:#a7afb8;--line:#4a525c;--btn:#2a2f36}}
 :root[data-theme="dark"]{--bg:#1b1e22;--panel:rgba(36,40,46,.94);--ink:#eef1f4;--mute:#a7afb8;--line:#4a525c;--btn:#2a2f36}
 html,body{margin:0;height:100%;overflow:hidden;background:var(--bg);font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;color:var(--ink)}
 #c{position:fixed;inset:0;touch-action:none}
 #bar{position:fixed;top:10px;left:10px;right:10px;display:flex;flex-wrap:wrap;gap:6px;align-items:center;pointer-events:none}
 #bar>*{pointer-events:auto}
 h1{font-size:16px;margin:0 6px 0 0;font-weight:700;background:var(--panel);padding:6px 10px;border-radius:8px}
 h1 span{font-weight:400;font-size:12px;color:var(--mute)}
 button,select{font:inherit;font-size:13px;border:1px solid var(--line);background:var(--btn);color:var(--ink);border-radius:8px;padding:6px 10px;cursor:pointer}
 select{padding:3px 6px;font-size:12.5px}
 button.on{background:var(--ink);color:var(--bg);border-color:var(--ink)}
 .sep{font-size:12px;color:var(--mute);background:var(--panel);padding:6px 8px;border-radius:8px}
 .panel{position:fixed;bottom:10px;max-width:min(330px,calc(100vw - 20px));background:var(--panel);border-radius:10px;
        padding:10px 12px;font-size:12.5px;line-height:1.45;box-shadow:0 2px 10px rgba(0,0,0,.08);max-height:44vh;overflow:auto;box-sizing:border-box}
 #panel{left:10px} #hands{right:10px}
 .panel h2{font-size:13px;margin:0 0 6px}
 .panel label{display:flex;gap:6px;align-items:center;margin:2px 0;cursor:pointer}
 .row{display:flex;align-items:center;justify-content:space-between;gap:8px;margin:3px 0}
 .presets{display:flex;flex-wrap:wrap;gap:4px;margin-bottom:6px}
 .presets button{font-size:12px;padding:4px 8px}
 .sw{display:inline-block;width:11px;height:11px;border-radius:3px;border:1px solid rgba(0,0,0,.2)}
 #load{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;font-size:14px;color:var(--mute)}
 details summary{cursor:pointer;font-weight:600}
 .note{color:var(--mute);font-size:11.5px;margin-top:4px}
 @media (max-width:640px){ #hands{bottom:auto;top:120px;max-height:34vh} #panel{max-height:30vh} }
</style></head><body>
<canvas id="c"></canvas>
<div id="load">Loading Cephalo-2...</div>
<div id="bar">
 <h1>Cephalo-2 <span>REV</span></h1>
 <button id="b-stand" class="on">Standing</button>
 <button id="b-flight">Flying</button>
 <span class="sep">Belly rotor:</span>
 <button id="r-stowed" class="on">Stowed</button>
 <button id="r-legs">Tripod legs</button>
 <button id="r-bars">Dock bars</button>
 <button id="r-propeller">Propeller</button>
 <button id="b-xray">X-ray turret</button>
 <button id="b-spin">Auto-rotate</button>
 <button id="b-reset">Reset view</button>
</div>
<div id="hands" class="panel">
 <h2>Hands (any hand on any arm)</h2>
 <div class="presets">
  <button data-p="hand3">All hand3</button>
  <button data-p="wheels">4 wheels (arms 1, 3, 5, 7)</button>
  <button data-p="tool">Tool hand on arm 1</button>
  <button data-p="mix">Mix</button>
 </div>
 <div id="arms"></div>
 <div class="row"><span>hand3 grip layout</span><select id="h3lay"></select></div>
 <div class="row"><span>hand3 curl <b id="curlv">0 %</b></span><input type="range" id="curl" min="0" max="5" step="1" value="0" style="width:130px"></div>
 <label><input type="checkbox" id="toolout"> Tool hand: feed tool 1 out (90 mm)</label>
 <div class="note">hand3 is drawn from its full CAD: every finger's phalanges, pads, return bands and dowels, its root, winch screw and nut slider (the slider drops as the finger curls), and the cam sleeve at the chosen layout. The curl stops at 75 %: at 80 % the fingertips meet in every layout (curl_range_s3.py). The wheel stance is not solved yet: on these arms the servos cannot carry the robot on four wheels (wheelhand.md).</div>
</div>
<div id="panel" class="panel">
 <h2>Parts</h2>
 <div id="groups"></div>
 <details><summary>What is in Cephalo-2</summary>
 <ul style="padding-left:16px;margin:4px 0">
  <li><b>Arms</b>: rev 4 tentacles, 8 servo joints each, clutches, winch line, a camera in every tip bay.</li>
  <li><b>Coupler rev B.7</b> on every tip (orange: arm socket, nose ring and collar, locked; dark: the shared hand base with 3 motor bullets). Push the hand in, turn the collar 60°. The arm's ESC drives the hand's motor through the bullets, so motor hands swap.</li>
  <li><b>hand3 S3</b>: four fingers that are also a 9 in rotor, hub v3, a self-locking winch per finger, cam sleeve for four grip layouts. Drawn at full CAD resolution; use the grip-layout and curl controls in the Hands panel.</li>
  <li><b>Revolver tool hand (O1)</b>: five tool cartridges in a revolver cylinder, fed 90 mm out into a spinning barrel (selector, feed and spin servos). 347 g. Clocked 93° on the coupler. The study's decision is still open.</li>
  <li><b>Wheel hand</b>: Ø120 wheel on a T-Motor F60 through a 36:1 two-stage planetary, 289 g, run by the arm's ESC in wheel mode.</li>
  <li><b>Belly rotor</b>: 4-blade 22 in Scabbard rotor with its accepted drives (Nov 16): elevator on two GT2 loops, fold ring on three T8 lead screws, two STS3215, turret r 92, stow lift 185 mm. Four modes: stowed in the turret, tripod legs at 60°, dock / centaur bars, propeller.</li>
  <li><b>Turret</b>: scabbard cage, 5 cameras (4 side, 1 up) behind clear windows.</li>
 </ul>
 Estimated mass 14.8 kg with hand3 on all arms. Geometry only: the flight sim is not updated for these hands.
 </details>
</div>
<script>window.TIPS = TIPS_JSON;</script>
<script type="importmap">{"imports":{"three":"https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js",
"three/addons/":"https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/"}}</script>
<script type="module">
import * as THREE from 'three'; window.THREE_RC = THREE;
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
window.C2GLB = window.C2GLB || {};
function loadScript(src){ return new Promise((res, rej) => { const e = document.createElement('script'); e.src = src; e.onload = res; e.onerror = () => rej(new Error('missing ' + src)); document.head.appendChild(e); }); }
function b64(s){ const b = atob(s), u = new Uint8Array(b.length); for (let i = 0; i < b.length; i++) u[i] = b.charCodeAt(i); return u.buffer; }
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const canvas = document.getElementById('c');
const renderer = new THREE.WebGLRenderer({canvas, antialias:true});
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
const scene = new THREE.Scene(); scene.background = new THREE.Color(css('--bg') || '#e9edf1');
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => scene.background.set(css('--bg')));
const cam = new THREE.PerspectiveCamera(38, 1, 0.003, 30);      // near 3 mm: zooming onto a finger no longer slices it open
const controls = new OrbitControls(cam, canvas); controls.enableDamping = true; controls.minDistance = 0.03; window.C2VIEW = {cam, controls, renderer, scene};
scene.add(new THREE.HemisphereLight(0xffffff, 0xb8b2a8, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 2.2); sun.position.set(1.2, 2.5, 1.0); sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048); Object.assign(sun.shadow.camera, {left:-1, right:1, top:1, bottom:-1, near:0.1, far:6}); sun.shadow.bias = -0.0004; sun.shadow.normalBias = 0.0015; scene.add(sun);
const fill = new THREE.DirectionalLight(0xffffff, 0.6); fill.position.set(-1.5, 0.8, -1); scene.add(fill);
const ground = new THREE.Mesh(new THREE.PlaneGeometry(6, 6), new THREE.ShadowMaterial({opacity:0.18}));
ground.rotation.x = -Math.PI / 2; ground.receiveShadow = true; scene.add(ground);
const grid = new THREE.GridHelper(6, 24, 0x9aa3ad, 0xc3c9d0); grid.material.transparent = true; grid.material.opacity = 0.6; scene.add(grid);
const world = new THREE.Group(); world.rotation.x = -Math.PI / 2; scene.add(world);     // the CAD is z-up
const loader = new GLTFLoader();
async function parseKey(key){
  if (!window.C2GLB[key]) await loadScript(`cephalo2_${key}.js`);
  const buf = b64(window.C2GLB[key]); delete window.C2GLB[key];
  const g = await new Promise((res, rej) => loader.parse(buf, '', res, rej));
  return g.scene;
}
const groups = {};
function tag(root, gname){
  root.traverse(o => { if (o.isMesh){ o.castShadow = true; o.receiveShadow = true; o.material.side = THREE.DoubleSide;
    // parts that sit flush on another part (pads, inserts, pins, roots on the hub) share faces with it; a depth offset makes the
    // seated part win every pixel instead of flickering patches (z-fighting). Small parts win over the big part they sit on.
    const nm = (o.name || o.parent.name || '').toLowerCase(), col = nm.split('|')[1] || '';
    let u = 0;
    if (/^(tpu|brass|steel|alu|bell|band|root|lift)$/.test(col) || /^root\|/.test(nm)) u = 6;
    else if (/^slider\|/.test(nm)) u = 5;
    else { o.geometry.computeBoundingBox(); const d = o.geometry.boundingBox.getSize(new THREE.Vector3()).length() * (o.parent.scale ? o.parent.scale.x : 1);
      u = Math.max(0, Math.min(4, Math.round(2 * Math.log10(0.5 / Math.max(d, 1e-4))))); }
    if (u){ o.material = o.material.clone(); o.material.polygonOffset = true; o.material.polygonOffsetFactor = 0; o.material.polygonOffsetUnits = -u; }
    const g = gname || ((o.name || o.parent.name || '').split('|')[0] || 'body').replace(/_/g, ' ');
    o.userData.group = g; (groups[g] = groups[g] || []).push(o);
    if (g === 'turret shell' && !o.material.transparent) o.userData.shell = true; } });
  return root;
}
const POSES = ['stand', 'flight'], MODES = ['stowed', 'legs', 'bars', 'propeller'];
const bare = {}, rotors = {};
let toolProto = {}, wheelProto = null;
const H3 = window.TIPS.hand3, MM = 1;
const h3proto = {};                                                       // kind -> Group of meshes (hand3 frame)
const slots = {stand:[], flight:[]}, h3s = {stand:[], flight:[]}, h3r = {stand:[], flight:[]};
function mat(a){ const m = new THREE.Matrix4(); m.fromArray(a.flat()).transpose(); return m; }
function fixed(m){ const g = new THREE.Group(); g.matrixAutoUpdate = false; g.matrix.copy(m); return g; }
async function loadAll(){
  for (const m of MODES){ rotors[m] = tag(await parseKey('rotor_' + m)); rotors[m].visible = false; world.add(rotors[m]); }
  const h = await parseKey('hand3'); const meshes = []; h.traverse(o => { if (o.isMesh) meshes.push(o); });
  for (const o of meshes){ const k = (o.name || o.parent.name).split('|')[0]; (h3proto[k] = h3proto[k] || new THREE.Group()).add(o); o.position.set(0,0,0); o.rotation.set(0,0,0); o.scale.set(1,1,1); }
  for (const p of POSES){
    bare[p] = tag(await parseKey('bare_' + p)); bare[p].visible = false; world.add(bare[p]);
    for (let i = 0; i < 8; i++){
      const s = fixed(mat(window.TIPS[p].tips[i])); world.add(s); slots[p].push(s);
      const a = fixed(mat(window.TIPS[p].h3[i].static)); a.add(h3proto.static.clone(true)); tag(a, 'hands'); world.add(a); h3s[p].push(a);
      const r = fixed(mat(window.TIPS[p].h3[i].rotor)); world.add(r); h3r[p].push(r);
    }
  }
  for (const st of ['parked', 'out']) toolProto[st] = await parseKey('toolhand_' + st);
  wheelProto = await parseKey('wheelhand');
  const sel = document.getElementById('h3lay');
  H3.layouts.forEach((l, k) => { const o = document.createElement('option'); o.value = k; o.textContent = l.name; sel.appendChild(o); });
  document.getElementById('load').style.display = 'none';
}
let h3lay = H3.layouts.findIndex(l => l.name === 'cross'), h3curl = 0;
function buildRotor(p, i){
  const r = h3r[p][i]; r.clear();
  const L = H3.layouts[h3lay], c = H3.curls[h3curl], fk = 'finger' + String(Math.round(c * 100)).padStart(2, '0');
  r.add(h3proto.hub.clone(true));
  const sl = h3proto.sleeve.clone(true); sl.position.z = L.dz; r.add(sl);
  for (const az of L.az){
    const a = az * Math.PI / 180;
    for (const k of ['root', fk]){ const g = h3proto[k].clone(true); g.rotation.z = a; r.add(g); }
    const s = h3proto.slider.clone(true); s.rotation.z = a; s.position.z = -c * H3.stroke; r.add(s);
  }
  if (window.TIPS[p].h3[i].disc && h3curl === 0){                          // the 9 in rotor disc: only with straight fingers
    const t = new THREE.Mesh(new THREE.TorusGeometry(H3.disc.r, 0.0012, 4, 64), new THREE.MeshStandardMaterial({color:0x595e66}));
    t.position.z = H3.disc.z; r.add(t);
  }
  tag(r, 'hands');
}
const KINDS = {hand3:'hand3 S3', tool:'Revolver tool hand', wheel:'Wheel hand', none:'(empty socket)'};
let pose = 'stand', rmode = 'stowed', xray = false, spin = false, toolOut = false;
let loadout = Array(8).fill('hand3');
function buildSlot(p, i){
  const s = slots[p][i]; s.clear();
  const k = loadout[i];
  if (k === 'tool') s.add(tag(toolProto[toolOut ? 'out' : 'parked'].clone(true), 'hands'));
  if (k === 'wheel') s.add(tag(wheelProto.clone(true), 'hands'));
}
function refreshHands(){
  groups['hands'] = [];
  for (const p of POSES) for (let i = 0; i < 8; i++){ tag(h3s[p][i], 'hands'); buildRotor(p, i); buildSlot(p, i); }
  document.getElementById('curlv').textContent = Math.round(H3.curls[h3curl] * 100) + ' %';
  update();
}
const box3 = new THREE.Box3();
function update(){
  for (const p of POSES){
    bare[p].visible = p === pose;
    for (let i = 0; i < 8; i++){ const on = p === pose && loadout[i] === 'hand3'; h3s[p][i].visible = on; h3r[p][i].visible = on; slots[p][i].visible = p === pose; }
  }
  for (const m of MODES) rotors[m].visible = m === rmode;
  applyGroups(); setX(xray);
  let y = -0.62;
  if (pose === 'stand'){ scene.updateMatrixWorld(true); box3.makeEmpty(); box3.expandByObject(bare.stand); box3.expandByObject(rotors[rmode]);
    for (let i = 0; i < 8; i++){ if (loadout[i] === 'hand3'){ box3.expandByObject(h3s.stand[i]); box3.expandByObject(h3r.stand[i]); } else box3.expandByObject(slots.stand[i]); }
    y = box3.min.y; }
  ground.position.y = y; grid.position.y = y + 0.0005;
  document.getElementById('b-stand').classList.toggle('on', pose === 'stand');
  document.getElementById('b-flight').classList.toggle('on', pose === 'flight');
  for (const m of MODES) document.getElementById('r-' + m).classList.toggle('on', m === rmode);
  document.querySelectorAll('#arms select').forEach((s, i) => s.value = loadout[i]);
}
function setX(on){
  xray = on; document.getElementById('b-xray').classList.toggle('on', on);
  for (const o of groups['turret shell'] || []) if (o.userData.shell){
    o.material.transparent = on; o.material.opacity = on ? 0.18 : 1; o.material.depthWrite = !on; o.material.needsUpdate = true; o.castShadow = !on; }
}
function reset(){ if (pose === 'stand'){ cam.position.set(0.95, 0.55, 1.05); controls.target.set(0, -0.02, 0); } else { cam.position.set(1.25, 0.85, 1.4); controls.target.set(0, 0.12, 0); } controls.update(); }
const hidden = {};
function applyGroups(){ for (const g in groups) for (const o of groups[g]) if (o.isMesh) o.visible = !hidden[g]; }
const PRESETS = {hand3:Array(8).fill('hand3'), wheels:[0,1,2,3,4,5,6,7].map(i => i % 2 ? 'hand3' : 'wheel'),
  tool:[0,1,2,3,4,5,6,7].map(i => i === 0 ? 'tool' : 'hand3'), mix:['wheel','tool','hand3','hand3','wheel','tool','hand3','hand3']};
const SW = {"turret shell":"#eeeeea","arms":"#3866c7","hands":"#2a2b2f","bayonet connectors":"#f28c26","belly rotor":"#2a2b2f","rotor drives":"#386bc7","scabbard cage":"#c7ccd3","cameras":"#d83020","body":"#8c9299"};
async function main(){
  await loadAll();
  const box = document.getElementById('groups');
  for (const g of Object.keys(SW)){
    const l = document.createElement('label');
    l.innerHTML = `<input type="checkbox" checked> <span class="sw" style="background:${SW[g]}"></span> ${g}`;
    l.querySelector('input').onchange = e => { hidden[g] = !e.target.checked; applyGroups(); };
    box.appendChild(l);
  }
  const arms = document.getElementById('arms');
  for (let i = 0; i < 8; i++){
    const r = document.createElement('div'); r.className = 'row';
    r.innerHTML = `<span>Arm ${i + 1}</span><select>${Object.entries(KINDS).map(([k, v]) => `<option value="${k}">${v}</option>`).join('')}</select>`;
    r.querySelector('select').onchange = e => { loadout[i] = e.target.value; refreshHands(); };
    arms.appendChild(r);
  }
  document.querySelectorAll('.presets button').forEach(b => b.onclick = () => { loadout = PRESETS[b.dataset.p].slice(); refreshHands(); });
  document.getElementById('h3lay').value = h3lay;
  document.getElementById('h3lay').onchange = e => { h3lay = +e.target.value; refreshHands(); };
  document.getElementById('curl').oninput = e => { h3curl = +e.target.value; refreshHands(); };
  document.getElementById('toolout').onchange = e => { toolOut = e.target.checked; refreshHands(); };
  refreshHands(); reset();
}
function err(e){ document.getElementById('load').style.display = 'flex'; document.getElementById('load').textContent = 'Could not load the model: ' + e; }
for (const m of MODES) document.getElementById('r-' + m).onclick = () => { rmode = m; update(); };
document.getElementById('b-stand').onclick = () => { pose = 'stand'; rmode = 'stowed'; update(); reset(); };
document.getElementById('b-flight').onclick = () => { pose = 'flight'; rmode = 'propeller'; update(); reset(); };
document.getElementById('b-xray').onclick = () => setX(!xray);
document.getElementById('b-spin').onclick = () => { spin = !spin; controls.autoRotate = spin; document.getElementById('b-spin').classList.toggle('on', spin); };
document.getElementById('b-reset').onclick = reset;
function resize(){ const w = innerWidth, h = innerHeight; renderer.setSize(w, h, false); cam.aspect = w / h; cam.updateProjectionMatrix(); }
addEventListener('resize', resize); resize();
renderer.setAnimationLoop(() => { controls.update(); renderer.render(scene, cam); });
main().catch(err);
</script></body></html>"""

if __name__ == "__main__":
    os.makedirs("cephalo2_site", exist_ok=True)
    keep = {"thumb.jpg"}
    for f in os.listdir("cephalo2_site"):
        if f not in keep: os.remove(os.path.join("cephalo2_site", f))
    tips = json.load(open("cephalo2_tips.json"))
    open("cephalo2_site/index.html", "w").write(HTML.replace("REV", REV).replace("TIPS_JSON", json.dumps(tips)))
    keys = [f"bare_{p}" for p in ("stand", "flight")] + ["hand3"] + [f"rotor_{m}" for m in ("stowed", "legs", "bars", "propeller")] \
        + ["toolhand_parked", "toolhand_out", "wheelhand"]
    for k in keys:
        data = base64.b64encode(open(f"cephalo2_{k}.glb", "rb").read()).decode()
        open(f"cephalo2_site/cephalo2_{k}.js", "w").write(f'window.C2GLB=window.C2GLB||{{}};window.C2GLB["{k}"]="{data}";\n')
    print(sorted(os.listdir("cephalo2_site")))
