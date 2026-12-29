/* Cephalo-0 flight sim UI: three.js scene, touch sticks, HUD, setup sheet. Physics lives in sim_core.js (CephSim). */
(function () {
  'use strict';
  const Sim = window.CephSim, THREE = window.THREE;
  const $ = (id) => document.getElementById(id);
  const COL = { cap: 0xe8863a, lower: 0x4caf6a, upper: 0x4a86d6, ball: 0xf1f3f5 };
  const SECTCOL = [COL.cap, COL.lower, COL.upper];
  const NAMES = ['Cap', 'Lower', 'Upper'];

  // ---------------- settings (kept in this page only)
  const cfg = { legs: 'equal', mass15: false, drag30: false, batt20: false, wind: 0, gust: 0, travel: 30, speed: 1, gyro: true, yawBal: true };
  let C, S, paused = false;
  function opts() {
    return { mass: cfg.legs === 'equal' ? 8.69 : 8.19, massScale: cfg.mass15 ? 1.15 : 1, dragCase: cfg.drag30, batt80: cfg.batt20,
             travel: cfg.travel / 1000, gyro: cfg.gyro, yawBalance: cfg.yawBal };
  }
  function resetSim() { C = Sim.makeConfig(opts()); S = Sim.newState(C); trail.length = 0; showMsg(''); $('go').textContent = 'Take off'; $('go').className = ''; buildSheet(); }

  // ---------------- three.js scene
  if (!THREE) { document.body.insertAdjacentHTML('beforeend', '<div style="position:fixed;inset:0;display:flex;align-items:center;justify-content:center;padding:30px;text-align:center;font:16px system-ui;color:#12202e">The 3D library did not load. Check the connection and reload.</div>'); return; }
  const canvas = $('c');
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x9cc3e6);
  scene.fog = new THREE.Fog(0x9cc3e6, 40, 190);
  const camera = new THREE.PerspectiveCamera(55, 1, 0.05, 400);
  scene.add(new THREE.HemisphereLight(0xdfeeff, 0x6b7a5a, 0.85));
  const sun = new THREE.DirectionalLight(0xfff3dd, 0.9); sun.position.set(30, 60, 20); scene.add(sun);

  // ground with a grid texture
  (function () {
    const cv = document.createElement('canvas'); cv.width = cv.height = 512; const g = cv.getContext('2d');
    g.fillStyle = '#7f9a67'; g.fillRect(0, 0, 512, 512);
    g.fillStyle = '#88a46f'; g.fillRect(0, 0, 256, 256); g.fillRect(256, 256, 256, 256);
    g.strokeStyle = 'rgba(255,255,255,.18)'; g.lineWidth = 2; g.strokeRect(0, 0, 512, 512);
    const tex = new THREE.CanvasTexture(cv); tex.wrapS = tex.wrapT = THREE.RepeatWrapping; tex.repeat.set(60, 60); tex.anisotropy = 4;
    const m = new THREE.Mesh(new THREE.PlaneGeometry(600, 600), new THREE.MeshLambertMaterial({ map: tex }));
    m.rotation.x = -Math.PI / 2; scene.add(m);
    // pad
    const pc = document.createElement('canvas'); pc.width = pc.height = 256; const p = pc.getContext('2d');
    p.fillStyle = '#4b5560'; p.fillRect(0, 0, 256, 256); p.strokeStyle = '#e8eef5'; p.lineWidth = 10; p.beginPath(); p.arc(128, 128, 112, 0, 6.3); p.stroke();
    p.font = 'bold 120px system-ui'; p.fillStyle = '#e8eef5'; p.textAlign = 'center'; p.textBaseline = 'middle'; p.fillText('H', 128, 136);
    const pad = new THREE.Mesh(new THREE.CircleGeometry(1.6, 48), new THREE.MeshLambertMaterial({ map: new THREE.CanvasTexture(pc) }));
    pad.rotation.x = -Math.PI / 2; pad.position.y = 0.01; scene.add(pad);
    // markers for scale: cones every 10 m, taller poles at 20 m
    for (let i = 0; i < 24; i++) {
      const a = i / 24 * 6.2832, r = i % 2 ? 10 : 20;
      const h = i % 2 ? 1.0 : 3.0;
      const cone = new THREE.Mesh(new THREE.ConeGeometry(0.35, h, 12), new THREE.MeshLambertMaterial({ color: i % 2 ? 0xff7a2f : 0xffd24d }));
      cone.position.set(Math.cos(a) * r, h / 2, Math.sin(a) * r); scene.add(cone);
    }
    // windsock
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 2.2, 8), new THREE.MeshLambertMaterial({ color: 0xdddddd }));
    pole.position.set(3.2, 1.1, 3.2); scene.add(pole);
    const sock = new THREE.Mesh(new THREE.ConeGeometry(0.22, 1.1, 14, 1, true), new THREE.MeshLambertMaterial({ color: 0xff6a2a, side: THREE.DoubleSide }));
    sock.geometry.translate(0, -0.55, 0); sock.rotation.z = Math.PI / 2; const sockG = new THREE.Group(); sockG.add(sock); sockG.position.set(3.2, 2.15, 3.2); scene.add(sockG);
    window.__sock = sockG;
  })();

  // vehicle (built in the sim body frame, z up, then rotated into three's y-up)
  const veh = new THREE.Group(); const inner = new THREE.Group(); inner.rotation.x = -Math.PI / 2; veh.add(inner); scene.add(veh);
  const rotorGroups = [], discs = [];
  (function () {
    const R = Sim.R_BALL;
    const white = new THREE.MeshStandardMaterial({ color: COL.ball, roughness: 0.45, metalness: 0.05 });
    inner.add(new THREE.Mesh(new THREE.SphereGeometry(R, 48, 32), white));
    // tinted section bands (latitude ranges are only for show)
    const bands = [[-90, -52], [-52, -28], [-28, -4]];
    bands.forEach((b, i) => {
      const th0 = (90 - b[1]) * Math.PI / 180, th1 = (90 - b[0]) * Math.PI / 180;
      const geo = new THREE.SphereGeometry(R * 1.004, 48, 4, 0, Math.PI * 2, th0, th1 - th0); geo.rotateX(Math.PI / 2);
      inner.add(new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: SECTCOL[i], roughness: 0.5, transparent: true, opacity: 0.42 })));
    });
    [-52, -28, -4].forEach(lat => { const ra = R * Math.cos(lat * Math.PI / 180) * 1.006; const t = new THREE.Mesh(new THREE.TorusGeometry(ra, 0.0022, 6, 64), new THREE.MeshBasicMaterial({ color: 0x2a323b })); t.position.z = R * Math.sin(lat * Math.PI / 180); inner.add(t); });
    // eye on the fixed upper body
    const eye = new THREE.Group();
    const ring = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.05, 0.012, 24), new THREE.MeshStandardMaterial({ color: 0x20262e, roughness: 0.4 }));
    const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.032, 0.016, 24), new THREE.MeshStandardMaterial({ color: 0x1a4f9c, emissive: 0x0a2a60, roughness: 0.15 }));
    ring.rotation.x = Math.PI / 2; lens.rotation.x = Math.PI / 2; lens.position.y = 0.002; eye.add(ring, lens);
    const lat = 40 * Math.PI / 180; eye.position.set(R * Math.cos(lat) * 1.0, 0, R * Math.sin(lat)); eye.lookAt(new THREE.Vector3(1, 0, 0.6).multiplyScalar(2).add(eye.position)); eye.rotation.set(0, 0, 0);
    eye.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(Math.cos(lat), 0, Math.sin(lat)));
    inner.add(eye);
    // rotor sections
    Sim.SECT.forEach((sc, i) => {
      const grp = new THREE.Group(); grp.position.z = sc.z; inner.add(grp); rotorGroups.push(grp);
      const mat = new THREE.MeshStandardMaterial({ color: SECTCOL[i], roughness: 0.5 });
      const dark = new THREE.MeshStandardMaterial({ color: 0x1e252d, roughness: 0.6 });
      [0, Math.PI].forEach(a0 => {
        const arm = new THREE.Group(); arm.rotation.z = a0; grp.add(arm);
        const pitch = new THREE.Group(); pitch.position.x = sc.r0; pitch.rotation.x = 20 * Math.PI / 180; arm.add(pitch);
        for (let j = 0; j < 5; j++) {
          const seg = new THREE.Mesh(new THREE.BoxGeometry(0.076, 0.09, 0.036), mat); seg.position.x = 0.04 + j * 0.08; pitch.add(seg);
          if (j) { const pin = new THREE.Mesh(new THREE.CylinderGeometry(0.013, 0.013, 0.094, 10), dark); pin.position.x = j * 0.08; pitch.add(pin); }
        }
      });
      const disc = new THREE.Mesh(new THREE.CircleGeometry(sc.Rb, 48), new THREE.MeshBasicMaterial({ color: SECTCOL[i], transparent: true, opacity: 0.0, side: THREE.DoubleSide, depthWrite: false }));
      disc.position.z = sc.z; inner.add(disc); discs.push(disc);
    });
    // moving-mass hint: small dark dot on top
  })();
  // blob shadow
  const shadow = new THREE.Mesh(new THREE.CircleGeometry(0.5, 32), new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.35, depthWrite: false }));
  shadow.rotation.x = -Math.PI / 2; shadow.position.y = 0.02; scene.add(shadow);
  // trail
  const trail = []; const TR = 500;
  const trailGeo = new THREE.BufferGeometry(); trailGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(TR * 3), 3)); trailGeo.setDrawRange(0, 0);
  const trailLine = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.55 })); trailLine.frustumCulled = false; scene.add(trailLine);

  const Qc = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2);
  const QcI = Qc.clone().invert();
  const spinAng = [0, 0, 0];

  // ---------------- camera
  const cam = { az: 0, el: 0.32, dist: 2.6, follow: true, mode: 0 };
  const modes = [{ d: 2.6, e: 0.32, name: 'close' }, { d: 6, e: 0.4, name: 'chase' }, { d: 16, e: 0.55, name: 'far' }];
  const camPos = new THREE.Vector3(), camTgt = new THREE.Vector3();
  let drag = null; const pointers = new Map(); let pinch0 = 0, dist0 = 0;
  canvas.addEventListener('pointerdown', (e) => { pointers.set(e.pointerId, [e.clientX, e.clientY]); canvas.setPointerCapture(e.pointerId); if (pointers.size === 2) { const [a, b] = [...pointers.values()]; pinch0 = Math.hypot(a[0] - b[0], a[1] - b[1]); dist0 = cam.dist; } cam.follow = false; });
  canvas.addEventListener('pointermove', (e) => {
    if (!pointers.has(e.pointerId)) return; const p = pointers.get(e.pointerId);
    if (pointers.size === 1) { cam.az -= (e.clientX - p[0]) * 0.008; cam.el = Math.max(0.02, Math.min(1.45, cam.el + (e.clientY - p[1]) * 0.006)); }
    pointers.set(e.pointerId, [e.clientX, e.clientY]);
    if (pointers.size === 2) { const [a, b] = [...pointers.values()]; const d = Math.hypot(a[0] - b[0], a[1] - b[1]); cam.dist = Math.max(1.2, Math.min(60, dist0 * pinch0 / Math.max(d, 1))); }
  });
  const upP = (e) => { pointers.delete(e.pointerId); };
  canvas.addEventListener('pointerup', upP); canvas.addEventListener('pointercancel', upP);
  canvas.addEventListener('wheel', (e) => { cam.dist = Math.max(1.2, Math.min(60, cam.dist * (1 + e.deltaY * 0.001))); e.preventDefault(); }, { passive: false });
  $('bcam').onclick = () => { cam.mode = (cam.mode + 1) % modes.length; cam.dist = modes[cam.mode].d; cam.el = modes[cam.mode].e; cam.follow = true; };
  $('bpause').onclick = () => { paused = !paused; $('bpause').textContent = paused ? 'Resume' : 'Pause'; };

  // ---------------- sticks
  const inp = { climb: 0, yaw: 0, fwd: 0, right: 0 };
  const keys = {};
  function makeStick(id, cb) {
    const el = $(id), knob = el.querySelector('.knob'); let pid = null;
    const R = (el.getBoundingClientRect().width / 2) - 14;
    function set(e) {
      const r = el.getBoundingClientRect(); let dx = e.clientX - (r.left + r.width / 2), dy = e.clientY - (r.top + r.height / 2);
      const m = Math.hypot(dx, dy); if (m > R) { dx *= R / m; dy *= R / m; }
      knob.style.transform = 'translate(' + dx + 'px,' + dy + 'px)'; cb(dx / R, -dy / R);
    }
    el.addEventListener('pointerdown', (e) => { pid = e.pointerId; el.setPointerCapture(pid); set(e); e.preventDefault(); });
    el.addEventListener('pointermove', (e) => { if (e.pointerId === pid) set(e); });
    const end = (e) => { if (e.pointerId !== pid) return; pid = null; knob.style.transform = ''; cb(0, 0); };
    el.addEventListener('pointerup', end); el.addEventListener('pointercancel', end);
  }
  const stickL = { x: 0, y: 0 }, stickR = { x: 0, y: 0 };
  makeStick('sl', (x, y) => { stickL.x = x; stickL.y = y; });
  makeStick('sr', (x, y) => { stickR.x = x; stickR.y = y; });
  window.addEventListener('keydown', (e) => { keys[e.key.toLowerCase()] = true; if (e.key === ' ') { e.preventDefault(); goBtn(); } if (e.key.toLowerCase() === 'r') resetSim(); });
  window.addEventListener('keyup', (e) => { keys[e.key.toLowerCase()] = false; });
  function readInputs() {
    let cl = stickL.y, ya = stickL.x, fw = stickR.y, rt = stickR.x;
    if (keys['w']) cl = 1; if (keys['s']) cl = -1; if (keys['a']) ya = -1; if (keys['d']) ya = 1;
    if (keys['arrowup']) fw = 1; if (keys['arrowdown']) fw = -1; if (keys['arrowleft']) rt = -1; if (keys['arrowright']) rt = 1;
    const dz = (v) => Math.abs(v) < 0.08 ? 0 : v;
    inp.climb = dz(cl); inp.yaw = -dz(ya); inp.fwd = dz(fw); inp.right = dz(rt);
  }

  // ---------------- buttons, messages
  function showMsg(t) { const m = $('msg'); m.style.display = t ? 'block' : 'none'; m.textContent = t; }
  function goBtn() {
    if (S.crashed) { resetSim(); return; }
    if (!S.armed) { S.armed = true; S.ctl.zHold = 3.0; S.ctl.landing = false; $('go').textContent = 'Land'; $('go').className = 'land'; }
    else if (!S.ctl.landing) { S.ctl.landing = true; $('go').textContent = 'Landing...'; }
    else { S.ctl.landing = false; $('go').textContent = 'Land'; }
  }
  $('go').onclick = goBtn;
  $('bset').onclick = () => { const sh = $('sheet'); sh.style.display = sh.style.display === 'block' ? 'none' : 'block'; if (sh.style.display === 'block') buildSheet(); };

  // ---------------- setup sheet
  function f(x, d) { return x.toFixed(d == null ? 1 : d); }
  function buildSheet() {
    const sh = $('sheet'); if (!sh) return;
    const open = sh.style.display === 'block';
    const hc = Sim.hoverCheck(opts());
    const tilt = hc.tauMax / Math.max(Math.abs(hc.Hz), 0.01) * 57.3;
    let h = '<div style="display:flex;justify-content:space-between;align-items:center"><b style="font-size:16px">Setup and flight check</b><button id="sclose">Close</button></div>';
    h += '<h3>Vehicle</h3>';
    h += '<div class="opt"><span>Legs version<small>equal-length legs add about 0.5 kg</small></span><select id="o_legs"><option value="equal"' + (cfg.legs === 'equal' ? ' selected' : '') + '>Equal legs, 8.69 kg</option><option value="old"' + (cfg.legs === 'old' ? ' selected' : '') + '>Earlier fit, 8.19 kg</option></select></div>';
    const tg = (id, label, sub, v) => '<div class="opt"><span>' + label + '<small>' + sub + '</small></span><input type="checkbox" id="' + id + '"' + (v ? ' checked' : '') + '></div>';
    h += tg('o_m15', 'Mass +15%', 'study stress case', cfg.mass15) + tg('o_d30', 'Blade drag +30%', 'study stress case', cfg.drag30) + tg('o_b20', 'Battery -20%', 'study stress case', cfg.batt20);
    h += '<div class="opt"><span>Moving-mass travel<small>attitude control: study value 30 mm each way</small></span><input type="range" id="o_trav" min="20" max="120" step="5" value="' + cfg.travel + '"><b id="v_trav">' + cfg.travel + ' mm</b></div>';
    h += tg('o_yb', 'Balance yaw with thrust split', 'off = equal thrust, body must be held by yaw torque', cfg.yawBal);
    h += '<h3>Weather and speed</h3>';
    h += '<div class="opt"><span>Steady wind</span><input type="range" id="o_wind" min="0" max="10" step="0.5" value="' + cfg.wind + '"><b id="v_wind">' + cfg.wind + ' m/s</b></div>';
    h += '<div class="opt"><span>Gusts<small>turbulence on top of the wind</small></span><input type="range" id="o_gust" min="0" max="6" step="0.5" value="' + cfg.gust + '"><b id="v_gust">' + cfg.gust + ' m/s</b></div>';
    h += '<div class="opt"><span>Sim speed</span><select id="o_speed">' + [1, 2, 5].map(v => '<option value="' + v + '"' + (cfg.speed === v ? ' selected' : '') + '>' + v + 'x</option>').join('') + '</select></div>';
    h += '<div class="opt"><span>Start over<small>also happens when a vehicle setting changes</small></span><button id="o_reset">Reset</button></div>';
    h += '<h3>Hover check for this setup</h3><table><tr><th></th><th>Cap</th><th>Lower</th><th>Upper</th></tr>';
    h += '<tr><td>spin</td>' + hc.cfg.rot.map(r => '<td>' + (r.s > 0 ? 'CW' : 'CCW') + '</td>').join('') + '</tr>';
    h += '<tr><td>thrust N</td>' + hc.T.map(x => '<td>' + f(x) + '</td>').join('') + '</tr>';
    h += '<tr><td>rpm</td>' + hc.rpm.map(x => '<td>' + Math.round(x) + '</td>').join('') + '</tr>';
    h += '<tr><td>% of limit</td>' + hc.u.map(x => '<td class="' + (x > 0.85 ? 'warn' : '') + '">' + Math.round(x * 100) + '</td>').join('') + '</tr>';
    h += '<tr><td>shaft W</td>' + hc.P.map(x => '<td>' + Math.round(x) + '</td>').join('') + '</tr></table>';
    const mcls = hc.margin >= 1.25 ? 'good' : (hc.margin >= 1.1 ? 'warn' : 'bad');
    h += '<p class="note">Weight ' + f(hc.W, 0) + ' N. Thrust margin with yaw balanced: <b class="' + mcls + '">' + f(hc.margin, 2) + 'x</b> (the study asks for 1.25x). Electric power ' + Math.round(hc.Pel) + ' W, hover time <b>' + f(hc.tHover, 1) + ' min</b>. Net rotor angular momentum ' + f(Math.abs(hc.Hz), 1) + ' N m s; the moving mass gives ' + f(hc.tauMax, 2) + ' N m, so it can tilt the body at only about ' + f(tilt, 1) + ' deg/s.</p>';
    h += '<h3>Findings from my test flights</h3><ul class="note" style="padding-left:18px;margin:4px 0">'
      + '<li>It takes off, climbs, holds altitude and heading, flies at 3 m/s, turns and lands. Hover time, 3.8 min, matches the study. A separate MuJoCo model (inertias from geometry) agrees on hover and on the tilt response.</li>'
      + '<li>Balancing yaw with three rotors costs thrust margin: 1.16x here against the study gate of 1.25x (the study\'s 1.57x assumed equal thrust per rotor, which leaves about 3.7 N m of unbalanced torque). Mass +15% leaves 1.01x and cannot hold hover in MuJoCo, blade drag +30% leaves 1.05x, all three together cannot hover. The upper band has to be the lone rotor turning the other way; cap or lower band in that role fails.</li>'
      + '<li>Steady wind to about 12 m/s and gusts to about 5 m/s are held with the study\'s 30 mm slide. Gusts of 7 m/s are survived with big excursions, 10 m/s flips it.</li>'
      + '<li>Upset recovery: the rotors\' spin momentum makes tilting slow, about 3 deg/s, so a 30 deg kick takes about 10 s to recover (MuJoCo). Cancelling the rotors\' net spin momentum with about 0.13 kg of tip weights on the upper band cuts that to under 2 s; this page does not model that yet.</li></ul>';
    h += '<h3>What this is</h3><p class="note">Rigid-body flight model of the sphere with three coaxial rotor sections (cap, lower band, upper band; 2 blades each, blades 0.46, 0.53, 0.56 m). Rotor thrust and torque come from the study\'s blade-element model; motor limits, battery and mass from the same files. Attitude is controlled only by sliding the battery (as in the study). The mass split between parts, drag and slide speed are guesses; the inertias follow from that split. Nothing here is measured. Controls: left stick climb and turn, right stick move; the aircraft holds altitude, heading and tilt by itself.</p>';
    sh.innerHTML = h; sh.style.display = open ? 'block' : 'none';
    const on = (id, fn) => { const el = $(id); if (el) el.onchange = fn; };
    $('sclose').onclick = () => { sh.style.display = 'none'; };
    const re = () => { resetSim(); };
    on('o_legs', (e) => { cfg.legs = e.target.value; re(); }); on('o_m15', (e) => { cfg.mass15 = e.target.checked; re(); }); on('o_d30', (e) => { cfg.drag30 = e.target.checked; re(); }); on('o_b20', (e) => { cfg.batt20 = e.target.checked; re(); });
    on('o_yb', (e) => { cfg.yawBal = e.target.checked; re(); });
    $('o_trav').oninput = (e) => { cfg.travel = +e.target.value; $('v_trav').textContent = cfg.travel + ' mm'; }; $('o_trav').onchange = re;
    $('o_wind').oninput = (e) => { cfg.wind = +e.target.value; $('v_wind').textContent = cfg.wind + ' m/s'; };
    $('o_gust').oninput = (e) => { cfg.gust = +e.target.value; $('v_gust').textContent = cfg.gust + ' m/s'; };
    on('o_speed', (e) => { cfg.speed = +e.target.value; }); $('o_reset').onclick = re;
  }

  // ---------------- HUD
  let hudT = 0;
  function updateHud() {
    const L = S.ctl, spd = Math.hypot(S.v[0], S.v[1]), tilt = (L.tilt || 0) * 57.3;
    const cap = C.battWh * C.usable, left = Math.max(0, cap - S.Wh), pct = left / cap * 100;
    const P = L.Pel || 30, mins = left * 60 / Math.max(P, 30);
    const hdg = ((-(L.psi || 0) * 57.3) % 360 + 360) % 360;
    let h = '<div class="row"><span>ALT</span><b>' + (S.p[2] - Sim.R_BALL).toFixed(1) + ' m</b></div>';
    h += '<div class="row"><span>SPEED / CLIMB</span><b>' + spd.toFixed(1) + ' / ' + S.v[2].toFixed(1) + '</b></div>';
    h += '<div class="row"><span>TILT</span><b>' + tilt.toFixed(1) + ' deg</b></div>';
    h += '<div class="row"><span>HEADING</span><b>' + Math.round(hdg) + ' deg</b></div>';
    h += '<div class="row"><span>BATTERY</span><b style="color:' + (pct < 15 ? '#ff8a7a' : '#fff') + '">' + Math.round(pct) + '% / ' + mins.toFixed(1) + ' min</b></div>';
    h += '<div class="row"><span>POWER</span><b>' + Math.round(P) + ' W</b></div>';
    const fl = L.flags || {}; const chip = (t, bad) => '<span class="chip' + (bad ? '' : ' ok') + '">' + t + '</span>';
    h += '<div id="chips">' + (S.armed ? chip('ARMED', false) : chip('ON PAD', false)) + (fl.thrustSat ? chip('THRUST LIMIT', true) : '') + (fl.attSat ? chip('TILT AUTHORITY MAXED', true) : '') + (fl.yawSat ? chip('YAW LIMIT', true) : '') + (pct < 15 && S.armed ? chip('LOW BATTERY', true) : '') + '</div>';
    $('hud').innerHTML = h;
    let r = '';
    for (let i = 0; i < 3; i++) { const u = (L.T && L.T[i] != null) ? L.T[i] / C.rot[i].Tmax : 0; r += '<div><div class="bar"><i style="height:' + Math.min(100, u * 100) + '%;background:' + (u > 0.92 ? '#ff7a6a' : '#4fb3ff') + '"></i><u></u></div><div class="rl">' + NAMES[i] + '<br>' + Math.round(S.W[i] * 60 / 6.2832) + '</div></div>'; }
    $('rot').innerHTML = r;
    // auto land warning
    if (S.armed && pct < 8 && !L.landing) { L.landing = true; $('go').textContent = 'Landing...'; }
    if (S.crashed) showMsg(S.msg + '. Tap the big button to reset.'); else if (S.msg === 'Battery empty') showMsg('Battery empty');
    if (S.crashed) { $('go').textContent = 'Reset'; $('go').className = 'land'; }
  }

  // ---------------- main loop
  function resize() { const w = window.innerWidth, h = window.innerHeight; renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix(); }
  window.addEventListener('resize', resize); resize();
  let last = performance.now(), acc = 0;
  const DT = 1 / 480;
  const env = {};
  function frame(now) {
    requestAnimationFrame(frame);
    let dtr = Math.min(0.1, (now - last) / 1000); last = now;
    readInputs(); env.wind = cfg.wind; env.gust = cfg.gust; env.windDir = 0.5;
    if (!paused) {
      acc += dtr * cfg.speed; let n = 0;
      while (acc >= DT && n < 2600) { Sim.step(C, S, inp, env, DT); acc -= DT; n++; }
      if (n >= 2600) acc = 0;
    }
    // vehicle pose
    veh.position.set(S.p[0], S.p[2], -S.p[1]);
    const q = new THREE.Quaternion(S.q[0], S.q[1], S.q[2], S.q[3]);
    veh.quaternion.copy(Qc).multiply(q).multiply(QcI);
    for (let i = 0; i < 3; i++) {
      const w = S.W[i] * C.rot[i].s;
      spinAng[i] += w * dtr * cfg.speed * 0.11;
      rotorGroups[i].rotation.z = spinAng[i];
      discs[i].material.opacity = Math.min(0.16, S.W[i] / 100 * 0.14);
    }
    shadow.position.set(S.p[0], 0.02, -S.p[1]); const hh = Math.max(0, S.p[2] - Sim.R_BALL); const sc = 1 + hh * 0.08; shadow.scale.set(sc, sc, sc); shadow.material.opacity = Math.max(0.05, 0.4 - hh * 0.03);
    // trail
    if (!paused && (trail.length === 0 || Math.hypot(S.p[0] - trail[trail.length - 3], -S.p[1] - trail[trail.length - 1]) > 0.15)) { trail.push(S.p[0], S.p[2], -S.p[1]); if (trail.length > TR * 3) trail.splice(0, 3); const a = trailGeo.attributes.position.array; a.set(trail); trailGeo.attributes.position.needsUpdate = true; trailGeo.setDrawRange(0, trail.length / 3); }
    // wind sock
    if (window.__sock) { const ph = env.windDir; window.__sock.rotation.y = -ph + Math.PI; window.__sock.children[0].rotation.z = Math.PI / 2 - Math.min(1.2, cfg.wind * 0.12); }
    // camera
    const psi = S.ctl.psi || 0;
    if (cam.follow) { let d = (-psi + Math.PI / 2) - cam.az; while (d > Math.PI) d -= 2 * Math.PI; while (d < -Math.PI) d += 2 * Math.PI; cam.az += d * Math.min(1, dtr * 1.5); }
    camTgt.lerp(veh.position, Math.min(1, dtr * 6));
    const cd = cam.dist, ce = cam.el;
    const cx = camTgt.x + Math.cos(cam.az) * Math.cos(ce) * cd, cz = camTgt.z - Math.sin(cam.az) * Math.cos(ce) * cd;
    const cy = Math.max(0.25, camTgt.y + Math.sin(ce) * cd);
    camera.position.set(cx, cy, cz); camera.lookAt(camTgt.x, camTgt.y + 0.05, camTgt.z);
    renderer.render(scene, camera);
    hudT += dtr; if (hudT > 0.1) { hudT = 0; updateHud(); }
  }
  camTgt.set(0, Sim.R_BALL, 0); cam.az = Math.PI / 2 + 0.0; cam.az = Math.PI / 2;
  resetSim();
  requestAnimationFrame(frame);
  window.__ceph = { get S() { return S; }, get C() { return C; }, cfg, resetSim, goBtn, inp };
})();
