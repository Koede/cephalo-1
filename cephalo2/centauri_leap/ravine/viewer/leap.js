// The Nov 27 bounding leap (rev C legs), kept as it was; it now starts when its tab is first opened.
window.initLeap = async function () {
  const $ = (id) => document.getElementById(id);
  let M, R;
  try {
    [M, R] = await Promise.all([fetch("leg_meshes.json").then(r => r.json()), fetch("leap_replay.json").then(r => r.json())]);
  } catch (e) { document.querySelector("#leap .stage").innerHTML = '<p class="err">The replay data did not load. Reload the page to try again.</p>'; return; }
  const res = R.res, frames = R.frames, names = R.bodies;
  const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();

  // ---------- numbers
  const fmt = (v, d = 0) => (v == null ? "-" : Number(v).toFixed(d));
  $("big").innerHTML = `
    <div><span class="v">${fmt(res.leap_length_m * 1000)}<small> mm</small></span><span class="k">hind take-off to fore landing</span></div>
    <div><span class="v">${fmt(res.air_travel_m * 1000)}<small> mm</small></span><span class="k">body travel in the air</span></div>
    <div><span class="v">${fmt(res.flight_time_s * 1000)}<small> ms</small></span><span class="k">all four hooves off</span></div>
    <div><span class="v">${fmt(res.com_rise_m * 1000)}<small> mm</small></span><span class="k">centre of mass rise</span></div>`;
  const ext = res.extension;
  $("bignote").innerHTML = `Full extension in the air: ${ext.err_min_deg <= ext.tol_deg ? '<span class="pill ok">reached</span>' : '<span class="pill warn">' + fmt(ext.err_min_deg, 1) + ' deg short</span>'}
    (fores ${ext.target.fore[0]}/${ext.target.fore[1]} deg, hinds ${ext.target.hind[0]}/${ext.target.hind[1]} deg pivot/flex). Body ends ${fmt(res.ground_travel_m * 1000)} mm ahead of where it started, at rest. Bus ${res.V_bus} V.`;
  const JN = { fore_q0: "Fore pivot", fore_q1: "Fore flex (shoulder)", hind_q0: "Hind pivot", hind_q1: "Hind flex (stifle)" };
  const keys = Object.keys(JN);
  const barCls = (f) => (f >= 0.99 ? "max" : f >= 0.8 ? "hot" : "");
  $("peaks").innerHTML = `<tr><th>Joint, motor</th><th></th><th class="n">N m / peak</th><th class="n">deg/s</th></tr>` + keys.map(k => {
    const j = res.joints[k];
    return `<tr><td>${JN[k]}<br><span class="note">${j.motor}${k === "fore_q1" ? " + belt" : ""}, phase ${fmt(j.phase_A_peak)} A</span></td>
      <td style="width:30%"><div class="bar"><i class="${barCls(j.peak_frac)}" style="width:${Math.min(100, j.peak_frac * 100)}%"></i></div></td>
      <td class="n">${fmt(j.peak_Nm, 1)} / ${fmt(j.peak_joint_Nm, 1)}</td><td class="n">${fmt(j.peak_speed_deg_s)}</td></tr>`;
  }).join("");
  const L = [
    ["Fore pair landing force", `${fmt(res.landing_force_peak_N.fore)} N (${fmt(res.landing_force_peak_bw.fore, 2)} x weight)`],
    ["Hind pair landing force", `${fmt(res.landing_force_peak_N.hind)} N (${fmt(res.landing_force_peak_bw.hind, 2)} x weight)`],
    ["Elbow / hock tendon peak", `${fmt(res.tendon_peak_N)} N, SF ${fmt(res.tendon_SF, 1)}`],
    ["Bus current peak", `${fmt(res.bus_A_peak)} A (regen ${fmt(res.bus_A_regen_peak)} A)`],
    ["Grip used (friction 0.7)", `${fmt(res.grip_max, 2)}`],
    ["Hoof slip peak", `${fmt(res.slip_peak_m_s * 1000)} mm/s`],
    ["Hoof skid under load (left fore + hind)", `${fmt(res.slide_mm)} mm`],
    ["Hardest hit on a joint stop", (() => { const e = Object.entries(res.joints).sort((a, b) => b[1].stop_load_Nm - a[1].stop_load_Nm)[0]; return e[1].stop_load_Nm > 0 ? `${fmt(e[1].stop_load_Nm)} N m, ${JN[e[0]].toLowerCase()}` : "none"; })()],
    ["Gas strut shortest", `${fmt(res.gas_min_len_mm, 1)} mm (bottoms at ${res.gas_bottom_mm})`],
    ["Fore to hind leg gap", `${fmt(res.leg_leg_min_mm)} mm`],
    ["Lowest hoof in the air", `${fmt(res.hoof_clearance_flight_min_mm)} mm`],
    ["Body touches the floor", res.body_floor_contact ? "yes" : "never"],
  ];
  $("loads").innerHTML = L.map(([a, b]) => `<tr><td>${a}</td><td class="n">${b}</td></tr>`).join("");
  $("est").innerHTML = [
    "Body: 24.18 kg with Cephalo-2 docked; centre of mass from the Nov 20 study, pitch inertia 1.4 kg m2.",
    "Motors: peak torque to half the no-load speed, then linear to zero, at 39.6 V.",
    "RobStride 04 torque constant and resistance (phase current, bus current).",
    "Dyneema tendon break load about 8 kN per 3 mm line.",
    "Body and octopus are drawn as plain shapes; legs are the rev C CAD.",
    "Not checked: legs against the body shell, neck and octopus (that chassis code is not in the repo). Leg to leg and every body to floor contact are checked.",
  ].map(s => `<li>${s}</li>`).join("");
  $("live").innerHTML = keys.map((k, i) => `<tr><td style="width:44%">${JN[k]}</td><td><div class="bar"><i id="lb${i}"></i></div></td><td class="n" id="lv${i}">0</td></tr>`).join("") +
    `<tr><td>Ground force, fore / hind</td><td></td><td class="n" id="gf">0 / 0 N</td></tr>`;

  // ---------- scene (z up, metres)
  const canvas = $("view");
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
  const scene = new THREE.Scene();
  const cam = new THREE.PerspectiveCamera(32, 1.6, 0.05, 50); cam.up.set(0, 0, 1);
  const ctl = new THREE.OrbitControls(cam, canvas); ctl.enableDamping = true;
  scene.add(new THREE.HemisphereLight(0xffffff, 0x888888, 0.75));
  const sun = new THREE.DirectionalLight(0xffffff, 0.75); sun.position.set(2, -3, 4); scene.add(sun);
  const back = new THREE.DirectionalLight(0xffffff, 0.3); back.position.set(-3, 2, 2); scene.add(back);

  // floor with 10 cm marks
  const floorG = new THREE.Group(); scene.add(floorG);
  function buildFloor() {
    floorG.clear();
    const ink = new THREE.Color(css("--rule")), ink2 = new THREE.Color(css("--ink2"));
    const plane = new THREE.Mesh(new THREE.PlaneGeometry(8, 3), new THREE.MeshBasicMaterial({ color: new THREE.Color(css("--stage")) }));
    plane.position.set(1.5, 0, -0.0005); floorG.add(plane);
    const pts = [], pts2 = [];
    for (let x = -2.5; x <= 5.51; x += 0.1) { const major = Math.abs(Math.round(x * 10) % 5) === 0; (major ? pts2 : pts).push(x, -0.6, 0, x, 0.6, 0); }
    for (let y = -0.6; y <= 0.61; y += 0.3) pts.push(-2.5, y, 0, 5.5, y, 0);
    const mk = (p, c) => { const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.Float32BufferAttribute(p, 3)); return new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: c })); };
    floorG.add(mk(pts, ink)); floorG.add(mk(pts2, ink2));
    // take-off and landing marks
    const acc = new THREE.Color(css("--accent"));
    const ev = res.events;
    [[ev.mark_hind_lo, "hind take-off"], [ev.mark_fore_td, "fore landing"]].forEach(([x]) => {
      if (x == null) return; const m = new THREE.Mesh(new THREE.BoxGeometry(0.008, 1.0, 0.002), new THREE.MeshBasicMaterial({ color: acc })); m.position.set(x, 0, 0.001); floorG.add(m);
    });
    if (ev.mark_hind_lo != null && ev.mark_fore_td != null) {
      const m = new THREE.Mesh(new THREE.BoxGeometry(ev.mark_fore_td - ev.mark_hind_lo, 0.006, 0.002), new THREE.MeshBasicMaterial({ color: acc }));
      m.position.set((ev.mark_fore_td + ev.mark_hind_lo) / 2, -0.5, 0.001); floorG.add(m);
    }
  }
  buildFloor();

  const matCache = {};
  const mat = (hex) => matCache[hex] || (matCache[hex] = new THREE.MeshStandardMaterial({ color: new THREE.Color(hex), roughness: 0.6, metalness: 0.15, side: THREE.DoubleSide }));
  function meshGroup(list) {
    const g = new THREE.Group();
    list.forEach(p => {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.Float32BufferAttribute(p.v, 3)); geo.setIndex(p.t); geo.computeVertexNormals();
      g.add(new THREE.Mesh(geo, mat(p.col)));
    });
    g.scale.set(0.001, 0.001, 0.001); return g;
  }
  const PIV = { fore: [236.0, 178.5, 467.5], hind: [-135.3, 178.5, 378.0] };
  const objs = {};
  // torso: plain body block + docked octopus stand-in + the body-side leg hardware (yoke, cradle, rocker) at each pivot
  const torso = new THREE.Group(); scene.add(torso); objs.torso = torso;
  const shell = new THREE.Mesh(new THREE.BoxGeometry(0.72, 0.26, 0.18), new THREE.MeshStandardMaterial({ color: new THREE.Color(css("--steel")), transparent: true, opacity: 0.28, roughness: 0.8 }));
  shell.position.set(0.05, 0, 0.52); torso.add(shell);
  const octo = new THREE.Mesh(new THREE.SphereGeometry(0.16, 32, 16, 0, Math.PI * 2, 0, Math.PI / 2), new THREE.MeshStandardMaterial({ color: new THREE.Color(css("--accent")), transparent: true, opacity: 0.35, roughness: 0.7 }));
  octo.rotation.x = Math.PI / 2; octo.position.set(0.12, 0, 0.61); torso.add(octo);
  ["fore", "hind"].forEach(k => [1, -1].forEach(s => {
    const g = meshGroup(M[k].torso); g.scale.set(0.001, 0.001 * s, 0.001); g.position.set(PIV[k][0] / 1000, s * PIV[k][1] / 1000, PIV[k][2] / 1000); torso.add(g);
  }));
  names.slice(1).forEach(n => {
    const [tag, part] = n.split("_"); const k = tag.slice(0, 4), s = tag.endsWith("L") ? 1 : -1;
    const g = new THREE.Group(); const inner = meshGroup(M[k][part]); inner.scale.set(0.001, 0.001 * s, 0.001); g.add(inner);
    scene.add(g); objs[n] = g;
  });

  // ---------- playback
  const T0 = frames[0].f[0], T1 = frames[frames.length - 1].f[0];
  let t = T0, speed = 0.25, playing = true, camMode = "follow";
  // Saved frames are 20 ms apart; blend between neighbours so playback does not jump frame to frame.
  const DT = frames[1].f[0] - T0;
  function frameAt(tt) {
    const u = Math.min(frames.length - 1, Math.max(0, (tt - T0) / DT)), i = Math.min(frames.length - 2, Math.floor(u)), a = u - i;
    const A = frames[i], B = frames[i + 1], near = a < 0.5 ? A : B;
    return { f: A.f.map((v, k) => v + (B.f[k] - v) * a), qa: A.f, qb: B.f, a, ph: near.ph,
      pitch: A.pitch + (B.pitch - A.pitch) * a, tq: A.tq.map((v, k) => v + (B.tq[k] - v) * a),
      gf: Math.round(A.gf + (B.gf - A.gf) * a), gh: Math.round(A.gh + (B.gh - A.gh) * a) };
  }
  const q = new THREE.Quaternion(), qB = new THREE.Quaternion();
  function apply(fr) {
    const f = fr.f;
    names.forEach((n, i) => { const o = 1 + i * 7; const ob = objs[n]; ob.position.set(f[o], f[o + 1], f[o + 2]);
      q.set(fr.qa[o + 4], fr.qa[o + 5], fr.qa[o + 6], fr.qa[o + 3]); qB.set(fr.qb[o + 4], fr.qb[o + 5], fr.qb[o + 6], fr.qb[o + 3]);
      q.slerp(qB, fr.a); ob.quaternion.copy(q); });
    $("clock").textContent = f[0].toFixed(3) + " s";
    $("phase").innerHTML = `fore <b>${fr.ph[0]}</b> hind <b>${fr.ph[1]}</b> pitch <b>${fr.pitch.toFixed(1)}&deg;</b>`;
    keys.forEach((k, i) => {
      const j = res.joints[k]; const fx = Math.abs(fr.tq[i]) / j.peak_joint_Nm;
      const b = $("lb" + i); b.style.width = Math.min(100, fx * 100) + "%"; b.className = barCls(fx); $("lv" + i).textContent = fr.tq[i].toFixed(1);
    });
    $("gf").textContent = `${fr.gf} / ${fr.gh} N`;
    $("scrub").value = Math.round((f[0] - T0) / (T1 - T0) * 1000);
  }
  function setCam(mode, init) {
    camMode = mode;
    document.querySelectorAll("[data-cam]").forEach(b => b.setAttribute("aria-pressed", b.dataset.cam === mode));
    const cx = objs.torso.position.x + 0.1;
    if (mode === "side") { cam.position.set(cx, -3.2, 0.45); ctl.target.set(cx, 0, 0.35); }
    else { cam.position.set(cx + 1.6, -2.2, 1.2); ctl.target.set(cx, 0, 0.3); }
    ctl.update();
  }
  document.querySelectorAll("[data-cam]").forEach(b => b.addEventListener("click", () => setCam(b.dataset.cam)));
  document.querySelectorAll("[data-speed]").forEach(b => b.addEventListener("click", () => {
    speed = +b.dataset.speed; document.querySelectorAll("[data-speed]").forEach(x => x.setAttribute("aria-pressed", x === b));
  }));
  $("play").addEventListener("click", () => { playing = !playing; $("play").textContent = playing ? "Pause" : "Play"; if (playing && t >= T1) t = T0; });
  $("scrub").addEventListener("input", (e) => { t = T0 + (T1 - T0) * e.target.value / 1000; playing = false; $("play").textContent = "Play"; apply(frameAt(t)); });

  function resize() {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (canvas.width !== Math.round(w * renderer.getPixelRatio()) || canvas.height !== Math.round(h * renderer.getPixelRatio())) { renderer.setSize(w, h, false); cam.aspect = w / h; cam.updateProjectionMatrix(); }
  }
  const mq = window.matchMedia("(prefers-color-scheme: dark)");
  const retheme = () => { buildFloor(); shell.material.color.set(css("--steel")); octo.material.color.set(css("--accent")); };
  mq.addEventListener && mq.addEventListener("change", retheme);
  new MutationObserver(retheme).observe(document.documentElement, { attributes: true, attributeFilter: ["data-theme"] });

  apply(frameAt(t)); setCam("quarter"); camMode = "follow"; document.querySelectorAll("[data-cam]").forEach(b => b.setAttribute("aria-pressed", b.dataset.cam === "follow"));
  let last = performance.now(); let prevX = objs.torso.position.x;
  function loop(now) {
    if ($("leap").hidden) { last = now; requestAnimationFrame(loop); return; }
    const dt = Math.min(0.05, (now - last) / 1000); last = now;
    if (playing) { t += dt * speed; if (t > T1 + 0.6) t = T0; apply(frameAt(Math.min(t, T1))); }
    if (camMode === "follow") { const dx = objs.torso.position.x - prevX; cam.position.x += dx; ctl.target.x += dx; }
    prevX = objs.torso.position.x;
    resize(); ctl.update(); renderer.render(scene, cam); requestAnimationFrame(loop);
  }
  requestAnimationFrame(loop);
};
