// Ravine replay: the course and the robot are the simulator's own solids and CAD meshes; the motion is the recorded physics run.
window.initRavine = async function () {
  "use strict";
  const $ = (id) => document.getElementById(id), T = THREE, D = Math.PI / 180;
  const load = $("rv-load"), stage = $("rv-stage");
  const bytes = {};
  async function get(name) {
    const r = await fetch(name); if (!r.ok) throw new Error(name);
    if (!r.body || !r.body.getReader) return r.json();
    const rd = r.body.getReader(), parts = [];
    for (;;) { const { done, value } = await rd.read(); if (done) break; parts.push(value); bytes[name] = (bytes[name] || 0) + value.length;
      load.textContent = "Loading the ravine, " + Math.round(Object.values(bytes).reduce((a, b) => a + b, 0) / 1024) + " KB"; }
    return JSON.parse(await new Blob(parts).text());
  }
  let C, B, W;
  try { [C, B, W] = await Promise.all([get("ravine_course.json"), get("ravine_robot.json"), get("ravine_walk.json")]); }
  catch (e) { load.textContent = "The ravine data did not load. Reload the page to try again."; return null; }
  load.textContent = "Building the ravine";
  await new Promise(r => setTimeout(r, 30));
  const raw = (s) => { const b = atob(s), u = new Uint8Array(b.length); for (let i = 0; i < b.length; i++) u[i] = b.charCodeAt(i); return u.buffer; };
  const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();

  // ---------- renderer, sky, light
  const canvas = $("rv-view");
  let renderer;
  try { renderer = new T.WebGLRenderer({ canvas, antialias: true, powerPreference: "high-performance" }); }
  catch (e) { load.textContent = "This browser could not start 3D graphics, so the replay can't be shown here."; return null; }
  renderer.outputEncoding = T.sRGBEncoding; renderer.localClippingEnabled = true;
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = T.PCFSoftShadowMap;
  let ratio = Math.min(2, window.devicePixelRatio || 1); renderer.setPixelRatio(ratio);
  const scene = new T.Scene(); scene.fog = new T.Fog(0xe9b98c, 7, 26);
  const cam = new T.PerspectiveCamera(38, 1, 0.03, 80); cam.up.set(0, 0, 1);
  const ctl = new T.OrbitControls(cam, canvas); ctl.enableDamping = true; ctl.minDistance = 0.5; ctl.maxDistance = 9; ctl.maxPolarAngle = 1.62; ctl.enablePan = false;
  const hemi = new T.HemisphereLight(0xffe9d2, 0x9a5a3c, 0.62); scene.add(hemi);
  const sun = new T.DirectionalLight(0xfff0d8, 1.05); sun.castShadow = true; sun.shadow.mapSize.set(1024, 1024);
  Object.assign(sun.shadow.camera, { left: -1.5, right: 1.5, top: 1.3, bottom: -1.3, near: 0.5, far: 9 }); sun.shadow.bias = -0.0012; sun.shadow.normalBias = 0.012; scene.add(sun, sun.target);
  const rnd = (() => { let s = 7; return () => (s = (s * 16807) % 2147483647) / 2147483647; })();
  { // sky dome
    const g = new T.SphereGeometry(40, 24, 12), c = [], p = g.attributes.position, a = new T.Color(0x5f9fc9), b = new T.Color(0xf6cf9f), m = new T.Color(0xe9b98c), k = new T.Color();
    for (let i = 0; i < p.count; i++) { const h = p.getY(i) / 40; k.copy(h > 0.12 ? b.clone().lerp(a, Math.min(1, (h - 0.12) / 0.5)) : m.clone().lerp(b, Math.max(0, h / 0.12))); c.push(k.r, k.g, k.b); }
    g.setAttribute("color", new T.Float32BufferAttribute(c, 3)); g.rotateX(Math.PI / 2);
    const s = new T.Mesh(g, new T.MeshBasicMaterial({ vertexColors: true, side: T.BackSide, fog: false, depthWrite: false })); s.position.set(4, 0, 0); s.renderOrder = -2; scene.add(s);
  }

  // ---------- sandstone colours: beds by height, a little noise per face
  const BEDS = [0xb4512c, 0xc9683a, 0xd98a55, 0xa8452a, 0xe2a878, 0xbf5a34, 0xd07843, 0x9c3f28].map(h => new T.Color(h).convertSRGBToLinear());
  const SAND = new T.Color(0xd99a68).convertSRGBToLinear(), CAP = new T.Color(0xe3ad7d).convertSRGBToLinear(), WARN = new T.Color(0xc06a3c).convertSRGBToLinear();
  const tmp = new T.Color();
  function bed(z, tone, up) {
    const t = z * 5.2 + tone * 3.0 + 16, i = Math.floor(t), f = Math.max(0, Math.min(1, (t - i - 0.72) / 0.28));
    tmp.copy(BEDS[((i % 8) + 8) % 8]).lerp(BEDS[(((i + 1) % 8) + 8) % 8], f); if (up > 0.7) tmp.lerp(CAP, 0.45); return tmp;
  }
  const CV = new Int16Array(raw(C.v)), CF = new Uint8Array(raw(C.f)), K = C.kinds; let fo = 0;
  const bag = {}; const looseGeo = [], solids = [], cuts = [];
  const hull2 = (P) => { P = P.sort((a, b) => a[0] - b[0] || a[1] - b[1]); const h = (Q) => { const o = []; for (const p of Q) { while (o.length > 1 && (o[o.length - 1][0] - o[o.length - 2][0]) * (p[1] - o[o.length - 2][1]) - (o[o.length - 1][1] - o[o.length - 2][1]) * (p[0] - o[o.length - 2][0]) <= 0) o.pop(); o.push(p); } o.pop(); return o; }; return h(P).concat(h(P.slice().reverse())); };
  for (const [k, tone, vo, nv, nf] of C.pieces) {
    const kind = K[k], cy = (() => { let s = 0; for (let i = 0; i < nv; i++) s += CV[(vo + i) * 3 + 1]; return s / nv; })();
    const key = kind === "loose" ? "loose" : kind === "wall" || kind === "fin" ? kind + (cy > 0 ? "L" : "R") : kind === "roof" ? "roof" : "floor";
    const dst = key === "loose" ? { p: [], c: [] } : (bag[key] = bag[key] || { p: [], c: [] }), sc = kind === "loose" ? 1e-4 : 1e-3;
    if (kind === "roof" || kind === "fin" || kind === "wall") { const b = [9, -9, 9, -9, 9, -9]; for (let i = 0; i < nv; i++) for (let e = 0; e < 3; e++) { const v = CV[(vo + i) * 3 + e] * 1e-3; b[2 * e] = Math.min(b[2 * e], v); b[2 * e + 1] = Math.max(b[2 * e + 1], v); } solids.push(b); }
    if (kind === "roof") { const P = []; for (let f = 0; f < nf; f++) for (let j = 0; j < 3; j++) { const a = (vo + CF[(fo + f) * 3 + j]) * 3, b = (vo + CF[(fo + f) * 3 + (j + 1) % 3]) * 3, ya = CV[a + 1], yb = CV[b + 1]; if (ya * yb < 0) { const u = ya / (ya - yb); P.push([(CV[a] + (CV[b] - CV[a]) * u) * 1e-3, (CV[a + 2] + (CV[b + 2] - CV[a + 2]) * u) * 1e-3]); } } if (P.length > 2) cuts.push(hull2(P)); }
    for (let f = 0; f < nf; f++) {
      const q = [0, 1, 2].map(j => { const i = (vo + CF[(fo + f) * 3 + j]) * 3; return [CV[i] * sc, CV[i + 1] * sc, CV[i + 2] * sc]; });
      const ux = q[1][0] - q[0][0], uy = q[1][1] - q[0][1], uz = q[1][2] - q[0][2], wx = q[2][0] - q[0][0], wy = q[2][1] - q[0][1], wz = q[2][2] - q[0][2];
      const nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, L = Math.hypot(nx, ny, nz) || 1, up = nz / L, zc = (q[0][2] + q[1][2] + q[2][2]) / 3;
      if (kind === "ground" && Math.abs(up) < 0.3) { const mx = (q[0][0] + q[1][0] + q[2][0]) / 3, my = (q[0][1] + q[1][1] + q[2][1]) / 3; if (!C.holes.some(h => Math.hypot(mx - h[0], my - h[1]) < h[2] * 1.01)) continue; }      // joints between slabs of the same floor are not drawn
      const parts = [q];
      for (const t of parts) {
        const zt = (t[0][2] + t[1][2] + t[2][2]) / 3, n = kind === "rock" || kind === "loose" ? 0.86 + 0.28 * rnd() : 1;
        if (kind === "ground" && up > 0.9) tmp.copy(SAND).lerp(BEDS[2], tone * 0.5); else if (kind !== "rock" && kind !== "loose" && up > 0.7) tmp.copy(CAP).lerp(BEDS[1], tone * 0.6); else if (kind !== "rock" && kind !== "loose") { const g = 0.82 + tone * 0.32; tmp.setRGB(g, g, g); } else if (kind === "rock" || kind === "loose") { tmp.copy(BEDS[Math.floor(tone * 7.99)]); if (up > 0.6) tmp.lerp(CAP, 0.35); } else bed(zt, tone, up);
        for (const v of t) { dst.p.push(v[0], v[1], v[2]); dst.c.push(tmp.r * n, tmp.g * n, tmp.b * n); }
      }
    }
    fo += nf; if (key === "loose") looseGeo.push(dst);
  }
  const mkGeo = (d) => { const g = new T.BufferGeometry(); g.setAttribute("position", new T.Float32BufferAttribute(d.p, 3)); g.setAttribute("color", new T.Float32BufferAttribute(d.c, 3)); g.computeVertexNormals(); return g; };
  const cutRoof = new T.Plane(new T.Vector3(0, 1, 0), 9), cutFin = new T.Plane(new T.Vector3(0, 1, 0), 9);
  // sandstone: beds that dip a little and pinch in and out, worked out per pixel from where the point is
  const GLSL = `
    float h1(float n) { return fract(sin(n * 91.7) * 4375.5); }
    float vn(vec2 p) { vec2 i = floor(p), f = fract(p); f = f * f * (3. - 2. * f); float a = h1(i.x + i.y * 57.), b = h1(i.x + 1. + i.y * 57.), c = h1(i.x + (i.y + 1.) * 57.), d = h1(i.x + 1. + (i.y + 1.) * 57.); return mix(mix(a, b, f.x), mix(c, d, f.x), f.y); }
    vec3 strata(vec3 p, vec3 base, float mode) {
      float n = vn(p.xy * 2.3) * .5 + vn(p.xy * 6.1 + 9.) * .25 + vn(p.xy * 17. + p.z * 9.) * .12;
      float z = p.z + .05 * p.x * .4 + .05 * vn(p.xy * 1.1 + 4.), t = z * 11. + n * .7, i = floor(t), f = fract(t);
      vec3 A = vec3(.46, .10, .035), B = vec3(.70, .25, .09), C2 = vec3(.80, .42, .20), E2 = vec3(.33, .065, .03);
      float r0 = h1(i), r1 = h1(i + 1.); vec3 c0 = r0 < .3 ? A : r0 < .62 ? B : r0 < .85 ? C2 : E2, c1 = r1 < .3 ? A : r1 < .62 ? B : r1 < .85 ? C2 : E2;
      vec3 c = mix(c0, c1, smoothstep(.80, 1., f)) * (1. - .28 * smoothstep(.90, .97, f) * (1. - smoothstep(.97, 1., f))) * (.86 + .3 * n);
      float fine = vn(vec2(p.z * 95., (p.x + p.y) * 3.)); c *= .90 + .18 * fine;
      if (mode > .5) c = base * (.80 + .26 * n + .16 * vn(p.xy * 41.) + .08 * vn(p.xy * 120.)); else c *= base * 1.05;
      return c; }`;
  const rockMat = (o, mode) => { const m = new T.MeshLambertMaterial(Object.assign({ vertexColors: true, side: T.DoubleSide }, o)); if (mode === undefined) return m;
    m.onBeforeCompile = (s) => { s.vertexShader = s.vertexShader.replace("#include <common>", "#include <common>\nvarying vec3 vWp;").replace("#include <begin_vertex>", "#include <begin_vertex>\nvWp = (modelMatrix * vec4(position, 1.)).xyz;");
      s.fragmentShader = s.fragmentShader.replace("#include <common>", "#include <common>\nvarying vec3 vWp;" + GLSL).replace("#include <color_fragment>", "diffuseColor.rgb = strata(vWp, vColor, step(.02, abs(vColor.r - vColor.b)));"); };
    m.customProgramCacheKey = () => "rock"; return m; };
  const land = {};
  for (const k in bag) { const m = new T.Mesh(mkGeo(bag[k]), rockMat(k === "roof" ? { clippingPlanes: [cutRoof], transparent: true } : k.startsWith("fin") ? { clippingPlanes: [cutFin] } : {}, 1)); m.receiveShadow = true; m.castShadow = k !== "floor"; if (k.startsWith("wall")) m.castShadow = false; land[k] = m; scene.add(m); }
  // the roof cut open down the middle, like a section drawing, for the side views
  const section = new T.Group(); { const p = [], l = []; for (const h of cuts) { for (let i = 1; i < h.length - 1; i++) for (const v of [h[0], h[i], h[i + 1]]) p.push(v[0], 0, v[1]); h.forEach((v, i) => { const w = h[(i + 1) % h.length]; l.push(v[0], 0, v[1], w[0], 0, w[1]); }); }
    const g = new T.BufferGeometry(); g.setAttribute("position", new T.Float32BufferAttribute(p, 3)); const e = new T.BufferGeometry(); e.setAttribute("position", new T.Float32BufferAttribute(l, 3)); section.add(new T.Mesh(g, new T.MeshBasicMaterial({ color: new T.Color(0x6e2f1c).convertSRGBToLinear(), side: T.DoubleSide, fog: false })), new T.LineSegments(e, new T.LineBasicMaterial({ color: 0xf3cfa4 }))); section.visible = false; scene.add(section); }
  const stoneMat = rockMat({});
  const stones = looseGeo.map((d) => { const m = new T.Mesh(mkGeo(d), stoneMat); m.castShadow = true; m.receiveShadow = true; scene.add(m); return m; });

  { // the desert beyond: plain, buttes, a little brush.  Looks only, outside the lane.
    const g = new T.PlaneGeometry(90, 90, 1, 1), m = new T.Mesh(g, new T.MeshLambertMaterial({ color: 0xd08e5e })); m.position.set(4, 0, -0.9); scene.add(m);
    const P = [], Q = [];
    const butte = (x, y, r, h, tone) => { const n = 11, lv = [[1.9, 0], [1.25, 0.42], [1.0, 0.46], [0.96, 1.0]], rr = Array.from({ length: n }, () => 0.82 + 0.36 * rnd());
      for (let l = 0; l < 3; l++) for (let i = 0; i < n; i++) { const a = i / n * 2 * Math.PI, b = (i + 1) / n * 2 * Math.PI, j = (i + 1) % n, pt = (L, A, R) => [x + Math.cos(A) * r * lv[L][0] * R, y + Math.sin(A) * r * lv[L][0] * R, -0.9 + h * lv[L][1]];
          const q = [pt(l, a, rr[i]), pt(l, b, rr[j]), pt(l + 1, b, rr[j]), pt(l + 1, a, rr[i])]; for (const t of [[0, 1, 2], [0, 2, 3]]) { bed(tone + l * 0.6, tone, 0); const s = 0.8 + 0.3 * rnd(); for (const e of t) { P.push(...q[e]); Q.push(tmp.r * s, tmp.g * s, tmp.b * s); } } }
      for (let i = 0; i < n; i++) { const a = i / n * 2 * Math.PI, b = (i + 1) / n * 2 * Math.PI, z = -0.9 + h, R = r * 0.96; tmp.copy(CAP); P.push(x, y, z, x + Math.cos(a) * R * rr[i], y + Math.sin(a) * R * rr[i], z, x + Math.cos(b) * R * rr[(i + 1) % n], y + Math.sin(b) * R * rr[(i + 1) % n], z); for (let e = 0; e < 3; e++) Q.push(tmp.r, tmp.g, tmp.b); } };
    [[20, 9, 1.8, 4.6, .1], [17, -10, 2.4, 3.8, .5], [25, -3, 2.0, 6.0, .3], [-12, 7, 2.2, 5.0, .7], [-14, -8, 2.8, 4.2, .2], [3, 15, 3.0, 5.4, .4], [8, -16, 2.6, 5.8, .6], [-3, -17, 2.0, 4.4, .8], [13, 17, 1.6, 6.4, .25]].forEach(a => butte(...a));
    const mm = new T.Mesh(mkGeo({ p: P, c: Q }), rockMat({})); scene.add(mm);
    const bp = [], bc = [], tuft = (x, y, z, s) => { for (let i = 0; i < 16; i++) { const a = rnd() * 6.28, r = s * (0.3 + 0.7 * rnd()), h = s * (0.8 + 0.9 * rnd()), w = s * 0.10; tmp.setHex(rnd() > 0.35 ? 0x7f8a5c : 0xb9a765).convertSRGBToLinear(); const n = 0.75 + 0.5 * rnd();
      bp.push(x - Math.sin(a) * w, y + Math.cos(a) * w, z, x + Math.sin(a) * w, y - Math.cos(a) * w, z, x + Math.cos(a) * r, y + Math.sin(a) * r, z + h); for (let e = 0; e < 3; e++) bc.push(tmp.r * n, tmp.g * n, tmp.b * n); } };
    const zAt = (x) => { let z = 0; for (const [a, b, h] of C.profile) if (x >= a && x < b) z = h; return z; }, busy = (x) => C.squeeze.some(s => x > s.x0 - 0.2 && x < s.x1 + 0.2);
    for (let i = 0; i < 70; i++) { const x = -1.4 + rnd() * 10.8, s = rnd() > 0.5 ? 1 : -1; if (busy(x)) continue; tuft(x, s * (0.80 + rnd() * 0.13), zAt(x), 0.05 + rnd() * 0.07); }
    const b = new T.Mesh(mkGeo({ p: bp, c: bc }), rockMat({})); b.castShadow = true; scene.add(b);
  }

  // ---------- robot: the joint tree of the model
  const RV = new Int16Array(raw(B.v)), RF = new Uint16Array(raw(B.f)), mats = {}, geos = {};
  const mat = (c) => mats[c] || (mats[c] = new T.MeshStandardMaterial({ color: new T.Color(c).convertSRGBToLinear(), roughness: 0.55, metalness: 0.2, side: T.DoubleSide, flatShading: true }));
  const by = {};
  B.meshes.forEach((m, i) => { const g = new T.BufferGeometry(), v = new Float32Array(m.v[1] * 3), f = new Uint16Array(m.f[1] * 3); for (let k = 0; k < v.length; k++) v[k] = RV[m.v[0] * 3 + k] * 1e-4; for (let k = 0; k < f.length; k++) f[k] = RF[m.f[0] * 3 + k];
    g.setAttribute("position", new T.BufferAttribute(v, 3)); g.setIndex(new T.BufferAttribute(f, 1)); g.computeVertexNormals(); (by[m.n] = by[m.n] || []).push([g, m.c]); });
  const part = (n, s) => { const o = new T.Group(); (by[n] || []).forEach(([g, c]) => { const m = new T.Mesh(g, mat(c)); m.castShadow = true; m.receiveShadow = true; o.add(m); }); o.scale.y = s; return o; };
  const torso = new T.Group(); scene.add(torso); ["shell", "trim", "receiver", "dome"].forEach(n => torso.add(part("body_" + n, 1)));
  const arms = { tuck: new T.Group(), fans: new T.Group() }; for (const t in arms) { for (let i = 0; i < 4; i++) { arms[t].add(part(t + "_arm" + i, 1)); arms[t].add(part(t + "_arm" + i, -1)); } torso.add(arms[t]); } arms.fans.visible = false;
  const legs = W.legs.map((tag) => {
    const k = tag.slice(0, 4), s = tag.endsWith("L") ? 1 : -1, L = B.legs[k], piv = L.piv, chain = ["cradle", "yoke", "upper", "middle", "lower"].concat(k === "fore" ? ["cannon"] : [], ["hoof"]);
    const fix = part(k + "_torso", s); fix.position.set(piv[0] / 1e3, s * piv[1] / 1e3, piv[2] / 1e3); torso.add(fix);
    let par = torso, prev = [-piv[0], -piv[1], -piv[2]]; const N = {};
    for (const c of chain) { const o = L.org[c], n = new T.Group(); n.position.set((o[0] - prev[0]) / 1e3, s * (o[1] - prev[1]) / 1e3, (o[2] - prev[2]) / 1e3); n.add(part(k + "_" + c, s)); par.add(n); N[c] = n; par = n; prev = o; }
    return { k, s, N, fore: k === "fore" };
  });
  // hoof prints: where every step landed
  const makePrints = (W) => { const g = new T.RingGeometry(0.014, 0.024, 16), col = [0xffffff, 0xffe08a, 0xffffff, 0xffe08a]; return W.steps.map(([l, t0, t1, x, y, z]) => { const m = new T.Mesh(g, new T.MeshBasicMaterial({ color: col[l], transparent: true, opacity: 0.75, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -4, side: T.DoubleSide })); m.position.set(x, y, z + 0.003); m.visible = false; scene.add(m); return { m, t0, t1 }; }); }; let prints = makePrints(W);
  const arrows = W.legs.map(() => { const g = new T.Group(), m = new T.MeshBasicMaterial({ color: 0x1f6fb2 }), a = new T.Mesh(new T.CylinderGeometry(0.006, 0.006, 1, 8), m), h = new T.Mesh(new T.ConeGeometry(0.016, 0.04, 10), m); a.rotation.x = h.rotation.x = Math.PI / 2; g.add(a, h); g.userData = { a, h }; g.visible = false; scene.add(g); return g; });
  let showForce = false;

  // ---------- playback: cubic between the 25 frames a second
  let A, F, LD, GP, S, N, DT, T1, notes;
  const NOTE = { slip: "Hoof slides", slid: "Hoof slid", push: "Knocked off balance", replan: "Plans again from here", late: "Feels for the ground", missed: "Missed its spot", stumble: "Trips, lifts the hoof over", catch: "Puts the hoof down" };
  function load2(w) { W = w; A = new Int16Array(raw(W.a)); F = new Int16Array(raw(W.force)); LD = new Uint8Array(raw(W.load)); GP = new Int16Array(raw(W.gap)); S = W.stride; N = W.n; DT = W.dt; T1 = (N - 1) * DT;
    notes = (W.shoves || []).map(([a]) => [a, "Shoved"]).concat((W.res.events || []).map(([a, k]) => [a, NOTE[k.split(" ")[0]]]).filter(e => e[1])).sort((a, b) => a[0] - b[0]); }
  load2(W);
  let t = 0, speed = 2, playing = !window.matchMedia("(prefers-reduced-motion: reduce)").matches, mode = "follow";
  const val = new Float64Array(S), X = new T.Vector3(1, 0, 0), Y = new T.Vector3(0, 1, 0), Z = new T.Vector3(0, 0, 1), q1 = new T.Quaternion();
  function sample(tt) { const u = Math.min(N - 1.0001, Math.max(0, tt / DT)), i = Math.floor(u), a = u - i, i0 = Math.max(0, i - 1) * S, i1 = i * S, i2 = (i + 1) * S, i3 = Math.min(N - 1, i + 2) * S, a2 = a * a, a3 = a2 * a;
    for (let k = 0; k < S; k++) { const p0 = A[i0 + k], p1 = A[i1 + k], p2 = A[i2 + k], p3 = A[i3 + k]; val[k] = 0.5 * (2 * p1 + (p2 - p0) * a + (2 * p0 - 5 * p1 + 4 * p2 - p3) * a2 + (3 * p1 - p0 - 3 * p2 + p3) * a3); } return i; }
  const secs = C.sections; let curSec = -1, pin = -1;      // pin: the section just tapped, shown from its run-up on
  const live = $("rv-live"), JN = ["Sideways", "Twist", "Pivot", "Flex"];
  live.innerHTML = '<div class="lg-h"></div>' + JN.map(n => `<div class="lg-h">${n}</div>`).join("") + ["Fore left", "Fore right", "Hind left", "Hind right"].map((n, l) => `<div class="lg-n">${n}</div>` + JN.map((_, j) => `<div class="bar"><i id="rl${l}${j}"></i></div>`).join("")).join("");
  const bars = [0, 1, 2, 3].map(l => [0, 1, 2, 3].map(j => $("rl" + l + j)));
  const hx = new T.Vector3(); let shownGap = "", shownNote = "", lastTxt = 0;
  function apply(tt, force) {
    const i = sample(tt), s4 = 1 / 5e3; torso.position.set(val[0] * s4 + 4, val[1] * s4, val[2] * s4); torso.quaternion.set(val[4], val[5], val[6], val[3]).normalize();
    let k = 7; for (const L of legs) { const a = (j) => val[k + j] * 1e-4, n = L.N, s = L.s;
      n.cradle.quaternion.setFromAxisAngle(X, s * a(0)); n.yoke.quaternion.setFromAxisAngle(Z, s * a(1)); n.upper.quaternion.setFromAxisAngle(Y, -a(2)); n.middle.quaternion.setFromAxisAngle(Y, a(3)); n.lower.quaternion.setFromAxisAngle(Y, -a(4));
      n.hoof.quaternion.setFromAxisAngle(Y, a(5)).multiply(q1.setFromAxisAngle(X, s * a(6))); if (L.fore) { n.cannon.quaternion.setFromAxisAngle(Y, a(7)); k += 8; } else k += 7; }
    W.stones.forEach((st, j) => { let a = 0, b = st.k.length - 1; while (a < b) { const m = (a + b + 1) >> 1; if (st.k[m] <= i) a = m; else b = m - 1; } const q = st.q, o = a * 7; stones[j].position.set(q[o] * 1e-4, q[o + 1] * 1e-4, q[o + 2] * 1e-4); stones[j].quaternion.set(q[o + 4], q[o + 5], q[o + 6], q[o + 3]).normalize(); });
    for (const p of prints) p.m.visible = p.t1 <= tt && tt - p.t1 < 14;
    if (showForce) { torso.updateMatrixWorld(true); legs.forEach((L, l) => { const f = F[i * 4 + l], g = arrows[l]; g.visible = f > 8; if (!g.visible) return; L.N.hoof.getWorldPosition(hx); const h = f / 900; g.position.copy(hx); g.position.z -= 0.02; g.userData.a.scale.y = h; g.userData.a.position.z = h / 2; g.userData.h.position.z = h; }); }
    const now = performance.now();
    if (force || now - lastTxt > 90) { lastTxt = now;
      const x = torso.position.x + 0.12, b = Math.max(0, i - 12) * S, e = Math.min(N - 1, i + 12) * S, v = (A[e] - A[b]) * s4 / ((e - b) / S * DT);
      let c = secs.findIndex(z => x >= z[1] && x < z[2]); if (c < 0) c = x < secs[0][1] ? 0 : secs.length - 1;
      if (c < pin && pin - c < 2) c = pin; else pin = -1;
      if (c !== curSec) { curSec = c; $("rv-sec").textContent = secs[c][0]; document.querySelectorAll("#rv-jump button").forEach((b2, j) => { b2.setAttribute("aria-pressed", j === c); if (j === c && b2.parentNode.scrollWidth > b2.parentNode.clientWidth) b2.parentNode.scrollTo({ left: b2.offsetLeft - 60, behavior: "smooth" }); }); }
      const gr = GP[i * 2], gs = GP[i * 2 + 1], g = [gr < 119 ? `roof gap ${gr} mm` : "", gs < 119 ? `side gap ${gs} mm` : ""].filter(Boolean).join(", ");
      if (g !== shownGap) { shownGap = g; $("rv-gap").textContent = g; $("rv-gap").hidden = !g; $("rv-gap").classList.toggle("tight", Math.min(gr, gs) < 12); }
      let nt = ""; for (const [a, k] of notes) { if (a > tt) break; if (tt - a < (k === "Shoved" ? 1.6 : 1.2)) nt = nt === "Shoved" && k !== "Plans again from here" ? nt : k; } if (nt !== shownNote) { shownNote = nt; $("rv-note").textContent = nt; $("rv-note").hidden = !nt; }
      $("rv-clock").textContent = tt.toFixed(1) + " s"; $("rv-vel").textContent = `${v.toFixed(2)} m/s`; if (!scrubbing) $("rv-scrub").value = Math.round(tt / T1 * 1000);
      for (let l = 0; l < 4; l++) for (let j = 0; j < 4; j++) { const f = LD[i * 16 + l * 4 + j] / 200, el = bars[l][j]; el.style.width = Math.min(100, f * 100) + "%"; el.className = f >= 0.98 ? "max" : f >= 0.8 ? "hot" : ""; } }
  }

  // ---------- cameras
  const VIEWS = { follow: [1.55, -1.75, 0.95], side: [0.05, -2.9, 0.55], front: [2.35, -0.42, 0.55], behind: [-1.9, 0.38, 0.85], top: [-0.1, -0.02, 3.4] };
  const focus = new T.Vector3(), want = new T.Vector3();
  function aim(o) { return o.set(torso.position.x + 0.1, torso.position.y * 0.3, torso.position.z + 0.36); }
  function setCam(m) { mode = m; document.querySelectorAll("#rv-cams button").forEach(b => b.setAttribute("aria-pressed", b.dataset.rcam === m)); aim(focus); ctl.target.copy(focus); const tall = canvas.clientHeight > canvas.clientWidth ? 1.22 : 1, v = VIEWS[m]; cam.position.set(focus.x + v[0] * tall, focus.y + v[1] * tall, focus.z + v[2] * tall); ctl.update(); }
  document.querySelectorAll("#rv-cams button").forEach(b => b.addEventListener("click", () => setCam(b.dataset.rcam)));
  document.querySelectorAll("#rv-speeds button").forEach(b => b.addEventListener("click", () => { speed = +b.dataset.rspeed; document.querySelectorAll("#rv-speeds button").forEach(z => z.setAttribute("aria-pressed", z === b)); }));
  const playBtn = $("rv-play"), setPlay = (p) => { playing = p; playBtn.textContent = p ? "Pause" : "Play"; }; setPlay(playing);
  playBtn.addEventListener("click", () => { if (!playing && t >= T1 - 0.01) t = 0; setPlay(!playing); });
  let scrubbing = false; const sc = $("rv-scrub");
  sc.addEventListener("input", () => { pin = -1; t = T1 * sc.value / 1000; scrubbing = true; setPlay(false); apply(t, true); }); sc.addEventListener("change", () => { scrubbing = false; });
  $("rv-jump").innerHTML = secs.map((z, i) => `<button type="button" data-i="${i}">${z[0]}</button>`).join("");
  const timeAt = (x) => { for (let i = 0; i < N; i++) if (A[i * S] / 5e3 + 4 + 0.35 >= x) return i * DT; return T1; };
  document.querySelectorAll("#rv-jump button").forEach(b => b.addEventListener("click", () => { t = secs[+b.dataset.i][1] <= 0 ? 0 : timeAt(secs[+b.dataset.i][1]); pin = +b.dataset.i; apply(t, true); setCam(mode); setPlay(true); }));
  const tog = (id, f) => $(id).addEventListener("click", (e) => { const on = e.currentTarget.getAttribute("aria-pressed") !== "true"; e.currentTarget.setAttribute("aria-pressed", on); f(on); });
  tog("rv-force", on => { showForce = on; if (!on) arrows.forEach(a => a.visible = false); apply(t, true); });
  tog("rv-arms", on => { arms.fans.visible = on; arms.tuck.visible = !on; $("rv-armnote").hidden = !on; });

  // ---------- loop, with a drop in quality before a drop in frame rate
  const keep = new T.Vector3(); let pull = 1, vis = true, raf = 0, still = 0, seen = "", last = 0, slow = 0, frames = 0, tier = 0;
  function resize() { const w = canvas.clientWidth, h = canvas.clientHeight; if (!w || !h) return; if (canvas.width !== Math.floor(w * ratio) || canvas.height !== Math.floor(h * ratio)) { renderer.setPixelRatio(ratio); renderer.setSize(w, h, false); cam.aspect = w / h; cam.updateProjectionMatrix(); } }
  function frame(now) {
    raf = 0; if (!vis) return; raf = requestAnimationFrame(frame);
    const dt = Math.min(0.1, (now - last) / 1000 || 0); last = now;
    if (dt > 0.034 && still < 2) slow++; if (++frames >= 90) { if (slow > 45 && tier < 3) { tier++; if (tier === 1) ratio = Math.min(ratio, 1.25); if (tier === 2) { sun.shadow.mapSize.set(512, 512); if (sun.shadow.map) { sun.shadow.map.dispose(); sun.shadow.map = null; } ratio = Math.min(ratio, 1); } if (tier === 3) renderer.shadowMap.autoUpdate = false, sun.castShadow = false; } slow = frames = 0; }
    if (playing) { t += dt * speed; if (t > T1 + 1.2) t = 0; apply(Math.min(t, T1)); }
    aim(want); const jump = Math.abs(want.x - focus.x) > 0.6; const f = jump ? 1 : 1 - Math.exp(-dt * 6), dx = (want.x - focus.x) * f, dy = (want.y - focus.y) * f, dz = (want.z - focus.z) * f; focus.x += dx; focus.y += dy; focus.z += dz; cam.position.x += dx; cam.position.y += dy; cam.position.z += dz; ctl.target.copy(focus);
    ctl.update(); resize();
    // paused and nothing moved: keep the last picture, save the battery
    const key = [cam.position.x, cam.position.y, cam.position.z, focus.x, focus.z, t, canvas.width, canvas.height, showForce, arms.fans.visible].map(v => +(+v).toFixed(4)).join(); if (key === seen) { if (++still > 3) return; } else { seen = key; still = 0; }
    // look into the slot: hide the rock between the camera and the robot
    const cy = cam.position.y, el = cam.position.z - focus.z, side = cy < 0 ? 1 : -1, off = Math.abs(cy), sidey = off > 0.45, high = el > 2.0 && off < 1.2;
    land.wallR && (land.wallR.visible = !(cy < -0.7)); land.wallL && (land.wallL.visible = !(cy > 0.7));
    cutFin.normal.set(0, side, 0); cutFin.constant = sidey ? 0.20 : 9; cutRoof.normal.set(0, side, 0); cutRoof.constant = sidey ? 0.0 : 9; land.roof.material.opacity = high ? 0.22 : 1; land.roof.material.depthWrite = !high;
    section.visible = sidey;
    // never look from inside the rock: come closer until the line to the robot is free
    let k = 1; if (!sidey && !high) { const o = [focus.x, focus.y, focus.z], d = [cam.position.x - o[0], cam.position.y - o[1], cam.position.z - o[2]];
      for (const b of solids) { let a0 = 0, a1 = 1; for (let e = 0; e < 3 && a0 <= a1; e++) { const lo = b[2 * e] - 0.06, hi = b[2 * e + 1] + 0.06; if (Math.abs(d[e]) < 1e-9) { if (o[e] < lo || o[e] > hi) a1 = -1; } else { const u = (lo - o[e]) / d[e], w = (hi - o[e]) / d[e]; a0 = Math.max(a0, Math.min(u, w)); a1 = Math.min(a1, Math.max(u, w)); } } if (a0 <= a1 && a0 > 0) k = Math.min(k, a0); }
      const L = Math.hypot(...d); k = Math.max(k, Math.min(1, 0.95 / L)); }
    pull += (k - pull) * (k < pull ? 0.5 : 0.06); if (Math.abs(k - pull) > 0.002) still = 0;
    sun.position.set(focus.x + 1.6, focus.y - 2.0, focus.z + 3.6); sun.target.position.copy(focus);
    if (pull < 0.998) { keep.copy(cam.position); cam.position.lerpVectors(focus, keep, pull); cam.updateMatrixWorld(); renderer.render(scene, cam); cam.position.copy(keep); cam.updateMatrixWorld(); } else renderer.render(scene, cam);
  }
  const start = () => { vis = true; last = performance.now(); still = 0; if (!raf) raf = requestAnimationFrame(frame); }, stop = () => { vis = false; };
  document.addEventListener("visibilitychange", () => { if (document.hidden) stop(); else if (!stage.closest("section[hidden]")) start(); });
  apply(0, true); setCam("follow"); load.hidden = true; resize(); start();
  if (window.IntersectionObserver) new IntersectionObserver(([e]) => { if (e.isIntersecting && !stage.closest("section[hidden]")) start(); else stop(); }).observe(canvas);
  const setWalk = (w) => { const x = torso.position.x; prints.forEach(p => scene.remove(p.m)); load2(w); prints = makePrints(W); t = x < 0.05 ? 0 : (() => { for (let i = 0; i < N; i++) if (A[i * S] / 5e3 + 4 >= x) return i * DT; return 0; })(); apply(t, true); setCam(mode); };
  return { start, stop, setWalk, course: C, get walk() { return W; }, seek: (x) => { t = x; pin = -1; apply(t, true); }, view: setCam, play: setPlay, time: () => t, info: renderer.info };
};
