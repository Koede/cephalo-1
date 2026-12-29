/* Cephalo-0 flight sim core: rigid body + 3 coaxial rotor sections, no DOM.
   Every number below comes from the v3 study files (bem.py coefficients, model.py limits) or is marked GUESS.
   Kinematics/dynamics only, nothing measured. Units SI, z up. */
(function (root) {
  'use strict';
  const G = 9.81;
  // --- rotor sections (cap, lower band, upper band), blade polar from bem.py at pitch 20 deg, chord 90 mm, 2 blades each
  // kT: T = kT*W^2, kQ: Q = kQ*W^2 (W in rad/s). Roots from the equal-leg layout (-65.9/-40.5/-15 deg).
  const ROT = {
    base:   [ {kT:3.030e-3,kQ:4.173e-4}, {kT:4.458e-3,kQ:6.733e-4}, {kT:5.442e-3,kQ:8.664e-4} ],
    drag30: [ {kT:3.014e-3,kQ:4.559e-4}, {kT:4.437e-3,kQ:7.375e-4}, {kT:5.416e-3,kQ:9.503e-4} ]
  };
  const SECT = [
    {name:'Cap',   z:-0.1644, r0:0.0737, Rb:0.461, I:0.109},   // spin inertia about the axis from the MuJoCo geometry model (mass split is a guess)
    {name:'Lower', z:-0.1170, r0:0.1370, Rb:0.525, I:0.161},
    {name:'Upper', z:-0.0466, r0:0.1740, Rb:0.562, I:0.198}
  ];
  const MOTOR = { Qmax:7.5, Pmax:1150, Wmax:0.8*3800/3*2*Math.PI/60 };  // T6007 class, belt 1:3: 2.6 N m peak x3 x0.96, 1150 W peak, 80% of no-load rpm
  const ETA = 0.83*0.96, P_AVIONICS = 30;
  const R_BALL = 0.18;

  function vec(a,b,c){return [a,b,c];}
  function cross(a,b){return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];}
  function dot(a,b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
  function norm(a){return Math.hypot(a[0],a[1],a[2]);}
  function qmul(a,b){return [a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1], a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0], a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3], a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2]];}
  function qrot(q,v){ // body -> world
    const u=[q[0],q[1],q[2]], s=q[3];
    const c1=cross(u,v), c2=cross(u,c1);
    return [v[0]+2*(s*c1[0]+c2[0]), v[1]+2*(s*c1[1]+c2[1]), v[2]+2*(s*c1[2]+c2[2])];
  }
  function qrotInv(q,v){return qrot([-q[0],-q[1],-q[2],q[3]],v);}
  function clamp(x,a,b){return x<a?a:(x>b?b:x);}

  function makeConfig(o) {
    o = o || {};
    const c = {
      mass: o.mass || 8.69,           // kg; 8.69 = equal-leg layout, 8.19 = previous best fit
      massScale: o.massScale || 1.0,  // 1.15 for the +15% stress case
      dragCase: o.dragCase ? 'drag30' : 'base',
      battWh: (o.battWh || 100) * (o.batt80 ? 0.8 : 1.0),
      usable: 0.85,
      travel: (o.travel != null ? o.travel : 0.030),   // m, moving-mass travel each way (study: 30 mm)
      massMoved: 0.71,                // kg, the battery (study: Wh/140)
      slew: 0.15,                     // m/s slide speed: GUESS
      gyro: o.gyro !== false,
      yawBalance: o.yawBalance !== false,
      lone: o.lone != null ? o.lone : 2   // which section turns the other way (upper band by default: least power)
    };
    c.M = c.mass * c.massScale;
    const k = c.M / 8.69;
    c.It = 0.32 * k;            // transverse inertia, average over blade azimuth, from the MuJoCo geometry model
    c.Ib = 0.028 * k;           // fixed body yaw inertia (geometry model)
    c.rot = ROT[c.dragCase].map((r,i)=>({kT:r.kT, kQ:r.kQ, I:SECT[i].I*k, s:(i===c.lone?-1:1),
      Tmax: Math.min(r.kT*MOTOR.Wmax*MOTOR.Wmax, r.kT*MOTOR.Qmax/r.kQ, r.kT*Math.pow(MOTOR.Pmax/r.kQ,2/3)),
      q: r.kQ/r.kT }));
    c.Izz = c.Ib + c.rot.reduce((a,r)=>a+r.I,0);
    c.kLin = 0.6*(o.dragCase?1.3:1);    // rotor momentum drag N/(m/s): GUESS
    c.kQuad = 0.5*1.2*0.47*Math.PI*R_BALL*R_BALL*(o.dragCase?1.3:1)+0.01;   // sphere Cd 0.47
    return c;
  }

  function newState(c) {
    return { t:0, p:[0,0,R_BALL], v:[0,0,0], q:[0,0,0,1], w:[0,0,0],
      W:[0,0,0], d:[0,0], dcmd:[0,0], Wh:0, landed:true, armed:false, crashed:false, msg:'',
      ctl:{ zHold:R_BALL, Iz:0, Ivx:0, Ivy:0, psiT:0, tauI:[0,0], yawHold:true, landing:false, Wdot:[0,0,0], T:[0,0,0], u:[0,0,0], flags:{} } };
  }

  // allocate thrusts: sum T = Tc and sum s*q*T = Qc (desired net aero reaction). One degree of freedom is left:
  // pick the split with the least shaft power (soft wall at the rotor limits).
  function allocate(c, Tc, Qc) {
    const r = c.rot, umin = 0.03;
    function pw(T, i) { return r[i].kQ*Math.pow(Math.max(T,0)/r[i].kT, 1.5); }
    function cost(T) {
      let x = 0;
      for (let i = 0; i < 3; i++) { x += pw(T[i], i); const u = T[i]/r[i].Tmax; if (u > 0.92) x += 4000*(u-0.92)*(u-0.92); if (u < umin) x += 4000*(umin-u); }
      return x;
    }
    function solveFrom(i0, T0) {            // note: uses the current Tc, Qc            // given thrust of rotor i0, solve the other two
      const [j, k] = [0,1,2].filter(x => x !== i0);
      const A = [[1,1],[r[j].s*r[j].q, r[k].s*r[k].q]];
      const b = [Tc - T0, Qc - r[i0].s*r[i0].q*T0];
      const det = A[0][0]*A[1][1] - A[0][1]*A[1][0];
      const Tj = (b[0]*A[1][1] - A[0][1]*b[1])/det, Tk = (A[0][0]*b[1] - A[1][0]*b[0])/det;
      const T = [0,0,0]; T[i0] = T0; T[j] = Tj; T[k] = Tk; return T;
    }
    if (c.yawBalance) {
      const i0 = 1;                          // free variable: lower band thrust
      const Tc0 = Tc, Qc0 = Qc;
      for (let k = 0; k < 60; k++) {         // if the full thrust cannot be balanced, back off until it can
        const f = 1 - 0.01*k; Tc = Tc0*f; Qc = Qc0*f;
        let best = null, bc = 1e18;
        for (let n = 0; n <= 80; n++) {
          const T0 = r[i0].Tmax*(n/80);
          const T = solveFrom(i0, T0);
          if (T.some((x,i) => x < 0 || x > r[i].Tmax)) continue;
          const cc = cost(T); if (cc < bc) { bc = cc; best = T; }
        }
        if (best) return { T: best, sat: k > 0 };
      }
    }
    const sum = r.reduce((s,x)=>s+x.Tmax,0), f = clamp(Tc/sum, umin, 1);
    return { T: r.map(x => f*x.Tmax), sat: c.yawBalance };
  }

  function windAt(c, S, env) {
    const t = S.t, ph = env.windDir || 0.5;
    const base = env.wind || 0, g = env.gust || 0;
    const gx = g*(0.6*Math.sin(0.8*t) + 0.4*Math.sin(2.3*t+1.0) + 0.25*Math.sin(5.1*t+2.0));
    const gy = g*(0.6*Math.sin(0.6*t+0.7) + 0.4*Math.sin(1.9*t+2.5) + 0.25*Math.sin(4.3*t));
    const gz = 0.4*g*(Math.sin(1.1*t+0.3) + 0.5*Math.sin(3.1*t));
    return [base*Math.cos(ph)+gx, base*Math.sin(ph)+gy, gz];
  }

  function controller(c, S, inp, dt) {
    const L = S.ctl; const M = c.M;
    const zb = qrot(S.q, [0,0,1]);
    const tilt = Math.acos(clamp(zb[2],-1,1));
    // heading (yaw of body x projected)
    const xw = qrot(S.q, [1,0,0]);
    const psi = Math.atan2(xw[1], xw[0]);
    // ---- altitude
    let vzc;
    if (L.landing) { vzc = (S.p[2] > 1.2) ? -0.8 : -0.4; L.zHold = S.p[2]; }
    else if (Math.abs(inp.climb) > 0.06) { vzc = inp.climb > 0 ? inp.climb*2.0 : inp.climb*1.5; L.zHold = S.p[2]; }
    else { vzc = clamp(0.6*(L.zHold - S.p[2]), -0.8, 0.8); }
    const ez = vzc - S.v[2];
    L.Iz = clamp(L.Iz + 0.5*ez*dt, -0.4*G, 0.4*G);
    const az = 1.6*ez + L.Iz;
    // ---- horizontal velocity (assist)
    const cp = Math.cos(psi), sp = Math.sin(psi);
    const vmax = 3.0;
    const act = (Math.abs(inp.fwd)+Math.abs(inp.right) > 0.02) ? 1 : 0;      // body x = forward, body y = left, so 'right' is -y
    const vcx = (inp.fwd*cp + inp.right*sp)*vmax*act;
    const vcy = (inp.fwd*sp - inp.right*cp)*vmax*act;
    const ex = vcx - S.v[0], ey = vcy - S.v[1];
    L.Ivx = clamp(L.Ivx + 0.15*ex*dt, -1.0, 1.0); L.Ivy = clamp(L.Ivy + 0.15*ey*dt, -1.0, 1.0);
    let ax = 0.15*ex + L.Ivx, ay = 0.15*ey + L.Ivy;
    const amax = G*Math.tan(8*Math.PI/180);
    const am = Math.hypot(ax, ay); if (am > amax) { ax *= amax/am; ay *= amax/am; }
    // desired thrust direction
    let nd = [ax, ay, G + clamp(az, -0.6*G, 0.8*G)]; const ln = norm(nd); nd = [nd[0]/ln, nd[1]/ln, nd[2]/ln];
    // total thrust magnitude along body axis
    const TcRaw = M*(G + clamp(az,-0.6*G,0.8*G))/Math.max(0.7, zb[2]);
    L.TcF = (L.TcF == null) ? TcRaw : L.TcF + (TcRaw - L.TcF)*Math.min(1, dt/0.15);
    const Tc = L.TcF;
    // ---- attitude (moving mass), gyro aware
    const Tnow = Math.max(L.T[0]+L.T[1]+L.T[2], 0.2*M*G);
    const tauMax = c.massMoved*G*c.travel*Tnow/(M*G);   // N m available from the slide at current thrust
    const Hz = c.gyro ? c.rot.reduce((a,r,i)=>a + r.s*r.I*S.W[i], 0) : 0;
    const ew = cross(zb, nd);                 // world rotation vector
    const eb = qrotInv(S.q, ew);              // body
    const wlim = Math.min(0.6, 0.85*tauMax/Math.max(Math.abs(Hz), 0.5));
    let wdx = 0.6*eb[0], wdy = 0.6*eb[1];
    const wm = Math.hypot(wdx, wdy); if (wm > wlim) { wdx *= wlim/wm; wdy *= wlim/wm; }
    const Kw = 3.0;
    const awx = Kw*(wdx - S.w[0]), awy = Kw*(wdy - S.w[1]);
    if (!L.attSat) { L.tauI[0] = clamp(L.tauI[0] + 0.15*c.It*(wdx - S.w[0])*dt*Kw, -0.5*tauMax, 0.5*tauMax);
    L.tauI[1] = clamp(L.tauI[1] + 0.15*c.It*(wdy - S.w[1])*dt*Kw, -0.5*tauMax, 0.5*tauMax); }
    // tau = It*alpha_d + w x (I w + H)
    let tx = c.It*awx + wdy*Hz + L.tauI[0];          // gyro feed-forward from the DESIRED rate (using the measured rate made it orbit)
    let ty = c.It*awy - wdx*Hz + L.tauI[1];
    const tm = Math.hypot(tx, ty);
    L.attSat = tm > tauMax;
    if (tm > tauMax) { tx *= tauMax/tm; ty *= tauMax/tm; }
    // moving mass position (body xy) giving torque: tauX = -cy*T, tauY = cx*T, c = CG shift = m_b*d/M
    const cy = -tx/Tnow, cx = ty/Tnow;
    S.dcmd = [clamp(cx*M/c.massMoved, -c.travel, c.travel), clamp(cy*M/c.massMoved, -c.travel, c.travel)];
    // ---- yaw
    let rc;
    if (Math.abs(inp.yaw) > 0.06) { rc = inp.yaw*1.05; L.psiT = psi; }
    else { let e = L.psiT - psi; while (e > Math.PI) e -= 2*Math.PI; while (e < -Math.PI) e += 2*Math.PI; rc = clamp(1.5*e, -1.05, 1.05); }
    L.Kyaw = 1.0;
    const alpha = clamp(5.0*(rc - S.w[2]), -4, 4);
    L.yawTq = -c.Izz*alpha;                   // wanted sum(s*tau_motor): the body reacts with minus this
    const Qc = 0;
    // ---- allocate and command rotor speeds
    const al = allocate(c, Tc, Qc);
    L.u = al.T.map((x,i)=>x/c.rot[i].Tmax);
    L.flags = { thrustSat: Tc > c.rot.reduce((a,r)=>a+r.Tmax,0)*0.995, yawSat: al.sat || !!L.yawSat, attSat: !!L.attSat };
    L.Wcmd = al.T.map((x,i)=>Math.sqrt(Math.max(x,0)/c.rot[i].kT));
    L.tilt = tilt; L.psi = psi; L.tauMax = tauMax; L.Hz = Hz; L.Tc = Tc;
  }

  function step(c, S, inp, env, dt) {
    if (S.crashed) return;
    const M = c.M, L = S.ctl;
    if (S.armed && !S.landed || (S.armed && S.landed && inp.takeoffHold)) {}
    // controller
    let Wcmd = [0,0,0];
    if (S.armed && S.Wh < c.battWh*c.usable) {
      controller(c, S, inp, dt);
      if (!L.Wd) L.Wd = [0,0,0];
      for (let i = 0; i < 3; i++) { const e = L.Wcmd[i] - L.Wd[i]; L.Wd[i] += clamp(e, -(S.landed?18:10)*dt, (S.landed?18:10)*dt); }
      Wcmd = L.Wd;
    }
    else { L.T = [0,0,0]; S.dcmd = [0,0]; L.Wd = [0,0,0]; }
    // rotors
    let Pel = P_AVIONICS, Tsum = 0, Hz = 0, Hzdot = 0, Qnet = 0;
    const T = [0,0,0];
    // speed loop (12 /s) + feed-forward of the aero torque on every rotor; then one common correction y so that the body yaw
    // torque -sum(s*tau) equals the commanded one exactly (this cancels the yaw kick that unequal rotor inertias give on every thrust change)
    const Qa3 = [0,0,0], base = [0,0,0]; let sb = 0;
    for (let i = 0; i < 3; i++) {
      const r = c.rot[i];
      Qa3[i] = r.kQ*S.W[i]*S.W[i];
      base[i] = Qa3[i] + r.I*8.0*(Wcmd[i] - S.W[i]);
      if (!S.armed) base[i] = -2.0;
      sb += r.s*base[i];
    }
    let y = 0;
    if (S.armed && L.yawTq != null) y = (L.yawTq - sb)/3;
    L.yawSat = false;
    for (let i = 0; i < 3; i++) {
      const r = c.rot[i];
      const Qa = Qa3[i];
      let tm = base[i] + r.s*y;
      if (tm > MOTOR.Qmax) { tm = MOTOR.Qmax; L.yawSat = true; } else if (tm < -MOTOR.Qmax) { tm = -MOTOR.Qmax; L.yawSat = true; }
      const Wd = (tm - Qa)/r.I;
      L.Wdot[i] = Wd;
      S.W[i] = clamp(S.W[i] + Wd*dt, 0, MOTOR.Wmax);
      T[i] = r.kT*S.W[i]*S.W[i];
      Tsum += T[i]; Qnet += r.s*Qa; Hz += r.s*r.I*S.W[i]; Hzdot += r.s*r.I*Wd;
      Pel += Math.max(0, tm)*S.W[i]/ETA;
    }
    L.T = T;
    S.Wh += Pel*dt/3600;
    // moving mass
    for (let k = 0; k < 2; k++) { const e = S.dcmd[k] - S.d[k]; S.d[k] += clamp(e, -c.slew*dt, c.slew*dt); }
    const cgx = c.massMoved*S.d[0]/M, cgy = c.massMoved*S.d[1]/M;
    let tx = -cgy*Tsum, ty = cgx*Tsum;
    // wind, drag, disturbance torque
    const wind = windAt(c, S, env);
    const vr = [S.v[0]-wind[0], S.v[1]-wind[1], S.v[2]-wind[2]];
    const sp = norm(vr);
    const Fd = [-(c.kLin + c.kQuad*sp)*vr[0], -(c.kLin + c.kQuad*sp)*vr[1], -(c.kLin + c.kQuad*sp)*vr[2]];
    const gust = env.gust || 0;
    tx += 0.03*gust*(Math.sin(2.7*S.t+0.4)+0.6*Math.sin(6.3*S.t)) + 0.01*Math.abs(env.wind||0)*Math.sin(0.9*S.t);
    ty += 0.03*gust*(Math.sin(2.1*S.t+1.4)+0.6*Math.sin(5.7*S.t+0.8)) + 0.01*Math.abs(env.wind||0)*Math.cos(0.7*S.t);
    // rotational dynamics (Euler with spinning rotors, H along body z)
    const H = c.gyro ? Hz : 0, Hd = c.gyro ? Hzdot : 0;
    const w = S.w;
    const Iw = [c.It*w[0], c.It*w[1], c.Izz*w[2]];
    const gy = cross(w, [Iw[0], Iw[1], Iw[2] + H]);
    const dw = [(tx - gy[0] - 0.05*w[0])/c.It, (ty - gy[1] - 0.05*w[1])/c.It, (-Qnet - Hd - 0.02*w[2] - 0.0)/c.Izz];
    if (S.landed) dw[2] = -10*w[2];            // resting in the cradle: it holds the body against the spool-up reaction
    // ground
    const Fw = qrot(S.q, [0,0,Tsum]);
    const acc = [(Fw[0]+Fd[0])/M, (Fw[1]+Fd[1])/M, (Fw[2]+Fd[2])/M - G];
    S.w = [w[0]+dw[0]*dt, w[1]+dw[1]*dt, w[2]+dw[2]*dt];
    S.v = [S.v[0]+acc[0]*dt, S.v[1]+acc[1]*dt, S.v[2]+acc[2]*dt];
    S.p = [S.p[0]+S.v[0]*dt, S.p[1]+S.v[1]*dt, S.p[2]+S.v[2]*dt];
    const dq = qmul(S.q, [0.5*S.w[0]*dt, 0.5*S.w[1]*dt, 0.5*S.w[2]*dt, 0]);
    S.q = [S.q[0]+dq[0], S.q[1]+dq[1], S.q[2]+dq[2], S.q[3]+dq[3]];
    const nq = Math.hypot(S.q[0],S.q[1],S.q[2],S.q[3]); S.q = S.q.map(x=>x/nq);
    S.t += dt;
    // pad contact
    const zb = qrot(S.q,[0,0,1]); const tilt = Math.acos(clamp(zb[2],-1,1));
    if (S.p[2] <= R_BALL) {
      const impact = -S.v[2];
      if (!S.landed && impact > 0.05) {
        if (impact > 1.6 || tilt > 0.3 || Math.hypot(S.v[0],S.v[1]) > 1.5) { S.crashed = true; S.msg = 'Hard landing: '+impact.toFixed(1)+' m/s down, '+(tilt*57.3).toFixed(0)+' deg tilt'; }
      }
      S.p[2] = R_BALL; if (S.v[2] < 0) S.v[2] = 0;
      if (Tsum < 0.9*M*G) {
        // resting on the pad: friction, self-level (a cradle is assumed, not designed)
        S.landed = true;
        S.v[0] *= Math.exp(-6*dt); S.v[1] *= Math.exp(-6*dt);
        const lv = cross(zb,[0,0,1]); S.w = [S.w[0]*0.9, S.w[1]*0.9, S.w[2]*0.9];
        const k = 3*dt; const e = qrotInv(S.q, lv);
        const dq2 = qmul(S.q,[0.5*e[0]*k,0.5*e[1]*k,0,0]); S.q = S.q.map((x,i)=>x+dq2[i]); const n2=Math.hypot(...S.q); S.q=S.q.map(x=>x/n2);
        if (L.landing) { S.armed = false; L.landing = false; }
        L.Iz = 0;
      }
    } else if (S.p[2] > R_BALL + 0.02) S.landed = false;
    if (S.Wh >= c.battWh*c.usable && S.armed && !S.crashed) { S.msg = 'Battery empty'; }
    L.Pel = Pel;
  }

  // static hover check for the report panel
  function hoverCheck(o) {
    const c = makeConfig(o); const W = c.M*G;
    const a = allocate(c, W, 0);
    const out = { M:c.M, W:W, T:a.T, sat:a.sat };
    out.u = a.T.map((x,i)=>x/c.rot[i].Tmax);
    out.rpm = a.T.map((x,i)=>Math.sqrt(x/c.rot[i].kT)*60/(2*Math.PI));
    out.P = a.T.map((x,i)=>c.rot[i].kQ*Math.pow(Math.sqrt(x/c.rot[i].kT),3));
    out.Pel = out.P.reduce((s,x)=>s+x,0)/ETA + P_AVIONICS;
    out.margin = 1/Math.max(...out.u);
    out.tHover = c.battWh*c.usable*60/out.Pel;
    out.Tmax = c.rot.map(r=>r.Tmax);
    out.Hz = c.rot.reduce((s,r,i)=>s + r.s*r.I*Math.sqrt(a.T[i]/r.kT), 0);
    out.tauMax = c.massMoved*G*c.travel*W/(c.M*G);
    out.cfg = c;
    return out;
  }

  const API = { G, ROT, SECT, MOTOR, R_BALL, makeConfig, newState, step, hoverCheck, allocate, qrot, windAt };
  if (typeof module !== 'undefined' && module.exports) module.exports = API; else root.CephSim = API;
})(typeof window !== 'undefined' ? window : globalThis);
