// Golden data from the JavaScript reference simulation (reference/core.js).
// The C# port must reproduce these numbers (within the tolerances in docs/ARCHITECTURE.md).
// Usage: node tools/golden/export.js  -> writes tools/golden/data/*.json
const fs = require('fs'), path = require('path');
const S = require(path.join(__dirname, '../../reference/core.js'));
const out = path.join(__dirname, 'data'); fs.mkdirSync(out, { recursive: true });
const save = (name, obj) => { fs.writeFileSync(path.join(out, name + '.json'), JSON.stringify(obj)); console.log('wrote', name, JSON.stringify(obj).length, 'bytes'); };
const st = (r) => ({ p: r.p, v: r.v, q: r.q, w: r.w, c: r.c, phase: r.phase, contact: !!r.contact });

// 1. RNG stream: the port's mulberry32 must match bit for bit
{ const rng = S.mulberry32 ? S.mulberry32(12345) : null; if (rng) save('rng_mulberry32_12345', Array.from({ length: 1000 }, () => rng())); }

// 2. Standing still, then one hop forward, then one hop in place; state every 1 ms for 4 s
for (const env of ['bando', 'bunker']) {
  const sim = new S.Sim({ seed: 7, params: { env } }), rec = [];
  const step = () => { for (let i = 0; i < 20; i++) sim.step(); rec.push(Object.assign({ t: sim.t }, JSON.parse(JSON.stringify(st(sim.robot))))); };
  for (let k = 0; k < 1000; k++) step();
  sim.input.stick = [0.6, 0]; for (let k = 0; k < 1500; k++) step();
  sim.input.stick = [0, 0]; for (let k = 0; k < 1500; k++) step();
  save('hop_' + env + '_seed7', { params: sim.P, rec });
}

// 3. One ToF frame from a fixed, still pose (ranges, sigma, signal per zone and target)
{ const sim = new S.Sim({ seed: 7, params: { env: 'bunker' } }); sim.run(2); const f = sim.tof.last;
  save('tof_bunker_seed7', { pose: { p: sim.robot.p, q: sim.robot.q }, frame: JSON.parse(JSON.stringify(f, (k, v) => (ArrayBuffer.isView(v) ? Array.from(v) : v))) }); }

// 4. Level generation: the bunker's open grid and prims for a few seeds
for (const seed of [1, 7, 42]) { const ter = new S.Terrain(seed, 24, 0.05, 'bunker');
  save('level_bunker_' + seed, { prims: ter.prims.map((p) => ({ type: p.type, kind: p.kind, c: p.c, e: p.e, R: p.R, a: p.a, r: p.r, hl: p.hl, mat: p.mat })), size: ter.size }); }

// 5. Math helpers and the JS engine's libm on reproducible inputs. Catches last-bit differences between
//    V8 and .NET (Math.hypot, sin, cos, atan2, ...) before they show up as unexplained drift in physics.
{ const rng = S.mulberry32(2024), r = (a, b) => a + (b - a) * rng();
  const v3 = () => [r(-3, 3), r(-3, 3), r(-3, 3)], qn = () => { const q = [r(-1, 1), r(-1, 1), r(-1, 1), r(-1, 1)]; const l = Math.hypot(...q); return q.map((x) => x / l); };
  const cases = [];
  for (let i = 0; i < 200; i++) {
    const a = v3(), b = v3(), q1 = qn(), q2 = qn(), ang = r(-7, 7), yaw = r(-4, 4), pitch = r(-1.6, 1.6), roll = r(-4, 4), x = r(-10, 10), y = r(-10, 10), u = r(1e-9, 1);
    const M = S.qmat(q1);
    cases.push({ a, b, q1, q2, ang, yaw, pitch, roll, x, y, u,
      hypot2: Math.hypot(a[0], a[1]), hypot3: Math.hypot(...a), hypot4: Math.hypot(...q1),
      qmul: S.qmul(q1, q2), qaxis: S.qaxis(a, ang), qmat: M, mv: S.mv(M, b), mtv: S.mtv(M, b),
      euler: S.eulerOf(q1), yaw_of: S.yawOf(q1), rotZYX: S.rotZYX(yaw, pitch, roll),
      sin: Math.sin(x), cos: Math.cos(x), atan2: Math.atan2(y, x), asin: Math.asin(x / 10), sqrt: Math.sqrt(Math.abs(x)), log: Math.log(u), exp: Math.exp(x) });
  }
  const edge = [[0, 0, 0], [3, 4, 0], [1e-200, 1e-200, 1e-200], [1e200, 1e200, 1e200], [-2, 0, 5e-324], [1, 1e-17, 1e-17]];
  save('math_seed2024', { cases, hypotEdge: edge.map((e) => ({ in: e, out: Math.hypot(...e) })) });
}

// 6. Bunker terrain beyond the prims: layout, heightfield hash and queries (height, normal, material, contact,
//    solidAt, topAt, rays) at reproducible random points. Section 4 stays as it is.
{ const fnv = (bytes) => { let h = 0x811c9dc5; for (let i = 0; i < bytes.length; i++) { h ^= bytes[i]; h = Math.imul(h, 0x01000193); } return h >>> 0; };
  for (const seed of [1, 7, 42]) {
    const ter = new S.Terrain(seed, 24, 0.05, 'bunker'), rng = S.mulberry32(99), r = (a, b) => a + (b - a) * rng(), L = ter.size / 2 - 0.5;
    const points = [], rays = [];
    for (let i = 0; i < 300; i++) {
      const p = [r(-L, L), r(-L, L), r(-0.05, 2.6)], c = ter.contact(p);
      points.push({ p, height: ter.height(p[0], p[1]), normal: ter.normal(p[0], p[1]), mat: ter.mat(p[0], p[1]), solid: ter.solidAt(p), contact: c && { pen: c.pen, n: c.n }, top: ter.topAt(p[0], p[1]) });
    }
    for (let i = 0; i < 300; i++) {
      const o = [r(-L, L), r(-L, L), r(0.05, 2.2)], d = (() => { const v = [r(-1, 1), r(-1, 1), r(-1, 0.6)], l = Math.hypot(...v); return v.map((x) => x / l); })();
      const h = ter.rayAll(o, d, 8, null);
      rays.push({ o, d, hit: h && { t: h.t, n: h.n, mat: h.mat } });
    }
    save('terrain_bunker_' + seed, {
      N: ter.N, open: Array.from(ter.open).join(''), openN: ter.openN, openG: ter.openG,
      rooms: ter.rooms.map((m) => ({ i: m.i, j: m.j, cx: m.cx, cy: m.cy, w: m.w, h: m.h, big: m.big })), startRoom: ter.rooms.indexOf(ter.startRoom),
      spawn: ter.spawn, base: ter.base, puddles: ter.puddles, labels: ter.labels,
      hHash: fnv(new Uint8Array(ter.h.buffer)), mHash: fnv(ter.m), hSample: Array.from(ter.h.filter((_, i) => i % 997 === 0)), mSample: Array.from(ter.m.filter((_, i) => i % 997 === 0)),
      points, rays });
  }
}

// 7. The hopper on its own: Robot (body, leg, ratchet, winch, props, battery) with its controller and estimator,
//    driven by a scripted input, with its OWN rng (the full Sim shares one rng with ToF, camera and link, which the
//    port does not do: one stream per subsystem). No sensors, no link, no base station. State every 5 ms.
{ const scenario = [[1.0, {}], [4.0, { stick: [0.6, 0] }], [2.0, { stick: [0, 0] }], [3.0, { jump: true }], [1.0, { jump: false }]];
  const P = S.defaultParams(); P.env = 'bunker';
  const ter = new S.Terrain(7, 24, 0.05, 'bunker'), robot = new S.Robot(P, ter, S.mulberry32(4242));
  const sim = { t: 0, steps: 0, estDt: 1e-3, ctlDt: 1e-3, cam: null, link: null }, dt = 5e-5;
  const input = { fwd: 0, left: 0, lean: 10 * S.DEG, yawRate: 0, winch: false, jump: false };
  const rec = [], r = robot;
  const snap = () => rec.push({ t: sim.t, p: r.p, v: r.v, q: r.q, w: r.w, c: r.c, cd: r.cd, cLock: r.cLock, ratchet: r.ratchet, phase: r.phase,
    contact: r.contact, seq: r.seq, T: r.T, Tcmd: r.Tcmd, soc: r.soc, V: r.V, hops: r.hops, estP: r.est.p, estV: r.est.v, estQ: r.est.q });
  snap();
  for (const [secs, change] of scenario) {
    Object.assign(input, change);
    const n = Math.round(secs / dt);
    for (let i = 0; i < n; i++) {
      sim.estTick = sim.ctlTick = (sim.steps % 20) === 0;
      r.step(dt, input, sim); sim.t += dt; sim.steps++;
      if (sim.steps % 100 === 0) snap();
    }
  }
  save('robot_bunker7_rng4242', { rngSeed: 4242, terrainSeed: 7, dt, scenario, params: P, events: r.events, rec: JSON.parse(JSON.stringify(rec)) });
}

// 8. The dToF sensor on its own: frames from scripted poses (still, tilted, spinning and moving for motion blur) on
//    bunker 7, with the sensor's OWN rng (5150) used in this order, as in the port. Default VL53L5CX setup, plus a
//    VL53L8CX in continuous mode and a short ambient range. Float32 arrays are written as numbers.
{ const ter = new S.Terrain(7, 24, 0.05, 'bunker'), rng = S.mulberry32(5150);
  const [sx, sy] = ter.spawn, z0 = ter.height(sx, sy) + 0.12;
  const pose = (dx, dy, dz, yaw, pitch, roll) => S.qmul(S.qmul(S.qaxis([0, 0, 1], yaw), S.qaxis([0, 1, 0], pitch)), S.qaxis([1, 0, 0], roll));
  const cases = [
    { name: 'still_north', p: [sx, sy, z0], q: pose(0, 0, 0, Math.PI / 2, 0, 0), v: [0, 0, 0], w: [0, 0, 0], params: {} },
    { name: 'still_east_tilted', p: [sx + 0.3, sy + 0.2, z0], q: pose(0, 0, 0, 0.3, 0.12, -0.08), v: [0, 0, 0], w: [0, 0, 0], params: {} },
    { name: 'apex_looking_down', p: [sx, sy + 0.5, z0 + 0.8], q: pose(0, 0, 0, 2.2, 0.35, 0), v: [0.1, 0.2, 0.05], w: [0, 0, 0], params: {} },
    { name: 'spinning_moving', p: [sx - 0.2, sy + 0.3, z0 + 0.3], q: pose(0, 0, 0, -1.0, 0.05, 0.03), v: [0.6, -0.3, 1.2], w: [0.2, -0.1, 6.0], params: {} },
    { name: 'l8_continuous', p: [sx, sy, z0], q: pose(0, 0, 0, Math.PI, 0, 0), v: [0, 0, 0], w: [0, 0, 2.0], params: { tofModel: 'L8', tofMode: 'cont' } },
    { name: 'short_ambient', p: [sx, sy, z0], q: pose(0, 0, 0, -Math.PI / 2, 0, 0), v: [0, 0, 0], w: [0, 0, 0], params: { tofAmbientRange: 1.5 } },
  ];
  const frames = [];
  for (const c of cases) {
    const P = S.defaultParams(); P.env = 'bunker'; Object.assign(P, c.params);
    const robot = { P, ter, p: c.p, q: c.q, v: c.v, w: c.w, est: { p: c.p, q: c.q, gyro: c.w }, resetCount: 0, corrA: null };
    const tof = new S.ToF(robot, rng);
    const f = tof.capture({ t: 0, thingSeen() {} });
    const arr = (a) => Array.from(a);
    frames.push({ name: c.name, p: c.p, q: c.q, v: c.v, w: c.w, params: c.params, opt: S.tofOpt(P), power: S.tofPower(P),
      origin: f.origin, ranges: arr(f.ranges), valid: arr(f.valid), hits: arr(f.hits), mats: arr(f.mats), dropDark: f.dropDark,
      nT: arr(f.nT), tD: arr(f.tD), tSig: arr(f.tSig), tSnr: arr(f.tSnr), tRefl: arr(f.tRefl), tVeg: arr(f.tVeg), nValid: f.nValid, min: f.min, max: f.max });
  }
  save('tof_bunker7_rng5150', { rngSeed: 5150, terrainSeed: 7, frames, rngAfter: rng() });
}

// 9. The radio link on its own: the robot moves along a straight line from the spawn through walls for 8 s and
//    back (truth path, 20 s in all: the stored frames pour out when it is back), the dToF pushes a frame every 1/15 s (sizes from a fixed target-count pattern), the channel updates
//    every 50 ms and the link runs every 1 ms, with the link's OWN rng (777). Recorded: every delivery, the channel
//    every 0.5 s, the counters at the end. Also hopLoss between fixed point pairs (no rng).
{ const ter = new S.Terrain(7, 24, 0.05, 'bunker'), P = S.defaultParams(); P.env = 'bunker';
  const [sx, sy] = ter.spawn, path = (t0) => { const t = t0 < 8 ? t0 : Math.max(0, 16 - t0), x = sx + 0.45 * t, y = sy + 0.35 * t; return [x, y, ter.height(x, y) + 0.12 + 0.3 * Math.max(0, Math.sin(t * 4))]; };
  const delivered = [], sim = { t: 0, P, ter, base: ter.base.slice(), relays: [], relayVer: 0, robot: { p: path(0), P },
    base_receive(f, t) { delivered.push({ seq: f.seq, t, bytes: f.bytes }); }, base_receive_cam() {}, base_receive_laser() {} };
  const link = new S.Link(sim, S.mulberry32(777)), channel = [];
  let seq = 0, tofT = 0, chanT = 0;
  for (let step = 1; step <= 20000; step++) {          // 1 ms steps
    sim.t = step * 1e-3; sim.robot.p = path(sim.t);
    if (sim.t - tofT >= 1 / 15) { tofT = sim.t; seq++; const nT = Array.from({ length: 64 }, (_, k) => (k * 7 + seq) % 3); link.push({ t: sim.t, seq, N: 8, nT }); }
    if (sim.t - chanT >= 0.05) { chanT = sim.t; link.updateChannel(0.05); }
    link.process(sim.t);
    if (step % 500 === 0) channel.push({ t: sim.t, rssi: link.rssi, per: link.per, fade: link.fade, obs: link.obsLoss, dist: link.dist, via: link.via, queue: link.queue.length, power: link.radioPower() });
  }
  const pairs = [], rp = S.mulberry32(31);
  for (let i = 0; i < 200; i++) { const a = [ter.o + rp() * ter.size, ter.o + rp() * ter.size, rp() * 3], b = [ter.o + rp() * ter.size, ter.o + rp() * ter.size, rp() * 3], low = rp() < 0.5;
    const h = link.hopLoss(a, b, low); pairs.push({ a, b, low, rssi: h.rssi, obs: h.obs, d: h.d }); }
  save('link_bunker7_rng777', { rngSeed: 777, terrainSeed: 7, base: sim.base, baseHeight: P.baseHeight, delivered, channel, pairs,
    end: { tx: link.tx, rx: link.rx, lost: link.lost, retries: link.retries, bytesRx: link.bytesRx, queue: link.queue.length, txTime: link.txTime } });
}

// 10. Base station map. Frames as the base station receives them (pose = the robot's drifting estimate), made by the
//     dToF on its own rng (909) along a scripted path: four laps around the start room of bunker 7 with hops, turns
//     and a scan spin. The estimate drifts (yaw 0.6 deg per metre, 2 % in x, a slow wobble in z). Saved: the frames
//     (also used by section 11), and the Mapper after the first 150 of them at 5 cm and at 2 cm cells.
const mapFrames = (() => {
  const ter = new S.Terrain(7, 24, 0.05, 'bunker'), P = S.defaultParams(); P.env = 'bunker';
  const rm = ter.startRoom, hx = rm.w / 2 - 0.8, hy = rm.h / 2 - 0.8, per = 4 * (hx + hy), speed = 0.55, rng = S.mulberry32(909);
  const at = (s) => { // point on the rectangle at arc length s, and the heading there
    s = ((s % per) + per) % per;
    const legs = [[rm.cx - hx, rm.cy - hy, 1, 0, 2 * hx], [rm.cx + hx, rm.cy - hy, 0, 1, 2 * hy], [rm.cx + hx, rm.cy + hy, -1, 0, 2 * hx], [rm.cx - hx, rm.cy + hy, 0, -1, 2 * hy]];
    for (const [x, y, dx, dy, L] of legs) { if (s <= L) return { x: x + dx * s, y: y + dy * s, yaw: Math.atan2(dy, dx) }; s -= L; }
    return { x: legs[0][0], y: legs[0][1], yaw: 0 };
  };
  const frames = [], T = 4 * per / speed + 3;
  let dist = 0, prev = null;
  for (let k = 1; k * (1 / 15) <= T; k++) {
    const t = k / 15, s = Math.max(0, t - 1.5) * speed, a = at(s);
    const hop = 0.35 * Math.abs(Math.sin(Math.PI * t / 0.9));          // ~0.9 s hops
    const spin = t > 10 && t < 13 ? (t - 10) * 2 * Math.PI / 3 : t >= 13 ? 2 * Math.PI : 0; // one scan turn
    const yaw = a.yaw + spin, z = ter.height(a.x, a.y) + 0.12 + hop;
    const p = [a.x, a.y, z], q = S.qmul(S.qaxis([0, 0, 1], yaw), S.qaxis([0, 1, 0], 0.06 * Math.sin(t * 7)));
    if (prev) dist += Math.hypot(p[0] - prev[0], p[1] - prev[1]); prev = p;
    const wz = t > 10 && t < 13 ? 2 * Math.PI / 3 : 0, v = [0, 0, 0];
    const robot = { P, ter, p, q, v, w: [0, 0, wz], est: { p, q, gyro: [0, 0, wz] }, resetCount: 1, corrA: null };
    const f = new S.ToF(robot, rng).capture({ t, thingSeen() {} });
    // the estimate: drifts with the distance travelled
    const dyaw = 0.6 * S.DEG * dist, ex = 0.02 * dist, ez = 0.02 * Math.sin(t / 3);
    const c = Math.cos(dyaw), sn = Math.sin(dyaw), x0 = rm.cx, y0 = rm.cy;
    const pHat = [x0 + c * (p[0] - x0) - sn * (p[1] - y0) + ex, y0 + sn * (p[0] - x0) + c * (p[1] - y0), p[2] + ez];
    const qHat = S.qmul(S.qaxis([0, 0, 1], dyaw), q);
    frames.push({ t, seq: k, N: f.N, fov: f.fov, dep: f.dep, pos: f.pos, ranges: Array.from(f.ranges), valid: Array.from(f.valid), MT: f.MT,
      nT: Array.from(f.nT), tD: Array.from(f.tD), tSig: Array.from(f.tSig), tSnr: Array.from(f.tSnr), tRefl: Array.from(f.tRefl),
      pHat, qHat, rate: Math.abs(wz), rc: 1, corrA: null });
  }
  return frames;
})();
{ const ter = new S.Terrain(7, 24, 0.05, 'bunker');
  const dump = (m) => {
    const n = m.n, sl = [];
    for (let s = 0; s < n; s++) {
      const nb = (m.normalAt(s), m.nrmCache.get(s));
      sl.push([m.vid[s], m.L[s], m.S[s * 3], m.S[s * 3 + 1], m.S[s * 3 + 2], m.W[s], m.cnt[s], m.miss[s], m.foot[s], m.xsig[s], m.snr[s], m.refl[s], m.multi[s], m.lf[s],
        m.show(s) ? 1 : 0, m.classify(s), nb ? nb.nb : -1, m.conf(s)]);
    }
    let mesh = 0; for (const ch of m.chunkTris.keys()) mesh += m.meshChunk(ch).idx.length / 3;
    const pc = m.pointCloud();
    return { n, res: m.res, fine: m.fine, tris: m.tris.size, nRaw: m.nRaw, hits: m.hits, version: m.version, floorZ: m.floorZ,
      dark: [...m.dark.entries()].sort(), slots: sl, mesh, cloud: pc.count, cloudFirst: Array.from(pc.arr.slice(0, 300)) };
  };
  const out = {};
  for (const res of [0.05, 0.02]) { const m = new S.Mapper(ter, res, true); for (const f of mapFrames.slice(0, 150)) m.insert(f); out['r' + Math.round(res * 100)] = dump(m); }
  save('map_bunker7_frames', { terrainSeed: 7, frames: mapFrames });
  save('map_bunker7_mapper', Object.assign({ terrainSeed: 7, frames: 150 }, out));
}

// 11. Base station receive flow: the frames of section 10 through scan matching (batches of 6 registered to the map,
//     per-frame floor height, keyframes, loop closure with map rebuild). From frame 120 on the robot has applied a
//     correction (corrA) the base station must undo. Saved per batch: the matcher state; at the end: the map.
{ const ter = new S.Terrain(7, 24, 0.05, 'bunker'), A = { t: [0.06, -0.04, 0.01], th: 1.5 * S.DEG };
  const frames = mapFrames.map((f, i) => {
    if (i < 120) return Object.assign({}, f);
    const c = Math.cos(A.th), s = Math.sin(A.th), p = f.pHat;
    return Object.assign({}, f, { corrA: { t: A.t.slice(), th: A.th }, pHat: [c * p[0] - s * p[1] + A.t[0], s * p[0] + c * p[1] + A.t[1], p[2] + A.t[2]], qHat: S.qmul(S.qaxis([0, 0, 1], A.th), f.qHat) });
  });
  const out = { terrainSeed: 7, corrFrom: 120, corr: A };
  for (const mapRes of [0.05, 0.02]) {
    const sim = Object.create(S.Sim.prototype), P = Object.assign(S.defaultParams(), { env: 'bunker', mapRes });
    Object.assign(sim, { P, ter, matcher: new S.Matcher(), laserLog: [], camLog: null, t: 0 });
    sim.mapper = new S.Mapper(ter, P.mapRes, P.coneCarve !== false); sim.newNav();
    const batches = [];
    frames.forEach((f, i) => {
      const m = sim.matcher, nb = m.log.length, loops = m.loops; sim.t = f.t;
      sim.base_receive(f, f.t);
      if (m.log.length !== nb || m.loops !== loops) {
        const r = m.last || {};
        batches.push({ i, t: m.t.slice(), th: m.th, ok: !!r.ok, dt: r.dt, dth: r.dth, used: r.used, rms: r.rms, path: m.path, keys: m.keys.length, loops: m.loops, loopTries: m.loopTries,
          loopTry: m.lastLoopTry ? { ok: !!m.lastLoopTry.ok, used: m.lastLoopTry.used, rms: m.lastLoopTry.rms, dt: m.lastLoopTry.dt, dth: m.lastLoopTry.dth } : null,
          dz: m.log.slice(nb).map((e) => e.dz) });
      }
    });
    const mp = sim.mapper, nav = sim.nav(), pc = mp.pointCloud();
    let mesh = 0; for (const ch of mp.chunkTris.keys()) mesh += mp.meshChunk(ch).idx.length / 3;
    out['r' + Math.round(mapRes * 100)] = { batches, n: mp.n, tris: mp.tris.size, hits: mp.hits, version: mp.version, mesh, cloud: pc.count, cloudFirst: Array.from(pc.arr.slice(0, 300)),
      navN: nav.n, navTris: nav.tris.size, lastLoop: sim.matcher.lastLoop, keyC: sim.matcher.keys.map((k) => k.c) };
    console.log('scan matching', mapRes, 'batches', batches.length, 'accepted', sim.matcher.accepted, 'loops', sim.matcher.loops, 'tries', sim.matcher.loopTries, 't', sim.matcher.t, 'th', sim.matcher.th / S.DEG);
  }
  save('map_bunker7_matcher', out);
}

// 12. The ESP32-CAM on its own: stills from scripted poses on bunker 7 (dark: only the camera's LED lights the
//     scene), with the camera's OWN rng (6060), one camera instance so the auto exposure carries over from one still
//     to the next. Standing twice (exposure settles), at the apex looking down, spinning (rolling shutter), and QVGA
//     with a coarser tile grid. Images are written as base64 of the 8-bit full picture and the thumbnail.
{ const ter = new S.Terrain(7, 24, 0.05, 'bunker'), rng = S.mulberry32(6060);
  const [sx, sy] = ter.spawn, z0 = ter.height(sx, sy) + 0.12;
  const pose = (yaw, pitch, roll) => S.qmul(S.qmul(S.qaxis([0, 0, 1], yaw), S.qaxis([0, 1, 0], pitch)), S.qaxis([1, 0, 0], roll));
  const cases = [
    { name: 'standing_first', p: [sx, sy, z0], q: pose(Math.PI / 2, 0, 0), v: [0, 0, 0], w: [0, 0, 0], phase: 'LOCKED', params: {} },
    { name: 'standing_settled', p: [sx, sy, z0], q: pose(Math.PI / 2, 0, 0), v: [0, 0, 0], w: [0, 0, 0], phase: 'LOCKED', params: {} },
    { name: 'apex_looking_down', p: [sx, sy + 0.5, z0 + 0.8], q: pose(2.2, 0.35, 0), v: [0.1, 0.2, 0.05], w: [0.1, 0, 0.2], phase: 'FLIGHT', params: {} },
    { name: 'spinning', p: [sx - 0.2, sy + 0.3, z0 + 0.3], q: pose(-1.0, 0.05, 0.03), v: [0.6, -0.3, 1.2], w: [0.2, -0.1, 6.0], phase: 'FLIGHT', params: {} },
    { name: 'qvga_grid10', p: [sx + 0.3, sy + 0.2, z0], q: pose(0.3, 0.12, -0.08), v: [0, 0, 0], w: [0, 0, 0], phase: 'LOCKED', params: { camRes: 'qvga', camGX: 10 } },
  ];
  const b64 = (a) => Buffer.from(a.buffer, a.byteOffset, a.byteLength).toString('base64');
  const stills = [];
  let cam = null;
  for (const c of cases) {
    const P = S.defaultParams(); P.env = 'bunker'; Object.assign(P, c.params);
    const robot = { P, ter, p: c.p, q: c.q, v: c.v, w: c.w, phase: c.phase, est: { p: c.p, q: c.q, gyro: c.w, lastFootZ: z0 - 0.1 }, corrA: null };
    if (!cam) cam = new S.Camera(robot, rng); else cam.r = robot;
    const sim = { t: 1, thingSeen() {} };
    const s = cam.capture(sim, { seq: 1 });
    const tm = cam.timing;
    stills.push({ name: c.name, p: c.p, q: c.q, v: c.v, w: c.w, phase: c.phase, params: c.params,
      W: s.FW, H: s.FH, full: b64(s.full), thumb: b64(s.thumb), GX: s.GX, GY: s.GY, labels: Array.from(s.labels), conf: Array.from(s.conf),
      feat: cam.last.feat, gain: s.gain, led: s.led, blurPx: s.blurPx, bytes: s.bytes, te: cam.te, ga: cam.ga,
      timing: { tGrab: tm.tGrab, tFeat: tm.tFeat, tJpeg: tm.tJpeg, tTot: tm.tTot, px: tm.px, skewPx: tm.skewPx, where: tm.where, h: tm.h } });
  }
  save('cam_bunker7_rng6060', { rngSeed: 6060, terrainSeed: 7, stills, rngAfter: rng() });
}
