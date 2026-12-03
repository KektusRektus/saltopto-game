/*
 * Saltopto 3D - physics, sensing, link and mapping core (no DOM).
 * Runs in the browser (window.Saltopto) and in Node (module.exports).
 *
 * World frame: x east, y north, z up. Body frame: x forward (ToF looks this
 * way), y left, z up along the leg (foot at -z).
 *
 * Model summary
 *  - Rigid body (mass mB) + foot point mass (mF) on a prismatic leg.
 *  - Leg: 2 extension springs behind a lever, end stop, bottom stop.
 *  - Ratchet: one-way floor on leg compression (captures landing energy).
 *  - Winch: N20 gearmotor raises the ratchet floor; at full stroke the cam
 *    releases the leg (auto release, no pawl actuator).
 *  - 4 tangential props (horizontal thrust) for attitude only, first-order
 *    thrust lag, voltage-dependent max thrust, drag-torque reaction.
 *  - Penalty contacts with stick/slip friction on a heightfield terrain.
 *  - Quadratic body drag with wind, small rotational drag.
 *  - 1S LiHV battery with OCV curve and internal resistance.
 *  - Onboard pod: IMU (bias, noise, 16 g clipping) + leg kinematics estimator,
 *    8x8 dToF sensor, ESP-NOW-like link to a base station that builds the map.
 */
(function (root) {
  'use strict';

  // ------------------------------------------------------------------ math
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const scl = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const crs = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const len = (a) => Math.hypot(a[0], a[1], a[2]);
  const nrm = (a) => { const l = len(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
  const clamp = (x, a, b) => (x < a ? a : x > b ? b : x);
  const DEG = Math.PI / 180;

  // quaternion [w,x,y,z]
  const qmul = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
  const qnorm = (q) => { const l = Math.hypot(q[0], q[1], q[2], q[3]) || 1; return [q[0] / l, q[1] / l, q[2] / l, q[3] / l]; };
  const qaxis = (ax, ang) => { const s = Math.sin(ang / 2); const n = nrm(ax); return [Math.cos(ang / 2), n[0] * s, n[1] * s, n[2] * s]; };
  // rotation matrix rows from quaternion (body -> world)
  function qmat(q) {
    const [w, x, y, z] = q;
    return [
      1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
      2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
      2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
  }
  const mv = (m, v) => [m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2], m[6] * v[0] + m[7] * v[1] + m[8] * v[2]];
  const mtv = (m, v) => [m[0] * v[0] + m[3] * v[1] + m[6] * v[2], m[1] * v[0] + m[4] * v[1] + m[7] * v[2], m[2] * v[0] + m[5] * v[1] + m[8] * v[2]];
  function qint(q, w, dt) { // body rates
    const a = len(w) * dt;
    if (a < 1e-12) return q;
    return qnorm(qmul(q, qaxis(w, a)));
  }
  const yawOf = (q) => Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
  function eulerOf(q) {
    const [w, x, y, z] = q;
    return {
      roll: Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
      pitch: Math.asin(clamp(2 * (w * y - z * x), -1, 1)),
      yaw: Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    };
  }

  // seeded RNG
  function mulberry32(a) {
    return function () {
      a |= 0; a = (a + 0x6D2B79F5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  function gauss(rng) {
    let u = 0, v = 0;
    while (u === 0) u = rng();
    while (v === 0) v = rng();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }

  // ------------------------------------------------------------ materials
  // reflectance at 940 nm (assumed values), colour for rendering
  const MATS = [
    { name: 'dirt', refl: 0.30, col: [0.42, 0.34, 0.25] },          // 0
    { name: 'gravel', refl: 0.35, col: [0.55, 0.52, 0.48] },        // 1
    { name: 'dark rock', refl: 0.18, col: [0.30, 0.29, 0.28] },     // 2
    { name: 'concrete', refl: 0.55, col: [0.66, 0.64, 0.60] },      // 3
    { name: 'tall grass', refl: 0.45, col: [0.33, 0.43, 0.20] },    // 4 (porous layer)
    { name: 'rusty steel', refl: 0.45, col: [0.47, 0.26, 0.15] },   // 5
    { name: 'brick', refl: 0.40, col: [0.58, 0.30, 0.22] },         // 6
    { name: 'rubber', refl: 0.04, col: [0.07, 0.07, 0.08] },        // 7 black tyre: almost invisible to dToF
    { name: 'water', refl: 0.02, col: [0.20, 0.24, 0.26] },         // 8 puddle: specular, almost no return
    { name: 'blue HDPE', refl: 0.60, col: [0.10, 0.30, 0.62] },     // 9
    { name: 'wood', refl: 0.45, col: [0.55, 0.40, 0.24] },          // 10
    { name: 'foliage', refl: 0.50, col: [0.22, 0.38, 0.14] },       // 11 leaves are bright in near-IR
    { name: 'painted steel', refl: 0.55, col: [0.45, 0.52, 0.55] }, // 12
    { name: 'concrete floor', refl: 0.50, col: [0.52, 0.51, 0.48] },// 13
    { name: '???', refl: 0.07, col: [0.10, 0.10, 0.12] },           // 14 whatever lives down there: dull, absorbs IR
  ];
  const GRASS_H = 0.16, GRASS_DENS = 9; // tall grass layer height [m], leaf density [1/m]

  // rotation matrix (world <- local) from yaw (z), pitch (y), roll (x)
  function rotZYX(yaw = 0, pitch = 0, roll = 0) {
    const cy = Math.cos(yaw), sy = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch), cr = Math.cos(roll), sr = Math.sin(roll);
    return [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
      sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
      -sp, cp * sr, cp * cr];
  }

  // --------------------------------------------------------------- terrain
  // 2.5D heightfield for ground, rubble, stones, puddles and grass,
  // plus 3D primitives (boxes, cylinders, tyre rings, porous foliage) for
  // everything that has space under or behind it.
  class Terrain {
    constructor(seed = 7, size = 24, res = 0.05, kind = 'bando') {
      this.size = size; this.res = res;
      this.N = Math.round(size / res) + 1;
      this.o = -size / 2;
      this.h = new Float32Array(this.N * this.N);
      this.m = new Uint8Array(this.N * this.N);
      this.seed = seed;
      this.labels = [];
      this.prims = [];
      this.puddles = [];
      this.spawn = [0, -2.0];
      this.base = [-1.6, -4.4];
      this.kind = kind;
      if (kind === 'bunker') this.genBunker(seed); else this.gen(seed);
      this.buildGrid();
    }
    idx(ix, iy) { return iy * this.N + ix; }
    _noise(rng) {
      // periodic value noise (period G) - no seams at negative coordinates
      const G = 64, g = new Float32Array(G * G);
      for (let i = 0; i < g.length; i++) g[i] = rng();
      return (x, y) => {
        const xf0 = Math.floor(x), yf0 = Math.floor(y);
        const xf = x - xf0, yf = y - yf0;
        const xi = ((xf0 % G) + G) % G, yi = ((yf0 % G) + G) % G;
        const xj = (xi + 1) % G, yj = (yi + 1) % G;
        const s = (t) => t * t * (3 - 2 * t);
        const a = g[yi * G + xi], b = g[yi * G + xj], c = g[yj * G + xi], d = g[yj * G + xj];
        const u = s(xf), v = s(yf);
        return a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v;
      };
    }
    // ---- primitive constructors ------------------------------------------
    box(c, size, mat, kind, yaw = 0, pitch = 0, roll = 0) {
      this.prims.push({ type: 'box', c, e: [size[0] / 2, size[1] / 2, size[2] / 2], R: rotZYX(yaw, pitch, roll), mat, kind });
    }
    // axis-aligned box from min/max corners
    aabb(x0, y0, z0, x1, y1, z1, mat, kind) { this.box([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], [x1 - x0, y1 - y0, z1 - z0], mat, kind); }
    cyl(c, axis, r, len, mat, kind) { this.prims.push({ type: 'cyl', c, a: nrm(axis), r, hl: len / 2, mat, kind }); }
    ring(c, axis, ro, ri, width, mat, kind) { this.prims.push({ type: 'ring', c, a: nrm(axis), r: ro, ri, hl: width / 2, mat, kind }); }
    leaf(c, r, dens, kind) { this.prims.push({ type: 'leaf', c, r, dens, mat: 11, kind, porous: true }); }

    gen(seed) {
      const rng = mulberry32(seed);
      const n1 = this._noise(rng), n2 = this._noise(rng), n3 = this._noise(rng);
      const N = this.N, res = this.res, o = this.o;
      const fbm = (x, y) => 0.6 * n1(x * 0.25, y * 0.25) + 0.3 * n1(x * 0.7 + 13, y * 0.7) + 0.1 * n1(x * 2.1, y * 2.1 + 7);
      const B = { x0: -9.5, x1: 3.0, y0: 1.0, y1: 10.0 }; // building footprint
      const inB = (x, y, m = 0) => x > B.x0 - m && x < B.x1 + m && y > B.y0 - m && y < B.y1 + m;
      // ---- ground
      for (let iy = 0; iy < N; iy++) for (let ix = 0; ix < N; ix++) {
        const x = o + ix * res, y = o + iy * res, k = this.idx(ix, iy);
        if (inB(x, y, 0.05)) {
          this.h[k] = 0.01 + (n2(x * 6, y * 6) - 0.5) * 0.006;
          this.m[k] = 13;
        } else {
          const blend = Math.min(1, Math.max(0, (Math.min(Math.abs(x - B.x0), Math.abs(x - B.x1), Math.abs(y - B.y0), Math.abs(y - B.y1)) - 0.1) / 1.5));
          const fb = inB(x, y, 1.6) ? blend : 1;
          this.h[k] = 0.01 + ((fbm(x, y) - 0.5) * 0.16 + n2(x * 3, y * 3) * 0.012) * fb;
          const g = n3(x * 0.45, y * 0.45);
          this.m[k] = g > 0.58 ? 4 : (n2(x * 0.5 + 40, y * 0.5) > 0.55 ? 1 : 0);
        }
      }
      const self = this;
      function stampRock(cx, cy, r, H, mat, flat = 0) {
        const i0 = Math.max(0, Math.floor((cx - r - o) / res)), i1 = Math.min(N - 1, Math.ceil((cx + r - o) / res));
        const j0 = Math.max(0, Math.floor((cy - r - o) / res)), j1 = Math.min(N - 1, Math.ceil((cy + r - o) / res));
        const base = self.height(cx, cy);
        const sk = 0.6 + rng() * 0.8, ang = rng() * Math.PI;
        const ca = Math.cos(ang), sa = Math.sin(ang);
        for (let iy = j0; iy <= j1; iy++) for (let ix = i0; ix <= i1; ix++) {
          const dx = o + ix * res - cx, dy = o + iy * res - cy;
          const u = (dx * ca + dy * sa), v = (-dx * sa + dy * ca) / sk;
          const d2 = (u * u + v * v) / (r * r);
          if (d2 >= 1) continue;
          let z = base + H * Math.pow(1 - d2, 0.5 + flat);
          z += (n2(ix * 0.9, iy * 0.9) - 0.5) * H * 0.25;
          const k = self.idx(ix, iy);
          if (z > self.h[k]) { self.h[k] = z; self.m[k] = mat; }
        }
      }
      function pile(cx, cy, R, H, n, mats) {
        // a rubble heap: a low mound covered with chunks
        for (let iy = 0; iy < N; iy++) {
          const y = o + iy * res; if (Math.abs(y - cy) > R) continue;
          for (let ix = 0; ix < N; ix++) {
            const x = o + ix * res; if (Math.abs(x - cx) > R) continue;
            const d = Math.hypot(x - cx, y - cy) / R; if (d >= 1) continue;
            const k = self.idx(ix, iy);
            const z = self.h[k] + H * 0.7 * Math.pow(1 - d * d, 1.3) * (0.8 + 0.4 * n1(x * 2, y * 2));
            if (z > self.h[k]) { self.h[k] = z; self.m[k] = 1; }
          }
        }
        for (let i = 0; i < n; i++) {
          const a = rng() * 2 * Math.PI, d = Math.sqrt(rng()) * R * 0.95;
          const r = 0.04 + Math.pow(rng(), 1.8) * 0.2;
          stampRock(cx + Math.cos(a) * d, cy + Math.sin(a) * d, r, r * (0.4 + rng() * 0.5), mats[Math.floor(rng() * mats.length)]);
        }
      }
      function puddle(cx, cy, rx, ry) {
        let zmin = 9;
        for (let iy = 0; iy < N; iy++) for (let ix = 0; ix < N; ix++) {
          const x = o + ix * res, y = o + iy * res;
          const d = ((x - cx) / rx) ** 2 + ((y - cy) / ry) ** 2;
          if (d < 1.6) { const k = self.idx(ix, iy); self.h[k] -= 0.05 * Math.max(0, 1 - d / 1.6); if (d < 1) zmin = Math.min(zmin, self.h[k]); }
        }
        const lvl = zmin + 0.025;
        for (let iy = 0; iy < N; iy++) for (let ix = 0; ix < N; ix++) {
          const x = o + ix * res, y = o + iy * res; const k = self.idx(ix, iy);
          if (((x - cx) / rx) ** 2 + ((y - cy) / ry) ** 2 < 1.4 && self.h[k] < lvl) { self.h[k] = lvl; self.m[k] = 8; }
        }
        self.puddles.push({ c: [cx, cy, lvl], rx: rx * 1.15, ry: ry * 1.15 });
      }

      // ---- yard: rubble heaps, stones, puddles
      pile(-4.0, -6.5, 1.6, 0.55, 40, [1, 2, 3]);
      pile(5.5, -8.0, 2.0, 0.7, 55, [1, 2, 6]);
      pile(9.0, 0.5, 1.4, 0.5, 30, [1, 3, 6]);
      pile(-9.5, -2.5, 1.5, 0.45, 30, [2, 1]);
      for (let i = 0; i < 900; i++) {
        const x = o + 0.8 + rng() * (this.size - 1.6), y = o + 0.8 + rng() * (this.size - 1.6);
        if (inB(x, y, 0.3) || Math.hypot(x - this.spawn[0], y - this.spawn[1]) < 1.3) continue;
        if (n3(x * 0.4 + 9, y * 0.4 - 3) < 0.5) continue;
        const r = 0.03 + Math.pow(rng(), 2.4) * 0.14;
        stampRock(x, y, r, r * (0.45 + rng() * 0.45), rng() < 0.6 ? 1 : 2);
      }
      for (let i = 0; i < 12; i++) {
        const x = o + 2 + rng() * (this.size - 4), y = o + 2 + rng() * (this.size - 4);
        if (inB(x, y, 1.0) || Math.hypot(x - this.spawn[0], y - this.spawn[1]) < 2.5 || (x > 3.5 && x < 8.5 && y > -3.6 && y < -1.4)) continue;
        const r = 0.25 + rng() * 0.35;
        stampRock(x, y, r, r * (0.6 + rng() * 0.4), 2, 0.3);
      }
      puddle(-5.0, -4.0, 0.9, 0.55);
      puddle(2.2, -6.2, 1.1, 0.7);
      puddle(-0.5, 0.0, 0.5, 0.35);
      // ---- inside: collapse pile in the north-east room + floor debris
      pile(1.0, 8.4, 2.1, 0.95, 70, [3, 1, 6, 3]);
      for (let i = 0; i < 260; i++) {
        const x = B.x0 + 0.4 + rng() * (B.x1 - B.x0 - 0.8), y = B.y0 + 0.4 + rng() * (B.y1 - B.y0 - 0.8);
        const r = 0.02 + Math.pow(rng(), 2) * 0.07;
        stampRock(x, y, r, r * 0.5, rng() < 0.5 ? 3 : 6);
      }

      // ---- building shell (boxes, so windows and lintels leave real holes)
      const T = 0.25, H = 2.6, C = 3, BR = 6;
      const wallX = (x0, x1, y, z0, z1, mat = C) => this.aabb(x0, y - T / 2, z0, x1, y + T / 2, z1, mat, 'wall');
      const wallY = (y0, y1, x, z0, z1, mat = C) => this.aabb(x - T / 2, y0, z0, x + T / 2, y1, z1, mat, 'wall');
      // south wall: two windows and the main door
      wallX(B.x0, -7.5, B.y0, 0, H); wallX(-6.0, -4.5, B.y0, 0, 2.1); wallX(-3.0, -1.2, B.y0, 0, H); wallX(0.2, B.x1, B.y0, 0, 1.9);
      wallX(-7.5, -6.0, B.y0, 0, 0.9); wallX(-7.5, -6.0, B.y0, 1.9, H);
      wallX(-4.5, -3.0, B.y0, 0, 0.9); wallX(-4.5, -3.0, B.y0, 1.9, 2.3);
      wallX(-1.2, 0.2, B.y0, 2.1, H);                 // door lintel
      // north wall, partly collapsed
      wallX(B.x0, -0.2, B.y1, 0, H, BR); wallX(-0.2, B.x1, B.y1, 0, 1.1, BR);
      // west wall with a window
      wallY(B.y0, 6.0, B.x0, 0, H, BR); wallY(7.5, B.y1, B.x0, 0, H, BR); wallY(6.0, 7.5, B.x0, 0, 1.0, BR); wallY(6.0, 7.5, B.x0, 2.0, H, BR);
      // east wall with a breach
      wallY(B.y0, 4.0, B.x1, 0, 2.3); wallY(5.5, 7.0, B.x1, 0, H); wallY(7.0, B.y1, B.x1, 0, 0.55);
      // interior walls
      wallY(B.y0, 3.0, -5.0, 0, H); wallY(4.2, B.y1, -5.0, 0, H); wallY(3.0, 4.2, -5.0, 2.1, H);
      wallX(-5.0, -2.2, 5.5, 0, 2.2, BR); wallX(-1.0, B.x1, 5.5, 0, 1.7, BR);
      // mezzanine on two pillars, reached by stairs (18 cm risers)
      this.aabb(-9.37, 6.0, 1.08, -6.4, 9.87, 1.26, C, 'slab');
      this.aabb(-6.65, 6.1, 0, -6.45, 6.3, 1.08, C, 'pillar');
      this.aabb(-6.65, 9.55, 0, -6.45, 9.75, 1.08, C, 'pillar');
      for (let s = 0; s < 7; s++) this.aabb(-9.37, 2.5 + 0.5 * s, 0, -8.3, 6.0, 0.18 * (s + 1), C, 'stair');
      this.labels.push({ text: 'stairs 18 cm', pos: [-8.8, 3.0, 1.0] });
      this.labels.push({ text: 'mezzanine 1.26 m', pos: [-7.8, 8.0, 1.75] });
      // leaning slab: a ramp onto the collapse pile
      this.box([-1.6, 7.6, 0.42], [2.3, 1.1, 0.14], C, 'slab', 0.15, -0.36, 0);
      // rebar sticking out of the rubble (thin: dToF mostly misses it)
      for (let i = 0; i < 6; i++) {
        const a = rng() * 2 * Math.PI, d = 0.4 + rng() * 1.2;
        const cx = 1.0 + Math.cos(a) * d, cy = 8.4 + Math.sin(a) * d;
        const ax = [Math.cos(a) * 0.5 + rng() - 0.5, Math.sin(a) * 0.5 + rng() - 0.5, 1.2];
        this.cyl([cx, cy, this.height(cx, cy) + 0.3], ax, 0.006, 0.7 + rng() * 0.5, 5, 'rebar');
      }

      // ---- furniture
      const table = (cx, cy, yaw) => {
        const R = rotZYX(yaw, 0, 0); const at = (u, v, z) => [cx + R[0] * u + R[1] * v, cy + R[3] * u + R[4] * v, z];
        this.box(at(0, 0, 0.74), [1.2, 0.7, 0.035], 10, 'table', yaw);
        [[0.55, 0.3], [-0.55, 0.3], [0.55, -0.3], [-0.55, -0.3]].forEach(([u, v]) => this.box(at(u, v, 0.36), [0.045, 0.045, 0.72], 10, 'table', yaw));
      };
      const chair = (cx, cy, yaw, fallen) => {
        // local frame: seat at 0.45, back on -x side; fallen = tipped over backwards
        const parts = [[[0, 0, 0.45], [0.42, 0.42, 0.03]], [[-0.195, 0, 0.72], [0.03, 0.42, 0.5]],
          [[0.18, 0.18, 0.22], [0.035, 0.035, 0.45]], [[-0.18, 0.18, 0.22], [0.035, 0.035, 0.45]], [[0.18, -0.18, 0.22], [0.035, 0.035, 0.45]], [[-0.18, -0.18, 0.22], [0.035, 0.035, 0.45]]];
        const Rl = fallen ? rotZYX(yaw, -Math.PI / 2, 0) : rotZYX(yaw, 0, 0);
        const lift = fallen ? 0.21 : 0;
        parts.forEach(([p, s]) => {
          const w = mv(Rl, p);
          this.prims.push({ type: 'box', c: [cx + w[0], cy + w[1], w[2] + lift + (fallen ? 0.0 : 0)], e: [s[0] / 2, s[1] / 2, s[2] / 2], R: Rl, mat: 10, kind: 'chair' });
        });
      };
      table(-2.4, 3.1, 0.12);
      chair(-2.5, 2.25, Math.PI / 2 + 0.2, false);
      chair(-1.1, 3.9, 0.9, true);
      chair(-7.6, 4.8, 2.4, false);
      // crates and a pallet
      this.box([2.25, 1.75, 0.26], [0.5, 0.5, 0.5], 10, 'crate', 0.1);
      this.box([2.27, 1.74, 0.77], [0.5, 0.5, 0.5], 10, 'crate', 0.35);
      this.box([1.65, 1.6, 0.21], [0.4, 0.4, 0.4], 10, 'crate', -0.2);
      const pallet = (cx, cy, yaw, z0 = null) => {
        if (z0 === null) z0 = this.height(cx, cy);
        const R = rotZYX(yaw, 0, 0); const at = (u, v, z) => [cx + R[0] * u + R[1] * v, cy + R[3] * u + R[4] * v, z0 + z];
        [-0.5, 0, 0.5].forEach((v) => this.box(at(0, v * 0.78, 0.05), [1.2, 0.1, 0.1], 10, 'pallet', yaw));
        for (let i = 0; i < 7; i++) this.box(at(-0.54 + i * 0.18, 0, 0.111), [0.1, 0.9, 0.022], 10, 'pallet', yaw);
      };
      pallet(0.6, 4.4, 0.05);
      pallet(-3.0, -1.6, 0.6);
      // barrels (rusty steel, 58 cm x 88 cm), a blue plastic drum on its side
      const barrel = (x, y, mat = 5) => this.cyl([x, y, this.height(x, y) + 0.44], [0, 0, 1], 0.29, 0.88, mat, 'barrel');
      barrel(-4.45, 9.45); barrel(-3.8, 9.5); barrel(-4.4, 8.85);
      barrel(2.4, -0.6); barrel(3.05, -0.25);
      this.cyl([3.2, -1.6, 0.29 + this.height(3.2, -1.6)], [Math.cos(0.5), Math.sin(0.5), 0], 0.29, 0.88, 5, 'barrel');
      this.cyl([-7.9, 8.6, 0.295], [1, 0.1, 0], 0.285, 0.9, 9, 'drum');
      this.cyl([6.2, 2.0, 0.285 + this.height(6.2, 2.0)], [0.2, 1, 0], 0.285, 0.9, 9, 'drum');
      // tyres: black rubber, 62 cm outer, 38 cm hole, 20 cm wide
      const tyre = (c, axis) => this.ring([c[0], c[1], c[2] + this.height(c[0], c[1]) - 0.01], axis, 0.31, 0.19, 0.2, 7, 'tyre');
      tyre([-6.0, 2.0, 0.11], [0, 0, 1]); tyre([-6.02, 2.03, 0.31], [0, 0, 1]); tyre([-5.98, 1.98, 0.51], [0, 0, 1]);
      tyre([-5.25, 7.0, 0.32], [1, 0, 0]);
      tyre([-3.5, -2.6, 0.12], [0, 0, 1]); tyre([-3.05, -3.05, 0.12], [0, 0, 1]);
      tyre([-2.4, -3.8, 0.32], [0.3, 1, 0]);
      // car wreck in the yard (no wheels, lying on its sills)
      this.box([7.6, 4.6, 0.55 + this.height(7.6, 4.6)], [3.9, 1.7, 0.75], 12, 'car', 0.35);
      this.box([7.45, 4.55, 1.15 + this.height(7.6, 4.6)], [1.9, 1.5, 0.5], 12, 'car', 0.35);
      // loading dock remnants: test blocks 0.3 / 0.5 / 0.7 m
      [[4.6, 0.3], [5.9, 0.5], [7.2, 0.7]].forEach(([x, Hh]) => {
        const g0 = this.height(x, -2.5);
        this.aabb(x - 0.45, -3.1, g0 - 0.06, x + 0.45, -1.9, g0 + Hh, C, 'block');
        this.labels.push({ text: Hh.toFixed(1) + ' m', pos: [x, -2.5, g0 + Hh + 0.22] });
      });
      // concrete chunks scattered in the yard
      for (let i = 0; i < 26; i++) {
        const x = o + 1.5 + rng() * (this.size - 3), y = o + 1.5 + rng() * (this.size - 3);
        if (inB(x, y, 0.4) || Math.hypot(x - this.spawn[0], y - this.spawn[1]) < 1.6) continue;
        const s = [0.2 + rng() * 0.45, 0.15 + rng() * 0.35, 0.08 + rng() * 0.15];
        this.box([x, y, this.height(x, y) + s[2] * 0.35], s, rng() < 0.7 ? 3 : 6, 'chunk', rng() * 3, (rng() - 0.5) * 0.4, (rng() - 0.5) * 0.4);
      }
      // ---- foliage: bushes against walls, saplings with canopies over the robot
      const bush = (cx, cy, R) => {
        const n = 4 + Math.floor(rng() * 4);
        for (let i = 0; i < n; i++) {
          const a = rng() * 2 * Math.PI, d = rng() * R * 0.6, r = R * (0.45 + rng() * 0.45);
          this.leaf([cx + Math.cos(a) * d, cy + Math.sin(a) * d, this.height(cx, cy) + r * (0.55 + rng() * 0.5)], r, 14 + rng() * 10, 'bush');
        }
      };
      const sapling = (cx, cy) => {
        const z = this.height(cx, cy);
        this.cyl([cx, cy, z + 0.85], [0.05, 0.03, 1], 0.035, 1.7, 10, 'trunk');
        for (let i = 0; i < 5; i++) { const a = rng() * 2 * Math.PI; this.leaf([cx + Math.cos(a) * 0.3, cy + Math.sin(a) * 0.3, z + 1.55 + rng() * 0.5], 0.35 + rng() * 0.2, 10, 'canopy'); }
      };
      [[-9.9, 0.3, 0.8], [-6.6, 0.45, 0.6], [3.6, 3.2, 0.7], [3.5, 8.7, 0.9], [-3.6, 10.6, 0.8], [10.2, -5.5, 1.0], [-10.6, -8.2, 0.9], [1.4, -9.8, 0.8], [-6.5, -9.5, 0.7], [9.8, 9.6, 1.1]]
        .forEach(([x, y, r]) => bush(x, y, r));
      bush(-0.5, 9.2, 0.55); // weeds growing out of the collapse
      [[-7.5, -3.0], [4.2, -6.0], [10.0, 6.5], [-10.3, 10.3]].forEach(([x, y]) => sapling(x, y));
      // perimeter wall
      const S = this.size / 2 - 0.3;
      this.aabb(-S, S - 0.2, 0, S, S + 0.2, 1.6, C, 'wall'); this.aabb(-S, -S - 0.2, 0, S, -S + 0.2, 1.6, C, 'wall');
      this.aabb(S - 0.2, -S, 0, S + 0.2, S, 1.6, C, 'wall'); this.aabb(-S - 0.2, -S, 0, -S + 0.2, S, 1.6, C, 'wall');
      // a lone stub of the collapsed upper floor: 5 m concrete tower with a flat roof (drop tests)
      this.roof = [-6.6, -6.2];
      this.roofSpawn = [-6.6, -6.62]; this.roofYaw = -Math.PI / 2; // near the south edge, facing out
      this.aabb(this.roof[0] - 0.7, this.roof[1] - 0.7, 0, this.roof[0] + 0.7, this.roof[1] + 0.7, 5.0, C, 'wall');
      this.labels.push({ text: 'roof 5 m', pos: [this.roof[0], this.roof[1], 5.35] });
      // clear the spawn pad and the path to the door
      for (let iy = 0; iy < N; iy++) for (let ix = 0; ix < N; ix++) {
        const x = o + ix * res, y = o + iy * res, d = Math.hypot(x - this.spawn[0], y - this.spawn[1]);
        if (d < 0.9) { const k = this.idx(ix, iy); const t = d / 0.9; this.h[k] = 0.01 + (this.h[k] - 0.01) * t * t; if (t < 0.85) this.m[k] = 0; }
      }
    }
    // ---- procedural bunker: rooms on a 4 m grid joined by corridors (random spanning tree + a few loops),
    // concrete walls and a ceiling, debris, puddles, pipes. Dark. Seeded, so a seed is a level.
    genBunker(seed) {
      const rng = mulberry32(seed * 7919 + 13), N = this.N, res = this.res, o = this.o, S = this.size;
      const nz = this._noise(rng);
      for (let iy = 0; iy < N; iy++) for (let ix = 0; ix < N; ix++) { const k = this.idx(ix, iy), x = o + ix * res, y = o + iy * res; this.h[k] = 0.01 + (nz(x * 5, y * 5) - 0.5) * 0.008; this.m[k] = 13; }
      const g = 0.25, n = Math.round(S / g), open = new Uint8Array(n * n);
      const cellAt = (x, y) => [Math.floor((x - o) / g), Math.floor((y - o) / g)];
      const carve = (x0, y0, x1, y1) => { const [i0, j0] = cellAt(Math.min(x0, x1), Math.min(y0, y1)), [i1, j1] = cellAt(Math.max(x0, x1), Math.max(y0, y1)); for (let j = Math.max(1, j0); j <= Math.min(n - 2, j1); j++) for (let i = Math.max(1, i0); i <= Math.min(n - 2, i1); i++) open[j * n + i] = 1; };
      const C = 4.0, nc = 5, off = -nc * C / 2, cen = (a) => off + (a + 0.5) * C;
      const rooms = [];
      for (let j = 0; j < nc; j++) for (let i = 0; i < nc; i++) {
        const big = rng() < 0.72, w = big ? 1.8 + rng() * 1.7 : 1.1, h = big ? 1.8 + rng() * 1.7 : 1.1;
        const cx = cen(i) + (rng() - 0.5) * (C - w - 0.4) * 0.5, cy = cen(j) + (rng() - 0.5) * (C - h - 0.4) * 0.5;
        rooms.push({ i, j, cx, cy, w, h, big }); carve(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2);
      }
      // maze over the room grid
      const R = (i, j) => rooms[j * nc + i], seen = new Set(), edges = [];
      const start = [0, Math.floor(rng() * nc)], stack = [start]; seen.add(start.join());
      while (stack.length) {
        const [i, j] = stack[stack.length - 1];
        const nb = [[1, 0], [-1, 0], [0, 1], [0, -1]].map(([a, b]) => [i + a, j + b]).filter(([a, b]) => a >= 0 && b >= 0 && a < nc && b < nc && !seen.has(a + ',' + b));
        if (!nb.length) { stack.pop(); continue; }
        const nx = nb[Math.floor(rng() * nb.length)]; seen.add(nx.join()); edges.push([[i, j], nx]); stack.push(nx);
      }
      for (let j = 0; j < nc; j++) for (let i = 0; i < nc; i++) { if (i + 1 < nc && rng() < 0.18) edges.push([[i, j], [i + 1, j]]); if (j + 1 < nc && rng() < 0.18) edges.push([[i, j], [i, j + 1]]); }
      for (const [a, b] of edges) {
        const A = R(...a), B = R(...b), wd = 0.5 + rng() * 0.3;
        // L-shaped corridor: along x at A's y, then along y at B's x
        carve(A.cx, A.cy - wd, B.cx, A.cy + wd); carve(B.cx - wd, A.cy - wd, B.cx + wd, B.cy + wd);
      }
      this.open = open; this.openG = g; this.openN = n;
      // walls: every closed cell touching open space, merged into boxes (row runs extended downwards)
      const wall = new Uint8Array(n * n);
      for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) {
        if (open[j * n + i]) continue;
        let t = false; for (let b = -1; b <= 1 && !t; b++) for (let a = -1; a <= 1; a++) { const ii = i + a, jj = j + b; if (ii >= 0 && jj >= 0 && ii < n && jj < n && open[jj * n + ii]) { t = true; break; } }
        wall[j * n + i] = t ? 1 : 0;
      }
      const used = new Uint8Array(n * n), WH = 2.4;
      for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) {
        if (!wall[j * n + i] || used[j * n + i]) continue;
        let i1 = i; while (i1 + 1 < n && wall[j * n + i1 + 1] && !used[j * n + i1 + 1]) i1++;
        let j1 = j; for (;;) { const jj = j1 + 1; if (jj >= n) break; let ok = true; for (let a = i; a <= i1; a++) if (!wall[jj * n + a] || used[jj * n + a]) { ok = false; break; } if (!ok) break; j1 = jj; }
        for (let b = j; b <= j1; b++) for (let a = i; a <= i1; a++) used[b * n + a] = 1;
        this.aabb(o + i * g, o + j * g, 0, o + (i1 + 1) * g, o + (j1 + 1) * g, WH, 3, 'wall');
      }
      this.aabb(o, o, WH, o + S, o + S, WH + 0.25, 3, 'ceiling');
      // furnishing of the dead
      const inRoom = (rm, m) => [rm.cx + (rng() - 0.5) * (rm.w - 2 * m), rm.cy + (rng() - 0.5) * (rm.h - 2 * m)];
      const startRoom = R(...start);
      for (const rm of rooms) {
        if (!rm.big || rm === startRoom) continue;
        const roll = rng();
        if (roll < 0.35) { const n2 = 1 + Math.floor(rng() * 3); for (let q = 0; q < n2; q++) { const [x, y] = inRoom(rm, 0.45); const sz = 0.35 + rng() * 0.25; this.box([x, y, sz / 2], [sz, sz, sz], 10, 'crate', rng() * 3); } }
        if (rng() < 0.35) { const [x, y] = inRoom(rm, 0.4); this.cyl([x, y, 0.44], [0, 0, 1], 0.29, 0.88, 5, 'barrel'); if (rng() < 0.5) this.cyl([x + 0.6, y + 0.1, 0.3], [1, 0.2, 0], 0.29, 0.88, 12, 'barrel'); }
        if (rng() < 0.3) { // a bunk bed frame
          const [x, y] = inRoom(rm, 0.6), yaw = rng() < 0.5 ? 0 : Math.PI / 2;
          this.box([x, y, 0.42], [1.9, 0.8, 0.05], 12, 'bed', yaw); this.box([x, y, 1.2], [1.9, 0.8, 0.05], 12, 'bed', yaw);
        }
        if (rng() < 0.3) { // part of the ceiling came down
          const [x, y] = inRoom(rm, 0.5); this.box([x, y, 0.25], [1.2, 0.9, 0.12], 3, 'slab', rng() * 3, 0.35, 0.1);
          this.stampRubble(x + 0.4, y - 0.3, 0.45, 0.18, rng);
        }
        if (rng() < 0.4) { const [x, y] = inRoom(rm, 0.4); this.stampRubble(x, y, 0.3 + rng() * 0.3, 0.08 + rng() * 0.12, rng); }
        if (rng() < 0.3) { // standing water
          const [x, y] = inRoom(rm, 0.6), rx = 0.35 + rng() * 0.4, ry = 0.3 + rng() * 0.3;
          for (let iy = 0; iy < N; iy++) for (let ix = 0; ix < N; ix++) { const px = o + ix * res, py = o + iy * res, d = ((px - x) / rx) ** 2 + ((py - y) / ry) ** 2; if (d < 1) { const k = this.idx(ix, iy); this.h[k] -= 0.03 * (1 - d); this.m[k] = 8; } }
          this.puddles.push({ c: [x, y, 0.0], rx, ry });
        }
        if (rng() < 0.5) { // a pipe along the ceiling
          const alongX = rm.w > rm.h; this.cyl([rm.cx, rm.cy, 2.1], alongX ? [1, 0, 0] : [0, 1, 0], 0.05 + rng() * 0.04, (alongX ? rm.w : rm.h) + 2, 5, 'pipe');
        }
      }
      this.rooms = rooms; this.startRoom = startRoom;
      this.spawn = [startRoom.cx + 0.3, startRoom.cy];
      this.base = [startRoom.cx - startRoom.w / 2 + 0.3, startRoom.cy - startRoom.h / 2 + 0.3];
      this.roof = this.spawn; this.roofSpawn = this.spawn; this.roofYaw = 0;
      this.labels.push({ text: 'way in', pos: [this.base[0], this.base[1], 1.4] });
    }
    stampRubble(cx, cy, r, H, rng) {
      const N = this.N, res = this.res, o = this.o;
      for (let iy = Math.max(0, Math.floor((cy - r - o) / res)); iy <= Math.min(N - 1, Math.ceil((cy + r - o) / res)); iy++)
        for (let ix = Math.max(0, Math.floor((cx - r - o) / res)); ix <= Math.min(N - 1, Math.ceil((cx + r - o) / res)); ix++) {
          const dx = o + ix * res - cx, dy = o + iy * res - cy, d = Math.hypot(dx, dy) / r; if (d >= 1) continue;
          const k = this.idx(ix, iy); this.h[k] = Math.max(this.h[k], 0.01 + H * (1 - d * d) * (0.75 + 0.5 * rng())); this.m[k] = rng() < 0.5 ? 1 : 2;
        }
    }
    // ---- broadphase grid (1 m cells) over primitive AABBs ------------------
    primAabb(p) {
      let ext;
      if (p.type === 'box') { const R = p.R, e = p.e; ext = [0, 1, 2].map((r) => Math.abs(R[r * 3]) * e[0] + Math.abs(R[r * 3 + 1]) * e[1] + Math.abs(R[r * 3 + 2]) * e[2]); }
      else if (p.type === 'leaf') ext = [p.r, p.r, p.r];
      else { const a = p.a; ext = [0, 1, 2].map((k) => Math.abs(a[k]) * p.hl + Math.sqrt(Math.max(0, 1 - a[k] * a[k])) * p.r); }
      p.aabb = [p.c[0] - ext[0], p.c[1] - ext[1], p.c[2] - ext[2], p.c[0] + ext[0], p.c[1] + ext[1], p.c[2] + ext[2]];
    }
    gridRange(p) {
      const G = this.gN;
      return [Math.max(0, Math.floor(p.aabb[0] - this.o)), Math.min(G - 1, Math.floor(p.aabb[3] - this.o)), Math.max(0, Math.floor(p.aabb[1] - this.o)), Math.min(G - 1, Math.floor(p.aabb[4] - this.o))];
    }
    buildGrid() {
      const G = Math.ceil(this.size); this.gN = G; this.cells = Array.from({ length: G * G }, () => []);
      this.stamp = new Int32Array(this.prims.length + 16); this.stampId = 1;
      this.prims.forEach((p, i) => {
        this.primAabb(p);
        const [i0, i1, j0, j1] = this.gridRange(p);
        for (let j = j0; j <= j1; j++) for (let ii = i0; ii <= i1; ii++) this.cells[j * G + ii].push(i);
      });
    }
    // move a primitive (something that walks): update its box and the broadphase cells
    movePrim(i, c) {
      const p = this.prims[i], G = this.gN;
      let [i0, i1, j0, j1] = this.gridRange(p);
      for (let j = j0; j <= j1; j++) for (let ii = i0; ii <= i1; ii++) { const L = this.cells[j * G + ii], k = L.indexOf(i); if (k >= 0) L.splice(k, 1); }
      p.c = c; this.primAabb(p);
      [i0, i1, j0, j1] = this.gridRange(p);
      for (let j = j0; j <= j1; j++) for (let ii = i0; ii <= i1; ii++) this.cells[j * G + ii].push(i);
    }
    cellList(x, y) {
      const i = Math.floor(x - this.o), j = Math.floor(y - this.o);
      if (i < 0 || j < 0 || i >= this.gN || j >= this.gN) return [];
      return this.cells[j * this.gN + i];
    }
    height(x, y) {
      const fx = (x - this.o) / this.res, fy = (y - this.o) / this.res;
      const N = this.N;
      let ix = Math.floor(fx), iy = Math.floor(fy);
      if (ix < 0) ix = 0; if (iy < 0) iy = 0; if (ix > N - 2) ix = N - 2; if (iy > N - 2) iy = N - 2;
      const tx = clamp(fx - ix, 0, 1), ty = clamp(fy - iy, 0, 1);
      const k = iy * N + ix, h = this.h;
      return h[k] * (1 - tx) * (1 - ty) + h[k + 1] * tx * (1 - ty) + h[k + N] * (1 - tx) * ty + h[k + N + 1] * tx * ty;
    }
    normal(x, y) {
      const e = this.res * 0.5;
      const dx = (this.height(x + e, y) - this.height(x - e, y)) / (2 * e);
      const dy = (this.height(x, y + e) - this.height(x, y - e)) / (2 * e);
      return nrm([-dx, -dy, 1]);
    }
    mat(x, y) {
      const ix = clamp(Math.round((x - this.o) / this.res), 0, this.N - 1);
      const iy = clamp(Math.round((y - this.o) / this.res), 0, this.N - 1);
      return this.m[iy * this.N + ix];
    }
    // ---- point vs primitive: penetration depth and outward normal ----------
    _penPrim(p, q) {
      if (q.type === 'box') {
        const d = sub(p, q.c), l = mtv(q.R, d), e = q.e;
        const dx = e[0] - Math.abs(l[0]), dy = e[1] - Math.abs(l[1]), dz = e[2] - Math.abs(l[2]);
        if (dx <= 0 || dy <= 0 || dz <= 0) return null;
        let ax = 0, pen = dx; if (dy < pen) { ax = 1; pen = dy; } if (dz < pen) { ax = 2; pen = dz; }
        const nl = [0, 0, 0]; nl[ax] = Math.sign(l[ax]) || 1;
        return { pen, n: mv(q.R, nl) };
      }
      if (q.type === 'cyl' || q.type === 'ring') {
        const d = sub(p, q.c), ax = dot(d, q.a), rad = sub(d, scl(q.a, ax)), rr = len(rad);
        if (Math.abs(ax) >= q.hl || rr >= q.r) return null;
        if (q.type === 'ring' && rr <= q.ri) return null;
        const outR = q.r - rr, capD = q.hl - Math.abs(ax), inR = q.type === 'ring' ? rr - q.ri : 9;
        if (capD <= outR && capD <= inR) return { pen: capD, n: scl(q.a, Math.sign(ax) || 1) };
        const rn = rr > 1e-9 ? scl(rad, 1 / rr) : [1, 0, 0];
        if (outR <= inR) return { pen: outR, n: rn };
        return { pen: inR, n: scl(rn, -1) };
      }
      return null;
    }
    // deepest contact of a point with the ground or any solid primitive
    contact(p) {
      let best = null;
      const hz = this.height(p[0], p[1]);
      if (p[2] < hz) { const n = this.normal(p[0], p[1]); best = { pen: (hz - p[2]) * n[2], n }; }
      const L = this.cellList(p[0], p[1]);
      for (let i = 0; i < L.length; i++) {
        const q = this.prims[L[i]];
        if (q.porous) continue;
        const a = q.aabb;
        if (p[0] < a[0] || p[0] > a[3] || p[1] < a[1] || p[1] > a[4] || p[2] < a[2] || p[2] > a[5]) continue;
        const c = this._penPrim(p, q);
        if (c && (!best || c.pen > best.pen)) best = c;
      }
      return best;
    }
    solidAt(p) {
      if (p[2] < this.height(p[0], p[1])) return true;
      const L = this.cellList(p[0], p[1]);
      for (let i = 0; i < L.length; i++) { const q = this.prims[L[i]]; if (!q.porous && this._penPrim(p, q)) return true; }
      return false;
    }
    // ---- ray vs primitive (origin outside) -> {t, n} -------------------------
    _rayPrim(o, d, q, tmax, rng) {
      if (q.type === 'box') {
        const ol = mtv(q.R, sub(o, q.c)), dl = mtv(q.R, d), e = q.e;
        let t0 = -1e9, t1 = 1e9, ax = -1, sg = 1;
        for (let k = 0; k < 3; k++) {
          if (Math.abs(dl[k]) < 1e-12) { if (Math.abs(ol[k]) > e[k]) return null; continue; }
          let ta = (-e[k] - ol[k]) / dl[k], tb = (e[k] - ol[k]) / dl[k], s = -1;
          if (ta > tb) { const tt = ta; ta = tb; tb = tt; s = 1; }
          if (ta > t0) { t0 = ta; ax = k; sg = s; }
          if (tb < t1) t1 = tb;
          if (t0 > t1) return null;
        }
        if (t0 < 1e-4 || t0 > tmax || ax < 0) return null;
        const nl = [0, 0, 0]; nl[ax] = sg;
        return { t: t0, n: mv(q.R, nl) };
      }
      if (q.type === 'cyl' || q.type === 'ring') {
        const op = sub(o, q.c), oa = dot(op, q.a), da = dot(d, q.a);
        const opp = sub(op, scl(q.a, oa)), dpp = sub(d, scl(q.a, da));
        let best = null;
        const tryT = (t, n) => { if (t > 1e-4 && t <= tmax && (!best || t < best.t)) best = { t, n }; };
        const side = (r, inner) => {
          const A = dot(dpp, dpp); if (A < 1e-12) return;
          const Bq = 2 * dot(opp, dpp), Cq = dot(opp, opp) - r * r, disc = Bq * Bq - 4 * A * Cq;
          if (disc < 0) return;
          const sq = Math.sqrt(disc);
          for (const t of [(-Bq - sq) / (2 * A), (-Bq + sq) / (2 * A)]) {
            if (Math.abs(oa + t * da) > q.hl) continue;
            const rp = add(opp, scl(dpp, t));
            const n = scl(rp, 1 / r);
            tryT(t, inner ? scl(n, -1) : n);
          }
        };
        side(q.r, false);
        if (q.type === 'ring') side(q.ri, true);
        if (Math.abs(da) > 1e-12) for (const s of [-1, 1]) {
          const t = (s * q.hl - oa) / da; const rp = add(opp, scl(dpp, t)); const rr = len(rp);
          if (rr <= q.r && (q.type !== 'ring' || rr >= q.ri)) tryT(t, scl(q.a, s));
        }
        return best;
      }
      if (q.type === 'leaf') {
        const oc = sub(o, q.c), b = dot(oc, d), c = dot(oc, oc) - q.r * q.r, disc = b * b - c;
        if (disc <= 0) return null;
        const sq = Math.sqrt(disc); let t0 = Math.max(1e-4, -b - sq); const t1 = -b + sq;
        if (t1 <= t0 || t0 > tmax) return null;
        const L = t1 - t0, pHit = 1 - Math.exp(-q.dens * L);
        const u = rng ? rng() : 0.5;
        if (u > pHit) return null;
        const t = t0 - Math.log(1 - u / pHit * pHit) / q.dens;
        if (t > tmax) return null;
        return { t, n: scl(d, -1), leaf: true };
      }
      return null;
    }
    // full raycast: heightfield (with porous tall grass) + primitives
    rayAll(o, d, tmax, rng) {
      let best = null;
      // primitives along the ray (broadphase cells sampled every 10 cm)
      this.stampId++;
      const steps = Math.ceil(tmax / 0.1);
      for (let s = 0; s <= steps; s++) {
        const t = Math.min(tmax, s * 0.1);
        const L = this.cellList(o[0] + d[0] * t, o[1] + d[1] * t);
        for (let i = 0; i < L.length; i++) {
          const pi = L[i]; if (this.stamp[pi] === this.stampId) continue; this.stamp[pi] = this.stampId;
          const q = this.prims[pi];
          const h = this._rayPrim(o, d, q, best ? best.t : tmax, rng);
          if (h) { h.mat = q.mat; best = h; }
        }
      }
      // heightfield march (stops at the best primitive hit)
      const lim = best ? best.t : tmax;
      let t = 0.01, prevT = t;
      for (let it = 0; it < 500 && t < lim; it++) {
        const x = o[0] + d[0] * t, y = o[1] + d[1] * t, z = o[2] + d[2] * t;
        const hz = this.height(x, y), gap = z - hz;
        if (gap <= 0) {
          let a = prevT, b = t;
          for (let k = 0; k < 7; k++) { const m = (a + b) / 2; if (o[2] + d[2] * m - this.height(o[0] + d[0] * m, o[1] + d[1] * m) > 0) a = m; else b = m; }
          const hx = o[0] + d[0] * b, hy = o[1] + d[1] * b;
          return { t: b, n: this.normal(hx, hy), mat: this.mat(hx, hy) };
        }
        const step = clamp(gap * 0.5, 0.008, 0.03);
        if (rng && gap < GRASS_H && this.mat(x, y) === 4 && rng() < 1 - Math.exp(-GRASS_DENS * step)) {
          return { t, n: scl(d, -1), mat: 4, leaf: true };
        }
        prevT = t; t += step;
      }
      return best;
    }
    raycast(o, d, tmax) { const h = this.rayAll(o, d, tmax, null); return h ? h.t : -1; }
    // truth for scoring: inside the tall-grass layer (ground covered by grass counts as vegetation, not as bare floor)
    inGrass(p) { return this.mat(p[0], p[1]) === 4 && p[2] < this.height(p[0], p[1]) + GRASS_H + 0.05 && p[2] > this.height(p[0], p[1]) - 0.08; }
    vegetationAt(p, tol = 0) {
      if (this.mat(p[0], p[1]) === 4 && p[2] < this.height(p[0], p[1]) + GRASS_H + tol) return true;
      const L = this.cellList(p[0], p[1]);
      for (let i = 0; i < L.length; i++) { const q = this.prims[L[i]]; if (q.type === 'leaf' && len(sub(p, q.c)) < q.r + tol) return true; }
      return false;
    }
    // top of everything (ground or solid/leafy primitive) at (x, y)
    topAt(x, y) {
      let z = this.height(x, y);
      const o = [x, y, 6], d = [0, 0, -1];
      const L = this.cellList(x, y);
      for (let i = 0; i < L.length; i++) {
        const q = this.prims[L[i]];
        if (q.kind === 'ceiling' || q.kind === 'thing') continue;
        if (q.type === 'leaf') { const dx = x - q.c[0], dy = y - q.c[1], r2 = q.r * q.r - dx * dx - dy * dy; if (r2 > 0) z = Math.max(z, q.c[2] + Math.sqrt(r2) * 0.8); continue; }
        if (x < q.aabb[0] || x > q.aabb[3] || y < q.aabb[1] || y > q.aabb[4]) continue;
        const h = this._rayPrim(o, d, q, 7, null);
        if (h) z = Math.max(z, 6 - h.t);
      }
      return z;
    }
  }

  // --------------------------------------------------------------- params
  function defaultParams() {
    const mB = 0.0517, mF = 0.004;
    return {
      g: 9.81,
      mB, mF,
      I: [mB * 0.035 ** 2, mB * 0.035 ** 2, mB * 0.025 ** 2],
      lExt: 0.10, stroke: 0.05, lever: 0.70, nSpr: 2, kSpr: 400, f0: 2.0,
      legOffset: 0.0005, tooth: 0.0002, // 0.2 mm ~ one-way roller clutch; 1.5 mm pawl teeth bounce badly
      kStop: 3e5, cStop: 150,
      kN: 2e5, cN: 60, cSep: 80, kT: 1e5, cT: 60, muFoot: 0.7,
      kNb: 2500, cNb: 6, kTb: 1500, cTb: 3, muBody: 0.5,
      // airframe: 'ring' = 4 tangential props (attitude only),
      // 'shuttle' = X props on top canted outward by `cant` (yaw from reaction torque)
      airframe: 'ring', cant: 15 * DEG, xArm: 0.0325, xH: 0.05,
      armR: 0.03, armH: 0.045, tMaxRef: 0.20, vRef: 3.9, tIdle: 0.02,
      idleMode: 'adaptive', idleLo: 0.005, // N per motor when balanced and calm
      tauUp: 0.025, tauDown: 0.045, kq: 0.012,
      pRef: 2.4, tRef: 0.075, p0: 0.05,
      rho: 1.2, cdA: 1.05 * 0.0035, rotDrag: 2e-7,
      wind: [0, 0, 0],
      gmVnom: 6, gmRpm: 200, gmStall: 0.196, gmIstall: 0.7, gmI0: 0.06,
      drumR: 0.004, winchEff: 0.85, prestop: 0.003,
      pFC: 0.25, pESP: 0.45, pFPV: 1.5, pToF: 0.15, fpvOn: true,
      // ESP32-CAM (estimates): one photo per standing moment at most every camPeriod s
      // laser line module next to the camera (vertical line, horizontal baseline): triangulated by the base station
      laser: true, laserB: 0.05, laserZ0: 0.5, laserFan: 60 * DEG, laserRes: 'svga', laserStep: 0.5 * DEG, laserSector: 90 * DEG,
      laserCal: 'typical', // calibration left over after the checkerboard: 'perfect' | 'typical' | 'sloppy'
      laserTe: 0.008, laserMaxR: 2.0,
      camMode: 'on', camRes: 'qqvga', camHfov: 62 * DEG, camLed: 'auto', camLedK: 0.9, camMaxGain: 16, camPeriod: 1.0,
      camGX: 20, camWhen: 'both', camMaxExp: 0.03, camReadout: 0.03, camMaxBlur: 2.5, camSpinPause: true, camCycPx: 60, camPActive: 0.45, camPLed: 0.6, camIdle: 0.08, camFuse: true,
      capAh: 0.30, rInt: 0.15,
      // control
      flightWn: 16, flightZeta: 1.0, stanceWn: 11, stanceZeta: 1.0, stanceKi: 1.5,
      yawKp: 8, gravFF: true, landMode: 'estimator', mirrorK: 0.9, tdAlign: 0.9, tdMax: 20 * DEG,
      leanRate: 0.6, leanAcc: 4.0, releaseTol: 1.5 * DEG, releaseRateTol: 0.4,
      gait: 'chain',        // 'stop' (settle each hop) | 'chain' (no pause) | 'pogo' (pre-wind in flight, release on landing)
      pogoVmax: 1.2, pogoK: 0.05,
      scanSpin: 0,          // degrees of yaw spin per flight for scanning (0, 360, 720)
      scanRate: 180 * DEG,  // static scan (hold space): continuous yaw rate while hopping in place
      twist: 0,             // shuttle: tangential tilt of every prop (helix) - thrust itself makes yaw torque
      gBreak: 150,          // g: a hard bottom-out above this is counted as a broken leg
      descent: true, descVz: -2.5, descDrop: 0.3, descSpin: 540 * DEG, // shuttle: prop-braked fall with a scan spin
      tofBlur: 0.02,        // s, ToF integration window (motion blur)
      // sensor
      tofDep: 15 * DEG, tofFov: 45 * DEG, tofZones: 8, tofAmbientRange: 4.0,
      // which ST chip: 'L5' = VL53L5CX, 'L8' = VL53L8CX (stronger VCSEL: ~285 vs ~170 cm under ambient light per ST,
      // same 45° FoV, SPI). Ranging mode: 'auto' = autonomous with tofInt integration time, 'cont' = continuous
      // (integrates the whole frame period: more range, less noise, much more motion blur while spinning)
      tofModel: 'L5', tofMode: 'auto', tofInt: 0.02,
      tofPos: [0.025, 0, 0.02],
      // estimator
      liftoffK: 0.95, // calibrated: momentum shared with the foot at the end stop
      poseMode: 'imu', gyroBias: 0.4 * DEG, gyroNoise: 0.004, accBias: 0.05, accNoise: 0.03, accClip: 16 * 9.81, mahonyKp: 2.0, mahonyKi: 0.6, gyroCal: true, // gyroCal: bench calibration before arming (yaw bias is not observable later)
      // link
      txPower: 19.5, baseHeight: 1.0, pathN: 2.4, wallLossPerM: 110, fadingSigma: 3, storeForward: true,
      // map
      env: 'bando', light: 'auto', things: 1, relays: 4, thingSpeed: 0.45,
      adaptiveLean: true, leanMin: 3 * DEG, leanMax: 16 * DEG, lostTimeout: 20, missionScanT: 4, // autonomy // env: bando | bunker; light: auto | day | dark
      mapRes: 0.05, coneCarve: true, exScanT: 3.0, exAutoRight: true,
      exSpin: 'stop', // exploration: stop and scan at each frontier, or spin all the time
      scanMatch: true, smBatch: 6, smMinInfo: 20, smGain: 0.6,
      loopClose: true, loopGap: 6, loopRadius: 1.2, loopMinT: 0.12, loopMinTh: 2.5 * DEG, smFrameZ: true, // loop closure: back within 1.2 m of a spot passed 6+ m of path ago
      smUplink: true, smUplinkPeriod: 0.5, // base station sends its pose correction back to the robot // base station registers every 6 frames (0.4 s) to the map
    };
  }

  const OCV = [[0, 3.30], [0.05, 3.45], [0.1, 3.60], [0.2, 3.70], [0.4, 3.80], [0.6, 3.90], [0.8, 4.05], [0.9, 4.15], [1, 4.35]];
  function ocv(soc) {
    soc = clamp(soc, 0, 1);
    for (let i = 1; i < OCV.length; i++) if (soc <= OCV[i][0]) {
      const [s0, v0] = OCV[i - 1], [s1, v1] = OCV[i];
      return v0 + (v1 - v0) * (soc - s0) / (s1 - s0);
    }
    return 4.35;
  }

  // prop geometry (body): position, thrust direction, spin sense (reaction torque)
  function PROPS(P) {
    if (P.airframe === 'shuttle') {
      const r = P.xArm, h = P.xH, b = P.cant;
      return [45, 135, 225, 315].map((az, i) => {
        const a = az * DEG, c = Math.cos(a), s = Math.sin(a);
        const tw = P.twist || 0;
        return { pos: [r * c, r * s, h], dir: nrm([c * Math.sin(b) - s * Math.sin(tw), s * Math.sin(b) + c * Math.sin(tw), Math.cos(b) * Math.cos(tw)]), spin: i % 2 ? -1 : 1, name: 'ABCD'[i] };
      });
    }
    return [
      { pos: [0, P.armR, P.armH], dir: [1, 0, 0], spin: 1, name: 'A' },
      { pos: [0, -P.armR, P.armH], dir: [-1, 0, 0], spin: 1, name: 'B' },
      { pos: [P.armR, 0, P.armH], dir: [0, 1, 0], spin: 1, name: 'C' },
      { pos: [-P.armR, 0, P.armH], dir: [0, -1, 0], spin: 1, name: 'D' },
    ];
  }
  function inv3(m) {
    const [a, b, c, d, e, f, g, h, i] = m;
    const A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g;
    const det = a * A + b * B + c * C;
    if (Math.abs(det) < 1e-18) return null;
    return [A / det, -(b * i - c * h) / det, (b * f - c * e) / det,
      B / det, (a * i - c * g) / det, -(a * f - c * d) / det,
      C / det, -(a * h - b * g) / det, (a * e - b * d) / det];
  }
  // symmetric 3x3 eigen-decomposition (Jacobi); eigenvalues ascending, vec[i] = unit eigenvector
  function eig3(A) {
    const a = A.slice(), V = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    for (let sweep = 0; sweep < 12; sweep++) {
      for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
        const apq = a[p * 3 + q]; if (Math.abs(apq) < 1e-14) continue;
        const th = (a[q * 3 + q] - a[p * 3 + p]) / (2 * apq);
        const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1)), c = 1 / Math.sqrt(t * t + 1), sn = t * c;
        for (let k = 0; k < 3; k++) { const akp = a[k * 3 + p], akq = a[k * 3 + q]; a[k * 3 + p] = c * akp - sn * akq; a[k * 3 + q] = sn * akp + c * akq; }
        for (let k = 0; k < 3; k++) { const apk = a[p * 3 + k], aqk = a[q * 3 + k]; a[p * 3 + k] = c * apk - sn * aqk; a[q * 3 + k] = sn * apk + c * aqk; }
        for (let k = 0; k < 3; k++) { const vkp = V[k * 3 + p], vkq = V[k * 3 + q]; V[k * 3 + p] = c * vkp - sn * vkq; V[k * 3 + q] = sn * vkp + c * vkq; }
      }
    }
    const idx = [0, 1, 2].sort((i, j) => a[i * 4] - a[j * 4]);
    return { val: idx.map((i) => a[i * 4]), vec: idx.map((i) => [V[i], V[3 + i], V[6 + i]]) };
  }
  // control allocation: B (3x4) torque per newton about point r0 (body), its pseudo-inverse
  function allocation(props, P, r0) {
    const B = [[], [], []];
    props.forEach((pr) => {
      const t = add(crs(sub(pr.pos, r0), pr.dir), scl(pr.dir, -pr.spin * P.kq));
      for (let k = 0; k < 3; k++) B[k].push(t[k]);
    });
    const BBt = [];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) BBt.push(B[i].reduce((s, v, k) => s + v * B[j][k], 0));
    const Mi = inv3(BBt);
    const pinv = props.map((_, k) => [0, 1, 2].map((j) => (Mi ? B[0][k] * Mi[j] + B[1][k] * Mi[3 + j] + B[2][k] * Mi[6 + j] : 0)));
    return { B, pinv };
  }
  // hull contact points (body)
  const HULL = [[0, 0, 0.065], [0.045, 0, 0.045], [-0.045, 0, 0.045], [0, 0.045, 0.045], [0, -0.045, 0.045],
    [0.03, 0, -0.02], [-0.03, 0, -0.02], [0, 0.03, -0.02], [0, -0.03, -0.02], [0.03, 0.02, 0.01], [-0.03, -0.02, 0.01]];

  // ----------------------------------------------------------------- robot
  class Robot {
    constructor(P, terrain, rng) {
      this.P = P; this.ter = terrain; this.rng = rng;
      this.props = PROPS(P);
      this.reset(terrain.spawn, Math.PI / 2, true);
      this.Pparts = null;
      this.soc = 1.0; this.mAh = 0; this.Ebatt = 0;
      this.E = { electronics: 0, props: 0, winch: 0, tof: 0, radio: 0, camera: 0 };
    }
    reset(xy, yaw, hard) {
      const P = this.P;
      const zg = this.ter.topAt(xy[0], xy[1]);
      this.p = [xy[0], xy[1], zg + P.lExt + 0.003];
      this.v = [0, 0, 0];
      this.q = qaxis([0, 0, 1], yaw);
      this.w = [0, 0, 0];
      this.c = 0; this.cd = 0; this.cLock = 0; this.ratchet = true;
      this.winch = false; this.winchI = 0; this.winchRate = 0;
      this.T = [P.tIdle, P.tIdle, P.tIdle, P.tIdle]; this.Tcmd = this.T.slice();
      this.footAnchor = null; this.hullAnchor = HULL.map(() => null);
      this.aPrev = [0, 0, 0];
      this.armed = true; this.fallen = false; this.broken = false; this.fallT = 0;
      this.resetCount = (this.resetCount || 0) + 1; // the estimator restarts from the true pose
      this.corrA = null; this.corrPending = null; this.corrApplied = this.corrApplied || 0;
      this.contact = true; this.footF = [0, 0, 0]; this.footN = 0; this.slip = false; this.slipRatio = 0;
      this.hullContact = false;
      this.ratchetF = 0; this.legF = 0;
      this.integ = [0, 0];
      this.launchTilt = [0, 0];
      this.leanRef = [0, 0];
      this.seq = 'idle'; // pilot automation: idle | wind | wait | fire
      this.hops = this.hops || 0;
      this.events = this.events || [];
      this.lastLiftoff = null; this.lastApex = 0; this.curApex = 0;
      this.gmax = 0; this.gHop = 0;
      this.est = new Estimator(this, hard);
      this.stableT = 0;
      this.phase = 'LOCKED';
      this.tauCmd = [0, 0, 0];
      this.yawRef = undefined; this.spin = null; this.leanV = [0, 0];
    }
    springF(c) { const P = this.P; return P.nSpr * P.lever * (P.f0 + P.kSpr * P.lever * Math.max(c, 0)); }
    springE(c) { const P = this.P; const s = P.lever * Math.max(0, c); return P.nSpr * (P.f0 * s + 0.5 * P.kSpr * s * s); }
    tMax(V) { return this.P.tMaxRef * (V / this.P.vRef) ** 2; }
    motorPower(T) { const P = this.P; return T <= 0 ? 0 : P.pRef * (T / P.tRef) ** 1.5 + P.p0; }

    // ------------------------------------------------ controller (pod + FC)
    control(dt, input, V) {
      const P = this.P, est = this.est;
      const qh = est.q, Rh = qmat(qh);
      const uh = [Rh[2], Rh[5], Rh[8]];         // estimated body up (world)
      const yaw = yawOf(qh);
      const gyro = est.gyro;
      const inContact = this.contact;
      // reference up-vector
      const stick = input.stick || [0, 0];
      const smag = Math.min(1, Math.hypot(stick[0], stick[1]));
      let tilt = [0, 0]; // world-frame horizontal tilt (sin components)
      if (inContact) {
        // settle after a landing before taking the pilot's lean (skipped when chaining hops)
        if (this.phase === 'LOCKED' && Math.hypot(gyro[0], gyro[1]) < 1.0) this.settleT = (this.settleT || 0) + dt; else if (this.phase !== 'PUSH') this.settleT = 0;
        const settled = this.settleT > 0.25 || this.phase === 'PUSH' || (P.gait !== 'stop' && this.chaining);
        let tx = 0, ty = 0;
        if (settled && smag > 0) {
          const sl = Math.sin(input.leanAuto !== undefined ? input.leanAuto : input.lean) * smag, fx = stick[0] / smag, fy = stick[1] / smag;
          tx = (fx * Math.cos(yaw) - fy * Math.sin(yaw)) * sl; ty = (fx * Math.sin(yaw) + fy * Math.cos(yaw)) * sl;
        }
        // second-order shaped lean reference (rate and acceleration limited): no step kicks
        this.leanV = this.leanV || [0, 0];
        for (let k = 0; k < 2; k++) {
          const tgt = k ? ty : tx, e = tgt - this.leanRef[k];
          const vWant = clamp(Math.sign(e) * Math.sqrt(2 * P.leanAcc * Math.abs(e)) * 0.9, -P.leanRate, P.leanRate);
          this.leanV[k] += clamp(vWant - this.leanV[k], -P.leanAcc * dt, P.leanAcc * dt);
          this.leanRef[k] += this.leanV[k] * dt;
        }
        tilt = this.leanRef.slice();
      } else {
        if (!this.brake && (this.launchVz === undefined ? 1 : this.launchVz) < 0.8) {
          // a few-cm bounce after a landing is not a hop: stay upright instead of aiming the leg
          tilt = [0, 0];
        } else if (P.gait === 'pogo' && this.chaining) {
          // Raibert foot placement: foot ahead by v*Ts/2, plus a speed correction towards the stick
          const vh = [est.v[0], est.v[1]];
          const vmax = P.pogoVmax * smag, fx = smag ? stick[0] / smag : 0, fy = smag ? stick[1] / smag : 0;
          const vd = [(fx * Math.cos(yaw) - fy * Math.sin(yaw)) * vmax, (fx * Math.sin(yaw) + fy * Math.cos(yaw)) * vmax];
          const Ts = this.TsEst || 0.045, l = P.lExt;
          let xf = [vh[0] * Ts / 2 + P.pogoK * (vh[0] - vd[0]), vh[1] * Ts / 2 + P.pogoK * (vh[1] - vd[1])];
          const m = Math.hypot(xf[0], xf[1]), mx = Math.sin(P.tdMax) * l;
          if (m > mx) xf = [xf[0] * mx / m, xf[1] * mx / m];
          tilt = [-xf[0] / l, -xf[1] / l];
        } else if (P.landMode === 'mirror') {
          tilt = [-P.mirrorK * this.launchTilt[0], -P.mirrorK * this.launchTilt[1]];
        } else {
          const vh = est.v;
          const dz = Math.max(0, est.p[2] - (est.lastFootZ + P.lExt));
          const vzTd = -Math.sqrt(vh[2] * vh[2] + 2 * P.g * dz);
          const d = nrm([-vh[0], -vh[1], -Math.min(vzTd, -0.3)]); // leg (COM->foot) along velocity -> up = -v
          let ang = Math.acos(clamp(d[2], -1, 1)) * P.tdAlign;
          ang = Math.min(ang, P.tdMax);
          const hz = Math.hypot(d[0], d[1]) || 1;
          tilt = [d[0] / hz * Math.sin(ang), d[1] / hz * Math.sin(ang)];
        }
        this.leanRef = tilt.slice(); this.leanV = [0, 0];
      }
      const ud = [tilt[0], tilt[1], Math.sqrt(Math.max(0, 1 - tilt[0] ** 2 - tilt[1] ** 2))];
      const ew = crs(uh, ud);
      const eb = mtv(Rh, ew);
      this.attErr = Math.asin(Math.min(1, len(ew)));
      let tau = [0, 0, 0];
      const s = P.lExt - this.c;
      if (inContact) {
        const Ip = P.I[0] + P.mB * s * s;
        const wn = P.stanceWn, z = P.stanceZeta;
        this.integ[0] = clamp(this.integ[0] + eb[0] * dt, -0.05, 0.05);
        this.integ[1] = clamp(this.integ[1] + eb[1] * dt, -0.05, 0.05);
        // PD on the deviation from the reference + small integral for build offsets
        tau[0] = Ip * (wn * wn * eb[0] - 2 * z * wn * gyro[0] + P.stanceKi * wn * wn * this.integ[0]);
        tau[1] = Ip * (wn * wn * eb[1] - 2 * z * wn * gyro[1] + P.stanceKi * wn * wn * this.integ[1]);
        if (P.gravFF) {
          // gravity torque about the foot at the current tilt: zero when upright
          const rCom = mv(Rh, [-P.legOffset, 0, s]);   // foot -> COM (world)
          const tg = crs(rCom, [0, 0, -P.mB * P.g]);
          const tb = mtv(Rh, tg);
          tau[0] -= tb[0]; tau[1] -= tb[1]; this.dbg = { eb: eb.slice(), g: gyro.slice(), I: this.integ.slice(), tb: tb.slice(), Ip };
        }
      } else {
        this.integ = [0, 0];
        const wn = P.flightWn, z = P.flightZeta;
        tau[0] = P.I[0] * (wn * wn * eb[0] - 2 * z * wn * gyro[0]);
        tau[1] = P.I[1] * (wn * wn * eb[1] - 2 * z * wn * gyro[1]);
      }
      // yaw: heading hold (pilot turns the reference); in flight optionally a scan spin
      if (this.yawRef === undefined) this.yawRef = yaw;
      // descent brake (shuttle): falling well below the launch height -> props carry part of the weight
      const mT = P.mB + P.mF;
      let coll = 0;
      if (inContact) this.brake = false;
      else if (P.descent && P.airframe === 'shuttle') {
        const drop = (this.launchZ === undefined ? est.p[2] : this.launchZ) - est.p[2];
        if (!this.brake && drop > P.descDrop && est.v[2] < -2.0) { this.brake = true; this.brakeT0 = this.flightT || 0; this.spin = null; }
        if (this.brake) {
          const Fz = mT * (P.g + 3.0 * (P.descVz - est.v[2]));
          const props = PROPS(P);
          const kz = props.reduce((a, pr) => a + mv(Rh, pr.dir)[2], 0) / 4;
          coll = Math.max(0, Fz / (4 * Math.max(0.3, kz)));
        }
      }
      this.coll = coll;
      // the scan spin pauses around the apex when a photo is due (a spinning camera smears the picture)
      const spinning = input.scan || input.spinCont;
      const pauseSpin = spinning && input.camDue && !inContact && Math.abs(est.v[2]) < 1.2;
      const scanYaw = spinning && !pauseSpin ? P.scanRate : this.brake ? P.descSpin : 0;
      this.yawRef += (input.yawRate + scanYaw) * dt;
      let ey = this.yawRef - yaw; ey = Math.atan2(Math.sin(ey), Math.cos(ey));
      let yawRateCmd = input.yawRate + scanYaw + 6 * ey;
      if (this.brake) { yawRateCmd = scanYaw; this.yawRef = yaw; }
      if (!inContact && this.spin) {
        const sp = this.spin, tt = clamp((this.flightT || 0) / sp.T, 0, 1);
        const sm = tt * tt * (3 - 2 * tt), dsm = 6 * tt * (1 - tt) / sp.T;
        sp.unwrap += gyro[2] * dt;
        const eS = (sp.yaw0 + sp.amount * sm) - sp.unwrap;
        yawRateCmd = sp.amount * dsm + 10 * eS;
      }
      tau[2] = P.I[2] * P.yawKp * (yawRateCmd - gyro[2]) * (inContact ? 1.5 : 1);

      this.tauCmd = tau;

      // ---- allocation (generic, about the COM in flight and about the foot on the ground)
      this.props = PROPS(P);
      const r0 = inContact ? [P.legOffset, 0, -s] : [0, 0, 0];
      const al = allocation(this.props, P, r0);
      const tmax = this.tMax(V);
      const dev = (t) => al.pinv.map((row) => row[0] * t[0] + row[1] * t[1] + row[2] * t[2]);
      // torque the collective itself makes (twisted props: yaw) is taken off the request
      const tc = [0, 1, 2].map((k) => al.B[k].reduce((a, b) => a + b * coll, 0));
      let dRP = dev([tau[0] - tc[0], tau[1] - tc[1], 0]), dY = dev([0, 0, tau[2] - tc[2]]);
      const spread = (d) => Math.max(...d) - Math.min(...d);
      let d = dRP.map((x, i) => x + dY[i]);
      this.sat = false;
      if (spread(d) > tmax) {
        this.sat = true;
        const kY = Math.max(0, Math.min(1, (tmax - spread(dRP)) / Math.max(1e-9, spread(d) - spread(dRP))));
        d = dRP.map((x, i) => x + kY * dY[i]);
        if (spread(d) > tmax) { const k = tmax / spread(d); d = d.map((x) => x * k); }
      }
      // adaptive idle: drop the idle thrust when standing calm (props spin slower = less power)
      const calm = inContact && this.phase === 'LOCKED' && this.attErr < 2.5 * DEG && Math.hypot(gyro[0], gyro[1]) < 0.35 && this.seq !== 'fire';
      const idleTgt = P.idleMode === 'adaptive' && calm ? P.idleLo : P.tIdle;
      this.idleNow = this.idleNow === undefined ? P.tIdle : this.idleNow + (idleTgt - this.idleNow) * Math.min(1, dt / (idleTgt < this.idleNow ? 0.3 : 0.02));
      let T = d.map((x) => Math.max(this.idleNow, coll) + x);
      const mn = Math.min(...T), mx = Math.max(...T);
      if (mn < 0) T = T.map((t) => t - mn);
      else if (mx > tmax) T = T.map((t) => t - (mx - tmax));
      T = T.map((t) => clamp(t, 0, tmax));
      if (!this.armed) T = [0, 0, 0, 0];
      this.Tcmd = T;
    }

    // ------------------------------------------- map correction from the base station
    receiveCorrection(T) { this.corrPending = { t: T.t.slice(), th: T.th }; }
    applyCorrection() {
      const T = this.corrPending; if (!T) return;
      const A = this.corrA || { t: [0, 0, 0], th: 0 }, e = this.est;
      const dth = T.th - A.th, c = Math.cos(dth), sn = Math.sin(dth);
      // D(x) = Rz(dth)(x - tA) + t : old map-frame estimate -> new map-frame estimate
      const D = (p) => { const d = sub(p, A.t); return [c * d[0] - sn * d[1] + T.t[0], sn * d[0] + c * d[1] + T.t[1], d[2] + T.t[2]]; };
      const dz = T.t[2] - A.t[2];
      e.p = D(e.p); if (e.foot) e.foot = D(e.foot);
      e.v = [c * e.v[0] - sn * e.v[1], sn * e.v[0] + c * e.v[1], e.v[2]];
      e.q = qmul(qaxis([0, 0, 1], dth), e.q);
      e.lastFootZ += dz;
      if (this.yawRef !== undefined) this.yawRef += dth;
      if (this.launchZ !== undefined) this.launchZ += dz;
      if (this.spin) { this.spin.yaw0 += dth; this.spin.unwrap += dth; }
      this.corrA = T; this.corrPending = null; this.corrApplied = (this.corrApplied || 0) + 1;
      this.lastCorr = { t: Math.hypot(T.t[0] - A.t[0], T.t[1] - A.t[1], dz), th: dth };
    }

    // --------------------------------------------------- pilot automation
    pilot(dt, input) {
      const P = this.P;
      const stick = input.stick || [0, 0];
      const moving = Math.hypot(stick[0], stick[1]) > 0.12;
      const want = input.jump || moving || input.scan;
      this.chaining = P.gait !== 'stop' && (moving || input.scan);
      // manual winch (space)
      if (input.winch) { this.winch = this.ratchet; this.seq = 'idle'; this.airTarget = undefined; return; }
      if (this.phase === 'FLIGHT') {
        this.seq = want ? 'air' : 'idle';
        // Salto-style pre-wind: wind so that the expected landing energy just fills the spring
        if (want && P.gait === 'pogo' && this.ratchet) {
          const e = this.est, m = P.mB + P.mF;
          const dz = Math.max(0, e.p[2] - (e.lastFootZ + P.lExt));
          const vzTd2 = e.v[2] * e.v[2] + 2 * P.g * dz;
          const keTd = 0.5 * m * (e.v[0] ** 2 + e.v[1] ** 2 + vzTd2);
          const eCap = (this.capEta || 0.7) * keTd;
          const eTgt = this.springE(P.stroke) - eCap;
          // invert springE by bisection
          let lo = 0, hi = P.stroke;
          for (let i = 0; i < 24; i++) { const mid = (lo + hi) / 2; if (this.springE(mid) < eTgt) lo = mid; else hi = mid; }
          this.airTarget = Math.max(0, lo - 0.002);
          this.winch = this.cLock < this.airTarget;
        } else { this.winch = false; this.airTarget = undefined; }
        return;
      }
      this.airTarget = undefined;
      if (!want) { this.seq = this.seq === 'fire' ? 'fire' : 'idle'; if (this.seq === 'idle') this.winch = false; }
      if (want && (this.seq === 'idle' || this.seq === 'air') && this.ratchet && (this.phase === 'LOCKED' || this.phase === 'COMPRESS')) this.seq = 'wind';
      if (this.seq === 'wind') {
        this.winch = true;
        if (this.cLock >= P.stroke - P.prestop) { this.winch = false; this.seq = 'wait'; this.seqT = 0; }
      } else if (this.seq === 'wait') {
        this.winch = false;
        this.seqT += dt;
        const e = this.est, R = qmat(e.q);
        const tiltNow = [R[2], R[5]];
        const err = Math.hypot(tiltNow[0] - this.leanRef[0], tiltNow[1] - this.leanRef[1]);
        const smag = Math.min(1, Math.hypot(stick[0], stick[1]));
        const leanTarget = Math.sin(input.leanAuto !== undefined ? input.leanAuto : input.lean) * smag;
        const refDone = Math.abs(Math.hypot(this.leanRef[0], this.leanRef[1]) - leanTarget) < 0.01;
        const tol = this.chaining ? 2.5 * P.releaseTol : P.releaseTol;
        if (refDone && err < Math.sin(tol) && Math.hypot(e.gyro[0], e.gyro[1]) < (this.chaining ? 2 : 1) * P.releaseRateTol && this.seqT > (this.chaining ? 0.02 : 0.1)) this.seq = 'fire';
        if (!want) this.seq = 'idle';
      } else if (this.seq === 'fire') {
        this.winch = true;
      } else {
        this.winch = false;
      }
    }

    // --------------------------------------------------------- physics
    step(dt, input, sim) {
      const P = this.P, ter = this.ter;
      // battery
      const Vocv = ocv(this.soc);
      const Iload = this.lastP ? this.lastP / Math.max(3.0, this.lastV || Vocv) : 0.5;
      const V = Math.max(3.0, Vocv - Iload * P.rInt);
      this.V = V; this.Vocv = Vocv;
      if (this.soc <= 0.001 && this.armed) { this.armed = false; this.events.push({ t: sim.t, name: 'battery empty' }); }

      if (sim.estTick) this.est.update(sim.estDt, sim);
      if (input.stickW) {
        // a direction in the world: turned into a stick on board, with the robot's own up-to-date heading
        const yw = yawOf(this.est.q), c = Math.cos(-yw), sn = Math.sin(-yw), w = input.stickW;
        input.stick = [c * w[0] - sn * w[1], sn * w[0] + c * w[1]];
      }
      this.pilot(dt, input);
      // a map correction from the base station is applied while standing (foot pinned, nothing in flight to upset)
      if (this.corrPending && sim.ctlTick && this.contact && this.phase === 'LOCKED' && this.seq !== 'fire') this.applyCorrection();
      if (sim.ctlTick) this.control(sim.ctlDt, input, V);

      // motor lag
      for (let i = 0; i < 4; i++) {
        const tc = this.Tcmd[i], t = this.T[i];
        // rotor speed ~ sqrt(thrust): low idle = slower spin-up
        const sc = Math.sqrt(P.tIdle / Math.max(t, 0.0015));
        const tau = clamp((tc > t ? P.tauUp : P.tauDown) * sc, 0.012, 0.09);
        this.T[i] = t + (tc - t) * dt / tau;
      }

      const R = qmat(this.q);
      const u = [R[2], R[5], R[8]];
      const xb = [R[0], R[3], R[6]];
      let F = [0, -0, -P.mB * P.g];
      let Tq = [0, 0, 0];
      const wW = mv(R, this.w);

      // props
      this.propF = [0, 0, 0];
      for (let i = 0; i < 4; i++) {
        const pr = this.props[i];
        const fw = mv(R, scl(pr.dir, this.T[i]));
        this.propF = add(this.propF, fw);
        const rw = mv(R, pr.pos);
        F = add(F, fw);
        Tq = add(Tq, crs(rw, fw));
        Tq = add(Tq, mv(R, scl(pr.dir, -pr.spin * P.kq * this.T[i])));
      }
      // aero drag with wind
      const vr = sub(this.v, P.wind);
      const sp = len(vr);
      const Fd = scl(vr, -0.5 * P.rho * P.cdA * sp);
      F = add(F, Fd);
      this.dragF = len(Fd); this.airspeed = sp;
      const wl = len(this.w);
      const Td = mv(R, scl(this.w, -P.rotDrag * wl));
      Tq = add(Tq, Td);

      // ---- foot
      const s = P.lExt - this.c;
      const rf = add(scl(xb, P.legOffset), scl(u, -s));
      const fp = add(this.p, rf);
      const vf = add(add(this.v, crs(wW, rf)), scl(u, this.cd));
      let G = [0, 0, 0];
      const cq = ter.contact(fp);
      this.slip = false;
      if (cq) {
        const n = cq.n;
        const pen = Math.min(cq.pen, 0.03);
        const vn = dot(vf, n);
        const cN = vn < 0 ? P.cN : P.cSep;
        let Fn = P.kN * pen - cN * vn;
        if (Fn < 0) Fn = 0;
        if (!this.footAnchor) this.footAnchor = fp.slice();
        let disp = sub(fp, this.footAnchor);
        disp = sub(disp, scl(n, dot(disp, n)));
        const vt = sub(vf, scl(n, vn));
        let Ft = sub(scl(disp, -P.kT), scl(vt, P.cT));
        const ftl = len(Ft);
        this.slipRatio = Fn > 1e-4 ? ftl / Fn : 0;
        if (ftl > P.muFoot * Fn) {
          Ft = scl(Ft, (P.muFoot * Fn) / (ftl || 1));
          this.footAnchor = add(fp, scl(Ft, 1 / P.kT));
          this.slip = Fn > 0.05;
        }
        G = add(scl(n, Fn), Ft);
        this.footN = Fn;
      } else {
        this.footAnchor = null; this.footN = 0; this.slipRatio = 0;
      }
      // ground damping stays explicit (an implicit term would make the ground sticky)
      let cImp = 0;
      this.footF = G;
      // contact with hysteresis (foot switch debounce, 15 ms)
      if (this.footN > 0.03) this.noFootT = 0; else this.noFootT = (this.noFootT || 0) + dt;
      this.contact = this.noFootT < 0.015;

      // leg axial forces on the foot (positive = towards the body = compressing)
      const Fs = this.springF(this.c);
      let Fint = -Fs;
      this.dbg = this.dbg || { ext: 0, bot: 0, rat: 0 };
      if (this.c < 0) { const f = P.kStop * (-this.c) - P.cStop * this.cd; if (f > 0) { Fint += f; cImp += P.cStop; this.dbg.ext += P.cStop * this.cd * this.cd * dt; } }
      if (this.c > P.stroke) { const f = -(P.kStop * (this.c - P.stroke) + P.cStop * this.cd); if (f < 0) { Fint += f; cImp += P.cStop; this.dbg.bot += P.cStop * this.cd * this.cd * dt; } }
      this.ratchetF = 0;
      if (this.ratchet && this.c < this.cLock) {
        const fr = P.kStop * (this.cLock - this.c) - P.cStop * this.cd;
        if (fr > 0) { Fint += fr; this.ratchetF = fr; cImp += P.cStop; this.dbg.rat += P.cStop * this.cd * this.cd * dt; }
      }
      this.legF = Fs;
      const Gu = dot(G, u);
      const wxr = crs(wW, crs(wW, rf));
      const Fax = Fint + Gu + P.mF * dot([0, 0, -P.g], u) - P.mF * dot(this.aPrev, u) - P.mF * dot(wxr, u);
      // implicit treatment of the stiff stop/ratchet damping on the tiny foot mass;
      // the body gets the same (implicit) damping force so momentum is conserved
      const cdNew = (this.cd + dt * (Fax + cImp * this.cd) / P.mF) / (1 + dt * cImp / P.mF);
      const FintEff = Fint + cImp * (this.cd - cdNew);
      this._cdNew = cdNew;
      // reaction on body
      const Fbody = scl(u, -FintEff);
      const Gperp = sub(G, scl(u, Gu));
      const gPerp = sub([0, 0, -P.mF * P.g], scl(u, -P.mF * P.g * u[2]));
      const Flat = add(Gperp, gPerp);
      F = add(F, add(Fbody, Flat));
      Tq = add(Tq, crs(rf, add(Fbody, Flat)));

      // ---- hull contacts
      this.hullContact = false;
      for (let i = 0; i < HULL.length; i++) {
        const rw = mv(R, HULL[i]);
        const pw = add(this.p, rw);
        const cq = ter.contact(pw);
        if (!cq) { this.hullAnchor[i] = null; continue; }
        this.hullContact = true;
        const n = cq.n;
        const pen = Math.min(cq.pen, 0.03);
        const vp = add(this.v, crs(wW, rw));
        const vn = dot(vp, n);
        let Fn = Math.max(0, P.kNb * pen - P.cNb * vn);
        if (!this.hullAnchor[i]) this.hullAnchor[i] = pw.slice();
        let disp = sub(pw, this.hullAnchor[i]);
        disp = sub(disp, scl(n, dot(disp, n)));
        const vt = sub(vp, scl(n, vn));
        let Ft = sub(scl(disp, -P.kTb), scl(vt, P.cTb));
        const ftl = len(Ft);
        if (ftl > P.muBody * Fn) { Ft = scl(Ft, P.muBody * Fn / (ftl || 1)); this.hullAnchor[i] = add(pw, scl(Ft, 1 / P.kTb)); }
        const Fc = add(scl(n, Fn), Ft);
        F = add(F, Fc);
        Tq = add(Tq, crs(rw, Fc));
      }

      // ---- integrate
      const a = scl(F, 1 / P.mB);
      this.aPrev = a;
      this.v = add(this.v, scl(a, dt));
      this.p = add(this.p, scl(this.v, dt));
      const tb = mtv(R, Tq);
      const I = P.I, w = this.w;
      const Iw = [I[0] * w[0], I[1] * w[1], I[2] * w[2]];
      const gy = crs(w, Iw);
      this.w = [w[0] + (tb[0] - gy[0]) / I[0] * dt, w[1] + (tb[1] - gy[1]) / I[1] * dt, w[2] + (tb[2] - gy[2]) / I[2] * dt];
      this.q = qint(this.q, this.w, dt);
      this.cd = this._cdNew;
      this.c += this.cd * dt;

      const gRaw = len(sub(a, [0, 0, -P.g])) / P.g;
      this.gNow = (this.gNow || 1) + (gRaw - (this.gNow || 1)) * Math.min(1, dt / 0.001);
      const gl = this.gNow; this.gmax = Math.max(this.gmax, gl); this.gHop = Math.max(this.gHop, gl);
      // a landing that bottoms the leg out at this level would break the leg or the ratchet
      if (gl > P.gBreak && !this.fallen) { this.fallen = true; this.broken = true; this.armed = false; this.events.push({ t: sim.t, name: 'broken', g: gl }); }

      // ---- ratchet / winch / release
      let Pw = 0;
      const doRelease = () => {
        this.ratchet = false; this.winch = false; this.seq = this.seq === 'idle' ? 'idle' : 'air';
        const Rh = qmat(this.est.q);
        this.launchTilt = [Rh[2], Rh[5]];
        this.releaseE = this.springE(this.c);
        this.events.push({ t: sim.t, name: 'release', E: this.releaseE, tilt: Math.asin(Math.min(1, Math.hypot(Rh[2], Rh[5]))) / DEG, onLanding: !this.winch && this.phase === 'COMPRESS' });
      };
      if (this.ratchet) {
        if (this.c > this.cLock + P.tooth) this.cLock = Math.floor(this.c / P.tooth) * P.tooth;
        // in flight the winch only pre-winds up to the planned target
        const airWind = this.phase === 'FLIGHT' && this.airTarget !== undefined;
        const windOn = this.winch && (!airWind || this.cLock < this.airTarget);
        if (windOn) {
          const vr2 = V / P.gmVnom;
          const wnl = P.gmRpm * 2 * Math.PI / 60 * vr2, tst = P.gmStall * vr2, ist = P.gmIstall * vr2, i0 = P.gmI0 * vr2;
          const load = Math.max(this.ratchetF, this.contact ? 0 : this.springF(this.cLock));
          const tq = load * P.drumR / P.winchEff;
          const om = tq >= tst ? 0 : wnl * (1 - tq / tst);
          this.winchRate = om * P.drumR;
          this.winchI = i0 + (ist - i0) * Math.min(1, tq / tst);
          Pw = V * this.winchI;
          this.cLock = Math.min(airWind ? Math.min(P.stroke - 0.004, this.airTarget) : P.stroke, this.cLock + this.winchRate * dt);
        } else { this.winchRate = 0; this.winchI = 0; }
        // the cam releases at the end of the stroke: driven there by the winch, or by a landing
        if (this.cLock >= P.stroke - 1e-7 && (windOn || (P.gait === 'pogo' && this.contact && this.seq !== 'idle'))) doRelease();
      } else {
        this.winchRate = 0; this.winchI = 0;
        if (!this.contact && this.c < 0.002) { this.ratchet = true; this.cLock = 0; }
      }

      // ---- phases, hops, apex
      const prevPhase = this.phase;
      if (this.fallen) this.phase = 'FALLEN';
      else if (!this.contact) this.phase = 'FLIGHT';
      else if (!this.ratchet) this.phase = 'PUSH';
      else if (this.cd > 0.02 && prevPhase !== 'LOCKED') this.phase = 'COMPRESS';
      else this.phase = 'LOCKED';
      if (prevPhase === 'COMPRESS' && this.phase === 'LOCKED' && this.tdKE > 0.05) {
        const eta = (this.springE(this.cLock) - this.tdE0) / this.tdKE;
        if (eta > 0.1 && eta < 1.2) this.capEta = (this.capEta || 0.7) * 0.6 + eta * 0.4;
        this.tdKE = 0;
      }
      if (prevPhase !== 'FLIGHT' && this.phase === 'FLIGHT') {
        this.hops++; this.lastLiftoff = { t: sim.t, p: this.p.slice(), v: this.v.slice() }; this.curApex = this.p[2]; this.gHop = 0;
        const ke = 0.5 * (P.mB + P.mF) * dot(this.v, this.v);
        this.events.push({ t: sim.t, name: 'liftoff', v: len(this.v), ke });
        this.flightT = 0;
        if (this.tdT !== undefined) { const ts = sim.t - this.tdT; if (ts < 0.15) this.TsEst = (this.TsEst || 0.045) * 0.6 + ts * 0.4; }
        const vz = Math.max(0.5, this.est.v[2]);
        this.launchZ = this.est.p[2]; this.launchVz = this.est.v[2]; this.brake = false;
        this.launchEst = this.est.p.slice(); this.launchLean = Math.asin(Math.min(1, Math.hypot(this.leanRef[0], this.leanRef[1])));
        this.spin = P.scanSpin && !input.scan && !input.camDue ? { yaw0: yawOf(this.est.q), amount: P.scanSpin * DEG, T: Math.max(0.25, 2 * vz / P.g * 0.8), unwrap: yawOf(this.est.q) } : null;
      }
      if (this.phase === 'FLIGHT') { this.curApex = Math.max(this.curApex, this.p[2]); this.flightT = (this.flightT || 0) + dt; }
      if (prevPhase === 'FLIGHT' && this.phase !== 'FLIGHT') {
        const apex = this.curApex - (this.lastLiftoff ? this.lastLiftoff.p[2] : 0);
        const hop = this.lastLiftoff ? Math.hypot(this.p[0] - this.lastLiftoff.p[0], this.p[1] - this.lastLiftoff.p[1]) : 0;
        if (apex > 0.05) { this.lastApex = apex; this.lastHop = hop; }
        this.events.push({ t: sim.t, name: 'touchdown', apex, hop });
        this.spin = null; this.tdT = sim.t;
        if (this.launchEst) this.hopEst = { d: Math.hypot(this.est.p[0] - this.launchEst[0], this.est.p[1] - this.launchEst[1]), lean: this.launchLean, n: (this.hopEst ? this.hopEst.n : 0) + 1 };
        this.tdKE = 0.5 * (P.mB + P.mF) * dot(this.v, this.v); this.tdC0 = this.c; this.tdE0 = this.springE(this.cLock);
        if (this.events.length > 400) this.events.splice(0, 200);
      }
      // fall detection
      const tilt = Math.acos(clamp(u[2], -1, 1));
      if (!this.fallen && ((tilt > 65 * DEG && (this.hullContact || this.contact)) || (tilt > 40 * DEG && this.hullContact))) {
        this.fallT += dt; if (this.fallT > 0.4) { this.fallen = true; this.events.push({ t: sim.t, name: 'fell' }); }
      } else if (!this.fallen) this.fallT = 0;
      if (this.fallen) { this.armed = false; }
      // stable spot memory
      if (this.phase === 'LOCKED' && tilt < 6 * DEG && len(this.v) < 0.1) {
        this.stableT += dt;
        if (this.stableT > 0.5) this.lastStable = { xy: [this.p[0] - rf[0], this.p[1] - rf[1]], yaw: yawOf(this.q) };
      } else this.stableT = 0;

      // ---- power & battery
      let Pp = 0;
      for (let i = 0; i < 4; i++) Pp += this.motorPower(this.T[i]);
      const Pel = P.pFC + P.pESP + (P.fpvOn ? P.pFPV : 0);
      const Ptof = tofPower(P);
      const cm = sim.cam, Pcam = P.camMode === 'off' ? 0 : P.camIdle + (cm && sim.t < cm.busyUntil ? P.camPActive + (cm.timing && cm.timing.led && sim.t < cm.lastT + cm.timing.tGrab ? P.camPLed : 0) : 0);
      const Prad = sim.link ? sim.link.radioPower() : 0;
      const Ptot = Pel + Pp + Pw + Ptof + Prad + Pcam;
      this.Pparts = { electronics: Pel, props: Pp, winch: Pw, tof: Ptof, radio: Prad, camera: Pcam };
      this.E.electronics += Pel * dt; this.E.props += Pp * dt; this.E.winch += Pw * dt; this.E.tof += Ptof * dt; this.E.radio += Prad * dt; this.E.camera += Pcam * dt;
      this.lastP = Ptot; this.lastV = V;
      const I_ = Ptot / V;
      this.I_ = I_;
      this.soc -= I_ * dt / (P.capAh * 3600);
      this.mAh += I_ * dt / 3.6;
      this.dist = (this.dist || 0) + Math.hypot(this.v[0], this.v[1]) * dt;
    }
  }

  // ------------------------------------------------------------- estimator
  class Estimator {
    constructor(robot, hard) {
      this.r = robot;
      const P = robot.P, rng = robot.rng;
      this.q = robot.q.slice(); this.p = robot.p.slice(); this.v = [0, 0, 0];
      if (hard || !this.bg) {
        this.bg = [gauss(rng) * P.gyroBias, gauss(rng) * P.gyroBias, gauss(rng) * P.gyroBias];
        this.ba = [gauss(rng) * P.accBias, gauss(rng) * P.accBias, gauss(rng) * P.accBias];
        // gyro calibration on the bench (robot lying still, motors off): leaves ~0.03 deg/s
        this.bHat = P.gyroCal ? this.bg.map((b) => b + gauss(rng) * 0.03 * DEG) : [0, 0, 0];
      }
      this.gyro = [0, 0, 0]; this.acc = [0, 0, 9.81];
      this.foot = null; this.lastFootZ = robot.p[2] - P.lExt; this.clip = 0; this.clipHop = false;
      this.prevContact = true;
    }
    update(dt, sim) {
      const r = this.r, P = r.P, rng = r.rng;
      // bias random walk
      for (let i = 0; i < 3; i++) this.bg[i] += gauss(rng) * 2e-6;
      const gyro = r.w.map((w, i) => clamp(w + this.bg[i] + gauss(rng) * P.gyroNoise, -2000 * DEG, 2000 * DEG));
      const R = qmat(r.q);
      const fw = sub(r.aPrev, [0, 0, -P.g]);
      let acc = mtv(R, fw).map((a, i) => a + this.ba[i] + gauss(rng) * P.accNoise);
      let clipped = false;
      acc = acc.map((a) => { if (Math.abs(a) > P.accClip) { clipped = true; return Math.sign(a) * P.accClip; } return a; });
      if (clipped) { this.clip++; this.clipHop = true; }
      this.gyro = gyro; this.acc = acc;
      if (P.poseMode === 'truth') {
        this.q = r.q.slice(); this.p = r.p.slice(); this.v = r.v.slice();
        if (r.contact && !this.prevContact) this.lastFootZ = r.p[2] - P.lExt;
        this.prevContact = r.contact;
        return;
      }
      // attitude: gyro + Mahony accel correction while standing still on the foot
      this.bHat = this.bHat || [0, 0, 0];
      let wc = sub(gyro, this.bHat);
      const an = len(acc);
      if (r.contact && r.ratchet && an > 0.85 * P.g && an < 1.15 * P.g) {
        const Rh = qmat(this.q);
        const vEst = [Rh[6], Rh[7], Rh[8]]; // world up expressed in body
        const vMeas = scl(acc, 1 / an);
        const e = crs(vMeas, vEst);
        wc = add(wc, scl(e, P.mahonyKp));
        // Mahony integral: learn the gyro bias while standing (roll/pitch observable via gravity)
        if (P.mahonyKi) for (let i = 0; i < 3; i++) this.bHat[i] -= P.mahonyKi * e[i] * dt;
      }

      this.q = qint(this.q, wc, dt);
      const Rh = qmat(this.q);
      const s = P.lExt - Math.round(r.c / 2e-5) * 2e-5; // leg encoder 0.02 mm
      const sd = this.sPrev === undefined ? 0 : (s - this.sPrev) / dt;
      this.sPrev = s;
      const rfB = [P.legOffset, 0, -s];
      const footSw = r.footN > 0.03;
      if (footSw) {
        if (!this.prevContact || !this.foot) {
          this.foot = add(this.p, mv(Rh, rfB));
          this.lastFootZ = this.foot[2];
          this.clipHop = false;
        }
        // stance kinematics: foot pinned, COM = foot - R*rf, velocity from gyro + leg encoder rate
        this.p = sub(this.foot, mv(Rh, rfB));
        const rCom = scl(rfB, -1);
        this.v = mv(Rh, add(crs(gyro, rCom), [0, 0, sd]));
      } else {
        // lift-off: the leg end stop shares the body's momentum with the foot mass
        if (this.prevContact && this.foot) this.v = scl(this.v, P.liftoffK);
        this.foot = null;
        const aw = add(mv(Rh, acc), [0, 0, -P.g]);
        // zero-velocity update: lying still (gravity-only accel, no rotation)
        // (not while the props carry the weight: a braked fall also reads ~1 g with no rotation)
        const lift = (r.Tcmd || [0]).reduce((x, y) => x + y, 0) > 0.3 * (P.mB + P.mF) * P.g;
        if (!lift && Math.abs(an - P.g) < 0.6 && len(gyro) < 0.15) this.still = (this.still || 0) + dt; else this.still = 0;
        if (this.still > 0.15) this.v = [0, 0, 0];
        else this.v = add(this.v, scl(aw, dt));
        this.p = add(this.p, scl(this.v, dt));
      }
      this.prevContact = footSw;
    }
  }

  // ----------------------------------------------------------------- dToF
  // effective integration window and what it does to range and noise (reference: 20 ms, the old fixed model).
  // Ambient-limited SNR ~ signal*sqrt(t) / sqrt(ambient), signal ~ 1/r^2  =>  range ~ t^(1/4), noise ~ t^(-1/2)
  function tofOpt(P) {
    const per = P.tofZones === 8 ? 1 / 15 : 1 / 60;
    const ti = P.tofMode === 'cont' ? per * 0.95 : Math.min(P.tofInt, per * 0.95);
    const l8 = P.tofModel === 'L8';
    const amb = P.tofAmbientRange >= 4 ? 4 : Math.min(4, P.tofAmbientRange * (l8 ? 285 / 170 : 1));
    return { per, ti, range: Math.min(4, amb * Math.pow(ti / 0.02, 0.25)), noiseK: Math.sqrt(0.02 / ti) * (l8 ? 0.8 : 1), duty: ti / per, l8 };
  }
  // electrical power (estimate): idle + laser/SPAD array while integrating. L8 is the lower-power part per ST.
  function tofPower(P) { const o = tofOpt(P); return 0.012 + (o.l8 ? 0.2 : 0.3) * o.duty + 0.02; }
  class ToF {
    constructor(robot, rng) {
      this.r = robot; this.rng = rng; this.t = 0; this.frames = 0; this.last = null;
    }
    period() { return this.r.P.tofZones === 8 ? 1 / 15 : 1 / 60; }
    capture(sim) {
      const r = this.r, P = r.P, ter = r.ter, rng = this.rng;
      const N = P.tofZones, fov = P.tofFov, zw = fov / N;
      const R = qmat(r.q);
      const cd = Math.cos(P.tofDep), sd = Math.sin(P.tofDep);
      const toWorldDir = (d) => { const dd = [d[0] * cd + d[2] * sd, d[1], -d[0] * sd + d[2] * cd]; return mv(R, dd); };
      const o = add(r.p, mv(R, P.tofPos));
      const wWb = mv(R, r.w);
      const ranges = new Float32Array(N * N), valid = new Uint8Array(N * N), hits = new Float32Array(N * N * 3), mats = new Int8Array(N * N).fill(-1);
      // per zone, up to 4 targets (closest first), like the sensor's multi-target output:
      // distance, sigma (range uncertainty), signal (return strength), reflectance estimate
      const MT = 4, nT = new Uint8Array(N * N), tD = new Float32Array(N * N * MT), tSig = new Float32Array(N * N * MT),
        tSnr = new Float32Array(N * N * MT), tRefl = new Float32Array(N * N * MT), tVeg = new Uint8Array(N * N * MT);
      let dropDark = 0;
      let nv = 0, mn = 99, mx = 0;
      const SUB = 3, sh = [], opt = tofOpt(P);
      for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) {
        const az = (j - (N - 1) / 2) * zw, el = ((N - 1) / 2 - i) * zw;
        let best = -1, bestP = null, bestM = -1, sawDark = false;
        sh.length = 0;
        let sub = 0;
        for (let si = 0; si < SUB; si++) for (let sj = 0; sj < SUB; sj++) {
          const a2 = az + ((sj + 0.5) / SUB - 0.5) * zw, e2 = el + ((si + 0.5) / SUB - 0.5) * zw;
          // motion blur: each sub-ray samples a different instant of the integration window
          const tb = ((sub++ + 0.5) / (SUB * SUB) - 0.5) * opt.ti;
          const d0 = toWorldDir(nrm([1, -Math.tan(a2), Math.tan(e2)]));
          const d = nrm(add(d0, scl(crs(wWb, d0), tb)));
          const os = add(o, scl(r.v, tb));
          const hit = ter.rayAll(os, d, 4.2, rng);
          if (!hit) continue;
          const t = hit.t;
          const hp = add(os, scl(d, t));
          const cosI = Math.max(0.05, Math.abs(dot(hit.n, d)));
          const refl = MATS[hit.mat].refl * (hit.leaf ? 0.8 : cosI);
          const rmax = Math.min(4.0, opt.range * Math.sqrt(refl / 0.5));
          if (t > rmax || t < 0.02) { if (t <= 4.0) sawDark = true; continue; }
          sh.push({ t, w: refl / (t * t), refl: MATS[hit.mat].refl, leaf: !!hit.leaf });
          if (hit.mat === 14) sim.thingSeen(hp);
          if (best < 0 || t < best) { best = t; bestP = hp; bestM = hit.mat; }
        }
        const k = i * N + j;
        if (best > 0) {
          // group the returns into targets the sensor can tell apart (assumed ~0.3 m separation)
          sh.sort((x, y) => x.t - y.t);
          const groups = [];
          for (const h of sh) { const g = groups[groups.length - 1]; if (g && h.t - g[g.length - 1].t < 0.3) g.push(h); else groups.push([h]); }
          const noise = (0.004 + 0.012 * best * (opt.range < 3 ? 1.8 : 1)) * opt.noiseK;
          let n = 0;
          for (const g of groups) {
            if (n >= MT) break;
            let W = 0, m = 0, rf = 0, leaves = 0;
            for (const h of g) { W += h.w; m += h.w * h.t; rf += h.refl; leaves += h.leaf ? 1 : 0; }
            m /= W;
            let v = 0; for (const h of g) v += h.w * (h.t - m) ** 2; v /= W;
            const sig = Math.sqrt(noise * noise + v);
            const snr = W / (SUB * SUB); // return strength: mean refl/t^2 over the zone (0.5 = white wall filling the zone at 1 m)
            if (n > 0 && snr < 0.15 * tSnr[k * MT]) continue;               // weak echoes behind a strong one are lost
            tD[k * MT + n] = Math.max(0.02, m + gauss(rng) * noise);
            tSig[k * MT + n] = sig * (1 + 0.15 * gauss(rng) ** 2);
            tSnr[k * MT + n] = snr;
            tRefl[k * MT + n] = clamp(rf / g.length * (1 + 0.1 * gauss(rng)), 0.01, 1);
            tVeg[k * MT + n] = leaves * 2 > g.length ? 1 : 0;          // truth label, for scoring only
            n++;
          }
          nT[k] = n;
          ranges[k] = tD[k * MT];
          valid[k] = 1; nv++; mn = Math.min(mn, ranges[k]); mx = Math.max(mx, ranges[k]);
          hits[k * 3] = bestP[0]; hits[k * 3 + 1] = bestP[1]; hits[k * 3 + 2] = bestP[2];
          mats[k] = bestM;
        } else if (sawDark) dropDark++;
      }
      this.frames++;
      const e = r.est;
      const frame = { t: sim.t, seq: this.frames, N, fov, dep: P.tofDep, pos: P.tofPos.slice(), ranges, valid, origin: o, hits, mats, dropDark, MT, nT, tD, tSig, tSnr, tRefl, tVeg,
        pHat: e.p.slice(), qHat: e.q.slice(), pTrue: r.p.slice(), qTrue: r.q.slice(), rate: len(e.gyro), rc: r.resetCount || 0, corrA: r.corrA ? { t: r.corrA.t.slice(), th: r.corrA.th } : null, nValid: nv, min: nv ? mn : 0, max: mx };
      this.last = frame;
      return frame;
    }
  }

  // ------------------------------------------------------------- camera
  // ESP32-CAM: OV2640 behind a cheap ~62 deg lens, mounted with the dToF and looking the same way, white flash LED.
  // The image is raytraced pixel by pixel at the real capture resolution. On the robot only cheap per-zone
  // features run (no vector unit on the classic ESP32), and only a label per dToF zone plus a small
  // thumbnail go over the radio. Timing, power and compute numbers are estimates, labelled as such in the UI.
  // how much light there is apart from the robot's own LED (relative units)
  function ambientOf(P, ter) {
    if (P.light === 'dark' || (P.light === 'auto' && ter && ter.kind === 'bunker')) return 0;
    return P.tofAmbientRange >= 3.5 ? 0.06 : P.tofAmbientRange >= 2 ? 0.45 : 1.0;
  }
  // ------------------------------------------------------------- laser line (structured light)
  // A 1 mW (class 2) red line laser sits laserB to the left of the ESP32-CAM, its fan vertical and toed in so it
  // crosses the optical axis at laserZ0. Each camera row sees the line once; the ESP32 finds the brightest column in
  // every row (sub-pixel centroid) and sends only those numbers. The base station intersects each pixel's ray with the
  // laser plane: that triangle (camera, laser, spot) gives the distance. Frame rates and readout are estimates.
  const LASER_MODES = { cif: { W: 400, H: 300, fps: 12, ro: 0.015 }, svga: { W: 800, H: 600, fps: 5, ro: 0.033 }, uxga: { W: 1600, H: 1200, fps: 1.5, ro: 0.066 } };
  const LASER_CAL = { perfect: [0, 0], typical: [0.0005, 0.1 * DEG], sloppy: [0.002, 0.5 * DEG] };
  function laserGeom(P, db = 0, dtoe = 0) {
    const cd = Math.cos(P.tofDep), sd = Math.sin(P.tofDep), f = [cd, 0, -sd], ly = [0, 1, 0], up = [sd, 0, cd], c = P.tofPos;
    const b = P.laserB + db, l = add(c, scl(ly, b));
    let d = nrm(sub(scl(f, P.laserZ0), scl(ly, b)));
    if (dtoe) { const cs = Math.cos(dtoe), sn = Math.sin(dtoe), k = up; d = nrm(add(add(scl(d, cs), scl(crs(k, d), sn)), scl(k, dot(k, d) * (1 - cs)))); }
    const n = nrm(crs(up, d));
    return { f, ly, up, c, l, d, n, b };
  }
  class LaserLine {
    constructor(sim) {
      this.sim = sim; this.state = 'idle'; this.frames = 0; this.lastT = -9; this.busyUntil = 0; this.lastHits = null; this.stats = null; this.progress = 0;
      // the calibration error is fixed for this unit (drawn once)
      const rng = sim.rng; this.calSeed = [gauss(rng), gauss(rng)];
    }
    mode() { return LASER_MODES[this.sim.P.laserRes] || LASER_MODES.svga; }
    calErr() { const e = LASER_CAL[this.sim.P.laserCal] || LASER_CAL.typical; return [e[0] * this.calSeed[0], e[1] * this.calSeed[1]]; }
    // sweep: turn to the start of the sector, then turn slowly through it taking a line every frame
    start() {
      const sim = this.sim, r = sim.robot, P = sim.P;
      if (!P.laser) return { ok: false, why: 'no laser module fitted' };
      this.yaw0 = yawOf(r.est.q); this.state = 'settle'; this.t0 = sim.t; this.frames0 = this.frames; this.progress = 0;
      this.full = P.laserSector >= 2 * Math.PI - 1e-3;
      this.from = this.full ? this.yaw0 : this.yaw0 - P.laserSector / 2; this.to = this.full ? this.yaw0 + 2 * Math.PI : this.yaw0 + P.laserSector / 2;
      this.acc = 0; this.lastYaw = this.yaw0;
      return { ok: true, T: (this.to - this.from) / (P.laserStep * this.mode().fps) };
    }
    stop() { this.state = 'idle'; this.sim.input.yawRate = 0; }
    // runs on the robot (ms tick): drives yaw, triggers frames
    tick(input) {
      const sim = this.sim, r = sim.robot, P = sim.P, M = this.mode();
      if (this.state === 'idle') return;
      input.stick = [0, 0]; input.scan = false; input.jump = false; input.spinCont = false; input.stickW = undefined;
      const yaw = yawOf(r.est.q); let dy = yaw - this.lastYaw; dy = Math.atan2(Math.sin(dy), Math.cos(dy)); this.acc += dy; this.lastYaw = yaw;
      const cur = this.yaw0 + this.acc;
      if (this.state === 'settle') {          // wait until it stands still on its foot
        input.yawRate = 0;
        if ((r.phase === 'LOCKED' && r.contact && len(r.est.gyro) < 0.05 && sim.t - this.t0 > 0.4) || sim.t - this.t0 > 6) this.state = 'turn';
        return;
      }
      if (this.state === 'turn') {             // quickly to the start of the sector
        const e = this.from - cur; input.yawRate = clamp(e * 2, -0.8, 0.8);
        if (Math.abs(e) < 0.4 * DEG) { this.state = 'sweep'; input.yawRate = 0; }
        return;
      }
      if (this.state === 'sweep') {
        input.yawRate = P.laserStep * M.fps;   // one step of yaw per frame
        if (sim.t >= this.busyUntil && sim.t - this.lastT >= 1 / M.fps) this.capture();
        this.progress = clamp((cur - this.from) / (this.to - this.from), 0, 1);
        if (cur >= this.to) this.state = 'back';
        return;
      }
      if (this.state === 'back') {
        const e = this.yaw0 + (this.full ? 2 * Math.PI : 0) - cur;
        input.yawRate = clamp(e * 2, -0.8, 0.8);
        if (Math.abs(e) < 1 * DEG) { this.state = 'idle'; input.yawRate = 0; this.done = sim.t; }
      }
    }
    capture() {
      const sim = this.sim, r = sim.robot, P = sim.P, ter = sim.ter, rng = sim.rng, M = this.mode(), W = M.W, H = M.H;
      const G = laserGeom(P), th = Math.tan(P.camHfov / 2), tv = th * H / W;
      const R0 = qmat(r.q), wW = mv(R0, r.w), amb = ambientOf(P, ter);
      const rows = new Float32Array(H).fill(NaN), truth = [];
      const K = Math.round(H * 1.15); // fan rays: a little more than one per row (rows are found per row on the chip)
      let lit = 0, shadow = 0, dim = 0, sSum = 0;
      for (let k = 0; k < K; k++) {
        const phi = ((k + 0.5) / K - 0.5) * P.laserFan;
        const db = add(scl(G.d, Math.cos(phi)), scl(G.up, Math.sin(phi)));
        // where the beam hits, at the moment this row is read (rolling shutter: the row is only known after a first pass)
        let tb = 0, hit = null, hp = null, Cw = null, R = R0;
        for (let it = 0; it < 2; it++) {
          const rot = scl(wW, tb), ang = len(rot);
          R = ang > 1e-9 ? qmat(qmul(qaxis(rot, ang), r.q)) : R0;
          const pos = add(r.p, scl(r.v, tb));
          const Lw = add(pos, mv(R, G.l)); Cw = add(pos, mv(R, G.c));
          const dw = mv(R, db);
          hit = ter.rayAll(Lw, dw, P.laserMaxR + 0.5, rng); if (!hit) break;
          hp = add(Lw, scl(dw, hit.t));
          const vb = mtv(R, sub(hp, Cw)), a = dot(vb, G.f); if (a < 0.05) { hit = null; break; }
          tb = (((-dot(vb, G.up) / a) / tv + 1) / 2 - 0.5) * M.ro;
        }
        if (!hit) continue;
        const vb = mtv(R, sub(hp, Cw)), a = dot(vb, G.f), u = ((-dot(vb, G.ly) / a) / th + 1) / 2, v = ((-dot(vb, G.up) / a) / tv + 1) / 2;
        if (u < 0 || u >= 1 || v < 0 || v >= 1) continue;
        const dc = len(vb);
        if (dc > P.laserMaxR) continue;
        // the camera must see the spot: anything in between casts a 'laser shadow'
        const toC = nrm(sub(hp, Cw)), oc = ter.rayAll(Cw, toC, dc - 0.004, null);
        if (oc && oc.t < dc - 0.006) { shadow++; continue; }
        // brightness: line power spread over its length (~1/d), Lambertian; ambient light on the same surface competes
        const refl = MATS[hit.mat].refl * (hit.leaf ? 0.8 : 1), cosL = Math.max(0.05, Math.abs(dot(hit.n, mv(R, db)))), cosC = Math.max(0.05, Math.abs(dot(hit.n, toC)));
        const S = refl * cosL / Math.max(0.1, hit.t), A = amb * refl, snr = S / (0.01 + A);
        if (snr < 3) { dim++; continue; }
        // sub-pixel centroid noise: photon/read noise, speckle, a line widened by a grazing view, smear while turning
        const smear = len(r.w) * P.laserTe / (P.camHfov / W);
        const sp = (0.12 + 1.2 / snr + 0.08) / Math.max(0.3, cosC) + 0.05 * smear;
        const row = Math.floor(v * H);
        if (!isNaN(rows[row])) continue;            // one peak per row
        rows[row] = u * W + gauss(rng) * sp;
        truth.push(hp); sSum += sp; lit++;
      }
      this.frames++; this.lastT = sim.t;
      const tProc = W * H * 6 / 240e6 + W * H * 2 / 40e6;     // per-row peak search + reading the frame from PSRAM (estimate)
      this.busyUntil = sim.t + tProc;
      this.lastHits = { t: sim.t, pts: truth, Lw: add(r.p, mv(R0, G.l)) };
      this.stats = { lit, shadow, dim, rows: H, sigPx: lit ? sSum / lit : 0, tProc };
      const e = r.est, fr = sim.tof.last;
      const pose = Object.assign({}, fr, { pHat: e.p.slice(), qHat: e.q.slice(), corrA: r.corrA ? { t: r.corrA.t.slice(), th: r.corrA.th } : null, pTrueC: r.p.slice(), qTrueC: r.q.slice() });
      sim.camOut.push({ kind: 'laser', t: sim.t, ready: sim.t + tProc + M.ro, frame: fr, pose, w: e.gyro.slice(), v: e.v.slice(), ro: M.ro, W, H, rows, hfov: P.camHfov, bytes: 40 + H * 2, truth });
    }
  }
  function hash3(x, y, z) { let h = Math.sin(x * 127.1 + y * 311.7 + z * 74.7) * 43758.5453; return h - Math.floor(h); }
  class Camera {
    constructor(robot, rng) { this.r = robot; this.rng = rng; this.busyUntil = 0; this.lastT = -9; this.captures = 0; this.last = null; this.E = 0; this.timing = null; }
    size(P) { return P.camRes === 'qvga' ? [320, 240] : [160, 120]; }
    // zone (i, j) of the dToF grid -> pixel rectangle (the camera sees a wider field than the dToF)
    zoneRect(P, i, j, W, H) {
      const N = P.tofZones, zw = P.tofFov / N, th = Math.tan(P.camHfov / 2), tv = th * H / W;
      const u = (a) => Math.round(W / 2 - Math.tan(a) / th * W / 2), v = (e) => Math.round(H / 2 - Math.tan(e) / tv * H / 2);
      const az0 = (j - N / 2) * zw, az1 = az0 + zw, el0 = (N / 2 - i) * zw, el1 = el0 - zw;
      return [Math.max(0, Math.min(u(az0), u(az1))), Math.min(W, Math.max(u(az0), u(az1))), Math.max(0, Math.min(v(el0), v(el1))), Math.min(H, Math.max(v(el0), v(el1)))];
    }
    capture(sim, frame) {
      const r = this.r, P = r.P, ter = r.ter, rng = this.rng;
      const [W, H] = this.size(P);
      const R = qmat(r.q), cd = Math.cos(P.tofDep), sd = Math.sin(P.tofDep);
      const o = add(r.p, mv(R, P.tofPos));
      const th = Math.tan(P.camHfov / 2), tv = th * H / W;
      const amb = ambientOf(P, ter);  // indoors dim / overcast / sun / none
      const led = P.camLed === 'on' || (P.camLed === 'auto' && amb < 0.3) ? 1 : 0;
      const img = new Float32Array(W * H * 3), truthVeg = new Uint8Array(W * H);
      let lum = 0;
      // rolling shutter: rows are read out one after another; each pixel also integrates over the exposure
      // (taken from the previous auto-exposure state, as a real camera does), so motion smears and skews
      const te = this.te || 0.004, ro = P.camReadout, w = r.w, vW = r.v;
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
        const dt = ((y + 0.5) / H - 0.5) * ro + (rng() - 0.5) * te;
        const dc = nrm([1, -((x + 0.5) / W * 2 - 1) * th, -((y + 0.5) / H * 2 - 1) * tv]);
        let db = [dc[0] * cd + dc[2] * sd, dc[1], -dc[0] * sd + dc[2] * cd];
        db = add(db, scl(crs(w, db), dt));
        const d = nrm(mv(R, db)), os = add(o, scl(vW, dt));
        const h = ter.rayAll(os, d, 9, rng), k = (y * W + x) * 3;
        let c;
        if (!h) { c = amb > 0.3 ? [0.62 * amb, 0.72 * amb, 0.86 * amb] : [0, 0, 0]; }
        else {
          const hp = add(os, scl(d, h.t)), m = MATS[h.mat];
          let al = m.col.slice();
          // surface texture: grass blades vary, wood has grain, stone and concrete are speckled
          const nz = hash3(Math.floor(hp[0] * 90), Math.floor(hp[1] * 90), Math.floor(hp[2] * 90));
          if (h.leaf) { const v = 0.6 + 0.8 * nz; al = [al[0] * v * 0.9, al[1] * v * 1.1, al[2] * v * 0.8]; truthVeg[y * W + x] = 1; }
          else if (h.mat === 10) { const g = 0.85 + 0.15 * Math.sin((hp[0] + hp[1]) * 140 + nz * 2); al = al.map((a) => a * g); }
          else al = al.map((a) => a * (0.85 + 0.3 * nz));
          if (h.mat === 11) truthVeg[y * W + x] = 1;
          if (h.mat === 14 && ((x + y) & 7) === 0) sim.thingSeen(hp);
          const cosI = Math.max(0, Math.abs(dot(h.n, d)));
          const E = amb * (0.55 + 0.45 * Math.max(0, h.n[2])) + led * P.camLedK * cosI / (h.t * h.t + 0.05);
          c = al.map((a) => a * E);
        }
        img[k] = c[0]; img[k + 1] = c[1]; img[k + 2] = c[2]; lum += (c[0] + c[1] + c[2]) / 3;
      }
      // auto exposure / gain, then sensor noise (worse at high gain) and RGB565 quantisation
      lum /= W * H;
      // auto exposure: mean towards mid-grey, but keep the brightest tenth out of clipping (LED right in front of grass)
      const ls = []; for (let k = 0; k < img.length; k += 3 * 7) ls.push((img[k] + img[k + 1] + img[k + 2]) / 3);
      ls.sort((x, y) => x - y); const p90 = ls[Math.floor(ls.length * 0.9)] || 1e-4;
      const gain = clamp(Math.min(0.18 / Math.max(1e-4, lum), 0.85 / Math.max(1e-4, p90)), 0.01, P.camMaxGain * P.camMaxExp / 0.002);
      // split into exposure time (up to one frame) and analog gain; 'gain' 1 = 2 ms at unity analog gain
      const teNew = clamp(gain * 0.002, 0.0001, P.camMaxExp), ga = Math.max(1, gain * 0.002 / teNew);
      this.te = teNew; this.ga = ga;
      const nsd = 0.004 + 0.004 * ga;
      for (let k = 0; k < img.length; k++) {
        const q = (k % 3) === 1 ? 63 : 31;
        // sensor noise on the linear signal, then the sensor's gamma curve (~1/2.2), then RGB565
        const lin = clamp(img[k] * gain + gauss(rng) * nsd, 0, 1);
        img[k] = Math.round(Math.pow(lin, 1 / 2.2) * q) / q;
      }
      // ---- on-board features on a tile grid over the whole picture (20x15 by default) (what the ESP32 can afford)
      const GX = P.camGX, GY = Math.round(P.camGX * 0.75), labels = new Int8Array(GX * GY).fill(-1), conf = new Float32Array(GX * GY), feat = [], zoneTruth = new Float32Array(GX * GY);
      let px = 0;
      for (let i = 0; i < GY; i++) for (let j = 0; j < GX; j++) {
        const x0 = Math.floor(j * W / GX), x1 = Math.floor((j + 1) * W / GX), y0 = Math.floor(i * H / GY), y1 = Math.floor((i + 1) * H / GY);
        let sr = 0, sg = 0, sb = 0, n = 0, lap = 0, jxx = 0, jyy = 0, jxy = 0, tv2 = 0;
        for (let y = Math.max(1, y0); y < Math.min(H - 1, y1); y++) for (let x = Math.max(1, x0); x < Math.min(W - 1, x1); x++) {
          const k = (y * W + x) * 3, L = (q) => img[q] + img[q + 1] + img[q + 2];
          sr += img[k]; sg += img[k + 1]; sb += img[k + 2]; n++;
          const c0 = L(k), cl = L(k - 3), cr = L(k + 3), cu = L(k - W * 3), cdn = L(k + W * 3);
          lap += Math.abs(4 * c0 - cl - cr - cu - cdn);
          const gx = cr - cl, gy = cdn - cu; jxx += gx * gx; jyy += gy * gy; jxy += gx * gy;
          tv2 += truthVeg[y * W + x];
        }
        px += n;
        if (!n) continue;
        const mr = sr / n, mg = sg / n, mb = sb / n, ml = (mr + mg + mb) / 3;
        const green = mg / Math.max(1e-3, mr + mg + mb) - 1 / 3;   // chromaticity: grass is green, wood is brown
        const tex = lap / n / Math.max(0.05, ml * 3);               // fine texture relative to brightness
        const coh = Math.sqrt((jxx - jyy) ** 2 + 4 * jxy * jxy) / Math.max(1e-6, jxx + jyy); // 1 = parallel edges (slats)
        const k = i * GX + j;
        zoneTruth[k] = tv2 / n;
        feat.push({ k, green, tex, coh, ml });
        if (ml < 0.12 || ga >= P.camMaxGain * 0.98 && ml < 0.3) continue;  // too dark (or all noise) to say
        // logistic score fitted on simulated captures (grass vs everything else): after the sensor's gamma curve the
        // green chromaticity alone separates them; texture and straight parallel edges only nudge it
        const score = 180.6 * green - 2.46 * tex - 1.66 * coh - 4.84;
        labels[k] = score > 1 ? 1 : score < -1 ? 0 : -1;                    // 1 vegetation, 0 not vegetation
        conf[k] = clamp(Math.abs(score) / 3, 0, 1) * clamp((ml - 0.12) / 0.25, 0.2, 1);
      }
      // thumbnail for the base station (80x60, box filtered); its JPEG is assumed ~2.5 kB
      const TW = 80, TH = 60, thumb = new Uint8Array(TW * TH * 3), fx = W / TW, fy = H / TH;
      for (let y = 0; y < TH; y++) for (let x = 0; x < TW; x++) for (let c = 0; c < 3; c++) {
        let a = 0, m = 0; for (let yy = Math.floor(y * fy); yy < Math.floor((y + 1) * fy); yy++) for (let xx = Math.floor(x * fx); xx < Math.floor((x + 1) * fx); xx++) { a += img[(yy * W + xx) * 3 + c]; m++; }
        thumb[(y * TW + x) * 3 + c] = Math.round(a / m * 255);
      }
      // ---- time and energy on the ESP32 (estimates): grab with flash (2 frames to settle exposure), features, JPEG
      const tGrab = (W > 200 ? 0.05 : 0.03) * (led ? 2 : 1.3) + teNew;
      const tFeat = px * P.camCycPx / 240e6 + W * H * 2 / 40e6;  // compute + reading the frame buffer from PSRAM
      const tJpeg = TW * TH * 150 / 240e6;
      const tTot = tGrab + tFeat + tJpeg;
      this.captures++; this.lastT = sim.t; this.busyUntil = sim.t + tTot;
      const blurPx = len(w) * teNew / (P.camHfov / W), skewPx = Math.abs(w[2]) * ro / (P.camHfov / W);
      this.timing = { tGrab, tFeat, tJpeg, tTot, gain, led, W, H, px, te: teNew, ga, blurPx, skewPx, where: r.phase === 'FLIGHT' ? 'apex' : 'standing', h: r.p[2] - (r.est.lastFootZ || 0) };
      // the full picture stays on the robot's microSD card (JPEG, ~10-20 kB) and is fetched after the run
      const full = new Uint8Array(W * H * 3); for (let i = 0; i < full.length; i++) full[i] = Math.round(clamp(img[i], 0, 1) * 255);
      this.last = { t: sim.t, img, W, H, labels, conf, feat, zoneTruth, thumb, TW, TH, GX, GY, gain, led };
      const e = r.est, pose = Object.assign({}, frame, { pHat: e.p.slice(), qHat: e.q.slice(), pTrueC: r.p.slice(), qTrueC: r.q.slice(), corrA: r.corrA ? { t: r.corrA.t.slice(), th: r.corrA.th } : null });
      return { kind: 'cam', t: sim.t, ready: sim.t + tTot, frame, pose, w: e.gyro.slice(), ro, gain, led, blurPx, labels, conf, thumb, TW, TH, GX, GY, full, FW: W, FH: H, hfov: P.camHfov, bytes: 16 + GX * GY * 2 + 2500, zoneTruth };
    }
  }

  // ----------------------------------------------------------------- link
  class Link {
    constructor(sim, rng) {
      this.sim = sim; this.rng = rng;
      this.queue = []; this.busyUntil = 0; this.inflight = null;
      this.tx = 0; this.rx = 0; this.lost = 0; this.retries = 0; this.bytesRx = 0;
      this.rssi = -40; this.fade = 0; this.obsLoss = 0; this.dist = 0; this.per = 0;
      this.latency = 0; this.lastRxT = 0; this.rxLog = []; this.maxQueue = 6000;
      this.txTime = 0;
    }
    basePos() { return this.sim.base; }
    // one radio hop: free-space-ish path loss plus what solid stuff is in the way (capped: diffraction finds a way,
    // but underground with no openings the cap is much higher)
    hopLoss(a, b, lowEnd) {
      const P = this.sim.P, ter = this.sim.ter, d = Math.max(0.3, len(sub(a, b)));
      let blocked = 0; const n = Math.ceil(d / 0.05);
      for (let i = 1; i < n; i++) { const t = i / n; if (ter.solidAt([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t])) blocked += d / n; }
      const cap = ter.kind === 'bunker' ? 110 : 45;
      const obs = Math.min(cap, blocked * P.wallLossPerM + (blocked > 0 ? 6 : 0)) + (lowEnd ? 4 : 0);
      return { rssi: P.txPower + 2 + 2 - (40 + 10 * P.pathN * Math.log10(d)) - obs, obs, d };
    }
    updateChannel(dt) {
      const sim = this.sim, r = sim.robot, P = r.P, ter = sim.ter;
      const a = add(r.p, [0, 0, 0.08]);
      const nodes = [[sim.base[0], sim.base[1], ter.height(sim.base[0], sim.base[1]) + P.baseHeight]].concat((sim.relays || []).map((q) => q.p));
      // relay chain: best bottleneck signal from each node back to the base (links between nodes are cached)
      if (this.relVer !== sim.relayVer) {
        this.relVer = sim.relayVer; const m = nodes.length, best = new Array(m).fill(-999); best[0] = 99;
        const L = []; for (let i = 0; i < m; i++) { L.push([]); for (let j = 0; j < m; j++) L[i].push(i === j ? 99 : this.hopLoss(nodes[i], nodes[j], true).rssi); }
        for (let it = 0; it < m; it++) for (let i = 1; i < m; i++) for (let j = 0; j < m; j++) if (i !== j) best[i] = Math.max(best[i], Math.min(best[j], L[i][j]));
        this.nodeLinks = [];
        for (let i = 1; i < m; i++) { let bj = 0, bl = -999; for (let j = 0; j < m; j++) if (j !== i) { const v = Math.min(best[j], L[i][j]); if (v > bl) { bl = v; bj = j; } } this.nodeLinks.push({ from: i, to: bj, rssi: best[i] }); }
        this.nodeBest = best; this.nodes = nodes;
      }
      const ground = r.p[2] - ter.height(r.p[0], r.p[1]) < 0.4;
      let bestR = -999, via = 0, h0 = null;
      for (let i = 0; i < nodes.length; i++) { const h = this.hopLoss(a, nodes[i], ground); const v = Math.min(h.rssi, this.nodeBest[i]); if (i === 0) h0 = h; if (v > bestR) { bestR = v; via = i; } }
      this.fade = this.fade * 0.98 + gauss(this.rng) * P.fadingSigma * Math.sqrt(1 - 0.98 * 0.98);
      this.obsLoss = h0.obs; this.dist = h0.d; this.via = via;
      this.rssi = bestR + this.fade;
      if (sim.t < (sim.jamUntil || 0)) this.rssi = -120;   // something is very close to the antenna
      this.per = 1 / (1 + Math.exp((this.rssi + 91) / 2));
    }
    push(frame) {
      // dToF frame: pose + per zone a status byte and ~5 bytes per target; camera packets carry their own size
      let bytes = frame.kind ? frame.bytes : 36 + frame.N * frame.N;
      if (!frame.kind) for (let k = 0; k < frame.N * frame.N; k++) bytes += 5 * (frame.nT ? frame.nT[k] : 1);
      frame.bytes = bytes;
      this.queue.push(frame);
      if (this.queue.length > this.maxQueue) { this.queue.shift(); this.lost++; }
    }
    radioPower() { return (this.sim.t < this.busyUntil) ? 0.6 : 0.0; }
    process(t) {
      const P = this.sim.robot.P;
      if (this.inflight && t >= this.inflight.done) {
        const f = this.inflight;
        if (this.rng() > this.per) {
          this.rx++; this.bytesRx += f.bytes; this.latency = t + 0.002 - f.t; this.lastAckT = t; // the robot sees the ESP-NOW ACK
          this.rxLog.push({ t, b: f.bytes });
          if (f.frame.kind === 'cam') this.sim.base_receive_cam(f.frame, t); else if (f.frame.kind === 'laser') this.sim.base_receive_laser(f.frame, t); else this.sim.base_receive(f.frame, t);
          this.queue.shift();
        } else {
          f.tries++; this.retries++;
          if (f.tries > 3) {
            if (P.storeForward) { f.frame._backoff = t + 0.05; }
            else { this.queue.shift(); this.lost++; }
          }
          if (f.tries > 3) f.tries = 0;
        }
        this.inflight = null;
      }
      if (!this.inflight && this.queue.length && t >= this.busyUntil) {
        const fr = this.queue[0];
        if (fr._backoff && t < fr._backoff) return;
        const air = 0.0004 + fr.bytes * 8 / 1e6;
        this.inflight = { frame: fr, done: t + air, bytes: fr.bytes, t: fr.t, tries: (this._tries || 0) };
        this.busyUntil = t + air + 0.0002 + this.rng() * 0.0005;
        this.tx++; this.txTime += air;
      }
      while (this.rxLog.length && this.rxLog[0].t < t - 1) this.rxLog.shift();
    }
    throughput() { return this.rxLog.reduce((a, b) => a + b.b, 0) * 8 / 1000; }
  }

  // ---------------------------------------------------------------- mapper
  class Mapper {
    // Sparse 3D occupancy (log-odds) built only from received packets.
    //  - points: one per voxel, the running mean of the real hits that landed in it
    //  - surface: triangles taken straight from the 8x8 zone grid of each frame
    //    (neighbouring zones that hit the same surface), vertices = voxel means.
    //    No smoothing, no iso-surface: a triangle exists only where the sensor saw one.
    //  - carving: rays that pass through a voxel lower its log-odds, so phantoms and
    //    stale points (and their triangles) disappear.
    constructor(ter, res, cone = true) {
      this.ter = ter; this.res = res;
      this.o = [ter.o, ter.o, -0.6];
      this.nx = Math.round(ter.size / res); this.ny = this.nx; this.nz = Math.round(7.2 / res);
      this.C = Math.max(16, Math.round(0.8 / res));   // mesh chunks stay >= 0.8 m across at any cell size
      // fine cells (< 3 cm): neighbourhood statistics (normals, nearest neighbour for scan matching) come from a 5 cm
      // grid of running moments of the cell means instead of looping over thousands of fine cells
      this.fine = res < 0.029; this.mgr = 0.05; this.mg = new Map(); this.mgN = new Map();
      this.ncx = Math.ceil(this.nx / this.C); this.ncy = Math.ceil(this.ny / this.C);
      this.map = new Map();            // voxel id -> slot
      this.cap = 0; this.n = 0; this.grow(65536);
      this.tris = new Set();           // "a,b,c" slot triples (sorted)
      this.chunkTris = new Map();      // chunk -> [[a,b,c], ...]
      this.dirty = new Set();
      this.frames = 0; this.trail = []; this.hits = 0;
      this.iso = 0.4; this.lHit = 0.85; this.lMiss = 0.35; this.lMin = -2; this.lMax = 3.5;
      this.version = 0;                // bumps when point visibility/positions change
      this.coarse = new Map(); this.cr = 0.15; this.nrmCache = new Map(); // coarse cells for scan matching
      this.nRaw = 0; this.rawCap = 0; this.cone = cone; this.dark = new Map();
      this.refine = { minConf: 0.12, outliers: true, smooth: true, priority: true, layers: true }; this.nmsCache = new Map();
      this.triRange = 2.5;             // m: beyond this the 8x8 grid is too sparse to triangulate
    }
    grow(n) {
      const cp = (A, B) => { if (A) B.set(A); return B; };
      this.L = cp(this.L, new Float32Array(n)); this.S = cp(this.S, new Float32Array(n * 3));
      this.cnt = cp(this.cnt, new Uint16Array(n)); this.vid = cp(this.vid, new Float64Array(n)); this.lf = cp(this.lf, new Int32Array(n));
      // per-cell evidence: weight of the position mean, pass-throughs, footprint, excess sigma, signal, reflectance, multi-target hits
      this.W = cp(this.W, new Float32Array(n)); this.miss = cp(this.miss, new Uint16Array(n)); this.foot = cp(this.foot, new Float32Array(n));
      this.xsig = cp(this.xsig, new Float32Array(n)); this.snr = cp(this.snr, new Float32Array(n)); this.refl = cp(this.refl, new Float32Array(n));
      this.multi = cp(this.multi, new Uint16Array(n)); this.vegT = cp(this.vegT, new Uint16Array(n)); this.nx2 = cp(this.nx2, new Uint16Array(n));
      // camera evidence per cell: label votes (vegetation / not) and the average photo colour
      this.camV = cp(this.camV, new Float32Array(n)); this.camS = cp(this.camS, new Float32Array(n));
      this.cR = cp(this.cR, new Float32Array(n)); this.cG = cp(this.cG, new Float32Array(n)); this.cB = cp(this.cB, new Float32Array(n)); this.cW = cp(this.cW, new Float32Array(n));
      this.mgP = cp(this.mgP, new Float32Array(n * 3)); this.mgOn = cp(this.mgOn, new Uint8Array(n));
      this.tc = this.tc || []; this.cap = n;
    }
    get np() { return this.n; }
    id(i, j, k) { return (k * this.ny + j) * this.nx + i; }
    chunkOf(i, j, k) { const C = this.C; return (((k / C) | 0) * this.ncy + ((j / C) | 0)) * this.ncx + ((i / C) | 0); }
    vox(p) {
      const i = Math.floor((p[0] - this.o[0]) / this.res), j = Math.floor((p[1] - this.o[1]) / this.res), k = Math.floor((p[2] - this.o[2]) / this.res);
      if (i < 0 || j < 0 || k < 0 || i >= this.nx || j >= this.ny || k >= this.nz) return null;
      return [i, j, k];
    }
    slot(v, create) {
      const id = this.id(v[0], v[1], v[2]);
      let s = this.map.get(id);
      if (s === undefined && create) {
        if (this.n >= this.cap) this.grow(this.cap * 2);
        s = this.n++; this.map.set(id, s); this.vid[s] = id; this.L[s] = 0; this.cnt[s] = 0; this.W[s] = 0; this.miss[s] = 0; this.foot[s] = 99;
        this.camV[s] = this.camS[s] = this.cW[s] = 0; this.nx2[s] = 0;
        this.tc[s] = [this.chunkOf(v[0], v[1], v[2])];
        this.S[s * 3] = this.S[s * 3 + 1] = this.S[s * 3 + 2] = 0;
        const ck = this.ckey(v);
        let cl = this.coarse.get(ck); if (!cl) this.coarse.set(ck, (cl = [])); cl.push(s);
      }
      return s;
    }
    occupied(s) { return this.L[s] > this.iso; }
    // ---- 5 cm moment grid (fine mode only) ----
    mgKey(x, y, z) { const r = this.mgr; return (Math.floor((z - this.o[2]) / r) * 2048 + Math.floor((y - this.o[1]) / r)) * 2048 + Math.floor((x - this.o[0]) / r); }
    mgAdd(x, y, z, sg, s) {
      const k = this.mgKey(x, y, z); let m = this.mg.get(k);
      if (!m) { m = { a: new Float64Array(10), rep: s, repC: 0, lf: 0 }; this.mg.set(k, m); }
      const a = m.a; a[0] += sg; a[1] += sg * x; a[2] += sg * y; a[3] += sg * z;
      a[4] += sg * x * x; a[5] += sg * x * y; a[6] += sg * x * z; a[7] += sg * y * y; a[8] += sg * y * z; a[9] += sg * z * z;
      if (sg > 0) { if (this.cnt[s] >= m.repC || this.L[m.rep] <= this.iso) { m.rep = s; m.repC = this.cnt[s]; } m.lf = Math.max(m.lf, this.lf[s]); }
    }
    // keep the moment grid in step with a cell's mean and visibility
    mgSync(s) {
      if (!this.fine) return;
      const P = this.mgP, i = s * 3;
      if (this.mgOn[s]) this.mgAdd(P[i], P[i + 1], P[i + 2], -1, s);
      if (this.L[s] > this.iso) { const c = this.W[s] || 1; P[i] = this.S[i] / c; P[i + 1] = this.S[i + 1] / c; P[i + 2] = this.S[i + 2] / c; this.mgAdd(P[i], P[i + 1], P[i + 2], 1, s); this.mgOn[s] = 1; }
      else this.mgOn[s] = 0;
    }
    mgNormal(x, y, z) {
      const r = this.mgr, i0 = Math.floor((x - this.o[0]) / r), j0 = Math.floor((y - this.o[1]) / r), k0 = Math.floor((z - this.o[2]) / r), key = (k0 * 2048 + j0) * 2048 + i0;
      const hit = this.mgN.get(key); if (hit && this.frames - hit.f < 30) return hit;
      const A = new Float64Array(10);
      for (let dk = -1; dk <= 1; dk++) for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
        const m = this.mg.get(((k0 + dk) * 2048 + j0 + dj) * 2048 + i0 + di); if (!m) continue; for (let q = 0; q < 10; q++) A[q] += m.a[q];
      }
      const nb = Math.round(A[0]); let n = null, plan = 0, mm = null, sd = 0;
      if (nb >= 5) {
        mm = [A[1] / A[0], A[2] / A[0], A[3] / A[0]];
        const C = [A[4] - A[0] * mm[0] * mm[0], A[5] - A[0] * mm[0] * mm[1], A[6] - A[0] * mm[0] * mm[2], 0, A[7] - A[0] * mm[1] * mm[1], A[8] - A[0] * mm[1] * mm[2], 0, 0, A[9] - A[0] * mm[2] * mm[2]];
        C[3] = C[1]; C[6] = C[2]; C[7] = C[5];
        const { val, vec } = eig3(C);
        plan = val[1] > 1e-9 ? clamp(1 - val[0] / val[1], 0, 1) : 0;
        if (val[0] < 0.15 * val[1] && val[1] > 1e-6) n = vec[0];
        sd = Math.sqrt(Math.max(0, val[0]) / nb);
      }
      const res = { f: this.frames, n, plan, m: mm, nb, sd }; this.mgN.set(key, res); return res;
    }
    // every measured target, as measured (the archive the cells are derived from)
    addRaw(p, foot, xs, snr, refl, t, nt) {
      if (this.nRaw >= this.rawCap) {
        const cap = Math.max(65536, this.rawCap * 2), a = new Float32Array(cap * 3), b = new Float32Array(cap * 4);
        if (this.raw) { a.set(this.raw); b.set(this.rawA); }
        this.raw = a; this.rawA = b; this.rawCap = cap;
      }
      const i = this.nRaw++;
      this.raw[i * 3] = p[0]; this.raw[i * 3 + 1] = p[1]; this.raw[i * 3 + 2] = p[2];
      this.rawA[i * 4] = foot; this.rawA[i * 4 + 1] = xs; this.rawA[i * 4 + 2] = refl; this.rawA[i * 4 + 3] = t + (nt > 1 ? 0.5 : 0);
    }
    // ---- surface refinement for display (the cells themselves are never deleted by this) ----------
    // confidence 0..1: seen often, never contradicted, seen up close, a tight range, and backed by neighbours
    conf(s) {
      const h = this.cnt[s]; if (!h) return 0;
      const pc = this.nrmCache.get(s) || (this.normalAt(s), this.nrmCache.get(s)), nb = pc ? pc.nb : 0;
      const ratio = h / (h + this.miss[s]);
      return Math.sqrt(1 - Math.exp(-h / 3)) * ratio * Math.pow(clamp(0.06 / this.foot[s], 0.2, 1), 0.3) / Math.sqrt(1 + this.xsig[s] / 0.03) * clamp((nb - 1) / 5, 0, 1);
    }
    // statistical outlier: too few neighbours within 20 cm (radius filter), or sticking out of the local plane by
    // more than 2.5 standard deviations of that plane (statistical filter)
    outlier(s) {
      const pc = this.nrmCache.get(s) || (this.normalAt(s), this.nrmCache.get(s));
      if (!pc || pc.nb < 4) return true;
      if (pc.n && pc.m) { const q = this._oq || (this._oq = [0, 0, 0]); this.pos(s, q, 0); const d = Math.abs((q[0] - pc.m[0]) * pc.n[0] + (q[1] - pc.m[1]) * pc.n[1] + (q[2] - pc.m[2]) * pc.n[2]); if (d > Math.max(0.025, 2.5 * pc.sd)) return true; }
      return false;
    }
    // a second, weaker copy of a surface a few cm off along its normal (left by pose drift on a later pass):
    // the better-supported layer wins, the other one is hidden (non-maximum suppression along the normal)
    shadowed(s) {
      if (this.fine) return false;   // layer suppression needs the per-cell neighbourhood: off for fine cells
      const hc = this.nmsCache.get(s); if (hc && this.frames - hc.f < 45) return hc.v;
      let v = false;
      const pc = this.nrmCache.get(s) || (this.normalAt(s), this.nrmCache.get(s));
      if (pc && pc.n) {
        const n = pc.n, q = [0, 0, 0], t = [0, 0, 0]; this.pos(s, q, 0);
        const me = this.cnt[s] * this.conf(s), c = this.cijk(q);
        outer: for (let dk = -1; dk <= 1; dk++) for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
          const cl = this.coarse.get(this.ckeyIJK(c[0] + di, c[1] + dj, c[2] + dk)); if (!cl) continue;
          for (const u of cl) {
            if (u === s || this.L[u] <= this.iso) continue;
            this.pos(u, t, 0);
            const dx = t[0] - q[0], dy = t[1] - q[1], dz = t[2] - q[2], along = dx * n[0] + dy * n[1] + dz * n[2];
            if (Math.abs(along) < 0.025 || Math.abs(along) > 0.14) continue;
            const lat = Math.hypot(dx - along * n[0], dy - along * n[1], dz - along * n[2]); if (lat > 0.06) continue;
            const pu = this.nrmCache.get(u); if (pu && pu.n && Math.abs(pu.n[0] * n[0] + pu.n[1] * n[1] + pu.n[2] * n[2]) < 0.8) continue;
            if (this.cnt[u] * this.conf(u) > me * 1.5) { v = true; break outer; }
          }
        }
      }
      this.nmsCache.set(s, { f: this.frames, v });
      return v;
    }
    show(s) {
      if (this.L[s] <= this.iso) return false;
      const R = this.refine; if (!R) return true;
      if (R.outliers && this.outlier(s)) return false;
      if (R.layers && this.shadowed(s)) return false;
      return !(R.minConf > 0) || this.conf(s) >= R.minConf;
    }
    // display position: on a clearly planar patch, pulled onto the fitted plane (moving-least-squares style)
    dispPos(s, out, o3) {
      this.pos(s, out, o3);
      const R = this.refine; if (!R || !R.smooth) return;
      const pc = this.nrmCache.get(s); if (!pc || !pc.n || !pc.m || pc.plan < 0.8 || pc.nb < 6) return;
      const n = pc.n, d = (out[o3] - pc.m[0]) * n[0] + (out[o3 + 1] - pc.m[1]) * n[1] + (out[o3 + 2] - pc.m[2]) * n[2];
      out[o3] -= d * n[0]; out[o3 + 1] -= d * n[1]; out[o3 + 2] -= d * n[2];
    }
    // evidence summary of a cell
    attr(s) {
      const h = this.cnt[s], m = this.miss[s];
      const nrm0 = this.normalAt(s), pl = this.nrmCache.get(s);
      return { hits: h, misses: m, ratio: h / Math.max(1, h + m), foot: this.foot[s], xsig: this.xsig[s], snr: this.snr[s], refl: this.refl[s],
        multi: this.multi[s] / Math.max(1, h), plan: pl ? pl.plan : 0, n: nrm0, truthVeg: this.vegT[s] / Math.max(1, h) };
    }
    // surface / vegetation / uncertain from the sensor evidence (no truth used)
    // fused: dToF evidence plus camera votes, added as log-odds (independent sensors)
    classify(s) {
      const cv = this.camV[s], cs = this.camS[s];
      if (!this.fuseCam || cv + cs < 0.03) return this.classifyTof(s);
      const tl = this.tofLogOdds(s), cl = 1.5 * Math.log((cv + 0.05) / (cs + 0.05)), L = tl + cl;
      return L > 1 ? 1 : L < -1 ? 0 : 2;
    }
    classifyCam(s) { const cv = this.camV[s], cs = this.camS[s]; if (cv + cs < 0.03) return 2; const l = Math.log((cv + 0.05) / (cs + 0.05)); return l > 0.8 ? 1 : l < -0.8 ? 0 : 2; }
    // capped: range spread alone cannot tell grass from a slatted pallet, so it never outvotes the camera
    tofLogOdds(s) { const v = this.tofScore(s); return v < 0 ? 0 : clamp((v - 0.65) * 3, -2, 1.6); }
    tofScore(s) {
      const h = this.cnt[s]; if (!h) return -1;
      const xs = this.xsig[s], ratio = h / (h + this.miss[s]), mu = this.multi[s] / h;
      const pc = this.nrmCache.get(s) || (this.normalAt(s), this.nrmCache.get(s)), plan = pc ? pc.plan : 0.5;
      return clamp((xs - 0.02) / 0.05, 0, 1.5) + 0.6 * clamp((0.6 - ratio) / 0.4, 0, 1) + 0.5 * mu + 0.5 * clamp((0.85 - plan) / 0.4, 0, 1);
    }
    classifyTof(s) {
      const h = this.cnt[s]; if (!h) return 2;
      const xs = this.xsig[s], ratio = h / (h + this.miss[s]), mu = this.multi[s] / h;
      const pc = this.nrmCache.get(s) || (this.normalAt(s), this.nrmCache.get(s)), plan = pc ? pc.plan : 0.5;
      // range spread inside the zone (excess sigma) is the strongest cue; flicker, multiple echoes and a ragged shape add to it
      const v = clamp((xs - 0.02) / 0.05, 0, 1.5) + 0.6 * clamp((0.6 - ratio) / 0.4, 0, 1) + 0.5 * mu + 0.5 * clamp((0.85 - plan) / 0.4, 0, 1);
      return v > 0.9 ? 1 : v < 0.4 ? 0 : 2; // 0 surface, 1 vegetation, 2 uncertain
    }
    // coarse cell key of a fine voxel (cells of cr metres)
    ckey(v) {
      const f = this.cr / this.res;
      return this.ckeyIJK(Math.floor(v[0] / f), Math.floor(v[1] / f), Math.floor(v[2] / f));
    }
    ckeyIJK(i, j, k) { return (k * 4096 + j) * 4096 + i; }
    cijk(p) { return [Math.floor((p[0] - this.o[0]) / this.cr), Math.floor((p[1] - this.o[1]) / this.cr), Math.floor((p[2] - this.o[2]) / this.cr)]; }
    // nearest occupied cell mean within rmax (searches the 27 coarse cells around p)
    nearest(p, rmax, out, minFrame = -1) {
      if (this.fine) {
        // on the 5 cm summary: nearest cell mean of the moment grid (what a real matcher would use: a downsampled map)
        const r = this.mgr, i0 = Math.floor((p[0] - this.o[0]) / r), j0 = Math.floor((p[1] - this.o[1]) / r), k0 = Math.floor((p[2] - this.o[2]) / r);
        const R = Math.min(4, Math.ceil(rmax / r)); let best = -1, bd = rmax * rmax, bx = 0, by = 0, bz = 0;
        for (let dk = -R; dk <= R; dk++) for (let dj = -R; dj <= R; dj++) for (let di = -R; di <= R; di++) {
          const m = this.mg.get(((k0 + dk) * 2048 + j0 + dj) * 2048 + i0 + di); if (!m || m.a[0] < 0.5 || m.lf < minFrame) continue;
          const x = m.a[1] / m.a[0], y = m.a[2] / m.a[0], z = m.a[3] / m.a[0], d2 = (x - p[0]) ** 2 + (y - p[1]) ** 2 + (z - p[2]) ** 2;
          if (d2 < bd && this.L[m.rep] > this.iso) { bd = d2; best = m.rep; bx = x; by = y; bz = z; }
        }
        if (best >= 0 && out) { out[0] = bx; out[1] = by; out[2] = bz; }
        return best;
      }
      const c = this.cijk(p); let best = -1, bd = rmax * rmax;
      for (let dk = -1; dk <= 1; dk++) for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
        const cl = this.coarse.get(this.ckeyIJK(c[0] + di, c[1] + dj, c[2] + dk)); if (!cl) continue;
        for (const s of cl) {
          if (this.L[s] <= this.iso || this.lf[s] < minFrame) continue;
          const n = this.W[s] || 1;
          const dx = this.S[s * 3] / n - p[0], dy = this.S[s * 3 + 1] / n - p[1], dz = this.S[s * 3 + 2] / n - p[2];
          const d2 = dx * dx + dy * dy + dz * dz;
          if (d2 < bd) { bd = d2; best = s; }
        }
      }
      if (best >= 0 && out) this.pos(best, out, 0);
      return best;
    }
    // local plane at a cell from its neighbours (PCA); null if not planar (grass, edges, too few)
    normalAt(s) {
      const hit = this.nrmCache.get(s);
      if (hit && this.frames - hit.f < (this.fine ? 30 : 90)) return hit.n;
      const q = [0, 0, 0]; this.pos(s, q, 0);
      if (this.fine) { const r = this.mgNormal(q[0], q[1], q[2]); this.nrmCache.set(s, r); return r.n; }
      const c = this.cijk(q), pts = [], t = [0, 0, 0];
      for (let dk = -1; dk <= 1; dk++) for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
        const cl = this.coarse.get(this.ckeyIJK(c[0] + di, c[1] + dj, c[2] + dk)); if (!cl) continue;
        for (const u of cl) { if (this.L[u] <= this.iso) continue; this.pos(u, t, 0); if ((t[0] - q[0]) ** 2 + (t[1] - q[1]) ** 2 + (t[2] - q[2]) ** 2 < 0.04) pts.push(t.slice()); }
      }
      let n = null, plan = 0, m = null, sd = 0;
      if (pts.length >= 5) {
        m = [0, 0, 0]; pts.forEach((p) => { m[0] += p[0]; m[1] += p[1]; m[2] += p[2]; }); m[0] /= pts.length; m[1] /= pts.length; m[2] /= pts.length;
        const C = [0, 0, 0, 0, 0, 0, 0, 0, 0];
        pts.forEach((p) => { const d = [p[0] - m[0], p[1] - m[1], p[2] - m[2]]; for (let a = 0; a < 3; a++) for (let b = 0; b < 3; b++) C[a * 3 + b] += d[a] * d[b]; });
        const { val, vec } = eig3(C);
        plan = val[1] > 1e-6 ? clamp(1 - val[0] / val[1], 0, 1) : 0;
        if (val[0] < 0.15 * val[1] && val[1] > 1e-5) n = vec[0];
        sd = Math.sqrt(Math.max(0, val[0]) / pts.length);
      }
      this.nrmCache.set(s, { f: this.frames, n, plan, m, nb: pts.length, sd });
      return n;
    }
    pos(s, out, o3) { const c = this.W[s] || 1; out[o3] = this.S[s * 3] / c; out[o3 + 1] = this.S[s * 3 + 1] / c; out[o3 + 2] = this.S[s * 3 + 2] / c; }
    touch(s) { for (const c of this.tc[s]) this.dirty.add(c); }
    // lower the log-odds of voxels the ray passes through (3D DDA), stop short of the hit
    carve(o, p) {
      const r = this.res, d = sub(p, o), dist = len(d);
      if (dist < 1e-6) return;
      const dir = scl(d, 1 / dist);
      const v = this.vox(o); if (!v) return;
      const step = dir.map((x) => (x > 0 ? 1 : -1));
      const tDelta = dir.map((x) => (Math.abs(x) < 1e-12 ? 1e9 : r / Math.abs(x)));
      const tMax = [0, 1, 2].map((a) => {
        if (Math.abs(dir[a]) < 1e-12) return 1e9;
        const b = this.o[a] + (v[a] + (dir[a] > 0 ? 1 : 0)) * r;
        return (b - o[a]) / dir[a];
      });
      const dims = [this.nx, this.ny, this.nz];
      const tEnd = dist - Math.max(r * 1.2, 0.03 + 0.012 * dist * 2); // keep clear of the hit and its noise
      const nMax = Math.ceil(dist / r * 1.8) + 10;
      for (let n = 0; n < nMax; n++) {
        const a = tMax[0] < tMax[1] ? (tMax[0] < tMax[2] ? 0 : 2) : (tMax[1] < tMax[2] ? 1 : 2);
        if (tMax[a] > tEnd) break;
        v[a] += step[a]; tMax[a] += tDelta[a];
        if (v[a] < 0 || v[a] >= dims[a]) break;
        const s = this.map.get(this.id(v[0], v[1], v[2]));
        if (s === undefined) continue;
        const old = this.L[s];
        if (old <= this.lMin) continue;
        // a ray skimming along a surface passes through the cells that hold it without contradicting it
        // (grazing incidence): only rays that cross the local surface count as real 'nothing here' evidence
        let k = 1;
        if (old > this.iso) {
          const n = this.normalAt(s);
          if (n) { const c = Math.abs(n[0] * dir[0] + n[1] * dir[1] + n[2] * dir[2]); if (c < 0.35) continue; k = Math.min(1, c * 1.4); }
          // and the ray must pass close to the measured point, not just clip a corner of its voxel
          const q = this._q || (this._q = [0, 0, 0]); this.pos(s, q, 0);
          const w0 = q[0] - o[0], w1 = q[1] - o[1], w2 = q[2] - o[2], tt = w0 * dir[0] + w1 * dir[1] + w2 * dir[2];
          const dd = Math.hypot(w0 - tt * dir[0], w1 - tt * dir[1], w2 - tt * dir[2]); if (dd > Math.max(r * 0.45, 0.012)) continue;  // within the cell, or within ~1 sigma of range noise
        }
        const nw = Math.max(this.lMin, old - this.lMiss * k);
        this.L[s] = nw; if (this.miss[s] < 65535) this.miss[s]++;
        if (old > this.iso && nw <= this.iso) { this.touch(s); this.version++; this.mgSync(s); }
      }
    }
    insert(frame) {
      const N = frame.N, zw = frame.fov / N;
      const R = qmat(frame.qHat);
      const cd = Math.cos(frame.dep), sd = Math.sin(frame.dep);
      const o = add(frame.pHat, mv(R, frame.pos));
      this.frames++;
      this.trail.push(frame.pHat.slice());
      const P = new Array(N * N), D = new Array(N * N), Sl = new Int32Array(N * N).fill(-1);
      const MT = frame.MT || 1, dirOf = (az, el) => { const d0 = nrm([1, -Math.tan(az), Math.tan(el)]); return mv(R, [d0[0] * cd + d0[2] * sd, d0[1], -d0[0] * sd + d0[2] * cd]); };
      for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) {
        const k = i * N + j;
        if (!frame.valid[k]) continue;   // no return: dark surface or nothing - do not carve
        const az = (j - (N - 1) / 2) * zw, el = ((N - 1) / 2 - i) * zw;
        const d = dirOf(az, el);
        const r0 = frame.ranges[k], p = add(o, scl(d, r0));
        P[k] = p; D[k] = d;
        if (this.cone) {
          // the closest return means the whole cone is empty up to it: carve the cone, not just the axis.
          // Overlapping cones from many poses then cut the blurry zone returns down to the real shape.
          for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) {
            const dd = (a || b) ? dirOf(az + b * zw * 0.4, el + a * zw * 0.4) : d;
            this.carve(o, add(o, scl(dd, r0)));
          }
        } else this.carve(o, p);
      }
      // zones with no return where the floor should be: water, black rubber or a hole. Remember where.
      const fz = this.floorZ === undefined ? frame.pHat[2] - 0.11 : this.floorZ;
      this.floorZ = this.floorZ === undefined ? fz : Math.min(this.floorZ + 0.002, frame.pHat[2] - 0.11); // tracks the lowest recent COM
      for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) {
        const k = i * N + j; if (frame.valid[k]) continue;
        const d = dirOf((j - (N - 1) / 2) * zw, ((N - 1) / 2 - i) * zw);
        if (d[2] > -0.05) continue;
        const t = (this.floorZ - o[2]) / d[2]; if (t <= 0 || t > 1.8) continue;   // the floor would be well in range
        const x = o[0] + d[0] * t, y = o[1] + d[1] * t, key = Math.floor((x - this.o[0]) / 0.25) + ',' + Math.floor((y - this.o[1]) / 0.25);
        this.dark.set(key, (this.dark.get(key) || 0) + 1);
      }
      for (let k = 0; k < N * N; k++) {
        if (!P[k]) continue;
        const nt = frame.nT ? frame.nT[k] : 1;
        for (let t = 0; t < nt; t++) {
          const rg = frame.tD ? frame.tD[k * MT + t] : frame.ranges[k];
          const p = t === 0 ? P[k] : add(o, scl(D[k], rg));
          const foot = rg * zw;
          const sig = frame.tSig ? frame.tSig[k * MT + t] : 0.004 + 0.012 * rg, xs = Math.max(0, sig - (0.004 + 0.012 * rg));
          this.addRaw(p, foot, xs, frame.tSnr ? frame.tSnr[k * MT + t] : 0, frame.tRefl ? frame.tRefl[k * MT + t] : 0, t, nt);
          const v = this.vox(p); if (!v) continue;
          const s = this.slot(v, true);
          const old = this.L[s];
          this.L[s] = Math.min(this.lMax, old + this.lHit * (t ? 0.6 : 1));
          // footprint-weighted mean: a close look (small footprint) outweighs many distant ones
          const w = (t ? 0.5 : 1) / (foot * foot);
          this.S[s * 3] += w * p[0]; this.S[s * 3 + 1] += w * p[1]; this.S[s * 3 + 2] += w * p[2]; this.W[s] += w;
          if (this.cnt[s] < 65535) this.cnt[s]++;
          const c = this.cnt[s];
          // spinning smears the zone across the scene: that range spread is motion, not texture
          if (!(frame.rate > 1.2)) { this.nx2[s]++; this.xsig[s] += (xs - this.xsig[s]) / this.nx2[s]; }
          this.snr[s] += ((frame.tSnr ? frame.tSnr[k * MT + t] : 0) - this.snr[s]) / c;
          this.refl[s] += ((frame.tRefl ? frame.tRefl[k * MT + t] : 0) - this.refl[s]) / c;
          if (nt > 1 && this.multi[s] < 65535) this.multi[s]++;
          if (frame.tVeg && frame.tVeg[k * MT + t] && this.vegT[s] < 65535) this.vegT[s]++;
          this.foot[s] = Math.min(this.foot[s], foot);
          if (old <= this.iso) this.version++;
          this.touch(s); this.hits++; this.lf[s] = this.frames;
          this.mgSync(s);
          if (t === 0) Sl[k] = s;
        }
      }
      // triangles between neighbouring zones that look at one continuous surface
      const tri = (ka, kb, kc) => {
        const a = Sl[ka], b = Sl[kb], c = Sl[kc];
        if (a < 0 || b < 0 || c < 0 || a === b || b === c || a === c) return;
        const pa = P[ka], pb = P[kb], pc = P[kc];
        const rr = Math.max(frame.ranges[ka], frame.ranges[kb], frame.ranges[kc]);
        if (rr > this.triRange) return;                        // far zones are too coarse: points only
        const maxE = rr * zw * 1.6 + 2 * this.res + 0.03;     // ~ neighbour spacing, with slack for slopes
        if (len(sub(pa, pb)) > maxE || len(sub(pb, pc)) > maxE || len(sub(pa, pc)) > maxE) return;
        const nn = crs(sub(pb, pa), sub(pc, pa)), nl = len(nn);
        if (nl < 1e-9) return;
        const view = Math.abs(dot(scl(nn, 1 / nl), D[ka]));
        if (view < 0.2) return;                               // grazing: a depth jump, not a surface
        const t3 = [a, b, c].sort((x, y) => x - y), key = t3.join(',');
        if (this.tris.has(key)) return;
        this.tris.add(key);
        const v = this.vid[t3[0]], i = v % this.nx, j = Math.floor(v / this.nx) % this.ny, kk = Math.floor(v / (this.nx * this.ny));
        const ch = this.chunkOf(i, j, kk);
        let lst = this.chunkTris.get(ch); if (!lst) this.chunkTris.set(ch, (lst = []));
        lst.push(t3);
        for (const s of t3) if (!this.tc[s].includes(ch)) this.tc[s].push(ch);
        this.dirty.add(ch);
      };
      for (let i = 0; i + 1 < N; i++) for (let j = 0; j + 1 < N; j++) {
        const k00 = i * N + j, k01 = k00 + 1, k10 = k00 + N, k11 = k10 + 1;
        // split along the shorter diagonal
        const ok = P[k00] && P[k11] && P[k01] && P[k10];
        if (ok && len(sub(P[k01], P[k10])) < len(sub(P[k00], P[k11]))) { tri(k00, k01, k10); tri(k01, k11, k10); }
        else { tri(k00, k01, k11); tri(k00, k11, k10); }
      }
    }
    meshChunk(ci) {
      const lst = this.chunkTris.get(ci);
      if (!lst) return { pos: new Float32Array(0), idx: new Uint32Array(0), sl: new Int32Array(0) };
      const R = this.refine, P0 = [0, 0, 0, 0, 0, 0, 0, 0, 0];
      // candidates, then (optionally) where several triangles cover the same bit of surface, the most confident wins
      const cand = [];
      for (const t of lst) {
        if (!this.show(t[0]) || !this.show(t[1]) || !this.show(t[2])) continue;
        this.dispPos(t[0], P0, 0); this.dispPos(t[1], P0, 3); this.dispPos(t[2], P0, 6);
        const c = R && R.priority ? (this.conf(t[0]) + this.conf(t[1]) + this.conf(t[2])) / 3 : 0;
        cand.push({ t, p: P0.slice(), c });
      }
      let keep = cand;
      if (R && R.priority && cand.length > 1) {
        const best = new Map();
        for (const k of cand) {
          const p = k.p, cx = (p[0] + p[3] + p[6]) / 3, cy = (p[1] + p[4] + p[7]) / 3, cz = (p[2] + p[5] + p[8]) / 3;
          const ux = p[3] - p[0], uy = p[4] - p[1], uz = p[5] - p[2], vx = p[6] - p[0], vy = p[7] - p[1], vz = p[8] - p[2];
          let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx; const nl = Math.hypot(nx, ny, nz) || 1; nx /= nl; ny /= nl; nz /= nl;
          if (nz < 0 || (nz === 0 && ny < 0)) { nx = -nx; ny = -ny; nz = -nz; }
          // bucket by position (6 cm) and coarse orientation so a floor and the wall above it don't compete
          const key = Math.floor(cx / 0.06) + ',' + Math.floor(cy / 0.06) + ',' + Math.floor(cz / 0.06) + ',' + Math.round(nx * 2) + ',' + Math.round(ny * 2) + ',' + Math.round(nz * 2);
          const o = best.get(key); if (!o || k.c > o.c) best.set(key, k);
        }
        keep = [...best.values()];
      }
      const pos = new Float32Array(keep.length * 9), sl = new Int32Array(keep.length * 3);
      keep.forEach((k, i) => { pos.set(k.p, i * 9); sl[i * 3] = k.t[0]; sl[i * 3 + 1] = k.t[1]; sl[i * 3 + 2] = k.t[2]; });
      const idx = new Uint32Array(keep.length * 3); for (let i = 0; i < idx.length; i++) idx[i] = i;
      return { pos, idx, sl };
    }
    // how far the shown cells sit from the true surface (simulation only: uses the truth). Grass and leaves are left
    // out (no single 'true surface' there). Distance: first inside/outside flip along the axes, up to 15 cm.
    truthError(n = 250, rng = Math.random) {
      const ter = this.ter, ids = []; for (let s = 0; s < this.n; s++) if (this.show(s)) ids.push(s);
      if (!ids.length) return null;
      const q = [0, 0, 0], e = [], D = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]], p = [0, 0, 0];
      for (let k = 0; k < n; k++) {
        this.dispPos(ids[Math.floor(rng() * ids.length)], q, 0);
        if (ter.inGrass(q) || ter.vegetationAt(q, 0.05)) continue;
        const ins = ter.solidAt(q); let d = 0.16;
        outer: for (let t = 0.002; t <= 0.15; t += 0.002) for (const u of D) { p[0] = q[0] + u[0] * t; p[1] = q[1] + u[1] * t; p[2] = q[2] + u[2] * t; if (ter.solidAt(p) !== ins) { d = t; break outer; } }
        e.push(d);
      }
      if (!e.length) return null;
      e.sort((a, b) => a - b);
      return { med: e[e.length >> 1], p90: e[Math.floor(e.length * 0.9)], w1: e.filter((x) => x <= 0.01).length / e.length, w5: e.filter((x) => x <= 0.05).length / e.length, n: e.length };
    }
    // occupied voxel means as a flat array (points view)
    pointCloud(out) {
      let m = 0;
      if (!out || out.length < this.n * 3) out = new Float32Array(Math.max(this.n * 3, 3 * 65536) * 2);
      const sl = this.plSl && this.plSl.length >= out.length / 3 ? this.plSl : (this.plSl = new Int32Array(out.length / 3));
      for (let s = 0; s < this.n; s++) if (this.show(s)) { this.dispPos(s, out, m * 3); sl[m] = s; m++; }
      return { arr: out, count: m, sl };
    }
    stats(rng) {
      let occ = 0, erased = 0;
      const occS = [];
      for (let s = 0; s < this.n; s++) { if (this.L[s] > this.iso) { occ++; occS.push(s); } else erased++; }
      let surf = 0, veg = 0, ph = 0; const conf = [0, 0, 0, 0, 0, 0];
      const n = Math.min(1500, occS.length), r = this.res, ter = this.ter, c = [0, 0, 0];
      for (let q = 0; q < n; q++) {
        const s = occS[Math.floor((rng ? rng() : Math.random()) * occS.length)];
        this.pos(s, c, 0);
        let near = false;
        const tol = Math.max(r, 0.08); // ~ the zone footprint quantisation, not the voxel size
        for (const o of [[0, 0, 0], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]]) {
          if (ter.solidAt([c[0] + o[0] * tol, c[1] + o[1] * tol, c[2] + o[2] * tol])) { near = true; break; }
        }
        const vg = ter.inGrass(c) || (!near && ter.vegetationAt(c, Math.max(r, 0.05)));
        if (near) surf++; else if (vg) veg++; else ph++;
        // classifier check against the truth: rows = truth (surface, vegetation), cols = predicted
        const cl = this.classify(s), row = vg ? 1 : near ? 0 : -1;
        if (row >= 0) conf[row * 3 + cl]++;
      }
      const rowN = (i) => conf[i * 3] + conf[i * 3 + 1] + conf[i * 3 + 2] || 1;
      return { occ, free: erased, tris: this.tris.size, volume: occ * r * r * r, surf: n ? surf / n : 0, veg: n ? veg / n : 0, phantom: n ? ph / n : 0,
        raw: this.nRaw, conf, surfOk: conf[0] / rowN(0), surfAsVeg: conf[1] / rowN(0), vegOk: conf[4] / rowN(1), vegAsSurf: conf[3] / rowN(1) };
    }
  }

  // ---------------------------------------------------- laser points (base station)
  // 3 mm averaging cells, plus a 2 cm column index for 'what is under the foot here' queries
  class LaserMap {
    constructor(ter) { this.ter = ter; this.res = 0.003; this.map = new Map(); this.col = new Map(); this.n = 0; this.cap = 0; this.grow(65536); this.ver = 0; }
    grow(n) { const S = new Float64Array(n * 3), C = new Uint16Array(n); if (this.S) { S.set(this.S); C.set(this.C); } this.S = S; this.C = C; this.cap = n; }
    add(p) {
      const r = this.res, o = this.ter.o, i = Math.floor((p[0] - o) / r), j = Math.floor((p[1] - o) / r), k = Math.floor((p[2] + 1) / r);
      const key = (k * 16384 + j) * 16384 + i; let s = this.map.get(key);
      if (s === undefined) {
        if (this.n >= this.cap) this.grow(this.cap * 2);
        s = this.n++; this.map.set(key, s); this.S[s * 3] = this.S[s * 3 + 1] = this.S[s * 3 + 2] = 0; this.C[s] = 0;
        const ck = Math.floor((p[0] - o) / 0.02) * 8192 + Math.floor((p[1] - o) / 0.02);
        let l = this.col.get(ck); if (!l) this.col.set(ck, (l = [])); l.push(s);
      }
      this.S[s * 3] += p[0]; this.S[s * 3 + 1] += p[1]; this.S[s * 3 + 2] += p[2]; if (this.C[s] < 65535) this.C[s]++;
      this.ver++;
    }
    pos(s, out, o3) { const c = this.C[s] || 1; out[o3] = this.S[s * 3] / c; out[o3 + 1] = this.S[s * 3 + 1] / c; out[o3 + 2] = this.S[s * 3 + 2] / c; }
    // the surface under a foot of radius rf at (x, y), at or below zMax: plane fit, slope, roughness, step height
    patch(x, y, zMax, rf = 0.03) {
      const o = this.ter.o, ci = Math.floor((x - o) / 0.02), cj = Math.floor((y - o) / 0.02), pts = [], q = [0, 0, 0];
      for (let di = -2; di <= 2; di++) for (let dj = -2; dj <= 2; dj++) {
        const l = this.col.get((ci + di) * 8192 + cj + dj); if (!l) continue;
        for (const s of l) { this.pos(s, q, 0); if ((q[0] - x) ** 2 + (q[1] - y) ** 2 < rf * rf && q[2] < zMax + 0.25) pts.push(q.slice()); }
      }
      if (pts.length < 10) return null;
      pts.sort((a, b) => b[2] - a[2]);
      const zTop = pts[Math.floor(pts.length * 0.05)][2], zLow = pts[Math.floor(pts.length * 0.95)][2];
      let m = [0, 0, 0]; for (const p of pts) { m[0] += p[0]; m[1] += p[1]; m[2] += p[2]; } m = scl(m, 1 / pts.length);
      const C = [0, 0, 0, 0, 0, 0, 0, 0, 0];
      for (const p of pts) { const d = sub(p, m); for (let a = 0; a < 3; a++) for (let b = 0; b < 3; b++) C[a * 3 + b] += d[a] * d[b]; }
      const { val, vec } = eig3(C); let n = vec[0]; if (n[2] < 0) n = scl(n, -1);
      const rms = Math.sqrt(Math.max(0, val[0]) / pts.length), zAt = n[2] > 0.2 ? m[2] - (n[0] * (x - m[0]) + n[1] * (y - m[1])) / n[2] : zTop;
      return { n, rms, z: Math.min(zTop, Math.max(zAt, zLow)), zTop, step: zTop - zLow, slope: Math.acos(clamp(n[2], -1, 1)), np: pts.length };
    }
    // simulation only: distance of laser points to the true surface
    truthError(n = 300, rng = Math.random) {
      if (!this.n) return null;
      const ter = this.ter, q = [0, 0, 0], p = [0, 0, 0], e = [], D = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
      for (let k = 0; k < n; k++) {
        this.pos(Math.floor(rng() * this.n), q, 0);
        if (ter.inGrass(q) || ter.vegetationAt(q, 0.03)) continue;
        const ins = ter.solidAt(q); let d = 0.05;
        outer: for (let t = 0.0005; t <= 0.05; t += 0.0005) for (const u of D) { p[0] = q[0] + u[0] * t; p[1] = q[1] + u[1] * t; p[2] = q[2] + u[2] * t; if (ter.solidAt(p) !== ins) { d = t; break outer; } }
        e.push(d);
      }
      if (!e.length) return null;
      e.sort((a, b) => a - b);
      return { med: e[e.length >> 1], p90: e[Math.floor(e.length * 0.9)], w1: e.filter((x) => x <= 0.001).length / e.length, w2: e.filter((x) => x <= 0.002).length / e.length, w5: e.filter((x) => x <= 0.005).length / e.length, n: e.length };
    }
  }
  // base station: rows of line peaks -> 3D points (camera ray x laser plane), placed with the corrected pose
  function laserTriangulate(P, pkt, fr, cal) {
    const G = laserGeom(P, cal[0], cal[1]), W = pkt.W, H = pkt.H, th = Math.tan(pkt.hfov / 2), tv = th * H / W, out = [];
    const off = dot(sub(G.l, G.c), G.n);
    for (let row = 0; row < H; row++) {
      const u = pkt.rows[row]; if (isNaN(u)) continue;
      const v = (row + 0.5) / H, uu = u / W;
      const db = add(add(G.f, scl(G.ly, -(2 * uu - 1) * th)), scl(G.up, -(2 * v - 1) * tv));
      const den = dot(db, G.n); if (Math.abs(den) < 1e-6) continue;
      const t = off / den; if (t <= 0) continue;
      const pb = add(G.c, scl(db, t));
      // pose at this row's read-out time (gyro + velocity from the robot's own estimate)
      const tb = (v - 0.5) * pkt.ro, rot = scl(pkt.w, tb), ang = len(rot);
      const q = ang > 1e-9 ? qmul(fr.qHat, qaxis(rot, ang)) : fr.qHat;
      out.push(add(add(fr.pHat, scl(pkt.v, tb)), mv(qmat(q), pb)));
    }
    return out;
  }

  // ---------------------------------------------------- scan matching (base station)
  // Frames are corrected by a 4-DOF offset (x, y, z, yaw: roll/pitch are fine thanks to gravity),
  // buffered into short batches and each batch is registered to the map built so far
  // (point-to-plane ICP, Huber weights, damped so unconstrained directions stay put).
  function framePoints(frame) {
    const N = frame.N, zw = frame.fov / N, R = qmat(frame.qHat);
    const cd = Math.cos(frame.dep), sd = Math.sin(frame.dep);
    const o = add(frame.pHat, mv(R, frame.pos)), out = [];
    for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) {
      const k = i * N + j; if (!frame.valid[k]) continue;
      const az = (j - (N - 1) / 2) * zw, el = ((N - 1) / 2 - i) * zw;
      const d0 = nrm([1, -Math.tan(az), Math.tan(el)]);
      const d = mv(R, [d0[0] * cd + d0[2] * sd, d0[1], -d0[0] * sd + d0[2] * cd]);
      out.push({ p: add(o, scl(d, frame.ranges[k])), r: frame.ranges[k] });
    }
    return out;
  }
  function solveN(H, b) {
    const n = b.length, M = H.map((row, i) => row.concat([b[i]]));
    for (let c = 0; c < n; c++) {
      let piv = c; for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[piv][c])) piv = r;
      [M[c], M[piv]] = [M[piv], M[c]];
      if (Math.abs(M[c][c]) < 1e-12) return null;
      for (let r = 0; r < n; r++) if (r !== c) { const f = M[r][c] / M[c][c]; for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k]; }
    }
    return M.map((row, i) => row[n] / row[i]);
  }
  class Matcher {
    constructor() { this.reset(); }
    reset() {
      this.t = [0, 0, 0]; this.th = 0; this.batch = []; this.rawBatch = []; this.runs = 0; this.accepted = 0; this.last = null;
      this.log = []; this.keys = []; this.path = 0; this.loops = 0; this.lastLoop = null; this.loopTries = 0; this.coolS = -1e9;
      this.sent = 0;
    }
    // the robot was reset: its odometry restarted at the true pose, the map stays
    restart() { this.t = [0, 0, 0]; this.th = 0; this.batch = []; this.rawBatch = []; this.lastPos = null; }
    // a frame's pose in raw odometry: undo the correction the robot had already applied (frame.corrA)
    static raw(f) {
      const A = f.corrA; if (!A || (!A.th && !A.t[0] && !A.t[1] && !A.t[2])) return { p: f.pHat, q: f.qHat };
      const c = Math.cos(-A.th), s = Math.sin(-A.th), d = sub(f.pHat, A.t);
      return { p: [c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]], q: qmul(qaxis([0, 0, 1], -A.th), f.qHat) };
    }
    static place(e) { const g = Matcher.apply(e.T, e.f); if (e.dz) g.pHat = [g.pHat[0], g.pHat[1], g.pHat[2] + e.dz]; return g; }
    static apply(T, f) {
      const r = Matcher.raw(f), c = Math.cos(T.th), s = Math.sin(T.th), p = r.p;
      return Object.assign({}, f, { pHat: [c * p[0] - s * p[1] + T.t[0], s * p[0] + c * p[1] + T.t[1], p[2] + T.t[2]], qHat: qmul(qaxis([0, 0, 1], T.th), r.q) });
    }
    // apply the current correction to a received frame (copy)
    correct(f) { return Matcher.apply({ t: this.t, th: this.th }, f); }
    // record the batch as inserted (with the final transform) and maintain keyframes
    record(frames, P, placed) {
      const T = { t: this.t.slice(), th: this.th };
      for (let i = 0; i < frames.length; i++) {
        const f = frames[i], dz = placed && placed[i] && placed[i].dzFrame || 0;
        const p = Matcher.apply(T, f).pHat;
        if (this.lastPos) this.path += Math.hypot(p[0] - this.lastPos[0], p[1] - this.lastPos[1]);
        this.lastPos = p.slice();
        this.log.push({ f, T, s: this.path, dz });
        const k = this.keys[this.keys.length - 1];
        if (!k || this.path - k.s > 0.8 || this.log.length - 1 - k.i > 75) this.keys.push({ i: this.log.length - 1, c: p.slice(), s: this.path });
      }
    }
    // look for an old keyframe near here, far back along the path; register against just that part
    tryLoop(sim, frames) {
      const P = sim.P, now = this.lastPos; if (!now || this.path - this.coolS < 1.5) return null;
      let best = -1, bd = P.loopRadius;
      for (let j = 0; j < this.keys.length; j++) {
        const k = this.keys[j];
        if (this.path - k.s < P.loopGap) break;
        const d = Math.hypot(k.c[0] - now[0], k.c[1] - now[1]);
        if (d < bd && Math.abs(k.c[2] - now[2]) < 0.6) { bd = d; best = j; }
      }
      if (best < 0) return null;
      this.loopTries++;
      // a small map of that old stretch only (in its current world placement)
      const i0 = this.keys[Math.max(0, best - 2)].i, i1 = best + 3 < this.keys.length ? this.keys[best + 3].i : this.log.length;
      const old = new Mapper(sim.ter, Math.max(0.05, P.mapRes));
      for (let i = i0; i < i1 && this.path - this.log[i].s >= P.loopGap * 0.6; i++) old.insert(Matcher.place(this.log[i]));
      // register the last ~1.2 s of frames (more points than one batch) to that old stretch
      const recent = this.log.slice(-12).map((e) => Matcher.place(e)).concat(frames);
      const res = this.solve(old, recent, P, { radii: [0.6, 0.45, 0.34, 0.26, 0.19, 0.14, 0.1, 0.08, 0.07], maxT: 0.8, maxTh: 12 * DEG, gain: 1, minUsed: 80, maxRms: 0.035 });
      res.j = best;
      this.lastLoopTry = res;
      if (!res.ok) return null;
      // accept only when two measurements in a row agree (the 8x8 data is coarse; one fit can be off)
      const pd = this.pendLoop;
      if (pd && Math.hypot(pd.dt[0] - res.dt[0], pd.dt[1] - res.dt[1], pd.dt[2] - res.dt[2]) < 0.04 && Math.abs(pd.dth - res.dth) < 0.7 * DEG) {
        this.pendLoop = null;
        res.dt = res.dt.map((v, i) => (v + pd.dt[i]) / 2); res.dth = (res.dth + pd.dth) / 2;
        // height is already pinned per frame to the floor (refineZ): a loop closure only moves x, y and yaw
        if (P.smFrameZ) res.dt[2] = 0;
        // small residuals are already handled by the sequential matcher snapping to the old map;
        // a closure is for drift beyond its reach
        if (Math.hypot(...res.dt) < P.loopMinT && Math.abs(res.dth) < P.loopMinTh) return null;
        return res;
      }
      this.pendLoop = res;
      return null;
    }
    // distribute a loop correction along the path since keyframe j (more for later frames) and rebuild the map
    closeLoop(sim, res, frames) {
      const sj = this.keys[res.j].s, span = Math.max(0.5, this.path - sj), cen = res.cen;
      const D = (a, p) => { const c = Math.cos(a * res.dth), sn = Math.sin(a * res.dth), dx = p[0] - cen[0], dy = p[1] - cen[1];
        return [cen[0] + c * dx - sn * dy + a * res.dt[0], cen[1] + sn * dx + c * dy + a * res.dt[1], p[2] + a * res.dt[2]]; };
      const frac = (sv) => clamp((sv - sj) / span, 0, 1);
      const seen = new Map();
      for (const e of this.log) {
        const a = frac(e.s); if (a <= 0) continue;
        // transforms are shared between the frames of a batch: update each once
        let nT = seen.get(e.T); if (!nT) { nT = { t: D(a, e.T.t), th: e.T.th + a * res.dth }; seen.set(e.T, nT); }
        e.T = nT;
      }
      for (const k of this.keys) { const a = frac(k.s); if (a > 0) k.c = D(a, k.c); }
      this.t = D(1, this.t); this.th += res.dth;
      this.lastPos = D(1, this.lastPos);
      this.loops++; this.lastLoop = { t: sim.t, dt: res.dt.slice(), dth: res.dth, span, used: res.used, rms: res.rms };
      this.coolS = this.path + 1.5;
      // rebuild the map from every received frame with its corrected pose
      const m = new Mapper(sim.ter, sim.P.mapRes, sim.P.coneCarve !== false);
      for (const e of this.log) m.insert(Matcher.place(e));
      return m;
    }
    // ICP of a batch of frames against a map: degeneracy-aware 4-DOF point-to-plane (x, y, z, yaw about the batch centroid)
    solve(mapper, frames, P, o) {
      const pts = [];
      frames.forEach((f) => framePoints(f).forEach((q) => { if (q.r < 3.0) pts.push(q.p); }));
      const res = { n: pts.length, used: 0, rms: 0, ok: false, dt: [0, 0, 0], dth: 0 };
      if (pts.length < 40 || mapper.n < 200) return res;
      const cen = [0, 0, 0]; pts.forEach((p) => { cen[0] += p[0]; cen[1] += p[1]; cen[2] += p[2]; }); cen[0] /= pts.length; cen[1] /= pts.length; cen[2] /= pts.length;
      let x = [0, 0, 0, 0];
      const q = [0, 0, 0];
      const radii = o.radii;
      let used = 0, rss = 0, cond = 0;
      for (const rmax of radii) {
        const c = Math.cos(x[3]), s = Math.sin(x[3]);
        const H = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]], b = [0, 0, 0, 0];
        used = 0; rss = 0;
        for (const p0 of pts) {
          const dx = p0[0] - cen[0], dy = p0[1] - cen[1];
          const p = [cen[0] + c * dx - s * dy + x[0], cen[1] + s * dx + c * dy + x[1], p0[2] + x[2]];
          const sl = mapper.nearest(p, rmax, q, o.minFrame === undefined ? -1 : o.minFrame); if (sl < 0) continue;
          const n = mapper.normalAt(sl); if (!n) continue;
          const r = n[0] * (p[0] - q[0]) + n[1] * (p[1] - q[1]) + n[2] * (p[2] - q[2]);
          const w = Math.abs(r) < 0.03 ? 1 : 0.03 / Math.abs(r);
          const a = [n[0], n[1], n[2], n[0] * -(p[1] - cen[1] - x[1]) + n[1] * (p[0] - cen[0] - x[0])];
          for (let i = 0; i < 4; i++) { b[i] -= w * a[i] * r; for (let j = 0; j < 4; j++) H[i][j] += w * a[i] * a[j]; }
          used++; rss += r * r;
        }
        if (used < o.minUsed) return Object.assign(res, { used });
        // degeneracy-aware: only move along directions the geometry actually pins down
        // (floor only -> z; a wall adds its normal; two walls or a post add yaw)
        const Lv = 1.0; // yaw scaled by a 1 m lever so the units compare
        const H3 = [H[0][0], H[0][1], H[0][3] / Lv, H[1][0], H[1][1], H[1][3] / Lv, H[3][0] / Lv, H[3][1] / Lv, H[3][3] / (Lv * Lv)];
        const ev = eig3(H3), thr = P.smMinInfo;
        const lam = 4;
        for (let i = 0; i < 4; i++) H[i][i] += lam;
        const dx = solveN(H, b); if (!dx) break;
        let v3 = [dx[0], dx[1], dx[3] * Lv];
        for (let e = 0; e < 3; e++) if (ev.val[e] < thr) { const u = ev.vec[e], d = u[0] * v3[0] + u[1] * v3[1] + u[2] * v3[2]; v3 = [v3[0] - d * u[0], v3[1] - d * u[1], v3[2] - d * u[2]]; }
        if (H[2][2] - lam < thr) dx[2] = 0;
        dx[0] = v3[0]; dx[1] = v3[1]; dx[3] = v3[2] / Lv;
        cond = ev.val[0];
        for (let i = 0; i < 4; i++) x[i] += dx[i];
      }
      res.used = used; res.rms = Math.sqrt(rss / Math.max(1, used));
      // sanity: small steps only, a decent fit
      res.cen = cen;
      if (Math.hypot(x[0], x[1], x[2]) > o.maxT || Math.abs(x[3]) > o.maxTh || res.rms > o.maxRms) { res.rejected = true; return res; }
      x = x.map((v) => v * o.gain);
      res.ok = true; res.dt = x.slice(0, 3); res.dth = x[3]; res.info = cond;
      return res;
    }
    // per-frame height refinement: the in-flight height estimate wanders by several cm within one hop,
    // which one rigid correction per batch cannot follow. Floor-like matches (normal near vertical) only.
    refineZ(mapper, f, minFrame) {
      const q = [0, 0, 0], rs = [];
      for (const pt of framePoints(f)) {
        if (pt.r > 2.5) continue;
        const sl = mapper.nearest(pt.p, 0.15, q, minFrame); if (sl < 0) continue;
        const n = mapper.normalAt(sl); if (!n || Math.abs(n[2]) < 0.85) continue;
        rs.push(((pt.p[0] - q[0]) * n[0] + (pt.p[1] - q[1]) * n[1] + (pt.p[2] - q[2]) * n[2]) / n[2]);
      }
      if (rs.length < 12) return f;
      rs.sort((a, b) => a - b);
      const dz = clamp(-rs[rs.length >> 1], -0.12, 0.12);
      return Object.assign({}, f, { pHat: [f.pHat[0], f.pHat[1], f.pHat[2] + dz], dzFrame: dz });
    }
    // sequential registration of a batch to the whole map; returns the batch with the refinement applied
    register(mapper, frames, P) {
      this.runs++;
      // sequential matching against the whole map: on a revisit it snaps to what is already there
      const minFrame = -1;
      const res = this.solve(mapper, frames, P, { radii: [0.30, 0.24, 0.18, 0.14, 0.11, 0.09, 0.08, 0.07], maxT: 0.12, maxTh: 4 * DEG, gain: P.smGain, minUsed: 30, maxRms: 0.05, minFrame });
      this.last = res;
      if (!res.ok) return frames;
      this.accepted++;
      const x = [res.dt[0], res.dt[1], res.dt[2], res.dth], cen = res.cen;
      // compose: p' = Rz(dth)(p - cen) + cen + dt applied on top of the current correction
      const c = Math.cos(x[3]), s = Math.sin(x[3]);
      const T = (p) => [cen[0] + c * (p[0] - cen[0]) - s * (p[1] - cen[1]) + x[0], cen[1] + s * (p[0] - cen[0]) + c * (p[1] - cen[1]) + x[1], p[2] + x[2]];
      const t0 = this.t;
      const tn = T(t0); // new translation = Rz(dth)(t0 - cen) + cen + dt
      this.t = tn; this.th += x[3];
      const dq = qaxis([0, 0, 1], x[3]);
      return frames.map((f) => Object.assign({}, f, { pHat: T(f.pHat), qHat: qmul(dq, f.qHat) }));
    }
  }

  // ------------------------------------------------ hop prediction (base station, from the map)
  // Where would the next hop land with the current stick? Ballistic arc from the takeoff speed of recent
  // hops along the leaned leg, checked against the map cells; the landing spot is graded by what the map knows.
  function predictHop(sim, stickO, leanO, standing) {
    const f = sim.lastRx, r = sim.robot, P = sim.P, mp = sim.nav(); if (!f) return null;
    const lo = r.events.filter((e) => e.name === 'liftoff' && e.v > 2).slice(-3);
    const v0 = lo.length ? lo.reduce((a, e) => a + e.v, 0) / lo.length : 4.2;
    let p = f.pHat.slice(), v;
    const inAir = r.phase === 'FLIGHT' && !standing;
    if (inAir) v = r.est.v.slice();
    else {
      const st = stickO || sim.input.stick || [0, 0], m = Math.min(1, Math.hypot(st[0], st[1])), yaw = yawOf(f.qHat);
      const ln = leanO !== undefined ? leanO : sim.input.leanAuto !== undefined ? sim.input.leanAuto : sim.input.lean;
      const sl = Math.sin(ln) * m, fx = m ? st[0] / m : 0, fy = m ? st[1] / m : 0;
      const tx = (fx * Math.cos(yaw) - fy * Math.sin(yaw)) * sl, ty = (fx * Math.sin(yaw) + fy * Math.cos(yaw)) * sl;
      const up = [tx, ty, Math.sqrt(Math.max(0, 1 - tx * tx - ty * ty))];
      v = scl(up, v0);
    }
    const pts = [p.slice()], q = [0, 0, 0], dt = 0.01, floorZ = mp.floorZ === undefined ? f.pHat[2] - 0.11 : mp.floorZ;
    let land = null;
    for (let i = 0; i < 300; i++) {
      v[2] -= P.g * dt; p = add(p, scl(v, dt)); pts.push(p.slice());
      // the body runs into something on the way (a wall, the underside of a table)
      if (i > 8 && mp.nearest(p, 0.06, q) >= 0) { land = { p: q.slice(), kind: 'blocked' }; break; }
      if (v[2] >= 0) continue;
      const foot = [p[0], p[1], p[2] - P.lExt];
      // millimetre laser data under the foot beats the 8x8 cells: plane, slope, roughness, step
      const lp = sim.laserMap && sim.laserMap.n ? sim.laserMap.patch(foot[0], foot[1], foot[2]) : null;
      if (lp) {
        if (foot[2] > lp.zTop) continue;
        let kind = lp.slope > 25 * DEG ? 'steep' : lp.step > 0.035 || lp.rms > 0.01 ? 'rough' : 'surface', z = lp.z;
        // the laser sees grass blades as a ragged wall: the dToF spread and the camera know it is vegetation
        if (kind !== 'surface') { const sv = mp.nearest([foot[0], foot[1], lp.zTop], 0.1, q); if (sv >= 0 && mp.classify(sv) === 1) { kind = 'vegetation'; z = lp.zTop - lp.step * 0.8; } }
        if (foot[2] > z) continue;
        land = { p: [foot[0], foot[1], z], kind, n: lp.n, laser: lp };
        break;
      }
      const s = mp.nearest(foot, 0.08, q);
      if (s >= 0) {
        const cl = mp.classify(s), n = mp.normalAt(s);
        const kind = cl === 1 ? 'vegetation' : n && Math.abs(n[2]) < 0.8 ? 'steep' : cl === 2 ? 'uncertain' : 'surface';
        land = { p: [foot[0], foot[1], q[2]], kind, n };
        break;
      }
      const key = Math.floor((foot[0] - mp.o[0]) / 0.25) + ',' + Math.floor((foot[1] - mp.o[1]) / 0.25);
      if (foot[2] <= floorZ && (mp.dark.get(key) || 0) >= 3) { land = { p: [foot[0], foot[1], floorZ], kind: 'hazard' }; break; }
      if (foot[2] <= floorZ - 0.02) { land = { p: [foot[0], foot[1], floorZ], kind: 'unknown' }; break; }
    }
    return { pts, land, inAir };
  }

  // ------------------------------------------------ adaptive hop angle
  // Base station, with the map: try a range of leans, predict each landing, keep the one that lands nearest
  // the aim point on something safe. Robot alone: its own learned hop length per lean (no map needed).
  const LAND_PENALTY = { surface: 0, rough: 0.6, vegetation: 0.1, uncertain: 0.25, unknown: 0.5, steep: 0.8, hazard: 5, blocked: 5 };
  function chooseLean(sim, aim) {
    const f = sim.lastRx, P = sim.P; if (!f) return undefined;
    const yaw = yawOf(f.qHat), dx = aim[0] - f.pHat[0], dy = aim[1] - f.pHat[1], d = Math.hypot(dx, dy) || 1;
    const c = Math.cos(-yaw), sn = Math.sin(-yaw), st = [(c * dx - sn * dy) / d, (sn * dx + c * dy) / d];
    let best = P.leanMin, bs = 1e9;
    for (let a = P.leanMin; a <= P.leanMax + 1e-6; a += 1.5 * DEG) {
      const pr = predictHop(sim, st, a, true); if (!pr || !pr.land) continue;
      const e = Math.hypot(pr.land.p[0] - aim[0], pr.land.p[1] - aim[1]) + (LAND_PENALTY[pr.land.kind] || 0);
      if (e < bs) { bs = e; best = a; }
    }
    sim.leanPick = { lean: best, score: bs, by: 'map' };
    return best;
  }
  function onboardLean(r, want) {
    // learned on board: hop length ~ k * sin(lean); k from the robot's own last hops (no radio, no map)
    const P = r.P, k = r.hopK || 3.7;
    const a = Math.asin(clamp(want / k, Math.sin(P.leanMin), Math.sin(P.leanMax)));
    return a;
  }

  // ------------------------------------------------ mission (runs on the robot)
  // The base station sends a list of waypoints while it still has a link. From then on everything here uses only
  // what the robot itself knows: its own pose estimate, whether its packets get acknowledged, a timer, and the
  // trail of where it has been. Out of range it keeps going until the timer runs out, scans at the goal, then
  // retraces its own steps until the link is back and the stored frames pour out.
  class Mission {
    constructor(sim) { this.sim = sim; this.active = false; this.state = 'idle'; this.cmd = { stick: [0, 0], scan: false, lean: undefined }; this.trail = []; }
    start(wps) {
      const sim = this.sim, r = sim.robot;
      this.wps = wps; this.i = 0; this.active = true; this.lookUntil = 0; sim.explorer.black = []; this.state = 'go'; this.t0 = sim.t; this.lostT = 0; this.goalReached = false;
      this.trail = [{ p: r.est.p.slice(), ok: true }]; this.lastGood = 0; this.okRun = 0;
      sim.explorer.active && sim.explorer.stop();
    }
    stop() { this.active = false; this.state = 'idle'; this.cmd = { stick: [0, 0], scan: false, lean: undefined }; }
    steer(target, near) {
      const sim = this.sim, r = sim.robot, e = r.est, P = sim.P;
      const yaw = yawOf(e.q), dx = target[0] - e.p[0], dy = target[1] - e.p[1], d = Math.hypot(dx, dy) || 1;
      const c = Math.cos(-yaw), sn = Math.sin(-yaw);
      const linked = sim.t - (sim.link.lastAckT || -9) < 0.5;
      let lean;
      if (P.adaptiveLean) lean = linked && sim.lastRx ? chooseLean(sim, target) : (sim.leanPick = { lean: onboardLean(r, Math.min(d, 0.95)), by: 'onboard' }, sim.leanPick.lean);
      this.cmd = { stick: [(c * dx - sn * dy) / d, (sn * dx + c * dy) / d], scan: false, lean };
      return d;
    }
    tick() {
      const sim = this.sim, r = sim.robot, e = r.est, P = sim.P; if (!this.active) return;
      if (r.fallen) { this.cmd = { stick: [0, 0], scan: false, lean: undefined }; if (P.exAutoRight && !r.broken) { this.fallT = this.fallT || sim.t; if (sim.t - this.fallT > 1.5) { this.fallT = 0; r.reset(r.lastStable ? r.lastStable.xy : sim.ter.spawn, r.lastStable ? r.lastStable.yaw : 0, false); } } return; }
      const linked = sim.t - (sim.link.lastAckT || -9) < 0.5;
      // stuck (against a wall nobody had seen when the path was planned): back off one hop, then skip ahead
      if (!this.prog || Math.hypot(e.p[0] - this.prog.p[0], e.p[1] - this.prog.p[1]) > 0.2) this.prog = { p: e.p.slice(), t: sim.t };
      if ((this.state === 'go' || this.state === 'return') && sim.t - this.prog.t > 4 && !this.backoff) {
        const c = this.cmd.stick; this.backoff = { until: sim.t + 1.3, stick: [-(c[0] || 1), -(c[1] || 0)] }; this.prog = { p: e.p.slice(), t: sim.t }; this.stucks = (this.stucks || 0) + 1;
        if (this.state === 'go') this.i = Math.min(this.wps.length - 1, this.i + 1); else this.ri = Math.max(0, this.ri - 1);
      }
      if (this.backoff) { if (sim.t < this.backoff.until) { this.cmd = { stick: this.backoff.stick, scan: false, lean: 6 * DEG }; return; } this.backoff = null; }
      // breadcrumbs, and the last place the link was fine
      const last = this.trail[this.trail.length - 1];
      if (Math.hypot(e.p[0] - last.p[0], e.p[1] - last.p[1]) > 0.25) this.trail.push({ p: e.p.slice(), ok: linked });
      if (linked) { this.lastGood = this.trail.length - 1; this.lostT = 0; this.okRun += 0.02; } else { this.lostT += 0.02; this.okRun = 0; }
      if (this.state !== 'return' && this.state !== 'done' && !linked && this.lostT > P.lostTimeout) { this.state = 'return'; this.ri = this.trail.length - 1; this.why = 'timer'; }
      if (this.state === 'go' && this.lookUntil > sim.t) { this.cmd = { stick: [0, 0], scan: true, lean: undefined }; return; }
      if (this.state === 'go') {
        // pure pursuit along the waypoints
        while (this.i < this.wps.length - 1 && Math.hypot(this.wps[this.i][0] - e.p[0], this.wps[this.i][1] - e.p[1]) < 0.55) this.i++;
        const goal = this.wps[this.wps.length - 1];
        if (Math.hypot(goal[0] - e.p[0], goal[1] - e.p[1]) < 0.35) { this.state = 'scan'; this.scanT0 = sim.t; this.goalReached = true; }
        else this.steer(this.wps[this.i]);
      }
      if (this.state === 'scan') {
        this.cmd = { stick: [0, 0], scan: true, lean: undefined };
        if (sim.t - this.scanT0 > P.missionScanT) { if (linked) { this.state = 'done'; } else { this.state = 'return'; this.ri = this.trail.length - 1; this.why = 'goal reached, no link'; } }
      }
      if (this.state === 'return') {
        // retrace the breadcrumbs until the link has been back for a moment (or the start of the trail)
        if (linked && this.okRun > 1.0) { this.state = 'done'; this.cmd = { stick: [0, 0], scan: false, lean: undefined }; return; }
        while (this.ri > 0 && Math.hypot(this.trail[this.ri].p[0] - e.p[0], this.trail[this.ri].p[1] - e.p[1]) < 0.45) this.ri--;
        if (this.ri <= 0 && Math.hypot(this.trail[0].p[0] - e.p[0], this.trail[0].p[1] - e.p[1]) < 0.35) { this.state = 'done'; this.cmd = { stick: [0, 0], scan: false, lean: undefined }; return; }
        this.steer(this.trail[Math.max(0, this.ri)].p);
      }
      if (this.state === 'done') this.cmd = { stick: [0, 0], scan: false, lean: undefined };
    }
  }

  // ------------------------------------------------ frontier exploration (base station)
  // A 2D grid from the 3D map: unknown / walkable / obstacle / vegetation. Frontiers are walkable cells next
  // to unknown ones; the robot is sent to the cheapest frontier cluster (path cost minus size), does a short
  // static scan there, and when nothing is left it hops back to where exploration started.
  const mp0 = (sim) => (sim.nav().floorZ === undefined ? 0 : sim.nav().floorZ);
  class Explorer {
    constructor(sim) {
      this.sim = sim; this.cs = 0.25; const ter = sim.ter;
      this.o = ter.o; this.n = Math.ceil(ter.size / this.cs);
      this.active = false; this.state = 'idle'; this.cmd = { stick: [0, 0], scan: false };
      this.black = []; this.vis = { frontiers: [], path: [], target: null }; this.planT = -1; this.goals = 0;
    }
    start() { const f = this.sim.lastRx; this.home = f ? f.pHat.slice() : this.sim.robot.p.slice(); this.active = true; this.black = []; this.goals = 0; this.t0 = this.sim.t;
      this.state = 'scan'; this.scanT0 = this.sim.t; this.vis.target = this.home.slice(); } // look around first
    stop() { this.active = false; this.state = 'idle'; this.cmd = { stick: [0, 0], scan: false }; this.vis = { frontiers: [], path: [], target: null }; }
    cellOf(x, y) { return [Math.floor((x - this.o) / this.cs), Math.floor((y - this.o) / this.cs)]; }
    grid() {
      const mp = this.sim.nav(), n = this.n, N2 = n * n;
      const zmin = new Float32Array(N2).fill(99), zmax = new Float32Array(N2).fill(-99), veg = new Uint16Array(N2), cnt = new Uint16Array(N2);
      const p = [0, 0, 0], over = (mp.floorZ === undefined ? 0 : mp.floorZ) + 1.6; // ceilings and pipes are not obstacles
      for (let s = 0; s < mp.n; s++) {
        if (mp.L[s] <= mp.iso) continue;
        mp.pos(s, p, 0); if (p[2] > over) continue;
        const [i, j] = this.cellOf(p[0], p[1]); if (i < 0 || j < 0 || i >= n || j >= n) continue;
        const k = j * n + i; cnt[k]++;
        if (mp.xsig[s] > 0.05) { veg[k]++; zmin[k] = Math.min(zmin[k], p[2]); continue; } // grass top is not a wall
        zmin[k] = Math.min(zmin[k], p[2]); zmax[k] = Math.max(zmax[k], p[2]);
      }
      // 0 unknown, 1 walkable, 2 obstacle (taller than a hop clears), 3 vegetation (walkable, a bit dearer), 4 no-return hazard
      const g = new Uint8Array(N2), floor = new Float32Array(N2);
      for (let k = 0; k < N2; k++) {
        if (!cnt[k]) continue;
        floor[k] = zmin[k];
        g[k] = zmax[k] - zmin[k] > 0.55 ? 2 : veg[k] * 2 > cnt[k] ? 3 : 1;
      }
      // no-return patches where the floor must be (puddles are invisible to dToF): hazard, unless something was seen there
      for (const [key, c] of mp.dark) {
        if (c < 3) continue; const [i, j] = key.split(',').map(Number); if (i < 0 || j < 0 || i >= n || j >= n) continue;
        const k = j * n + i; if (!g[k]) { g[k] = 4; floor[k] = 0; }
      }
      // where the robot has been is walkable by definition (the sensor never sees right under its foot)
      const tr = mp.trail;
      for (let q = Math.max(0, tr.length - 4000); q < tr.length; q += 2) {
        const [i, j] = this.cellOf(tr[q][0], tr[q][1]);
        for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) { const ii = i + di, jj = j + dj; if (ii < 0 || jj < 0 || ii >= n || jj >= n) continue; const k = jj * n + ii; if (!g[k]) { floor[k] = tr[q][2] - 0.12; g[k] = 1; } }
      }
      // fill single-cell holes in the sparse floor (the zone grid leaves gaps at range)
      const g2 = g.slice();
      for (let j = 1; j < n - 1; j++) for (let i = 1; i < n - 1; i++) {
        const k = j * n + i; if (g[k]) continue;
        let w = 0, fz = 0; for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) { const q = k + dj * n + di; if (g[q] === 1 || g[q] === 3) { w++; fz += floor[q]; } }
        if (w >= 4) { g2[k] = 1; floor[k] = fz / w; }
      }
      return { g: g2, floor };
    }
    plan() {
      const sim = this.sim, f = sim.lastRx; if (!f) return;
      const { g, floor } = this.grid(), n = this.n;
      const here = this.cellOf(f.pHat[0], f.pHat[1]), hk = here[1] * n + here[0];
      // Dijkstra from the robot over walkable cells
      const cost = new Float32Array(n * n).fill(1e9), prev = new Int32Array(n * n).fill(-1), done = new Uint8Array(n * n);
      cost[hk] = 0; const open = [hk];
      while (open.length) {
        let bi = 0; for (let q = 1; q < open.length; q++) if (cost[open[q]] < cost[open[bi]]) bi = q;
        const k = open[bi]; open[bi] = open[open.length - 1]; open.pop();
        if (done[k]) continue; done[k] = 1;
        const i = k % n, j = (k / n) | 0;
        for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
          if (!di && !dj) continue; const ii = i + di, jj = j + dj; if (ii < 0 || jj < 0 || ii >= n || jj >= n) continue;
          const q = jj * n + ii; if (done[q] || !(g[q] === 1 || g[q] === 3)) continue;
          // big height steps cost more (a stair or a pallet is a hop, not a stroll)
          const step = Math.abs(floor[q] - floor[k]) > 0.3 ? 2 : 0;
          // keep a cell of clearance from walls: landings scatter by ~10-20 cm
          let near = 0; for (let b = -1; b <= 1; b++) for (let a = -1; a <= 1; a++) if (g[q + b * n + a] === 2) near = 3;
          const c = cost[k] + (di && dj ? 1.414 : 1) + (g[q] === 3 ? 0.4 : 0) + step + near;
          if (c < cost[q]) { cost[q] = c; prev[q] = k; open.push(q); }
        }
      }
      // frontier cells and clusters
      const fr = new Uint8Array(n * n), front = [];
      const blocked = (x, y) => this.black.some((b) => Math.hypot(b[0] - x, b[1] - y) < 0.7);
      for (let j = 1; j < n - 1; j++) for (let i = 1; i < n - 1; i++) {
        const k = j * n + i; if (!(g[k] === 1 || g[k] === 3) || cost[k] >= 1e9) continue;
        if (!g[k - 1] || !g[k + 1] || !g[k - n] || !g[k + n]) {
          const x = this.o + (i + 0.5) * this.cs, y = this.o + (j + 0.5) * this.cs;
          if (blocked(x, y)) continue;
          fr[k] = 1; front.push([x, y, floor[k] + 0.03]);
        }
      }
      const seen = new Uint8Array(n * n), clusters = [];
      for (let k = 0; k < n * n; k++) {
        if (!fr[k] || seen[k]) continue;
        const cl = [], st = [k]; seen[k] = 1;
        while (st.length) { const q = st.pop(); cl.push(q); const i = q % n, j = (q / n) | 0;
          for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) { const r = (j + dj) * n + i + di; if (r >= 0 && r < n * n && fr[r] && !seen[r]) { seen[r] = 1; st.push(r); } } }
        if (cl.length >= 3) clusters.push(cl);
      }
      this.vis.frontiers = front;
      let best = null, bs = 1e9;
      for (const cl of clusters) {
        // target: the member cell closest (by path) to the cluster centre
        let cx = 0, cy = 0; cl.forEach((q) => { cx += q % n; cy += (q / n) | 0; }); cx /= cl.length; cy /= cl.length;
        let tk = cl[0], td = 1e9; for (const q of cl) { const d = Math.hypot(q % n - cx, ((q / n) | 0) - cy); if (d < td) { td = d; tk = q; } }
        const dist = cost[tk] * this.cs; if (dist < 0.5) continue;
        const sc = dist - 0.08 * cl.length;
        if (sc < bs) { bs = sc; best = tk; }
      }
      let goal = best;
      if (goal === null) {
        // nothing left to explore: go home
        const hc = this.cellOf(this.home[0], this.home[1]), hk2 = hc[1] * n + hc[0];
        if (cost[hk2] < 1e9 && Math.hypot(f.pHat[0] - this.home[0], f.pHat[1] - this.home[1]) > 0.5) { goal = hk2; this.state = 'home'; }
        else { this.state = 'done'; this.path = []; this.vis.path = []; this.vis.target = null; return; }
      } else if (this.state !== 'scan') this.state = 'go';
      const path = []; for (let q = goal; q >= 0; q = prev[q]) path.push([this.o + (q % n + 0.5) * this.cs, this.o + (((q / n) | 0) + 0.5) * this.cs, floor[q] + 0.03]);
      path.reverse();
      this.path = path; this.vis.path = path; this.vis.target = path[path.length - 1];
      if (this.goal !== goal) { this.goal = goal; this.goalT = sim.t; }
    }
    // base station: a path from the robot to a clicked point; unknown cells are allowed (dearer), so a goal
    // around a corner nobody has seen yet is fine. Returns waypoints in map coordinates.
    pathTo(target) {
      const sim = this.sim, f = sim.lastRx; if (!f) return null;
      const { g, floor } = this.grid(), n = this.n;
      const here = this.cellOf(f.pHat[0], f.pHat[1]), hk = here[1] * n + here[0];
      const tc = this.cellOf(target[0], target[1]); if (tc[0] < 0 || tc[1] < 0 || tc[0] >= n || tc[1] >= n) return null;
      const cost = new Float32Array(n * n).fill(1e9), prev = new Int32Array(n * n).fill(-1), done = new Uint8Array(n * n);
      cost[hk] = 0; const open = [hk];
      // unknown is allowed, but not right behind a seen wall (walls have thickness; what's behind one is not a way)
      const nearWall = new Uint8Array(n * n);
      for (let j = 1; j < n - 1; j++) for (let i = 1; i < n - 1; i++) { const k = j * n + i; if (g[k] !== 2 && g[k] !== 4) continue; for (let b = -2; b <= 2; b++) for (let a = -2; a <= 2; a++) { const ii = i + a, jj = j + b; if (ii >= 0 && jj >= 0 && ii < n && jj < n) nearWall[jj * n + ii] = 1; } }
      // known floor only: route to the known cell nearest the click, then the last leg goes straight on into the
      // unknown and gets re-planned as the map grows (routing through unknown space ran into unseen walls)
      const pass = (q) => g[q] === 1 || g[q] === 3;
      while (open.length) {
        let bi = 0; for (let q = 1; q < open.length; q++) if (cost[open[q]] < cost[open[bi]]) bi = q;
        const k = open[bi]; open[bi] = open[open.length - 1]; open.pop();
        if (done[k]) continue; done[k] = 1;
        const i = k % n, j = (k / n) | 0;
        for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
          if (!di && !dj) continue; const ii = i + di, jj = j + dj; if (ii < 1 || jj < 1 || ii >= n - 1 || jj >= n - 1) continue;
          const q = jj * n + ii; if (done[q] || !pass(q)) continue;
          let near = 0; for (let b = -1; b <= 1; b++) for (let a = -1; a <= 1; a++) if (g[q + b * n + a] === 2 || g[q + b * n + a] === 4) near = 6;
          const c = cost[k] + (di && dj ? 1.414 : 1) * (g[q] === 0 ? 4 : 1) + (g[q] === 3 ? 0.4 : 0) + near;
          if (c < cost[q]) { cost[q] = c; prev[q] = k; open.push(q); }
        }
      }
      // the click itself if it is reachable on known floor; otherwise the frontier (known floor next to unknown)
      // that best trades path length against how much closer it gets to the click: explore towards the goal
      let gk = -1, gd = 1e9;
      const tk = tc[1] * n + tc[0];
      for (let k = 0; k < n * n; k++) { if (cost[k] >= 1e9) continue; const d = Math.hypot(k % n - tc[0], ((k / n) | 0) - tc[1]); if (d < gd) { gd = d; gk = k; } }
      if (gk < 0) return null;
      this.goalKnown = gd <= 2;
      if (!this.goalKnown) {
        let bs = 1e9;
        for (let j = 1; j < n - 1; j++) for (let i = 1; i < n - 1; i++) {
          const k = j * n + i; if (cost[k] >= 1e9) continue;
          // a frontier only if the unknown next to it is not just the dark side of a seen wall
          let fr = false; for (const q of [k - 1, k + 1, k - n, k + n]) if (!g[q] && !nearWall[q]) { fr = true; break; }
          if (!fr) continue;
          const x = this.o + (i + 0.5) * this.cs, y = this.o + (j + 0.5) * this.cs;
          if (this.black.some((b) => Math.hypot(b[0] - x, b[1] - y) < 0.6)) continue;
          const sc = cost[k] * this.cs + 1.5 * Math.hypot(i - tc[0], j - tc[1]) * this.cs;
          if (sc < bs) { bs = sc; gk = k; }
        }
      }
      const path = []; for (let q = gk; q >= 0; q = prev[q]) path.push([this.o + (q % n + 0.5) * this.cs, this.o + (((q / n) | 0) + 0.5) * this.cs, (g[q] ? floor[q] : (mp0(sim))) + 0.03]);
      path.reverse();
      const end = path[path.length - 1];
      if (Math.hypot(end[0] - target[0], end[1] - target[1]) > 0.4) path.push([target[0], target[1], end[2]]);
      // thin it out: every ~0.5 m
      const out = [path[0]]; for (const p of path) if (Math.hypot(p[0] - out[out.length - 1][0], p[1] - out[out.length - 1][1]) >= 0.5) out.push(p);
      if (out[out.length - 1] !== path[path.length - 1]) out.push(path[path.length - 1]);
      return out;
    }
    tick() {
      const sim = this.sim, f = sim.lastRx; if (!this.active || !f) return;
      const r = sim.robot;
      if (r.fallen) {
        // stand-in for a self-righting manoeuvre: after a pause the robot is upright where it last stood stable
        this.cmd = { stick: [0, 0], scan: false };
        if (!sim.P.exAutoRight || r.broken) { this.state = 'fallen'; return; }
        this.fallT = this.fallT || sim.t;
        if (sim.t - this.fallT > 1.5) { this.falls = (this.falls || 0) + 1; this.fallT = 0; if (this.vis.target) this.black.push(this.vis.target.slice()); r.reset(r.lastStable ? r.lastStable.xy : sim.ter.spawn, r.lastStable ? r.lastStable.yaw : 0, false); this.planT = -1; this.state = 'go'; }
        return;
      }
      if (this.state === 'scan') {
        this.cmd = { stick: [0, 0], scan: true };
        if (sim.t - this.scanT0 > sim.P.exScanT) { this.black.push(this.vis.target.slice()); this.state = 'go'; this.planT = -1; }
      }
      if (this.state !== 'scan' && sim.t - this.planT > 0.5) { this.planT = sim.t; this.plan(); }
      if (this.state === 'done') { this.cmd = { stick: [0, 0], scan: false }; return; }
      if (this.state === 'scan' || !this.path || !this.path.length) return;
      const p = f.pHat, tgt = this.vis.target;
      if (Math.hypot(tgt[0] - p[0], tgt[1] - p[1]) < 0.4) {
        if (this.state === 'home') { this.state = 'done'; this.cmd = { stick: [0, 0], scan: false }; return; }
        if (sim.P.exSpin === 'continuous') { this.goals++; this.black.push(tgt.slice()); this.planT = -1; return; } // it has been spinning all along
        this.state = 'scan'; this.scanT0 = sim.t; this.goals++; this.cmd = { stick: [0, 0], scan: true }; return;
      }
      if (sim.t - this.goalT > 25) { this.black.push(tgt.slice()); this.planT = -1; return; } // unreachable or stuck
      // pure pursuit: aim at the path point ~0.7 m ahead
      let aim = tgt;
      for (const q of this.path) if (Math.hypot(q[0] - p[0], q[1] - p[1]) > 0.7) { aim = q; break; }
      const yaw = yawOf(f.qHat), dx = aim[0] - p[0], dy = aim[1] - p[1], d = Math.hypot(dx, dy) || 1;
      const c = Math.cos(-yaw), sn = Math.sin(-yaw);
      const m = Math.min(1, Math.hypot(tgt[0] - p[0], tgt[1] - p[1]) / 0.8 + 0.35);
      this.cmd = { stick: [(c * dx - sn * dy) / d * m, (sn * dx + c * dy) / d * m], stickW: [dx / d * m, dy / d * m], scan: false, lean: sim.P.adaptiveLean ? chooseLean(sim, aim) : undefined };
    }
  }

  // ------------------------------------------------------------- the thing
  // It only moves while no sensor is looking at it. It walks the bunker's open cells towards the robot,
  // and if it gets close it knocks the robot over and the radio goes dead for a while.
  class Thing {
    constructor(sim, p) {
      this.sim = sim; const ter = sim.ter;
      this.idx = ter.prims.length;
      ter.prims.push({ type: 'cyl', c: [p[0], p[1], 0.75], a: [0, 0, 1], r: 0.2, hl: 0.75, mat: 14, kind: 'thing' });
      ter.buildGrid();
      this.seenT = -9; this.restUntil = 0; this.attacks = 0; this.seenCount = 0; this.moving = false;
    }
    get p() { return this.sim.ter.prims[this.idx].c; }
    flow() {
      // breadth-first distances from the robot over the open cells
      const ter = this.sim.ter, n = ter.openN, g = ter.openG, o = ter.o, r = this.sim.robot.p;
      const dist = new Int16Array(n * n).fill(-1), q = [];
      const rk = Math.floor((r[1] - o) / g) * n + Math.floor((r[0] - o) / g); if (!ter.open[rk]) return null;
      dist[rk] = 0; q.push(rk);
      for (let h = 0; h < q.length; h++) { const k = q[h], i = k % n, j = (k / n) | 0; for (const [a, b] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) { const ii = i + a, jj = j + b, kk = jj * n + ii; if (ii < 0 || jj < 0 || ii >= n || jj >= n || !ter.open[kk] || dist[kk] >= 0) continue; dist[kk] = dist[k] + 1; q.push(kk); } }
      return dist;
    }
    update(dt) {
      const sim = this.sim, ter = sim.ter, r = sim.robot, P = sim.P;
      this.moving = false;
      if (sim.t - this.seenT < 0.6 || sim.t < this.restUntil) return;   // watched: perfectly still
      const p = this.p, to = sub(r.p, p); to[2] = 0; const d = Math.hypot(to[0], to[1]);
      if (d < 0.42 && !r.fallen) {
        r.v = add(r.v, [-to[0] / d * 1.5, -to[1] / d * 1.5, 1.2]); r.w = add(r.w, [8 * (sim.rng() - 0.5), 8 * (sim.rng() - 0.5), 6]);
        sim.jamUntil = sim.t + 3; this.attacks++; this.restUntil = sim.t + 12;
        const far = ter.rooms ? ter.rooms.filter((rm) => rm.big && Math.hypot(rm.cx - r.p[0], rm.cy - r.p[1]) > 7) : [];
        const rm = far.length ? far[Math.floor(sim.rng() * far.length)] : null;
        ter.movePrim(this.idx, rm ? [rm.cx, rm.cy, 0.75] : [p[0] - to[0] / d * 6, p[1] - to[1] / d * 6, 0.75]);
        return;
      }
      let dir = d > 1e-6 ? [to[0] / d, to[1] / d] : [0, 0];
      if (ter.open) {
        if (!this.field || sim.t - this.fieldT > 1) { this.field = this.flow(); this.fieldT = sim.t; }
        const f = this.field, n = ter.openN, g = ter.openG, o = ter.o;
        if (f) {
          const i = Math.floor((p[0] - o) / g), j = Math.floor((p[1] - o) / g);
          let best = null, bd = f[j * n + i] >= 0 ? f[j * n + i] : 1e9;
          for (let b = -1; b <= 1; b++) for (let a = -1; a <= 1; a++) { const kk = (j + b) * n + i + a, v = f[kk]; if (v >= 0 && v < bd) { bd = v; best = [a, b]; } }
          if (best) { const l = Math.hypot(best[0], best[1]); dir = [best[0] / l, best[1] / l]; }
        }
      }
      const step = P.thingSpeed * dt;
      ter.movePrim(this.idx, [p[0] + dir[0] * step, p[1] + dir[1] * step, 0.75]); this.moving = true;
    }
  }

  // ----------------------------------------------------------------- sim
  class Sim {
    constructor(opts = {}) {
      this.P = Object.assign(defaultParams(), opts.params || {});
      this.seed = opts.seed || 7;
      this.rng = mulberry32(this.seed * 977 + 1);
      this.ter = opts.terrain || new Terrain(this.seed, 24, 0.05, this.P.env);
      this.dt = 5e-5; this.t = 0; this.steps = 0;
      this.estDt = 1e-3; this.ctlDt = 1e-3;
      this.robot = new Robot(this.P, this.ter, this.rng);
      this.base = this.ter.base.slice();
      this.tof = new ToF(this.robot, this.rng);
      this.cam = new Camera(this.robot, this.rng); this.camOut = []; this.laser = new LaserLine(this); this.laserMap = new LaserMap(this.ter); this.laserLog = [];
      this.link = new Link(this, this.rng);
      this.mapper = new Mapper(this.ter, this.P.mapRes, this.P.coneCarve !== false); this.newNav();
      this.matcher = new Matcher();
      this.explorer = new Explorer(this);
      this.mission = new Mission(this);
      // radio relays the robot can drop behind itself, and whatever lives in the bunker
      this.relays = []; this.relayVer = 0; this.things = [];
      if (this.ter.kind === 'bunker' && this.P.things > 0 && this.ter.rooms) {
        const far = this.ter.rooms.filter((rm) => rm.big && Math.hypot(rm.cx - this.ter.spawn[0], rm.cy - this.ter.spawn[1]) > 9);
        for (let i = 0; i < Math.min(this.P.things, far.length); i++) { const rm = far[Math.floor(this.rng() * far.length)]; this.things.push(new Thing(this, [rm.cx, rm.cy])); }
      }
      this.received = []; this.lastRx = null;
      this.tofT = 0; this.chanT = 0;
      this.input = { fwd: 0, left: 0, lean: 10 * DEG, yawRate: 0, winch: false, jump: false };
      this.trueTrail = [];
    }
    // fine display cells (< 3 cm) get a 5 cm companion map: scan matching, exploration and hop prediction keep
    // working on the same evidence as before, only the picture changes
    newNav() { this.navMapper = this.P.mapRes < 0.029 ? new Mapper(this.ter, 0.05, this.P.coneCarve !== false) : null; }
    nav() { return this.navMapper || this.mapper; }
    mapInsert(f) { this.mapper.insert(f); if (this.navMapper) this.navMapper.insert(f); }
    base_receive(frame, t) {
      const P = this.P, m = this.matcher;
      if (!P.scanMatch) { this.mapInsert(frame); this.lastRx = frame; this.lastRxT = t; return; }
      if (frame.rc !== m.rc) { if (m.rc !== undefined) m.restart(); m.rc = frame.rc; } // robot was reset: its estimate restarted at the truth
      const fc = m.correct(frame);
      m.rawBatch = m.rawBatch || []; m.rawBatch.push(frame);
      this.lastRx = fc; this.lastRxT = t;
      m.batch.push(fc);
      if (m.batch.length >= P.smBatch) {
        let fixed = m.register(this.nav(), m.batch, P);
        if (P.smFrameZ) { const mf = -1; fixed = fixed.map((f) => m.refineZ(this.nav(), f, mf)); }
        // undo-able record: raw frames + the transform they were placed with
        const rawB = m.rawBatch;
        m.batch = []; m.rawBatch = [];
        let rebuilt = null;
        if (P.loopClose) {
          const lr = m.tryLoop(this, fixed);
          if (lr) {
            m.record(rawB, P, fixed);
            rebuilt = m.closeLoop(this, lr, fixed);
            this.mapper = rebuilt; this.mapVersion = (this.mapVersion || 0) + 1;
            this.newNav(); if (this.navMapper) for (const e of m.log) this.navMapper.insert(Matcher.place(e));
            if (this.laserLog.length) this.rebuildLaser(m);
            if (this.camLog) { const idx = new Map(m.log.map((e) => [e.f, e])); for (const pk of this.camLog) { const e = idx.get(pk.frame), fr = e ? Matcher.apply(e.T, pk.pose) : m.correct(pk.pose); this.fuseCam(rebuilt, pk, fr); if (this.navMapper) this.fuseCam(this.navMapper, pk, fr); } }
            return;
          }
        }
        fixed.forEach((f) => this.mapInsert(f));
        m.record(rawB, P, fixed);
      }
    }
    // camera packet at the base station: zone labels go into the cells those zones hit, the thumbnail colours the cells it sees
    base_receive_laser(pkt, t) {
      this.laserLog.push(pkt); this.lastLaser = pkt;
      const fr = this.P.scanMatch ? this.matcher.correct(pkt.pose) : pkt.pose, pts = laserTriangulate(this.P, pkt, fr, this.laser.calErr());
      for (const p of pts) this.laserMap.add(p);
      // simulation-only check: error relative to the robot (move each point by truth-pose * estimated-pose^-1),
      // i.e. what footstep planning sees; the absolute error also contains how far the whole map has drifted
      if (pkt.pose.pTrueC && pts.length) {
        const RT = qmat(pkt.pose.qTrueC), RE = qmat(fr.qHat), ter = this.ter, D = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]], p = [0, 0, 0];
        const E = this.laserRelErr || (this.laserRelErr = []);
        for (let k = 0; k < 8; k++) {
          const a = pts[Math.floor(this.rng() * pts.length)], q = add(pkt.pose.pTrueC, mv(RT, mtv(RE, sub(a, fr.pHat))));
          if (ter.inGrass(q) || ter.vegetationAt(q, 0.03)) continue;
          const ins = ter.solidAt(q); let d = 0.05;
          outer: for (let t = 0.0005; t <= 0.05; t += 0.0005) for (const u of D) { p[0] = q[0] + u[0] * t; p[1] = q[1] + u[1] * t; p[2] = q[2] + u[2] * t; if (ter.solidAt(p) !== ins) { d = t; break outer; } }
          E.push(d); if (E.length > 3000) E.shift();
        }
      }
    }
    laserRelStats() {
      const E = this.laserRelErr; if (!E || !E.length) return null; const e = E.slice().sort((a, b) => a - b);
      return { med: e[e.length >> 1], p90: e[Math.floor(e.length * 0.9)], w1: e.filter((x) => x <= 0.001).length / e.length, w2: e.filter((x) => x <= 0.002).length / e.length, w5: e.filter((x) => x <= 0.005).length / e.length, n: e.length };
    }
    rebuildLaser(m) {
      this.laserMap = new LaserMap(this.ter); const idx = new Map(m.log.map((e) => [e.f, e]));
      for (const pk of this.laserLog) { const e = idx.get(pk.frame), fr = e ? Matcher.apply(e.T, pk.pose) : m.correct(pk.pose); for (const p of laserTriangulate(this.P, pk, fr, this.laser.calErr())) this.laserMap.add(p); }
    }
    base_receive_cam(pkt, t) {
      this.camLog = this.camLog || []; this.camLog.push(pkt);
      this.lastCam = pkt; this.lastCamT = t;
      const fr = this.P.scanMatch ? this.matcher.correct(pkt.pose) : pkt.pose;
      if (this.navMapper) this.fuseCam(this.navMapper, pkt, fr);
      this.fuseCam(this.mapper, pkt, fr);   // last: the packet keeps the pose used for the displayed map
    }
    fuseCam(mp, pkt, fr) {
      const P = this.P; mp.fuseCam = P.camFuse; pkt.fr = fr; pkt.view = null;
      const N = fr.N, zw = fr.fov / N, R = qmat(fr.qHat), cd = Math.cos(fr.dep), sd = Math.sin(fr.dep);
      const o = add(fr.pHat, mv(R, fr.pos));
      const dirOf = (az, el) => { const d0 = nrm([1, -Math.tan(az), Math.tan(el)]); return mv(R, [d0[0] * cd + d0[2] * sd, d0[1], -d0[0] * sd + d0[2] * cd]); };
      // every map cell in front of the camera is projected into the picture: it takes the tile's label and the
      // pixel's colour, unless the dToF zone there saw something closer (then the cell is hidden)
      const f = mv(R, [cd, 0, -sd]), ly = mv(R, [0, 1, 0]), up = mv(R, [sd, 0, cd]);
      const th = Math.tan(pkt.hfov / 2), tv = th * pkt.TH / pkt.TW, q = [0, 0, 0];
      for (let s = 0; s < mp.n; s++) {
        if (mp.L[s] <= mp.iso) continue;
        mp.pos(s, q, 0); const v = sub(q, o); let a = dot(v, f); if (a < 0.08) continue;
        const dist = len(v); if (dist > 3) continue;
        let b = dot(v, ly), c = dot(v, up);
        let vv = ((-c / a) / tv + 1) / 2;
        if (pkt.w) {
          // rolling shutter: this row was exposed at a slightly different time, when the body had turned a bit
          const dtr = (vv - 0.5) * pkt.ro, vb = mtv(R, v), vb2 = sub(vb, scl(crs(pkt.w, vb), dtr));
          a = vb2[0] * cd - vb2[2] * sd; b = vb2[1]; c = vb2[0] * sd + vb2[2] * cd; if (a < 0.08) continue;
          vv = ((-c / a) / tv + 1) / 2;
        }
        const u = ((-b / a) / th + 1) / 2;
        if (u < 0 || vv < 0 || u >= 1 || vv >= 1) continue;
        let w = 1 / (0.2 + dist * dist);
        const az = Math.atan(-b / a), el = Math.atan(c / a), j = Math.floor(az / zw + N / 2), i = Math.floor(N / 2 - el / zw);
        // a zone's closest return can be well in front of the rest of what it covers (grazing floor), hence the slack
        if (i >= 0 && j >= 0 && i < N && j < N) { const k = i * N + j; if (fr.valid[k] && dist > fr.ranges[k] * 1.5 + 0.12) continue; }
        else { if (dist > 2.2) continue; w *= 0.4; }   // outside the dToF field: no occlusion check, trust it less
        const ti = Math.floor(vv * pkt.GY) * pkt.GX + Math.floor(u * pkt.GX), lab = pkt.labels[ti];
        if (lab === 1) mp.camV[s] += w * pkt.conf[ti]; else if (lab === 0) mp.camS[s] += w * pkt.conf[ti];
        const pi = (Math.floor(vv * pkt.TH) * pkt.TW + Math.floor(u * pkt.TW)) * 3;
        // per-surface colour fusion over all views: undo gamma and exposure, divide out the light that fell on the
        // surface (flash LED: distance and angle known from the map; ambient: rough guess), and weight each view by
        // how well it was exposed. Dark, distant or grazing views then barely count instead of greying the cell.
        const lin = [0, 1, 2].map((ch) => Math.pow(pkt.thumb[pi + ch] / 255, 2.2)), Lm = (lin[0] + lin[1] + lin[2]) / 3;
        if (Lm < 0.01 || Math.max(lin[0], lin[1], lin[2]) > 0.97) continue;          // black or clipped: no information
        const n = mp.normalAt(s), vd = scl(v, 1 / dist), cosI = n ? Math.abs(dot(n, vd)) : 0.6;
        const amb = ambientOf(P, this.ter);
        const E = amb * 0.8 + (pkt.led ? P.camLedK * Math.max(0.15, cosI) / (dist * dist + 0.05) : 0);
        const qw = clamp((Lm - 0.01) / 0.15, 0, 1) * Math.max(0.15, cosI) * (pkt.blurPx > 2 ? 0.3 : 1) * w;
        for (let ch = 0; ch < 3; ch++) { const alb = clamp(lin[ch] / (pkt.gain * E), 0, 1.5); (ch === 0 ? mp.cR : ch === 1 ? mp.cG : mp.cB)[s] += qw * alb; }
        mp.cW[s] += qw;
        mp.touch(s);
      }
    }
    // ---- projective texturing (base station): each mesh triangle gets the one photo that sees it best
    camView(pkt) {
      if (pkt.view && pkt.view.fr === pkt.fr) return pkt.view;
      const fr = pkt.fr, R = qmat(fr.qHat), cd = Math.cos(fr.dep), sd = Math.sin(fr.dep);
      const o = add(fr.pHat, mv(R, fr.pos)), th = Math.tan(pkt.hfov / 2);
      pkt.view = { fr, R, cd, sd, o, f: mv(R, [cd, 0, -sd]), ly: mv(R, [0, 1, 0]), up: mv(R, [sd, 0, cd]), th, tv: th * pkt.TH / pkt.TW, zw: fr.fov / fr.N };
      return pkt.view;
    }
    // world point -> [u, v] in 0..1 (v down), rolling shutter undone; null if behind / outside
    camProject(pkt, V, q, out) {
      const v = sub(q, V.o); let a = dot(v, V.f); if (a < 0.08) return null;
      let b = dot(v, V.ly), c = dot(v, V.up);
      let vv = ((-c / a) / V.tv + 1) / 2;
      if (pkt.w) {
        const dtr = (vv - 0.5) * pkt.ro, vb = mtv(V.R, v), vb2 = sub(vb, scl(crs(pkt.w, vb), dtr));
        a = vb2[0] * V.cd - vb2[2] * V.sd; b = vb2[1]; c = vb2[0] * V.sd + vb2[2] * V.cd; if (a < 0.08) return null;
        vv = ((-c / a) / V.tv + 1) / 2;
      }
      const u = ((-b / a) / V.th + 1) / 2;
      out[0] = u; out[1] = vv; out[2] = a; out[3] = b; out[4] = c;
      return out;
    }
    // pos: 9 floats per triangle (as meshChunk returns). Out: per triangle the camLog index (-1 = none) and 6 uvs.
    texTriangles(pos) {
      const nT = pos.length / 9, pick = new Int32Array(nT).fill(-1), uv = new Float32Array(nT * 6), log = this.camLog || [];
      if (!nT || !log.length) return { pick, uv };
      let cx = 0, cy = 0, cz = 0; for (let i = 0; i < pos.length; i += 3) { cx += pos[i]; cy += pos[i + 1]; cz += pos[i + 2]; }
      const n3 = pos.length / 3; cx /= n3; cy /= n3; cz /= n3;
      // photos taken near this chunk, closest first (cap keeps big runs cheap)
      let cand = [];
      for (let k = 0; k < log.length; k++) { const p = log[k]; if (!p.fr) continue; const V = this.camView(p), d = Math.hypot(V.o[0] - cx, V.o[1] - cy, V.o[2] - cz); if (d < 4) cand.push([d, k]); }
      cand.sort((x, y) => x[0] - y[0]); cand = cand.slice(0, 60).map((c) => c[1]);
      const pr = [0, 0, 0, 0, 0], q = [0, 0, 0], tri = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
      let prev = -1;
      for (let t = 0; t < nT; t++) {
        const p = pos.subarray(t * 9, t * 9 + 9);
        q[0] = (p[0] + p[3] + p[6]) / 3; q[1] = (p[1] + p[4] + p[7]) / 3; q[2] = (p[2] + p[5] + p[8]) / 3;
        const ux = p[3] - p[0], uy = p[4] - p[1], uz = p[5] - p[2], vx = p[6] - p[0], vy = p[7] - p[1], vz = p[8] - p[2];
        let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx; const nl = Math.hypot(nx, ny, nz) || 1; nx /= nl; ny /= nl; nz /= nl;
        let best = -1, bs = 0;
        for (const k of cand) {
          const pk = log[k], V = this.camView(pk);
          const dx = q[0] - V.o[0], dy = q[1] - V.o[1], dz = q[2] - V.o[2], d = Math.hypot(dx, dy, dz); if (d > 3 || d < 0.05) continue;
          const cosI = Math.abs(nx * dx + ny * dy + nz * dz) / d; if (cosI < 0.2) continue;
          if (!this.camProject(pk, V, q, pr)) continue;
          const u = pr[0], v = pr[1]; if (u < 0.01 || v < 0.01 || u > 0.99 || v > 0.99) continue;
          // hidden behind something the dToF zone saw closer?
          const fr = V.fr, az = Math.atan(-pr[3] / pr[2]), el = Math.atan(pr[4] / pr[2]);
          const j = Math.floor(az / V.zw + fr.N / 2), i = Math.floor(fr.N / 2 - el / V.zw);
          let w = 1;
          if (i >= 0 && j >= 0 && i < fr.N && j < fr.N) { const kk = i * fr.N + j; if (fr.valid[kk] && d > fr.ranges[kk] * 1.25 + 0.08) continue; }
          else w = 0.5;
          // how well exposed is it there (thumbnail luminance, linear)
          const pi = (Math.floor(v * pk.TH) * pk.TW + Math.floor(u * pk.TW)) * 3;
          const L = (Math.pow(pk.thumb[pi] / 255, 2.2) + Math.pow(pk.thumb[pi + 1] / 255, 2.2) + Math.pow(pk.thumb[pi + 2] / 255, 2.2)) / 3;
          if (L < 0.004) continue;
          const expo = clamp((L - 0.004) / 0.06, 0.1, 1) * (L > 0.9 ? 0.3 : 1);
          const centre = 1 - 0.5 * Math.max(Math.abs(u - 0.5), Math.abs(v - 0.5));     // lens edges are softer and darker
          let sc = w * cosI * expo * centre / (0.1 + d * d) * (pk.blurPx > 2 ? 0.25 : pk.blurPx > 1 ? 0.7 : 1);
          if (k === prev) sc *= 1.35;                                                  // fewer seams: stick with the neighbour's photo
          if (sc > bs) { bs = sc; best = k; }
        }
        if (best < 0) continue;
        const pk = log[best], V = this.camView(pk); let ok = true;
        for (let c = 0; c < 3 && ok; c++) {
          tri[c][0] = p[c * 3]; tri[c][1] = p[c * 3 + 1]; tri[c][2] = p[c * 3 + 2];
          if (!this.camProject(pk, V, tri[c], pr)) { ok = false; break; }
          uv[t * 6 + c * 2] = clamp(pr[0], 0, 1); uv[t * 6 + c * 2 + 1] = clamp(pr[1], 0, 1);
        }
        if (ok) { pick[t] = best; prev = best; }
      }
      return { pick, uv };
    }
    // point and click: the base plans a path (into the unknown if need be) and sends it while it still can
    goto(target) {
      const linked = this.t - (this.link.lastAckT || -9) < 0.5;
      if (!linked) return { ok: false, why: 'no link: the robot cannot be told' };
      const wps = this.explorer.pathTo(target); if (!wps || wps.length < 2) return { ok: false, why: 'no way there on the map' };
      this.mission.start(wps); this.missionTarget = target.slice();
      return { ok: true, n: wps.length };
    }
    dropRelay() {
      if (this.relays.length >= this.P.relays) return false;
      const r = this.robot; this.relays.push({ p: [r.p[0], r.p[1], this.ter.height(r.p[0], r.p[1]) + 0.06], t: this.t }); this.relayVer++;
      return true;
    }
    thingSeen(p) {
      for (const th of this.things) if (Math.hypot(th.p[0] - p[0], th.p[1] - p[1]) < 0.5) { if (this.t - th.seenT > 2) th.seenCount++; th.seenT = this.t; }
    }
    resetMap() { this.laserRelErr = []; this.laserLog = []; this.laserMap = new LaserMap(this.ter); this.camLog = []; this.mapper = new Mapper(this.ter, this.P.mapRes, this.P.coneCarve !== false); this.newNav(); this.matcher.reset(); this.mapVersion = (this.mapVersion || 0) + 1; }
    step() {
      const dt = this.dt;
      this.estTick = (this.steps % 20) === 0;
      this.ctlTick = this.estTick;
      if (this.estTick && this.laser.state !== 'idle') this.laser.tick(this.input);
      this.robot.step(dt, this.input, this);
      this.t += dt; this.steps++;
      if (this.t - this.tofT >= this.tof.period()) {
        this.tofT = this.t;
        const fr = this.tof.capture(this);
        this.link.push(fr);
      }
      // photos are timed by the ESP32 itself (checked every ms), not by the dToF frames
      if (this.estTick) {
        const r = this.robot, P = this.P, cam = this.cam;
        const due = P.camMode !== 'off' && this.laser.state === 'idle' && this.t >= cam.busyUntil && this.t - cam.lastT >= P.camPeriod;
        const hopping = r.chaining || this.input.scan || this.input.jump || this.input.spinCont;
        // while hopping, the top of the hop is the better spot: nearly still for a moment and ~1 m up, looking down
        this.input.camDue = due && hopping && P.camSpinPause && P.camWhen !== 'stance';
        if (due) {
          const pxA = P.camHfov / cam.size(P)[0], blur = len(r.est.gyro) * (cam.te || 0.004) / pxA;
          const apex = P.camWhen !== 'stance' && r.phase === 'FLIGHT' && Math.abs(r.est.v[2]) < 0.3 && Math.hypot(r.est.v[0], r.est.v[1]) < 0.8;
          const stand = (P.camWhen === 'stance' || (P.camWhen === 'both' && !hopping)) && r.contact && r.phase === 'LOCKED';
          if ((apex || stand) && blur < P.camMaxBlur && this.tof.last) this.camOut.push(cam.capture(this, this.tof.last));
        }
      }
      if (this.camOut.length > 1) this.camOut.sort((a, b) => a.ready - b.ready);
      while (this.camOut.length && this.t >= this.camOut[0].ready) this.link.push(this.camOut.shift());
      if (this.t - this.chanT >= 0.05) { this.chanT = this.t; this.link.updateChannel(0.05); for (const th of this.things) th.update(0.05); }
      if (this.estTick) this.link.process(this.t);
      // autonomous exploration: the base station plans, the stick command goes back over the link
      if (this.explorer.active && this.t - (this.exT || 0) >= 0.02) {
        this.exT = this.t;
        this.explorer.tick();
        const c = this.explorer.cmd, cont = this.P.exSpin === 'continuous' && this.explorer.active;
        this.input.stick = c.stick.slice(); this.input.scan = cont ? false : c.scan; this.input.leanAuto = c.lean;
        this.input.spinCont = cont; this.input.stickW = cont && c.stickW && Math.hypot(c.stickW[0], c.stickW[1]) > 0.05 ? c.stickW.slice() : (cont ? [0, 0] : undefined);
      }
      // a mission runs on the robot: it keeps going without the base station
      if (this.mission.active && this.mission.state === 'go' && this.t - (this.mpT || 0) > 1.5 && this.t - (this.link.lastAckT || -9) < 0.5) {
        // while the link holds, the base keeps re-planning on the growing map and resends the waypoints
        // ...but only when the map now shows the old path running into a wall or a no-return patch (no dithering)
        this.mpT = this.t; const ex = this.explorer, { g } = ex.grid(), n = ex.n, m = this.mission;
        let blocked = false;
        for (let i = Math.max(1, m.i); i < m.wps.length && !blocked; i++) { const a = m.wps[i - 1], b = m.wps[i]; for (let t = 0; t <= 1; t += 0.2) { const c = ex.cellOf(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t), q = g[c[1] * n + c[0]]; if (q === 2 || q === 4) { blocked = true; break; } } }
        // exploring towards an unseen goal: at the frontier, look around (a short spin), mark it done, pick the next one
        if (!ex.goalKnown && m.wps.length >= 2) {
          const fe = m.wps[m.wps.length - 2], e = this.robot.est.p;
          if (Math.hypot(fe[0] - e[0], fe[1] - e[1]) < 0.5) { ex.black.push(fe.slice()); m.lookUntil = this.t + 2.5; blocked = true; }
        }
        if (blocked || (!ex.goalKnown && this.t - (this.mpT2 || 0) > 4)) { this.mpT2 = this.t; const wps = ex.pathTo(this.missionTarget); if (wps && wps.length >= 2) { m.wps = wps; m.i = 0; m.replans = (m.replans || 0) + 1; } }
      }
      if (this.mission.active && this.t - (this.msT || 0) >= 0.02) {
        this.msT = this.t;
        this.mission.tick();
        const c = this.mission.cmd; this.input.stick = c.stick.slice(); this.input.scan = c.scan; this.input.leanAuto = c.lean;
      }
      if (!this.mission.active && !this.explorer.active) { this.input.leanAuto = undefined; this.input.spinCont = false; this.input.stickW = undefined; }
      // the robot learns its own hop length per unit of sin(lean) from its estimate
      const hp = this.robot.hopEst;
      // (only plausible hops: one that hit a wall or was pinned by grass says nothing about the leg)
      if (hp && hp.n !== this.hopSeen) { this.hopSeen = hp.n; const k = hp.d / Math.sin(Math.max(1e-3, hp.lean)); if (hp.lean > 4 * DEG && hp.d > 0.25 && k > 2.5 && k < 6) this.robot.hopK = (this.robot.hopK || 3.7) * 0.8 + 0.2 * k; }
      // downlink: the base station's current correction, as state (idempotent, a lost packet just waits for the next)
      if (this.P.scanMatch && this.P.smUplink && this.t - (this.upT || 0) >= this.P.smUplinkPeriod) {
        this.upT = this.t;
        const m = this.matcher, A = this.robot.corrA || { t: [0, 0, 0], th: 0 };
        const changed = Math.hypot(m.t[0] - A.t[0], m.t[1] - A.t[1], m.t[2] - A.t[2]) > 0.01 || Math.abs(m.th - A.th) > 0.2 * DEG;
        if (changed) {
          m.sent++; this.upTx = (this.upTx || 0) + 1;
          const L = this.link, ok = L.rssi > -92 && this.rng() > Math.min(0.95, L.per);
          if (ok) { this.robot.receiveCorrection({ t: m.t, th: m.th }); this.upRx = (this.upRx || 0) + 1; }
        }
      }
      if ((this.steps % 1000) === 0) this.trueTrail.push(this.robot.p.slice());
    }
    run(seconds) { const n = Math.round(seconds / this.dt); for (let i = 0; i < n; i++) this.step(); }
  }

  const api = { mulberry32, LaserLine, LaserMap, laserGeom, laserTriangulate, LASER_MODES, tofOpt, tofPower, Mission, chooseLean, Thing, Camera, predictHop, Explorer, Matcher, framePoints, rotZYX, GRASS_H, Sim, Terrain, Robot, Mapper, ToF, Link, defaultParams, MATS, PROPS, HULL, qmat, mv, mtv, eulerOf, yawOf, qaxis, qmul, DEG, ocv };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.Saltopto = api;
})(typeof window !== 'undefined' ? window : globalThis);
