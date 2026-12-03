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
