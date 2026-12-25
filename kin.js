// Model 3 viewer, part 2: how the car moves. Everything comes from the tables of joints, rods and springs in the mesh file. Millimetres and radians.
'use strict';
const { T, R, S: SC, mul: MM, ap: AP } = M34, Y = [0, 1, 0], X = [1, 0, 0], Z = [0, 0, 1], RATIO = 9.036, TYRE = 2.04 / TAU * 1000; // rolling radius in mm: a loaded 235/45 R18 covers about 2.04 m per turn (790 turns per mile)
const CORNER = ['fl', 'fr', 'rl', 'rr'], FAX = [0, 0, 327], RAX = [-2875, 0, 327];
const rpmOf = v => v / 3.6 / (TYRE / 1000) * RATIO / TAU * 60; // motor speed at v km/h
class Machine {
  constructor(meta) {
    this.m = meta; this.P = meta.parts; this.J = { '': M34.I }; const all = meta.joints || {}; this.order = []; const seen = new Set(['']); const put = n => { if (seen.has(n) || !all[n]) return; seen.add(n); if (all[n].parent) put(all[n].parent); this.order.push(n); }; Object.keys(all).forEach(put); this.joint = all;
    // roll: turns of the front wheels in radians, steer: road wheel angle, open: 0..1 per hinge or slide, z: wheel travel in mm, body: heave, pitch, roll of the body
    this.k = { E: 0, lift: 0, roll: 0, steer: 0, time: 0, open: {}, z: [0, 0, 0, 0], heave: 0, pitch: 0, rollB: 0, grow: 0 };
    for (const n of this.order) { const q = all[n]; if (q.type === 'hinge' || q.type === 'slide') this.k.open[n] = 0; }
    this.links = meta.links || {}; this.springs = meta.springs || {}; this.vary = meta.parts.map(p => { const n = p.k === 1 ? meta.parts[p.par].n : p.n; return this.springs[n] ? 2 : this.links[n] ? 1 : 0; }); /* a screw goes with the rod that it holds */
  }
  // front wheels: the inner one turns further than the outer one
  wheelAngle(i) { const s = this.k.steer; if (i > 1 || abs(s) < 1e-4) return i > 1 ? 0 : s; const r = 2875 / tan(s), y = i ? -735 : 735; return atan2(2875, r - y * 1) * 1 - (r < 0 ? PI : 0); }
  joints() {
    const k = this.k, J = this.J, all = this.joint;
    for (const n of this.order) { const q = all[n]; let M = M34.I; const f = k.open[q.with || n] || 0;
      if (q.type === 'hinge') { if (f) M = R(q.ax, q.sign * q.max * f, q.o); }
      else if (q.type === 'slide') { if (f) M = T(q.ax[0] * q.max * q.sign * f, q.ax[1] * q.max * q.sign * f, q.ax[2] * q.max * q.sign * f); }
      else if (q.type === 'spin') M = R(q.ax, (q.of === 'steer' ? k.steer : q.of === 'time' ? k.time : k.roll) * (q.ratio ?? 1) * q.sign, q.o);
      else if (q.type === 'susp' || q.type === 'steer') { const i = CORNER.indexOf(n.slice(-2)); M = T(0, 0, (k.z[i] || 0) * (q.type === 'susp' ? q.ratio ?? 1 : 1)); if (q.type === 'steer') { const a = this.wheelAngle(i); if (a) M = MM(M, R(q.ax, a, q.o)); } }
      else if (q.type === 'rig') M = T(0, 0, k.rig ? k.rig[CORNER.indexOf(n.slice(-2))] : 0);
      else if (q.type === 'grow') M = SC3(max(.02, k.grow), q.o);
      J[n] = q.parent ? MM(J[q.parent] || M34.I, M) : M; }
    return J;
  }
  // rods and springs: carried by their two ends
  between(p, kind) {
    const q = (kind === 2 ? this.springs : this.links)[p.n], A = AP(this.J[q.a.j] || M34.I, q.a.p), B = AP(this.J[q.b.j] || M34.I, q.b.p), d0 = v3.sub(q.b.p, q.a.p), d1 = v3.sub(B, A), L0 = v3.len(d0) || 1, L1 = v3.len(d1) || 1, u = v3.mul(d0, 1 / L0), w = v3.mul(d1, 1 / L1), c = v3.cross(u, w), s = v3.len(c);
    let M = s > 1e-6 ? R(v3.mul(c, 1 / s), atan2(s, v3.dot(u, w)), q.a.p) : M34.I; if (kind === 2) M = MM(M, SC(u, L1 / L0, q.a.p)); else if (q.spin) M = MM(M, R(u, this.k.roll * q.spin * (u[1] < 0 ? -1 : 1), q.a.p));
    return MM(T(A[0] - q.a.p[0], A[1] - q.a.p[1], A[2] - q.a.p[2]), M);
  }
  matrix(p, i) { const v = this.vary[i]; return v ? this.between(p.k === 1 ? this.P[p.par] : p, v) : this.J[p.j] || M34.I; }
  // the body stands on its springs: heave (mm), pitch and roll (radians) about the middle of the wheelbase; lifted for taking apart
  ground() { const k = this.k; let G = M34.I; if (k.rollB) G = MM(R(X, k.rollB, [-1437, 0, 330]), G); if (k.pitch) G = MM(R(Y, k.pitch, [-1437, 0, 330]), G); const h = k.heave + k.lift; if (h) G = MM(T(0, 0, h), G); return G; }
  // 0..1 progress of one part inside the global exploded amount: what lies outside comes off first
  prog(p, E) { const w = .42, s = clamp(p.ph, 0, 1) / .8 * (1 - w); return smoother((E - s) / w); }
}
const SC3 = (k, o) => [k, 0, 0, o[0] * (1 - k), 0, k, 0, o[1] * (1 - k), 0, 0, k, o[2] * (1 - k)];
