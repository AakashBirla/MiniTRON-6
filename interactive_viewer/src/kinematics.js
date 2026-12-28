/* Port of scripts/common.py fk(aux=True). Metres and radians, X forward, Y left, Z up.
   Pure functions with no browser dependency, so build_viewer.py can check them in Node.
   A frame is {R: [9 numbers, row major], t: [x, y, z]}. */
(function (root) {
  'use strict';
  const AXES = ['hip', 'knee', 'wheel'], LINKS = ['thigh', 'shank', 'wheel'], SIDES = [['left', 1], ['right', -1]];

  const Ry = q => { const c = Math.cos(q), s = Math.sin(q); return [c, 0, s, 0, 1, 0, -s, 0, c]; };
  const mul = (A, B) => {
    const C = new Array(9);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
      C[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
    return C;
  };
  const rot = (A, v) => [0, 1, 2].map(i => A[3 * i] * v[0] + A[3 * i + 1] * v[1] + A[3 * i + 2] * v[2]);
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const rad = d => d * Math.PI / 180;

  function create(cfg) {
    const G = cfg.geometry, GB = cfg.gearbox;
    const RATIO = 1 + GB.ring / GB.sun, CENTRE = (GB.sun + GB.planet) * GB.module_mm / 2000;
    const I3 = () => [1, 0, 0, 0, 1, 0, 0, 0, 1];
    const lever = rot(Ry(rad(G.knee_square_deg)), [-G.crank_radius, 0, 0]);
    const drive = rot(Ry(-rad(G.shin_square_deg)), [0, 0, G.crank_radius]);

    /* pose: [hip, knee, wheel] for both legs, or six values with the left leg first */
    function fk(pose, grounded) {
      const P = { base_link: { R: I3(), t: [0, 0, 0] } };
      SIDES.forEach(([side, s], n) => {
        const q = i => pose[(3 * n + i) % pose.length];
        let last = P.base_link;
        AXES.forEach((axis, i) => {
          const o = [0, s * (G[axis + '_y'] - (i ? G[AXES[i - 1] + '_y'] : 0)), i ? -G[LINKS[i - 1]] : 0];
          last = P[side + '_' + LINKS[i]] = { R: mul(last.R, Ry(q(i))), t: add(last.t, rot(last.R, o)) };
        });
        const h = q(0), k = q(1), w = q(2), S = Ry(h + k), xk = [G.knee_motor_x, 0, 0];
        P[side + '_bell'] = { R: S, t: [0, 0, 0] };
        P[side + '_crank'] = { R: S, t: xk.slice() };
        P[side + '_rod1'] = { R: I3(), t: rot(S, drive) };
        P[side + '_rod2'] = { R: Ry(h), t: rot(S, lever) };
        const wt = P[side + '_wheel'].t;
        for (const [axis, stator, phi, c] of [['hip', 'base_link', h, [0, 0, 0]], ['knee', 'base_link', h + k, xk],
          ['wheel', side + '_shank', w, [wt[0], 0, wt[2]]]]) {
          const R = P[stator].R;
          P[`${side}_${axis}_sun`] = { R: mul(R, Ry(RATIO * phi)), t: c.slice() };
          for (let m = 0; m < GB.planets; m++) {
            const a = 2 * Math.PI * m / GB.planets;
            const d = rot(mul(R, Ry(phi)), [CENTRE * Math.cos(a), 0, CENTRE * Math.sin(a)]);
            P[`${side}_${axis}_planet${m}`] = { R: mul(R, Ry(phi * (1 - GB.ring / GB.planet))), t: add(c, d) };
          }
        }
      });
      if (grounded) lift(P, G.wheel_radius - Math.min(P.left_wheel.t[2], P.right_wheel.t[2]));
      return P;
    }
    function lift(P, h) { for (const k in P) P[k].t = [P[k].t[0], P[k].t[1], P[k].t[2] + h]; return P; }

    /* Knee spring anchors in the thigh frame, mm. The upper one is fixed, the lower one rides on the shin lever. */
    function springEnds(knee, top) {
      const e = rot(Ry(knee), lever);
      return [top.slice(), [e[0] * 1e3, top[1], e[2] * 1e3 - G.thigh * 1e3]];
    }

    /* items: [mass kg, frame name, [centre of mass in that frame, mm]]. Returns {mass, com in metres}. */
    function centreOfMass(P, items) {
      let m = 0; const c = [0, 0, 0];
      for (const [mass, frame, p] of items) {
        const F = P[frame], v = rot(F.R, p);
        for (let i = 0; i < 3; i++) c[i] += mass * (v[i] * 1e-3 + F.t[i]);
        m += mass;
      }
      return { mass: m, com: c.map(v => v / m) };
    }

    /* outline: {frame: {xz: [[x, z], ...] hull, y: [min, max]}} in mm. Every joint turns about Y, so this is exact. */
    function extents(P, outline) {
      const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
      const put = (i, v) => { if (v < lo[i]) lo[i] = v; if (v > hi[i]) hi[i] = v; };
      for (const f in outline) {
        const { R, t } = P[f], o = outline[f];
        for (const [x, z] of o.xz) { put(0, R[0] * x + R[2] * z + t[0] * 1e3); put(2, R[6] * x + R[8] * z + t[2] * 1e3); }
        for (const y of o.y) put(1, y + t[1] * 1e3);
      }
      return { lo, hi };
    }
    return { fk, lift, springEnds, centreOfMass, extents, RATIO, CENTRE };
  }
  const api = { create };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.MiniKin = api;
})(typeof globalThis !== 'undefined' ? globalThis : this);
