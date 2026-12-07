// FM-6 joint model. Lengths are the URDF origins (metres): the shoulder sits
// 170 mm above the table, and the pad centre is 454 mm from the shoulder
// axis when the arm is straight. Angles are degrees. Zero is straight up.
// Limits are the software travel limits (cable twist on J1, collision on the rest).

export const JOINTS = [
  { id: "J1", name: "Base", blurb: "Turns left and right", lo: -150, hi: 150, vmax: 30, accel: 30 },
  { id: "J2", name: "Shoulder", blurb: "Leans the arm", lo: -80, hi: 110, vmax: 18, accel: 36 },
  { id: "J3", name: "Elbow", blurb: "Folds the arm", lo: -110, hi: 110, vmax: 30, accel: 60 },
  { id: "J4", name: "Wrist pitch", blurb: "Tips the gripper", lo: -70, hi: 85, vmax: 45, accel: 90 },
  { id: "J5", name: "Wrist yaw", blurb: "Swings the gripper", lo: -95, hi: 70, vmax: 45, accel: 90 },
  { id: "J6", name: "Wrist roll", blurb: "Spins the gripper", lo: -60, hi: 60, vmax: 60, accel: 180 },
];

export const GRIP = { min: 10, max: 90, home: 36, vmax: 160, accel: 500 };

// A reach in front of the base: shoulder leaned 25°, elbow folded to 90°.
// Pad centre lands near 320 mm forward and 200 mm up. Inside every limit.
export const READY = [0, 25, 90, 5, 0, 0];

const CHAIN = [
  { z: 0.08, axis: "z" },
  { z: 0.09, axis: "y" },
  { z: 0.175, axis: "y" },
  { z: 0.115, axis: "y" },
  { z: 0.06, axis: "x" },
  { z: 0.024, axis: "z" },
];
const TOOL = 0.08;
const D2R = Math.PI / 180;

export function clamp(v, lo, hi) {
  return Math.min(hi, Math.max(lo, v));
}

export function clampJoint(i, deg) {
  return clamp(deg, JOINTS[i].lo, JOINTS[i].hi);
}

export function clampGrip(mm) {
  return clamp(mm, GRIP.min, GRIP.max);
}

function rot(axis, p, a) {
  const c = Math.cos(a);
  const s = Math.sin(a);
  const x = p[0];
  const y = p[1];
  const z = p[2];
  if (axis === "z") return [c * x - s * y, s * x + c * y, z];
  if (axis === "y") return [c * x + s * z, y, -s * x + c * z];
  return [x, c * y - s * z, s * y + c * z];
}

/** Pad-centre position in metres. +X forward, +Y left, +Z up, from the middle of the base. */
export function fk(deg) {
  let p = [0, 0, TOOL];
  for (let i = 5; i >= 0; i--) {
    p = rot(CHAIN[i].axis, p, deg[i] * D2R);
    p[2] += CHAIN[i].z;
  }
  return p;
}

function dist3(a, b) {
  const dx = a[0] - b[0];
  const dy = a[1] - b[1];
  const dz = a[2] - b[2];
  return Math.hypot(dx, dy, dz);
}

function solve3(m, b) {
  const a00 = m[0][0], a01 = m[0][1], a02 = m[0][2];
  const a10 = m[1][0], a11 = m[1][1], a12 = m[1][2];
  const a20 = m[2][0], a21 = m[2][1], a22 = m[2][2];
  const det =
    a00 * (a11 * a22 - a12 * a21) -
    a01 * (a10 * a22 - a12 * a20) +
    a02 * (a10 * a21 - a11 * a20);
  if (Math.abs(det) < 1e-12) return null;
  const inv = 1 / det;
  const c00 = (a11 * a22 - a12 * a21) * inv;
  const c01 = (a02 * a21 - a01 * a22) * inv;
  const c02 = (a01 * a12 - a02 * a11) * inv;
  const c10 = (a12 * a20 - a10 * a22) * inv;
  const c11 = (a00 * a22 - a02 * a20) * inv;
  const c12 = (a02 * a10 - a00 * a12) * inv;
  const c20 = (a10 * a21 - a11 * a20) * inv;
  const c21 = (a01 * a20 - a00 * a21) * inv;
  const c22 = (a00 * a11 - a01 * a10) * inv;
  return [
    c00 * b[0] + c01 * b[1] + c02 * b[2],
    c10 * b[0] + c11 * b[1] + c12 * b[2],
    c20 * b[0] + c21 * b[1] + c22 * b[2],
  ];
}

/**
 * Move the pad centre to `target` (metres), starting from `deg`.
 * J6 does not move the pad, so only J1–J5 are solved.
 * Returns { ok, joints, error } with error in metres.
 */
export function solveIK(deg, target) {
  const q = deg.slice();
  const eps = 0.35 * D2R;
  let bestErr = Infinity;
  let stalled = 0;

  for (let iter = 0; iter < 36; iter++) {
    const p = fk(q);
    const e = [target[0] - p[0], target[1] - p[1], target[2] - p[2]];
    const err = Math.hypot(e[0], e[1], e[2]);
    if (err < bestErr - 1e-6) {
      bestErr = err;
      stalled = 0;
    } else if (++stalled > 5) {
      break;
    }
    if (err < 0.001) break;

    const cols = [];
    for (let j = 0; j < 5; j++) {
      const saved = q[j];
      const hi = clampJoint(j, saved + eps / D2R);
      const lo = clampJoint(j, saved - eps / D2R);
      q[j] = hi;
      const up = fk(q);
      q[j] = lo;
      const dn = fk(q);
      q[j] = saved;
      const span = (hi - lo) * D2R;
      if (span < 1e-8) cols.push([0, 0, 0]);
      else cols.push([(up[0] - dn[0]) / span, (up[1] - dn[1]) / span, (up[2] - dn[2]) / span]);
    }

    const lambda = 0.035;
    const a = [
      [lambda, 0, 0],
      [0, lambda, 0],
      [0, 0, lambda],
    ];
    for (let j = 0; j < 5; j++) {
      for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 3; c++) a[r][c] += cols[j][r] * cols[j][c];
      }
    }
    const y = solve3(a, e);
    if (!y) break;

    const step = [0, 0, 0, 0, 0];
    for (let j = 0; j < 5; j++) {
      let rad = cols[j][0] * y[0] + cols[j][1] * y[1] + cols[j][2] * y[2];
      let d = rad / D2R;
      if (d > 8) d = 8;
      if (d < -8) d = -8;
      step[j] = d;
    }

    let scale = 1;
    let applied = false;
    for (let attempt = 0; attempt < 7; attempt++) {
      const trial = q.slice();
      for (let j = 0; j < 5; j++) trial[j] = clampJoint(j, q[j] + step[j] * scale);
      if (dist3(fk(trial), target) < err - 1e-7) {
        for (let j = 0; j < 5; j++) q[j] = trial[j];
        applied = true;
        break;
      }
      scale *= 0.5;
    }
    if (!applied) break;
  }

  const error = dist3(fk(q), target);
  return { ok: error < 0.0025, joints: q, error };
}
