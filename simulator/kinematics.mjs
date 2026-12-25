// Units: metres and radians. This illustrative 6R chain is not rover CAD.
import { collisionInfo, motionCollision } from './collision.mjs';

export const DEG = Math.PI / 180;
export const BASE = [0, 0, 0.18];
export const AXES = [[0, 0, 1], [0, 1, 0], [0, 1, 0], [1, 0, 0], [0, 1, 0], [1, 0, 0]];
export const LINKS = [[0, 0, 0.12], [0.42, 0, 0], [0.34, 0, 0], [0.08, 0, 0], [0.12, 0, 0], [0.12, 0, 0]];
export const LIMITS = [[-180, 180], [-120, 120], [-150, 150], [-180, 180], [-120, 120], [-180, 180]].map(p => p.map(v => v * DEG));
export const HOME = [25, -45, 80, 25, -35, -20].map(v => v * DEG);
export const BOUNDS = [[-1.15, 1.15], [-1.15, 1.15], [0.05, 1.35]];
export const POSITION_TOLERANCE = 0.001;
export const ORIENTATION_TOLERANCE = 0.015;
const ORIENTATION_WEIGHT = 0.22;
const IDENTITY = [1, 0, 0, 0, 1, 0, 0, 0, 1];
export const norm = v => Math.hypot(...v);
const LINK_LENGTHS = LINKS.map(norm);
export const subtract = (a, b) => a.map((v, i) => v - b[i]);
const add = (a, b) => a.map((v, i) => v + b[i]);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const multiplyVector = (a, v) => [0, 1, 2].map(i => a[3 * i] * v[0] + a[3 * i + 1] * v[1] + a[3 * i + 2] * v[2]);
const transpose = a => [a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]];
const multiply = (a, b) => Array.from({ length: 9 }, (_, k) => {
  const i = Math.floor(k / 3), j = k % 3;
  return a[i * 3] * b[j] + a[i * 3 + 1] * b[j + 3] + a[i * 3 + 2] * b[j + 6];
});

function rotation(axis, angle) {
  const c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
  const [x, y, z] = axis;
  return [t*x*x+c, t*x*y-s*z, t*x*z+s*y, t*x*y+s*z, t*y*y+c, t*y*z-s*x, t*x*z-s*y, t*y*z+s*x, t*z*z+c];
}

export function forward(q) {
  let position = BASE.slice(), orientation = IDENTITY.slice();
  const origins = [], axes = [], points = [position.slice()], rotations = [];
  for (let i = 0; i < 6; i++) {
    origins.push(position.slice());
    axes.push(multiplyVector(orientation, AXES[i]));
    orientation = multiply(orientation, rotation(AXES[i], q[i]));
    rotations.push(orientation.slice());
    position = add(position, multiplyVector(orientation, LINKS[i]));
    points.push(position.slice());
  }
  return { position, orientation, origins, axes, points, rotations };
}

// World-frame rotation vector, including a stable near-pi branch.
export function orientationError(desired, actual) {
  const r = multiply(desired, transpose(actual));
  const angle = Math.acos(Math.max(-1, Math.min(1, (r[0] + r[4] + r[8] - 1) / 2)));
  if (angle < 1e-7) return [(r[7]-r[5])/2, (r[2]-r[6])/2, (r[3]-r[1])/2];
  if (Math.PI - angle < 1e-4) {
    const index = [r[0], r[4], r[8]].indexOf(Math.max(r[0], r[4], r[8]));
    const axis = [0, 0, 0];
    axis[index] = Math.sqrt(Math.max(0, (r[index * 3 + index] + 1) / 2));
    for (let j = 0; j < 3; j++) if (j !== index) axis[j] = (r[index * 3 + j] + r[j * 3 + index]) / (4 * axis[index]);
    return axis.map(v => v * angle);
  }
  const scale = angle / (2 * Math.sin(angle));
  return [r[7] - r[5], r[2] - r[6], r[3] - r[1]].map(v => v * scale);
}

export function jacobian(state) {
  const j = Array.from({ length: 6 }, () => Array(6).fill(0));
  for (let column = 0; column < 6; column++) {
    const linear = cross(state.axes[column], subtract(state.position, state.origins[column]));
    for (let row = 0; row < 3; row++) {
      j[row][column] = linear[row];
      j[row + 3][column] = ORIENTATION_WEIGHT * state.axes[column][row];
    }
  }
  return j;
}

// Partial-pivot Gaussian elimination solves A x = b without an explicit inverse.
function solveLinear(a, b) {
  const m = a.map((row, i) => [...row, b[i]]), n = b.length;
  for (let k = 0; k < n; k++) {
    let pivot = k;
    for (let r = k + 1; r < n; r++) if (Math.abs(m[r][k]) > Math.abs(m[pivot][k])) pivot = r;
    if (Math.abs(m[pivot][k]) < 1e-12) return null;
    [m[k], m[pivot]] = [m[pivot], m[k]];
    for (let r = k + 1; r < n; r++) {
      const scale = m[r][k] / m[k][k];
      for (let c = k; c <= n; c++) m[r][c] -= scale * m[k][c];
    }
  }
  const x = Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let value = m[r][n];
    for (let c = r + 1; c < n; c++) value -= m[r][c] * x[c];
    x[r] = value / m[r][r];
  }
  return x;
}

export const TOOL_ORIENTATION = forward(HOME).orientation;
export const HOME_TARGET = forward(HOME).position;
export function errors(state, target, orientation = TOOL_ORIENTATION) {
  const position = subtract(target, state.position);
  const angular = orientationError(orientation, state.orientation);
  const vector = [...position, ...angular.map(v => v * ORIENTATION_WEIGHT)];
  return { position: norm(position), angular: norm(angular), vector, cost: norm(vector) };
}

export function converged(error) {
  return error.position <= POSITION_TOLERANCE && error.angular <= ORIENTATION_TOLERANCE;
}

export function step(q, target, orientation = TOOL_ORIENTATION) {
  const state = forward(q), error = errors(state, target, orientation);
  const initialCollision = collisionInfo(state);
  if (initialCollision) return { q: q.slice(), state, error, moved: false, blocked: initialCollision.kind };
  if (converged(error)) return { q: q.slice(), state, error, moved: false };
  const j = jacobian(state);
  // More damping for large errors; a positive floor keeps singular poses stable.
  const damping = 0.025 + Math.min(0.065, error.position * 0.08);
  const normal = j.map((row, r) => j.map((other, c) => row.reduce((s, v, k) => s + v * other[k], 0) + (r === c ? damping ** 2 : 0)));
  const solved = solveLinear(normal, error.vector);
  if (!solved) return { q: q.slice(), state, error, moved: false };
  let delta = q.map((_, c) => j.reduce((s, row, r) => s + row[c] * solved[r], 0));
  const max = Math.max(...delta.map(Math.abs));
  if (max > 0.09) delta = delta.map(v => v * 0.09 / max);
  // Joint limits and backtracking avoid a diverging jump near singularities.
  let blocked = null;
  for (const scale of [1, 0.5, 0.25, 0.125]) {
    const next = q.map((v, i) => Math.max(LIMITS[i][0], Math.min(LIMITS[i][1], v + delta[i] * scale)));
    const nextState = forward(next), nextError = errors(nextState, target, orientation);
    if (nextError.cost < error.cost - 1e-12) {
      const collision = motionCollision(q, next, forward, LINK_LENGTHS);
      if (collision) { blocked = collision.kind; continue; }
      return { q: next, state: nextState, error: nextError, moved: true };
    }
  }
  return { q: q.slice(), state, error, moved: false, blocked };
}

export function solve(target, initial = HOME, iterations = 500, orientation = TOOL_ORIENTATION) {
  let result = { q: initial.slice(), state: forward(initial) };
  for (let i = 0; i < iterations; i++) {
    result = step(result.q, target, orientation);
    if (!result.moved) break;
  }
  return { ...result, error: errors(result.state, target, orientation) };
}
