import test from 'node:test';
import assert from 'node:assert/strict';
import { DEG, HOME, HOME_TARGET, LIMITS, forward, jacobian, solve, step, errors, converged, orientationError } from './kinematics.mjs';

test('home is a consistent six-axis pose', () => {
  assert.equal(HOME.length, 6);
  assert.deepEqual(forward(HOME).position, HOME_TARGET);
  assert.ok(converged(errors(forward(HOME), HOME_TARGET)));
});

test('analytic linear and angular Jacobian matches finite differences', () => {
  for (const q of [HOME, [0.6, -0.7, 1.4, 0.8, -0.9, 0.4]]) {
    const state = forward(q), j = jacobian(state), epsilon = 1e-6;
    for (let c = 0; c < 6; c++) {
      const perturbed = q.slice(); perturbed[c] += epsilon;
      const next = forward(perturbed);
      const angular = orientationError(next.orientation, state.orientation);
      for (let r = 0; r < 3; r++) {
        assert.ok(Math.abs((next.position[r] - state.position[r]) / epsilon - j[r][c]) < 1e-5);
        assert.ok(Math.abs(angular[r] * 0.22 / epsilon - j[r + 3][c]) < 1e-5);
      }
    }
  }
});

test('DLS converges to representative Cartesian targets while maintaining orientation', () => {
  for (const target of [[0.55, 0.2, 0.5], [0.6, -0.15, 0.4], [0.4, 0.4, 0.65], [0.7, 0, 0.35]]) {
    const result = solve(target);
    assert.ok(converged(result.error), `Error at ${target}: ${result.error.position}`);
    result.q.forEach((v, i) => assert.ok(v >= LIMITS[i][0] && v <= LIMITS[i][1]));
  }
});

test('closed demo path remains solvable over a complete cycle', () => {
  let q = HOME.slice();
  for (let i = 0; i <= 120; i++) {
    const t = i * 2 * Math.PI / 120;
    const target = [0.65 + 0.055 * Math.sin(2*t), 0.2 + 0.14 * Math.sin(t), 0.5 + 0.11 * Math.cos(t)];
    const result = solve(target, q, 120);
    assert.ok(converged(result.error), `Demo failed at ${i}: ${result.error.position}`);
    q = result.q;
  }
});

test('singular and unreachable targets stay finite and within joint limits', () => {
  for (const initial of [HOME, [0, 0, 0, 0, 0, 0]]) {
    const result = solve([1.15, 1.15, 1.35], initial);
    assert.ok(result.error.position > 0.01);
    assert.ok(Number.isFinite(result.error.angular));
    result.q.forEach((v, i) => assert.ok(Number.isFinite(v) && v >= LIMITS[i][0] && v <= LIMITS[i][1]));
  }
});

test('accepted steps reduce task error and respect the motion bound', () => {
  const target = [0.5, -0.2, 0.6];
  let q = HOME.slice();
  for (let i = 0; i < 100; i++) {
    const before = errors(forward(q), target).cost;
    const result = step(q, target);
    assert.ok(result.error.cost <= before + 1e-12);
    result.q.forEach((v, j) => assert.ok(Math.abs(v - q[j]) <= 0.09 + 1e-12));
    q = result.q;
  }
  assert.ok(converged(errors(forward(q), target)));
});

test('rotation error remains stable at a half turn', () => {
  const error = orientationError([1,0,0, 0,-1,0, 0,0,-1], [1,0,0, 0,1,0, 0,0,1]);
  assert.ok(Math.abs(Math.hypot(...error) - 180 * DEG) < 1e-8);
});
