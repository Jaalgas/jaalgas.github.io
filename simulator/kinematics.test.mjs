import test from 'node:test';
import assert from 'node:assert/strict';
import { DEG, HOME, HOME_TARGET, LIMITS, forward, jacobian, solve, step, errors, converged, orientationError } from './kinematics.mjs';
import { DEMO_SPEED, heartTarget, stepDemo } from './demo-path.mjs';
import { collisionInfo, motionCollision } from './collision.mjs';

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

test('heart demo remains solvable over a complete cycle', () => {
  let q = HOME.slice();
  for (let i = 0; i <= 120; i++) {
    const t = i * 2 * Math.PI / 120;
    const target = heartTarget(t);
    const result = solve(target, q, 120);
    assert.ok(converged(result.error), `Demo failed at ${i}: ${result.error.position}`);
    q = result.q;
  }
});

test('heart tracking stays within 3 mm at 30 and 60 animation frames per second', () => {
  for (const fps of [30, 60]) {
    let q = solve(heartTarget(0)).q;
    const frames = Math.ceil(2 * Math.PI / DEMO_SPEED * fps);
    for (let frame = 1; frame <= frames; frame++) {
      const target = heartTarget(frame * DEMO_SPEED / fps);
      const result = stepDemo(q, target);
      q = result.q;
      assert.ok(result.error.position < 0.003, `Tracking error at ${fps} fps, frame ${frame}`);
      assert.ok(result.error.angular < 0.015, `Orientation error at ${fps} fps, frame ${frame}`);
    }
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

test('collision guards distinguish self, base, and ground intersections', () => {
  assert.equal(collisionInfo(forward(HOME)), null);
  const poses = {
    ground: [-103, 90, 7, -56, 11, -46],
    base: [-92, -100, -140, 158, 91, -114],
    self: [-156, -111, -140, -22, -117, 163],
  };
  for (const [kind, angles] of Object.entries(poses)) {
    assert.equal(collisionInfo(forward(angles.map(value => value * DEG)))?.kind, kind);
  }
});

test('motion checks reject a collision between otherwise clear endpoint poses', () => {
  const destination = [-153, -62, 136, -131, 109, 130].map(value => value * DEG);
  assert.equal(collisionInfo(forward(HOME)), null);
  assert.equal(collisionInfo(forward(destination)), null);
  assert.ok(motionCollision(HOME, destination, forward, [0.12, 0.42, 0.34, 0.08, 0.12, 0.12]));
});

test('dragging into the base stops short and moving away remains collision-free', () => {
  let q = HOME.slice(), blocked = false;
  const targets = [[0, 0, 0.05], [0.6, 0.2, 0.5], [-0.4, -0.6, 0.05],
    [0.4, 0.4, 0.65], [0, 0, 0.3], [0.55, -0.2, 0.45]];
  for (const target of targets) {
    for (let iteration = 0; iteration < 100; iteration++) {
      const result = step(q, target);
      q = result.q;
      blocked = blocked || Boolean(result.blocked);
      assert.equal(collisionInfo(result.state), null, `Unsafe pose for target ${target}`);
      q.forEach((angle, i) => assert.ok(angle >= LIMITS[i][0] && angle <= LIMITS[i][1]));
    }
  }
  assert.ok(blocked, 'A collision warning should be reported for a blocked target');
});
