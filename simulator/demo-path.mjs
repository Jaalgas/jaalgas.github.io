import { step } from './kinematics.mjs';

export const DEMO_SPEED = 0.45;

// A vertical heart, in metres, facing the initial camera and inside the arm's workspace.
export function heartTarget(phase) {
  const horizontal = 0.011 * 16 * Math.sin(phase) ** 3;
  const vertical = 0.011 * (
    13 * Math.cos(phase) - 5 * Math.cos(2 * phase)
    - 2 * Math.cos(3 * phase) - Math.cos(4 * phase)
  );
  return [0.58 + 0.8 * horizontal, 0.12 + 0.6 * horizontal, 0.52 + vertical];
}

// A few bounded solver iterations keep the drawn path accurate at lower frame rates.
export function stepDemo(q, target) {
  let result, moved = false;
  for (let iteration = 0; iteration < 3; iteration++) {
    result = step(q, target);
    q = result.q;
    moved = moved || result.moved;
    if (!result.moved) break;
  }
  return { ...result, moved };
}
