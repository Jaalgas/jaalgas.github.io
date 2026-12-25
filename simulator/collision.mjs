// Conservative geometry guards for this illustrated arm, not a mesh/CAD physics engine.
const CLEARANCE = 0.008;
const FLOOR = 0.008;
const subtract = (a, b) => a.map((v, i) => v - b[i]);
const dot = (a, b) => a.reduce((sum, v, i) => sum + v * b[i], 0);
const clamp = value => Math.max(0, Math.min(1, value));
const interpolate = (a, b, t) => a.map((v, i) => v + (b[i] - v) * t);

function segmentDistance(a, b, c, d) {
  const u = subtract(b, a), v = subtract(d, c), w = subtract(a, c);
  const aa = dot(u, u), ee = dot(v, v), ff = dot(v, w);
  let s = 0, t = 0;
  if (aa < 1e-12 && ee < 1e-12) return Math.hypot(...w);
  if (aa < 1e-12) t = clamp(ff / ee);
  else {
    const cc = dot(u, w);
    if (ee < 1e-12) s = clamp(-cc / aa);
    else {
      const bb = dot(u, v), denominator = aa * ee - bb * bb;
      if (denominator > 1e-12) s = clamp((bb * ff - cc * ee) / denominator);
      t = (bb * s + ff) / ee;
      if (t < 0) { t = 0; s = clamp(-cc / aa); }
      else if (t > 1) { t = 1; s = clamp((bb - cc) / aa); }
    }
  }
  return Math.hypot(...subtract(interpolate(a, b, s), interpolate(c, d, t)));
}

function cylinderDistance(point, cylinder) {
  const radial = Math.max(0, Math.hypot(point[0], point[1]) - cylinder.radius);
  const vertical = Math.max(0, cylinder.bottom - point[2], point[2] - cylinder.top);
  return Math.hypot(radial, vertical);
}

function segmentCylinderDistance(a, b, cylinder) {
  // Distance to a convex solid is convex along a segment; include both end caps.
  let low = 0, high = 1;
  for (let i = 0; i < 24; i++) {
    const left = low + (high - low) / 3, right = high - (high - low) / 3;
    if (cylinderDistance(interpolate(a, b, left), cylinder) < cylinderDistance(interpolate(a, b, right), cylinder)) high = right;
    else low = left;
  }
  return Math.min(cylinderDistance(a, cylinder), cylinderDistance(b, cylinder),
    cylinderDistance(interpolate(a, b, (low + high) / 2), cylinder));
}

function capsules(state) {
  const result = [];
  for (let joint = 0; joint < 6; joint++) {
    const origin = state.origins[joint], axis = state.axes[joint];
    const half = joint < 3 ? 0.072 : 0.047;
    result.push({ joint, a: state.points[joint], b: state.points[joint + 1], radius: joint < 3 ? 0.027 : 0.019 });
    result.push({ joint, a: origin, b: origin, radius: joint < 3 ? 0.055 : 0.038 });
    result.push({ joint, a: origin.map((v, k) => v - axis[k] * half),
      b: origin.map((v, k) => v + axis[k] * half), radius: joint < 3 ? 0.039 : 0.027 });
  }
  const toolAxis = [state.orientation[0], state.orientation[3], state.orientation[6]];
  result.push({ joint: 6,
    a: state.position.map((v, i) => v - toolAxis[i] * 0.023),
    b: state.position.map((v, i) => v + toolAxis[i] * 0.078), radius: 0.056 });
  return result;
}

const BASE_PARTS = [
  { radius: 0.17, bottom: 0, top: 0.085 },
  { radius: 0.09, bottom: 0.08, top: 0.18 },
];

export function collisionInfo(state) {
  const parts = capsules(state);
  for (const part of parts) {
    if (Math.min(part.a[2], part.b[2]) - part.radius < FLOOR) return { kind: 'ground' };
    // Joint zero is mounted to the pedestal and intentionally touches it.
    if (part.joint > 0 && BASE_PARTS.some(base =>
      segmentCylinderDistance(part.a, part.b, base) < part.radius + CLEARANCE)) return { kind: 'base' };
  }
  for (let i = 0; i < parts.length; i++) {
    for (let j = i + 1; j < parts.length; j++) {
      const a = parts[i], b = parts[j];
      // Neighboring links share their joint housing by design.
      if (Math.abs(a.joint - b.joint) <= 1) continue;
      if (segmentDistance(a.a, a.b, b.a, b.b) < a.radius + b.radius + CLEARANCE) {
        return { kind: 'self', joints: [a.joint, b.joint] };
      }
    }
  }
  return null;
}

export function motionCollision(from, to, forward, linkLengths) {
  // Bound how far any body point can travel, then sample the joint-space sweep.
  // The 8 mm clearance covers half the maximum 12 mm sample displacement.
  let reach = 0.12, displacement = 0;
  for (let i = linkLengths.length - 1; i >= 0; i--) {
    reach += linkLengths[i];
    displacement += Math.abs(to[i] - from[i]) * reach;
  }
  const samples = Math.max(1, Math.ceil(displacement / 0.012));
  for (let sample = 1; sample <= samples; sample++) {
    const collision = collisionInfo(forward(interpolate(from, to, sample / samples)));
    if (collision) return collision;
  }
  return null;
}
