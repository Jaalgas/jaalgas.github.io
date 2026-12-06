# Rover inverse kinematics demonstration

Static, browser-only educational six-revolute-joint model. It is **not** a
digital twin or a statement of the real Aspan Rover arm's geometry or DOF.
The existing portfolio describes the physical rover's five-axis arm.

The solver uses an analytic geometric Jacobian derived from world joint axes
and origins. It computes bounded, iterative damped least squares steps:

`dq = Jᵀ (J Jᵀ + λ² I)⁻¹ e`

The six-component task error combines Cartesian position (metres) with an
axis-angle orientation error, weighted by 0.22 m/rad. Cartesian controls move
the target while holding the home tool orientation. The damping floor is
0.025; damping increases with position error. Gaussian elimination with partial
pivoting solves the normal system; no explicit matrix inverse is formed.
Joint steps are limited to 0.09 rad per iteration, constrained by joint limits,
and backtracked if the weighted task error increases. Reachable targets stop
at 1 mm position / 0.015 rad orientation tolerance. Infeasible or joint-limited
targets retain the nearest pose found locally and display residual error;
global reachability is not guaranteed. There is no collision or dynamics model.

The amber ball can be dragged in the view plane. Three.js TransformControls
also provides axis/plane handles; OrbitControls handles camera rotation/zoom.
Home restores the initial pose and clears the trace. Stop freezes arm and demo
motion until a target is changed or Home/Demo is selected. Clear Trajectory
only erases the trace, which is capped at 2,500 points. Animation is suspended
off-screen and in background tabs.

Three.js **0.180.0** is vendored under `vendor/`, with its MIT license, including
the unmodified OrbitControls and TransformControls addons. There are no CDN,
API, or backend dependencies. Serve the repository root over HTTP (JavaScript
modules do not work reliably with `file://`), or deploy to GitHub Pages.

Run the numerical checks with `node --test simulator/kinematics.test.mjs`.
