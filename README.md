# UAV Controller Design (LPV-MPC + Outer Loop Position Control)

This repository contains MATLAB code for simulating and controlling a quadrotor UAV
using a two-layer controller architecture: an outer-loop position controller
(feedback linearization style) and an inner-loop LPV-MPC (linear parameter-varying
model predictive controller). The project includes trajectory generation with
RRT-based obstacle avoidance and a small CBF-based QP filter for added safety.

Author: V69 TiCn 0A?t (header in code)
Created: 19/10/2025 (see `MAIN_LPV_MPC_drone.m`)

## Short summary
- Purpose: Simulate a quadrotor following a 3D trajectory while avoiding obstacles
	and stabilize attitude with an LPV-MPC inner loop.
- Control architecture:
	- Outer loop (position controller): state-feedback linearization -> computes
		desired roll/pitch (phi, theta) and total thrust U1.
	- Inner loop (LPV-MPC): runs a short-horizon discrete LPV MPC to compute
		attitude control moments (U2, U3, U4) using quadprog.
- Safety: a small Control Barrier Function (CBF) QP filter (`cbf_filter.m`) is
	applied on desired horizontal accelerations to reduce collision risk.

## Key files (short descriptions)
- `MAIN_LPV_MPC_drone.m` — Main script. Sets up constants, generates a 3-phase
	trajectory (climb → RRT-based cruise → descent), creates random obstacles,
	runs the two-layer controller in a nested loop, simulates the nonlinear
	dynamics with `ode45`, and produces animations and plots.
- `initial_constants.m` — Returns a `containers.Map` of physical parameters,
	MPC weights, sampling times, constraints, and RRT parameters.
- `trajectory_generator.m` — Produces time-parameterized reference trajectories
	in X, Y, Z and yaw (psi). Implements RRT planning in 2D for the cruise phase
	and smoothing (shortcut + spline). Uses `sampleRandomRadars` for obstacles.
- `sampleRandomRadars.m` — Utility to generate non-overlapping circular obstacles
	(radars) inside a bounding box while avoiding start/goal.
- `pos_controller.m` — Outer-loop position controller. Implements a
	feedback-linearization-like scheme to compute desired roll/pitch and U1 from
	reference position, velocity and acceleration.
- `LPV_cont_discrete.m` — Builds a small LPV linearized discrete model
	(Ad,Bd,Cd,Dd) for the inner-loop attitude dynamics and returns Euler rates.
- `MPC_simplification.m` — Constructs the expanded MPC Hessian and constraint
	matrices for the prediction horizon (used to build quadprog inputs).
- `nonlinear_drone_model.m` — Continuous-time nonlinear dynamics used by
	`ode45`. State vector is [u v w p q r x y z phi theta psi]. Includes motor
	reaction term via a global `omega_total` used in LPV terms.
- `cbf_filter.m` — Small QP-based safety filter (HOCBF style) that modifies
	desired horizontal accelerations to satisfy obstacle avoidance constraints.
- `makeUAV.m`, `updateUAV.m` — Simple visualization helpers that draw an X-shaped
	UAV in 3D and update its transform during animation.
- `eul2rotm_ZYX.m` — Euler ZYX → rotation matrix helper (yaw→pitch→roll).
- `Solver.m`, `Poly.m` — Example / demo scripts exploring QP/explicit solutions
	and partitioning; useful references for understanding explicit piecewise-
	affine solutions and mp-QP ideas (not required to run the main sim).
- `sindy_control_demo.m` — Demonstration script (SINDy control ideas). Separate
	demo, not used by the main LPV-MPC pipeline.

## How to run
Requirements: MATLAB (R2018b or newer recommended), Optimization Toolbox
(for `quadprog`).

1. Open MATLAB and set the working folder to this repository.
2. (Optional) Edit `initial_constants.m` to tune parameters (Ts, horizon `hz`,
	 MPC weights `Q,S,R`, obstacle list, etc.).
3. Run the main script:

	 MAIN_LPV_MPC_drone.m

	 The script will open animation and plotting figures, run the nested control
	 loops, call `ode45` for the nonlinear plant and show results.

Notes:
- The code uses `quadprog` (Optimization Toolbox). If `quadprog` fails in some
	rare solver cases, the code prints messages or falls back to a clipped
	solution in some smaller helper functions.
- If you see complex-valued states or solver errors, try re-running the script
	(the author noted occasional solver issues in comments). Adjusting MPC
	horizon (`hz`) or reducing obstacle density can improve robustness.

## Important parameters to tune
- `Ts` (sample time) and `innerDyn_length` in `initial_constants.m` — control
	the outer/inner loop timing.
- MPC horizon `hz` and weight matrices `Q,S,R` — in `initial_constants.m`.
- Obstacle set: either edit `radars` in `initial_constants.m` or let the main
	script generate random obstacles via `sampleRandomRadars`.

## Troubleshooting and tips
- Ensure Optimization Toolbox is installed (quadprog is required).
- If quadprog reports non-positive-definite Hessian (rare), check the
	formation of the MPC Hessian in `MPC_simplification.m` and verify `Q,R`.
- To debug trajectory/obstacle behavior, set RNG to a fixed seed (replace
	`rng('shuffle')` with `rng(0)` in `MAIN_LPV_MPC_drone.m` or
	`trajectory_generator.m`).
- To speed up visual replay, you can comment out drawing commands or reduce
	figure updates (e.g., comment `drawnow`), but this affects real-time
	observation.

## Files not used directly by the main run
- `Simulation.slx` — Simulink model (if present) — may require Simulink to
	open; not required for the main MATLAB scripts.

## Next steps / ideas
- Add unit tests or small scenario scripts to validate MPC and CBF modules.
- Replace `quadprog` calls with a faster QP solver (OSQP/CVX) if you want
	real-time performance or C-code generation.
- Export explicit MPC solution offline (mp-QP) to avoid solving QP online.

## License & contact
Check file headers for original author info. If you want me to expand this
README with run screenshots, a minimal test script, or instructions for
packaging into a toolbox, tell me which you'd prefer and I can add it.

---
Generated: by repository scan on 2025-11-08
