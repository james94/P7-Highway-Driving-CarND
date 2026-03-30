# Copilot Prompt: Create Problem Statement for C++ Path Planner Backend

You are GitHub Copilot. Write a clear, professional, engineering-grade Problem Statement for my C++ Path Planner Backend Application.

## Project Context You Must Use

- This is a Udacity Self-Driving Car Engineer Nanodegree Path Planning project.
- The backend is a C++ application (`path_planning`) that connects to the Udacity Unity 3D Highway Driving Simulator over WebSockets (port `4567`) using uWebSockets.
- The simulator provides telemetry and sensor fusion, and the backend returns smooth future trajectories (`next_x`, `next_y`) for the ego vehicle.
- The ego car must be commanded and controlled safely while interacting with approximately 18 AI-controlled traffic vehicles in the simulator highway scene.
- The planner must satisfy simulator/rubric constraints:
	- No collisions.
	- Keep lane discipline (except during lane changes).
	- Respect speed limit (target under 50 mph, implementation uses ~49.5 mph).
	- Keep acceleration and jerk under simulator limits.
	- Complete at least one full loop (~4.32 miles / 6945.554 m) safely.

## Implementation Facts to Reflect in the Problem Statement

- Architecture is organized around three path planning stages:
	1. Prediction.
	2. Behavior planning.
	3. Trajectory generation.
- Inputs include:
	- Ego localization (`x`, `y`, `s`, `d`, `yaw`, `speed`).
	- Previous path points and end-of-path Frenet values.
	- Sensor fusion data for surrounding vehicles.
- Prediction logic identifies:
	- Whether a vehicle ahead in the current lane is too close.
	- Whether left/right adjacent lanes are safe for lane change within a proximity buffer.
- Behavior planner:
	- Starts in center lane.
	- Chooses lane changes when blocked and safe.
	- Otherwise adjusts reference velocity incrementally (smooth accel/decel).
- Trajectory generation:
	- Reuses remaining previous path points for continuity.
	- Adds anchor waypoints at 30 m, 60 m, 90 m in target lane.
	- Transforms points to vehicle coordinates.
	- Uses cubic spline interpolation for smooth path.
	- Outputs 50 total trajectory points at 0.02 s intervals.

## Writing Requirements

- Write in concise technical prose.
- Focus on problem definition, operational context, and constraints, not implementation tutorial steps.
- Explicitly describe why this is a backend autonomy/path-planning problem (real-time decision + trajectory synthesis under safety and comfort limits).
- Include both functional and non-functional requirements.
- Include measurable success criteria.
- Include assumptions and scope boundaries.

## Output Format (Use Exactly)

Use the following section headers in order:

1. Problem Overview
2. Operational Environment
3. Core Challenge
4. Functional Requirements
5. Non-Functional Requirements
6. Constraints and Assumptions
7. Success Criteria
8. Out of Scope

## Quality Bar

- Make it specific to this project (Udacity Unity simulator, C++ backend, multi-vehicle highway behavior).
- Do not write generic autonomous driving fluff.
- Use concrete details (speed cap, loop distance, lane behavior, smoothness expectations).
- Keep total length around 500-900 words.
