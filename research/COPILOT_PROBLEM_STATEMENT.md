# Problem Statement: C++ Path Planner Backend for Udacity Highway Driving Simulator

## Problem Overview

This project addresses a real-time autonomous driving backend problem: generating safe, smooth, and feasible highway trajectories for an ego vehicle in a closed-loop simulation. The application is a C++ path planning service that communicates with the Udacity Unity 3D Highway Driving Simulator and continuously computes future waypoints for the main vehicle. The backend must convert perception and localization updates into motion commands that preserve safety, follow traffic behavior constraints, and maintain passenger-comfort-oriented kinematics.

Unlike a static routing problem, this planner operates in a dynamic multi-agent environment where surrounding traffic is continuously moving and potentially unpredictable. At each planning cycle, the backend must decide whether to keep lane, change lane, accelerate, or decelerate, and then generate a 50-point path that the simulator executes at 0.02 second intervals. The resulting system is judged by driving quality and rule compliance, not only by computational correctness.

## Operational Environment

The backend runs as a C++ executable (`path_planning`) and interfaces with the simulator through a WebSocket server on port 4567 via uWebSockets. The simulator provides telemetry for the ego vehicle (`x`, `y`, `s`, `d`, `yaw`, `speed`), unconsumed previous path points, and sensor fusion data for nearby traffic vehicles. In this project context, the ego vehicle must safely maneuver in highway traffic containing approximately 18 AI-controlled cars across three lanes.

The map model is Frenet-based and derived from `data/highway_map.csv`, which describes a looped highway with total track length approximately 6945.554 meters (4.32 miles). The controller in the simulator consumes all emitted path points exactly and evaluates trajectory validity using hard safety and motion limits, including lane discipline expectations, speed compliance, acceleration constraints, and jerk constraints.

## Core Challenge

The central challenge is to combine tactical behavior selection with smooth trajectory synthesis under strict real-time and safety constraints. The planner must reason about near-term interactions with vehicles in the same and adjacent lanes, detect risk states early, and choose minimally disruptive maneuvers. At the same time, it must produce mathematically smooth motion that avoids abrupt curvature or speed discontinuities.

This solution’s architecture uses three coordinated stages:

1. Prediction: classify surrounding vehicles by lane from Frenet `d`, project their future `s` positions using velocity and remaining prior path duration, and identify hazards (front blockage, left conflict, right conflict).
2. Behavior planning: apply lane and speed policy (start center lane, lane change when blocked and safe, otherwise adapt speed up/down in small increments around a ~49.5 mph cap).
3. Trajectory generation: preserve previous path continuity, create lane-aligned anchor points at +30m/+60m/+90m, transform to vehicle coordinates, fit cubic spline, and sample to produce 50 future points.

The backend therefore solves both decision-making and motion-generation problems continuously, not as separate offline steps.

## Functional Requirements

1. Consume simulator telemetry, previous path, and sensor fusion at each cycle and maintain persistent planning state (lane, reference velocity).
2. Detect when a leading vehicle in the current lane is within an unsafe forward gap (implemented with a 30m threshold).
3. Detect occupancy conflicts in adjacent lanes within a local safety buffer around the ego vehicle (implemented with ±30m along `s`).
4. Select behavior per cycle using deterministic lane/speed rules:
	- Prefer safe lane changes when blocked.
	- Decelerate when blocked and no safe lane exists.
	- Return toward center lane when unblocked and safe.
	- Accelerate gradually when below target speed.
5. Generate continuous trajectories that reuse unconsumed prior points to avoid discontinuities caused by planning latency.
6. Produce a complete output path of 50 points (`next_x`, `next_y`) each cycle for simulator execution.
7. Keep generated paths lane-consistent except during intentional lane transitions.

## Non-Functional Requirements

1. Safety-first behavior: no collision-causing trajectories under normal simulator conditions.
2. Motion comfort and physical plausibility: trajectories must remain smooth and avoid excessive acceleration and jerk.
3. Real-time responsiveness: planning must complete within simulator update cadence so decisions remain actionable.
4. Stability and predictability: policy should avoid oscillatory lane changes and excessive speed dithering.
5. Robustness to short communication/planning delays by leveraging prior path carryover.
6. Maintainability: planning logic should remain understandable, with clear separation of prediction, behavior, and trajectory phases.

## Constraints and Assumptions

1. The simulator is the system boundary for sensing and actuation; no direct low-level vehicle control tuning is required in this project.
2. Localization and sensor fusion are treated as sufficiently reliable inputs for rule-based planning.
3. Highway topology is fixed and represented by provided waypoints; no urban intersections, stop signs, or traffic lights are considered.
4. Lateral behavior is restricted to three lanes with standard lane-centering targets in Frenet coordinates.
5. Speed policy targets legal-compliant operation below 50 mph (implemented near 49.5 mph for margin).
6. The planner assumes a finite lookahead via spline anchor spacing and does not perform long-horizon global traffic optimization.
7. Evaluation is simulator-rubric-driven rather than certification-grade safety validation.

## Success Criteria

1. The ego vehicle completes at least one full loop (about 4.32 miles) without incident.
2. No collisions occur with any surrounding traffic vehicles.
3. Vehicle behavior respects lane boundaries except during lane changes.
4. Vehicle speed remains within simulator limits while maintaining efficient traffic flow.
5. Generated trajectories remain within allowed acceleration and jerk limits throughout runs.
6. Lane changes occur when beneficial and safe, demonstrating effective interaction with multi-vehicle traffic.
7. End-to-end backend and simulator connection remains stable, continuously exchanging telemetry and control messages.

## Out of Scope

1. Training or integrating machine learning models for prediction or policy.
2. Adverse weather, sensor failure simulation, or degraded localization handling.
3. Urban driving features (intersections, pedestrians, signals, complex right-of-way negotiation).
4. Multi-objective global route planning beyond the fixed highway loop.
5. Hardware deployment, embedded optimization, or production automotive safety certification workflows.
6. Formal verification of planner correctness across all possible traffic adversarial scenarios.
