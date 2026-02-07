# Question: Phase 1 - P3 Cellular Technologies for Unity3D + C++

Design and implement cellular-first connectivity that:
- Maps Unity RSRP zones to L3/L4 metrics (RTT, PLR, jitter, throughput) and simulates handovers.
- Applies L7 adaptation (conservative planning, video throttling, control prioritization) when coverage degrades.
- Preserves L5 session continuity during cellular handovers and degradations.
- Exposes ROS2 /cellular_status and operator APIs, with MiNiFi/NiFi analytics and closed-loop config updates.
- Remains transport-agnostic (uWS now, ROS2 optional).

---

## Step-by-step answer

1) Definition and OSI context
- L1/L2: RSRP/SINR, cell handover events.
- L3/L4: IP continuity, TCP/UDP behavior; base RTT 50–150 ms, PLR 1–8%.
- L5: stable sessions across handovers.
- L7: policy adapting app behavior (throttle video, prioritize control) under poor coverage.

2) Requirements
- RSRP→metrics mapping: e.g., -90 dBm ≈ 50 ms RTT/1% loss; -105 dBm ≈ 120 ms RTT/5% loss.
- Handover simulation: zone transitions every 30–60 s with short jitter spikes.
- L7 adaptation: “poor coverage mode” when RSRP < -105 dBm.
- Transport-agnostic: uWS now; ROS2/DDS later.
- Fleet observability via MiNiFi/NiFi; operator override via REST.
- Scale to 19 cars with non-blocking IO.

3) Architecture
- RadioProfile (L1/L2→L3/L4):
  - Fields: rsrpDbm, sinrDb, bandId, towerId; derived rttMs, lossPct, jitterMs, throughputKbps.
  - Methods: fromRSRP(rsrpDbm), applyHandover(prevTowerId, newTowerId).
- CellularPolicyEngine (L7):
  - Inputs: RadioProfile metrics; thresholds {rsrpPoor=-105, minScore}, weights {latency 0.6, loss 0.3, throughput 0.1}.
  - Outputs: mode {normal, poorCoverage}, actions {throttleVideo, prioritizeControl}, reason.
  - Methods: evaluate(carId, RadioProfile), loadConfig(path).
- ConnectionSession (L5):
  - Maintains continuity across handovers; retries; ordered delivery.
  - Methods: sendTelemetry(msg), onHandoverStart(), onHandoverComplete().
- CellularStatus (ROS2/uWS payloads):
  - Topic/payload: {carId, rsrpDbm, sinrDb, towerId, rttMs, lossPct, jitterMs, handoverEvent, ts}.

4) MVP (monolithic)
- main.cpp:
  - Zone→RSRP mapping; compute RTT/PLR; inject latency/loss in uWS.
  - Rule: if rsrpDbm < -105 → poorCoverageMode: maxSpeed=50%, followDistance×2, throttle video.
  - Keep simple ConnectionSession per car to mask transient handover disruptions.

5) Modular implementation
- Implement RadioProfile::fromRSRP() using curves (piecewise linear RSRP→RTT/PLR/jitter).
- CellularPolicyEngine scoring: score = 0.6*latNorm + 0.3*lossNorm + 0.1*thrNorm; set mode via thresholds/hysteresis.
- ConnectionSession: buffer during handover, retransmit unacked; monotonic seq IDs.
- Config-driven: JSON/YAML for thresholds/weights; hot-reload.

6) Unity3D changes
- Zones tagged with RSRP ranges (-120 to -80 dBm); emit /cellular_status or uWS heartbeat with RSRP/SINR.
- Simulate tower IDs per zone; trigger handover events on transitions.
- Keep gameplay unchanged; only augment networking/telemetry.

7) Observability (MiNiFi/NiFi)
- MiNiFi emits: metrics_tick, handover_event, policy_change, coverage_mode with ts, carId, rsrpDbm, rttMs, lossPct, reason.
- NiFi aggregates: coverage heatmaps, zone reliability, switch frequency; pushes updated configs via REST/file for hot-reload.

8) APIs
- RadioProfile::fromRSRP(double rsrpDbm) -> Metrics
- CellularPolicyEngine::evaluate(carId, const Metrics&) -> {mode, actions, score, reason}
- CellularPolicyEngine::loadConfig(const std::string& path)
- ConnectionSession::sendTelemetry(const Msg&)
- ConnectionSession::onHandoverStart(), onHandoverComplete()
- GET /api/cellular/{carId}: status, mode, current metrics, tower, history.

9) Testing
- Unit: RSRP→metrics curves; policy score/thresholds; session handover state machine.
- Integration:
  - Enter/exit poorCoverageMode at -105 dBm with hysteresis.
  - Handover spike: short jitter/RTT rise; no duplicate telemetry; ≤1 retransmit.
  - Zone sweeps: metrics follow curves; policy actions applied (video throttle, control priority).
  - Scale: 19 cars; measure CPU/memory and decision latency.
- Acceptance criteria:
  - Policy decision ≤ 200 ms after RSRP change.
  - Safety adaptations applied within one control cycle.
  - IP/session continuity across simulated handovers; no flapping.
  - MiNiFi/NiFi events present for all transitions; heatmaps generated.

10) Deliverables
- Unity C#: zone/RSRP tagging, tower IDs, status publisher.
- C++: RadioProfile, CellularPolicyEngine, ConnectionSession; config-driven.
- ROS2 optional: /cellular_status publisher/subscriber; QoS adaptation for /cmd_vel and /camera.
- MiNiFi/NiFi flow: ingestion, analytics, closed-loop config updates.
- Tests and report meeting acceptance criteria.

11) Interview talking points
- Cellular-first: RSRP maps to RTT/PLR; L7 adapts planner and streams under poor coverage.
- Handover robustness: L5 session continuity with jitter spikes; controlled retries.
- Transport-agnostic: same policy over uWS or ROS2/DDS; QoS adjustments when signal drops.
- Fleet analytics: MiNiFi/NiFi heatmaps and closed-loop policy tuning.
- Operator app: REST shows “Car 7: 2 bars, policy: video throttled,” supports overrides.
