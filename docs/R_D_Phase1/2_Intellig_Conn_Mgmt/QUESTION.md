# Question: Phase 1 - P2 Intelligent Connection Management for Unity3D + C++

Design and implement predictive, policy-driven connection management that:
- Monitors WiFi and Cellular endpoints per car at L3/L4 (RTT, loss, jitter, throughput, queue depth).
- Applies L7 scoring with hysteresis to preemptively switch before failure.
- Preserves L5 session continuity during endpoint changes.
- Exposes clean APIs and exports metrics/events to MiNiFi/NiFi.
- Remains transport-agnostic (uWS now, ROS2 optional).

---

## Step-by-step answer

1) Requirements (OSI-aware)
- L3/L4 metrics: rttMs, lossPct, jitterMs, throughputKbps, queueDepth, ts.
- L7 policy: weights {latency 0.6, loss 0.3, throughput 0.1}, minScore threshold, prefer WiFi unless degraded; minDwell/cooldown to avoid flapping.
- L5 continuity: uninterrupted telemetry/control with retry and ordered delivery.
- Config-driven: JSON/YAML for weights/thresholds and priorities; hot-reload.
- Scale: 19 cars; non-blocking IO; bounded CPU/memory.

2) Architecture
- LinkMetrics (L3/L4):
  - Fields: carId, interfaceId, rttMs, lossPct, jitterMs, throughputKbps, queueDepth, ts.
  - Methods: sample(), reset(), toJSON().
- PolicyEngine (L7):
  - Reads config; computes score and decision with reason; enforces hysteresis (minDwell, delta) and cooldown.
  - Methods: evaluateBestEndpoint(carId) -> {interfaceId, score, reason}, loadConfig(path), getHistory(carId).
- ConnectionSession (L5):
  - Stable send/receive; buffers and retransmits during switch; monotonic seq ids.
  - Methods: sendTelemetry(const Msg&), switchTo(interfaceId), onEndpointFailure().

3) MVP (monolithic)
- main.cpp tracks LinkMetrics for wifi/cell; score = 0.6*latencyNorm + 0.3*lossNorm + 0.1*throughputNorm.
- Rule: if primary score > minScore or metrics breached → switch to backup; keep a simple ConnectionSession per car.

4) Modular implementation
- Implement classes above; normalize metrics to [0,1]; lower score is better.
- Hysteresis: switch if best.score < active.score - delta AND dwell ≥ minDwell; then start cooldown.
- Predictive: trigger on rising jitter/loss trends or queueDepth growth, not just hard failures.

5) Unity3D changes
- Ensure dual endpoints: /car/{id}/wifi and /car/{id}/cell on distinct ports.
- Heartbeat ping carrying seq/time; include endpoint tag; optionally publish queueDepth.

6) Observability (MiNiFi/NiFi)
- Emit events: metrics_tick, decision_eval, interface_change, failure_reason with ts, carId, interfaceId, scores, policy config hash.
- MiNiFi forwards to NiFi; NiFi aggregates fleet KPIs and pushes updated configs via REST/file for hot-reload.

7) APIs
- PolicyEngine::evaluateBestEndpoint(carId) -> EndpointChoice
- PolicyEngine::loadConfig(const std::string& path)
- ConnectionSession::sendTelemetry(const Msg&)
- ConnectionSession::switchTo(InterfaceId)
- LinkMetrics::sample() -> LinkMetrics
- GET /api/connections/{carId} (current/best endpoints, scores, switch history) for operator app.

8) Testing
- Unit: score function, normalization, hysteresis gating, session switch state machine.
- Integration:
  - WiFi latency/jitter spike → preemptive switch to Cellular after minDwell.
  - Cellular loss rise → revert to WiFi respecting cooldown.
  - Link drop/recovery: bounded retransmits; no duplicates.
  - Trend detection: rising queueDepth triggers predictive switch.
  - Scale: 19 cars, dual endpoints; measure switch latency and resource usage.
- Acceptance criteria:
  - Decision latency ≤ 200 ms after breach/trend detection.
  - ≤ 1 retransmit per switch; zero duplicate telemetry.
  - No flapping: minDwell and cooldown honored; switch frequency within policy bounds.
  - Fleet metrics/events exported for all transitions.

9) Deliverables
- Unity C#: dual endpoints + heartbeat/queueDepth.
- C++: LinkMetrics, PolicyEngine, ConnectionSession; config-driven policy.
- MiNiFi/NiFi flow: metrics ingestion, KPI dashboards, closed-loop config updates.
- Tests and report aligned to acceptance criteria.

10) Optional: ROS2 + Operator App
- ROS2 transports: endpoints representing DDS-over-WiFi vs DDS-over-cellular; reuse PolicyEngine scoring on topic latency.
- React Native app: uses /api/connections to visualize health and request manual overrides; backend applies policy overrides at L7.
