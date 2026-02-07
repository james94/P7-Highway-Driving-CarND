# Question: Phase 1 - P1 Multi-Interface Network Management System for Unity3D + C++

Design and implement a Multi-Interface Network Management system that:
- Simulates WiFi and Cellular links per car via uWebSockets.
- Collects L3/L4 metrics (RTT, loss) per interface.
- Applies L7 policy to select the active interface while preserving L5 session continuity.
- Exposes clean APIs for selection and telemetry.
- Emits metrics to MiNiFi/NiFi for fleet analytics.
- Optionally integrates ROS2 transports and a phone app override.

---

## Step-by-step answer

1) Requirements (OSI-aware)
- L3/L4: per-interface TCP uWS endpoints, RTT and packet loss measurement.
- L5: stable per-car session abstraction during interface switches.
- L7: policy rules (prefer WiFi unless degraded), thresholds configurable.
- Fleet observability: MiNiFi edge metrics → NiFi aggregation and policy updates.
- Scale: 19 cars; non-blocking connections; controlled switching (no flapping).

2) Architecture
- InterfaceEndpoint (L3/L4):
  - Fields: carId, interfaceId, ip/port, rttMs, lossPct, state.
  - Methods: open(), close(), send(), sampleMetrics().
- InterfaceManager (L7 + L5 coordination):
  - Holds endpoints per car; scores and selects active interface.
  - Methods: selectBest(carId), updateMetrics(carId, interfaceId, Metrics), getActive(carId).
  - Policy: weights for latency/loss, priority table, min-dwell, cooldown.
- CarSession (L5):
  - Stable send/receive; buffer/retransmit during switch.
  - Methods: sendTelemetry(msg), onEndpointFailure(), switchTo(interfaceId).

3) MVP path (monolithic)
- main.cpp opens two uWS listeners per car (wifiPort, ltePort).
- InterfaceState {double latency; double loss; bool active;} per endpoint.
- Selection: if (wifi.latency < threshold) use WiFi else LTE.
- Maintain a simple CarSession per car to avoid breaking telemetry streams.

4) Modular path (classes)
- Implement InterfaceEndpoint, InterfaceManager, CarSession as above.
- Scoring: score = w_latency*norm(RTT) + w_loss*norm(loss) + priorityBias; lower is better.
- Hysteresis: switch if best.score < active.score - delta and dwell ≥ min_dwell; apply cooldown.

5) Unity3D changes
- Expose two endpoints per car: /car/{id}/wifi and /car/{id}/cellular on distinct ports.
- Add heartbeat ping and interface tag in handshake payload.
- Keep game logic unchanged; wire endpoints to backend.

6) Observability (MiNiFi/NiFi)
- Emit events: endpoint_up/down, metrics_tick, interface_change with ts, carId, interfaceId, rttMs, lossPct, reason.
- MiNiFi processors forward metrics/events to NiFi.
- NiFi aggregates KPIs and can push updated policy configs (thresholds/weights).

7) APIs
- InterfaceManager::selectBest(carId) -> interfaceId
- InterfaceManager::getActive(carId) -> interfaceId
- InterfaceManager::updateMetrics(carId, interfaceId, Metrics)
- CarSession::sendTelemetry(const Msg&)
- CarSession::switchTo(interfaceId)
- InterfaceEndpoint::sampleMetrics() -> Metrics

8) Testing
- Unit: scoring function, hysteresis, session switch state machine.
- Integration:
  - WiFi latency spike → switch to Cellular post min_dwell.
  - Cellular loss rise → revert to WiFi after cooldown.
  - Link drop/recovery → bounded retransmits; no duplicates.
  - Scale test with 19 cars; measure CPU/memory and switch latency.
- Acceptance criteria:
  - Switch decision < 200 ms after breach.
  - ≤ 1 retransmit per switch; no duplicate telemetry.
  - Stable under 19 cars with acceptable resource usage.
  - All transitions logged and exported.

9) Optional: ROS2 + Operator App
- ROS2: InterfaceEndpoint variants for DDS over WiFi vs Cellular; reuse InterfaceManager scoring.
- Phone app: L7 API to view interface status and apply overrides; backend reloads configs at runtime.

10) Deliverables
- Unity C#: dual endpoints per car with heartbeat.
- C++: InterfaceEndpoint, InterfaceManager, CarSession; config-driven policies.
- MiNiFi/NiFi flow for metrics and closed-loop policy updates.
- Test scripts and report aligned to acceptance criteria.
