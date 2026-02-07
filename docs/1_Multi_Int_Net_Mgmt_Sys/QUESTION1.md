# Question: Design and implement a Multi-Interface Network Management System for the Unity3D + C++ fleet simulation

Given the README’s OSI-layer mapping and development steps, design a system that:
- Simulates per-car WiFi and LTE endpoints in Unity3D.
- Maintains concurrent per-interface connections in C++.
- Measures latency and packet loss; selects the best endpoint per car.
- Preserves session continuity across interface switches.
- Emits observability metrics, optionally via MiNiFi/NiFi.

Provide: class design, APIs, switching logic, and a test/acceptance plan.

---

## Step-by-step answer

1) Requirements
- Two interfaces per car (WiFi, LTE) via separate uWS endpoints.
- Metrics: latency (RTT), packet loss, error rate, last-seen timestamp.
- Selection policy: dynamic scoring + hysteresis; interface priority table.
- Session continuity: CarSession abstracts active endpoint; seamless switch.
- Observability: structured logs + per-interface metrics; optional MiNiFi tap.

2) Architecture
- InterfaceEndpoint (L3/L4):
  - Holds socket handle, interfaceId, carId, metrics, connection state.
  - Methods: connect(), send(), close(), sampleMetrics().
- InterfaceManager (L5/L7 policy):
  - Maintains endpoints per car; computes scores; decides switches.
  - Methods: selectBest(carId), updateMetrics(carId, interfaceId), getActive(carId).
  - Policy inputs: weights for latency/loss, min-dwell ms, priority table.
- CarSession (L5 session continuity):
  - Tracks active endpoint; buffers in-flight messages during switch.
  - Methods: sendTelemetry(msg), onEndpointFailure(), switchTo(interfaceId).
  - Ensures ordering and minimal duplication on switch.

3) Unity3D changes (C# Command Server)
- Expose two uWS endpoints per car: car-{id}-wifi, car-{id}-lte (distinct ports or paths).
- Include lightweight health pings and interface tag in handshake/payload.
- Keep existing game logic; only augment networking to bind and advertise both interfaces.

4) C++ backend implementation
- Endpoint wrapper:
  - Create InterfaceEndpoint objects for each car/interface; non-blocking uWS connections.
  - Periodically measure RTT via ping/echo; track loss via missed acks.
- Metrics and scoring:
  - Score = w_latency*norm(latency) + w_loss*norm(loss) + priorityBias.
  - Lower score is better; normalize to [0,1]; update every T ms.
- Switching with hysteresis:
  - If best.score < active.score - delta and active.dwell_ms ≥ min_dwell → switch.
  - Guard with cooldown ms and grace period to avoid flapping.
- CarSession continuity:
  - Quiesce active endpoint, drain buffer, atomically swap to new endpoint.
  - Retransmit unacked messages; maintain monotonically increasing seq.
- Logging:
  - Emit events: endpoint_up/down, metrics_tick, selected_interface_change.
  - Structure: ts, carId, interfaceId, metrics, reason.

5) APIs (C++)
- InterfaceManager::selectBest(carId) -> interfaceId
- InterfaceManager::getActive(carId) -> interfaceId
- InterfaceManager::updateMetrics(carId, interfaceId, Metrics)
- CarSession::sendTelemetry(const Msg&)
- CarSession::switchTo(interfaceId)
- InterfaceEndpoint::sampleMetrics() -> Metrics

6) Observability (MiNiFi/NiFi optional)
- MiNiFi processors:
  - CollectMetrics (reads metrics/logs), PublishKafka/HTTP (to NiFi).
- NiFi flow:
  - Aggregate per-car metrics; compute fleet policies; optionally push config (e.g., weights/thresholds) back via REST.

7) Testing plan
- Unit: scoring function, hysteresis, state machine transitions (inactive→active, active→switching).
- Integration:
  - Latency spike on WiFi → switch to LTE after min_dwell.
  - Packet loss on LTE → revert to WiFi with cooldown respected.
  - Link drop and recovery; ensure no message loss beyond allowed retry budget.
  - Scale: 19 cars, both interfaces connected; measure CPU/mem and switch latency.
- Failure injection: random loss, jitter, disconnects; verify no flapping and bounded recovery time.
- Acceptance criteria:
  - Switch decision < 200 ms after metrics breach.
  - Zero duplicated telemetry; ≤ 1 message retransmit during switch.
  - Stable under 19 cars with < 30% CPU and acceptable memory footprint.
  - Logs/metrics present for all transitions.

8) Deliverables
- Updated Unity3D Command Server exposing dual endpoints per car.
- C++ modules: InterfaceEndpoint, InterfaceManager, CarSession, with policies configurable.
- Config: weights, thresholds, min_dwell, cooldown.
- Test scripts and report with metrics and pass/fail per scenario.
- Optional MiNiFi agent and NiFi flow definition for analytics.

9) Iteration
- Tune weights/hysteresis based on test data.
- Extend to more interfaces (Ethernet/5G) and prioritize per environment.
- Add QoS tiers and per-vehicle policy overrides.
