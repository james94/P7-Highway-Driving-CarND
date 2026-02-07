# Question: Phase 2 - P1 Automatic Failover & QoS for Unity3D + C++

Design and implement automatic failover with QoS that:
- Classifies traffic at L7 (control, telemetry, video) and prioritizes control.
- Monitors L3/L4 metrics (RTT, loss) per endpoint (WiFi: 4567, Cellular: 4568).
- Switches high-priority traffic to backup within <100 ms when primary degrades.
- Preserves L5 session continuity during failover.
- Exposes APIs and exports events to MiNiFi/NiFi; transport-agnostic (ROS2 optional).

---

## Step-by-step answer

1) Definition and OSI context
- L1/L2: radio diversity (WiFi vs cellular).
- L3/L4: RTT/loss monitoring; DSCP marking; endpoint ports 4567/4568.
- L5: session continuity during path changes.
- L7: traffic classification and policy-driven switching decisions.

2) Requirements
- Traffic classes: control (highest), telemetry (medium), video (best-effort).
- Metrics: rttMs, lossPct; sampling interval ≤ 100 ms.
- Failover: redirect control to backup path in <100 ms when WiFi degrades (e.g., RTT > threshold or loss > threshold).
- Hysteresis/cooldown to avoid flapping; per-class buffering behavior.
- Config-driven thresholds/weights; hot-reload.
- Fleet telemetry: MiNiFi → NiFi dashboards (MTTR per class, jitter).

3) Architecture
- LinkMetrics (L3/L4):
  - Fields: carId, endpointId (wifi/cell), rttMs, lossPct, ts.
  - Methods: sample(), toJSON().
- QoSChannel (L7):
  - Priority queues per class; DSCP/metadata tagging; backpressure controls.
  - Methods: enqueue(class, Msg), drain(activeEndpoint), setPolicy(policy).
- FailoverController (L5):
  - Monitors LinkMetrics; selects active endpoint per class; enforces <100 ms switch for control.
  - Methods: evaluate(carId) -> Decision, switch(class, endpointId), getStatus(carId).
- SessionRouter (L5):
  - Stable send/receive; maps classes to current endpoint; ensures continuity.
  - Methods: send(class, Msg), onFailoverStart(), onFailoverComplete().
- Optional ROS2:
  - Map classes to topics: control=/cmd_vel, telemetry=/vehicle/state, video=/camera/image_raw; transport swap WiFi↔cell.

4) MVP (monolithic)
- main.cpp:
  - Dual sockets per car (4567 WiFi, 4568 Cellular).
  - Simple policy: if wifi.rttMs > 100 or wifi.lossPct > 2% → route control to cellular immediately; telemetry/video stays on WiFi.
  - Minimal SessionRouter to keep seq/order.

5) Modular implementation
- Implement classes above; normalize metrics; lower score better.
- Policy: control switches when breach; telemetry/video switch with delay and buffering.
- Hysteresis: minDwell (e.g., 2 s) and cooldown (e.g., 5 s) per class; trend detection on rising RTT/loss.
- Config: JSON {thresholds: {control.rtt:100, control.loss:0.02}, dwell, cooldown, weights}; hot-reload.

6) Unity3D changes
- Ensure endpoints: WiFi on 4567, Cellular on 4568 per car.
- Heartbeat payload includes ts and seq; optional queueDepth for telemetry/video.
- Tag messages with class; or use distinct paths (e.g., /control, /telemetry, /video).

7) Observability (MiNiFi/NiFi)
- Events:
  - failover_event {carId, class, from, to, cause, decisionLatencyMs, ts}
  - metrics_tick {carId, endpointId, rttMs, lossPct, ts}
  - mttr_update, jitter_stats per class.
- MiNiFi forwards to NiFi; NiFi aggregates MTTR, failure causes; pushes policy updates via REST/file.

8) APIs
- FailoverController::evaluate(carId) -> Decision {per-class endpoint, reasons}
- FailoverController::switch(class, endpointId)
- QoSChannel::enqueue(QoSClass, const Msg&)
- SessionRouter::send(QoSClass, const Msg&)
- LinkMetrics::sample() -> Metrics
- REST:
  - GET /api/failover/{carId}: status, active endpoints per class, MTTR, history.
  - POST /api/failover/{carId}/override: {class, endpoint} to force path.

9) Testing
- Unit: decision logic, hysteresis/cooldown, class prioritization, session routing state machine.
- Integration:
  - WiFi RTT spike → control switches to cellular in <100 ms; telemetry/video buffered.
  - Cellular recovery → control returns after dwell; no flapping.
  - Packet loss burst → control switches; measure MTTR and ordering (no duplicates).
  - Scale: 19 cars; record CPU/memory; per-class latency/jitter under failover.
- Acceptance criteria:
  - Control failover decision latency ≤ 100 ms; MTTR ≤ 100 ms.
  - No duplicate control messages; ≤ 1 retransmit allowed during switch.
  - Telemetry/video tolerate buffering; overall stability without flapping.
  - All events/metrics exported; NiFi dashboards show per-class MTTR/jitter.

10) Deliverables
- Unity C#: dual endpoints (4567/4568), class tagging, heartbeat.
- C++: LinkMetrics, QoSChannel, FailoverController, SessionRouter; config-driven policies.
- MiNiFi/NiFi flows: ingestion, dashboards, closed-loop policy updates.
- Tests and report meeting acceptance criteria.

11) Interview talking points
- “QoSChannel classifies traffic (control highest) while FailoverController switches <100 ms on WiFi degradation, preserving L5 sessions.”
- “Transport-agnostic design: same logic maps to ROS2 (/cmd_vel vs /camera) and swaps DDS transports identically.”
- “MiNiFi/NiFi fleet telemetry quantifies MTTR/jitter per class; closed-loop configs tune thresholds without SSH.”
