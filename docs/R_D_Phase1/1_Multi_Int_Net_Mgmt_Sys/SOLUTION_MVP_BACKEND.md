# Phase 1 - P1 MVP Solution: Monolithic Multi-Interface Manager

Goal
- Single main.cpp managing two uWebSocket endpoints per car (“WiFi”, “Cellular”).
- Collect L3/L4 metrics (RTT, loss) per endpoint with heartbeats + sequence numbers.
- Simple L7 selection: prefer WiFi unless latency exceeds threshold or loss rises.
- Minimal L5 session abstraction so telemetry/control streams stay continuous.

Assumptions
- 19 cars: IDs 0..18.
- uWS endpoints per car:
  - WiFi: tcp://host:wifiBasePort + carId (e.g., 4600 + id)
  - Cellular: tcp://host:lteBasePort + carId (e.g., 4700 + id)
- Heartbeat interval: 100 ms.
- RTT and loss computed on echo responses; selection checks every 200 ms.

1) Unity3D (C# Command Server) changes
- Add dual endpoints per car:
  - Expose /car/{id}/wifi bound to wifiBasePort + id.
  - Expose /car/{id}/cellular bound to lteBasePort + id.
- Heartbeat/ping:
  - Send JSON payload on both endpoints every 100 ms:
    - { "carId": <int>, "iface": "wifi"|"cell", "seq": <uint64>, "ts": <unix_ms> }
  - Echo back received seq for RTT measurement; drop-rate sim via random discard (optional).
- Advertise endpoints:
  - At startup, publish a roster message listing carId and port pairs so the backend can connect.
- Keep gameplay untouched; only augment networking with two bindings and heartbeat.

2) C++ main.cpp (monolithic) outline
- Data structures:
  - InterfaceState:
    - rttMs (double), lossPct (double), active (bool)
    - lastSeqSeen (uint64), lastHeartbeatTs (unix_ms)
    - sentSeq (uint64), windowAcked (uint32), windowSent (uint32)
  - CarEndpoint:
    - carId (int), type ("wifi"/"cell"), port (int), socket handle
  - CarLinks:
    - wifi: InterfaceState + CarEndpoint
    - cell: InterfaceState + CarEndpoint
  - CarSession (minimal L5):
    - activeType ("wifi"/"cell"), nextSeq (uint64)
    - buffer (bounded queue) for in-flight telemetry during switches
- Initialization:
  - For each carId:
    - Connect to WiFi and Cellular sockets (non-blocking).
    - Initialize InterfaceState, start heartbeat timers.
- Metrics collection:
  - Every 100 ms per endpoint:
    - Send ping with seq; on echo, rttMs = now - ts; windowSent++
    - Track lossPct as 1 - (windowAcked/windowSent) over sliding window (e.g., last 50 heartbeats).
    - Update lastHeartbeatTs; mark endpoint down if no echo for > 500 ms.
- Selection rule (MVP L7):
  - prefer WiFi if (wifi.rttMs < RTT_THRESHOLD && wifi.lossPct < LOSS_THRESHOLD && wifiUp)
  - else select Cellular if (cellUp)
  - keep current if both exceed thresholds to avoid flapping; only change when current breaches.
- Switching (minimal L5 continuity):
  - On interface change:
    - Mark CarSession.activeType = newType.
    - Drain buffer to new endpoint; retransmit 1 unacked item if needed.
    - Maintain monotonic seq for application messages; avoid duplicates by de-duping on receiver with seq.
- Telemetry/commands routing:
  - CarSession sends via active endpoint; if send fails, enqueue to buffer and retry on next tick.

3) Configuration constants (top of main.cpp)
- wifiBasePort = 4600
- lteBasePort = 4700
- HEARTBEAT_INTERVAL_MS = 100
- METRICS_EVAL_INTERVAL_MS = 200
- RTT_THRESHOLD_MS = 120
- LOSS_THRESHOLD = 0.03
- ENDPOINT_DOWN_GRACE_MS = 500
- BUFFER_MAX_ITEMS = 128

4) Heartbeat and echo payloads
- Ping (backend → Unity):
  - { "type":"ping", "carId":X, "iface":"wifi"|"cell", "seq":S, "ts":now_ms }
- Echo (Unity → backend):
  - { "type":"pong", "carId":X, "iface":"wifi"|"cell", "seq":S, "ts":orig_ts }
- RTT = recv_now_ms - ts; loss computed over last N sequences not echoed within ENDPOINT_DOWN_GRACE_MS.

5) Logging and observability (MVP)
- Log lines (CSV or JSON):
  - metrics_tick: { ts, carId, iface, rttMs, lossPct, up }
  - interface_change: { ts, carId, from, to, reason }
  - endpoint_down/up: { ts, carId, iface, state }
- Store to local file (e.g., logs/multi_iface_mvp.jsonl).
- Optional: write a simple stdout summary every second.

6) Error handling and edge cases
- If both endpoints down: keep session open, buffer telemetry, and retry connects every 500 ms.
- If one endpoint flaps: apply a minimal dwell of 1 s before allowing another switch (basic hysteresis guard).
- If buffer overflows: drop oldest non-control telemetry in MVP to avoid blocking.

7) Testing plan (MVP)
- Unit-lite (in-process):
  - Verify RTT calculation and sliding-window loss.
  - Validate selection rule: WiFi < thresholds → WiFi; otherwise Cellular.
- Integration:
  - Inject WiFi latency spike to 200 ms: expect switch to Cellular within one metrics eval (~200 ms).
  - Increase WiFi loss to 5% with echoes dropped: expect Cellular selection.
  - Drop Cellular socket: remain on WiFi even if high RTT until Cellular recovers or WiFi below thresholds.
  - Scale: 19 cars connected; record CPU (<30%) and memory under heartbeat load.
- Acceptance criteria:
  - Switch decision < 200 ms after threshold breach.
  - ≤ 1 retransmit during a switch; no duplicate messages observed at receiver (seq monotonic).
  - No uncontrolled flapping; minimal dwell (1 s) enforced.
  - Logs present for metrics and interface changes.

8) Deliverables (MVP)
- Unity C#: dual endpoints + heartbeat echo on WiFi/Cell for all cars.
- C++: single main.cpp implementing:
  - Endpoint connect, heartbeat ping/pong, RTT/loss metrics
  - Selection rule and minimal L5 CarSession routing
  - Logging of metrics and switches
- Simple config header (constants) and a run script for the 19-car scenario.

9) Notes on transport-agnostic design (for later)
- The heartbeat/metrics abstraction is independent of uWS; same payloads can be carried over ROS2 topics.
- The selection rule can later be refactored into InterfaceManager with scoring and hysteresis.

10) Example pseudo-flow per car (timeline)
- t0: Connect WiFi:4600+id and Cell:4700+id; active=WiFi.
- t0+100ms: Send ping WiFi+Cell; receive pong; compute RTT/loss.
- t0+200ms: If WiFi rttMs 150 (>120), choose Cellular; CarSession.activeType=Cellular; retransmit 1 buffered packet.
- t0+210ms+: Continue heartbeats on both; remain on Cellular until WiFi metrics fall below thresholds and dwell passes.

Limitations (MVP)
- Hardcoded thresholds; no weights or scoring.
- Minimal hysteresis; potential brief oscillations under borderline metrics.
- No external config or NiFi integration; local file logging only.
