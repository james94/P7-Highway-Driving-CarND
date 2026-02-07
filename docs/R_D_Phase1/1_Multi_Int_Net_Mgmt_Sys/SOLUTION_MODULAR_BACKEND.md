# Phase 1 - P1 Modular Solution: InterfaceEndpoint + InterfaceManager + CarSession

Objectives
- Refactor MVP (see SOLUTION_MVP_BACKEND.md) into testable modules that separate OSI concerns.
- Add scoring (latency/loss weights), hysteresis/cooldown, and config-driven policies.
- Expose REST/WebSocket for React Native (see SOLUTION_MVP_FRONTEND.md) and MiNiFi/NiFi telemetry.
- Maintain transport-agnostic design usable for ROS2 later.

Assumptions
- 19 cars (IDs 0..18), dual endpoints (WiFi, Cellular).
- Heartbeat every 100 ms; metrics evaluation every 200 ms.
- React Native app consumes REST/WS; NiFi receives MiNiFi events.

1) Architecture (OSI-aware)
- InterfaceEndpoint (L3/L4)
  - Responsibility: wrap uWS socket, collect RTT/loss, track state (up/down).
  - Key fields: carId, interfaceId ("wifi"/"cell"), ip/port, rttMs, lossPct, lastSeenTs, up.
  - Methods: open(), close(), send(const Msg&), sampleMetrics(), toJSON().
- InterfaceManager (L7 policy + L5 coordination)
  - Responsibility: hold endpoints per car; compute scores; apply hysteresis/cooldown; command switches.
  - Methods:
    - updateMetrics(carId, ifaceId, Metrics)
    - selectBest(carId) -> {ifaceId, score, reason}
    - getActive(carId) -> ifaceId
    - applySwitch(carId, ifaceId) with dwell/cooldown guards
    - loadConfig(path), onOverride(carId, ifaceId)
- CarSession (L5 session continuity)
  - Responsibility: stable send/receive API, ordered delivery, buffer/retransmit during switch.
  - Methods: sendTelemetry(const Msg&), onEndpointFailure(), switchTo(ifaceId)
  - Guarantees: monotonic seq IDs, ≤1 retransmit per switch, no duplicates.

2) Policy and Scoring
- Normalize metrics: latNorm = clamp(RTT / RTT_MAX, 0..1); lossNorm = clamp(lossPct / LOSS_MAX, 0..1).
- Score: score = w_latency*latNorm + w_loss*lossNorm + priorityBias; lower is better.
- Hysteresis: switch if best.score < active.score − delta AND active.dwell ≥ minDwell; enforce cooldown after switch.
- Defaults: w_latency=0.7, w_loss=0.3, delta=0.1, minDwellMs=1000, cooldownMs=3000.

3) Config (JSON/YAML)
- Policy, thresholds, ports, per-vehicle overrides; hot-reload supported.

```json
{
  "ports": { "wifiBase": 4600, "cellBase": 4700 },
  "weights": { "latency": 0.7, "loss": 0.3 },
  "thresholds": { "rttMax": 250, "lossMax": 0.08, "switchDelta": 0.1 },
  "guards": { "minDwellMs": 1000, "cooldownMs": 3000 },
  "priorityBias": { "wifi": -0.05, "cell": 0.0 },
  "overrides": { "car7": "cell" }
}
```

4) C++ skeletons (minimal headers)
```cpp
// InterfaceEndpoint.hpp
struct Metrics { double rttMs; double lossPct; uint64_t lastSeenTs; bool up; };

class InterfaceEndpoint {
public:
  InterfaceEndpoint(int carId, std::string ifaceId, std::string host, int port);
  bool open(); void close(); bool send(const Msg& m);
  Metrics sampleMetrics(); Metrics getMetrics() const;
  int carId() const; std::string ifaceId() const; int port() const;
private:
  // ...socket handles, sliding windows for RTT/loss...
};

// InterfaceManager.hpp
struct Decision { std::string ifaceId; double score; std::string reason; };

class InterfaceManager {
public:
  void registerEndpoint(std::shared_ptr<InterfaceEndpoint> ep);
  void updateMetrics(int carId, const std::string& ifaceId, const Metrics& m);
  Decision selectBest(int carId);
  std::string getActive(int carId) const;
  bool applySwitch(int carId, const std::string& ifaceId);
  bool loadConfig(const std::string& path);
  void onOverride(int carId, const std::string& ifaceId);
private:
  // ...maps: carId -> {ifaceId -> Endpoint}, policy config, dwell/cooldown tracking...
  double score(const Metrics& m, const std::string& ifaceId) const;
};

// CarSession.hpp
class CarSession {
public:
  explicit CarSession(int carId);
  bool sendTelemetry(const Msg& m);
  void onEndpointFailure();
  bool switchTo(const std::string& ifaceId);
  void setTransmit(std::function<bool(const std::string&, const Msg&)> tx);
private:
  // ...active iface, ordered seq, bounded buffer, de-dupe...
};
```

5) REST and WebSocket API (for frontend)
- REST
  - GET /api/connections → [{carId, activeInterface, wifi:{rttMs,lossPct,up}, cell:{...}}]
  - GET /api/connections/{carId} → status + recent events
  - POST /api/connections/{carId}/override { "targetInterface": "wifi"|"cell" }
- WebSocket
  - /ws/metrics → stream metrics_tick, interface_change, failure_reason
- The React Native app in SOLUTION_MVP_FRONTEND.md switches from file-adapter to REST/WS by updating API_HOST.

6) MiNiFi/NiFi telemetry
- Emit L7 events:
  - metrics_tick {ts, carId, ifaceId, rttMs, lossPct, score}
  - decision_eval {ts, carId, active, best, delta, reason}
  - interface_change {ts, carId, from, to, reason, dwellMs}
- MiNiFi C++ processors forward to NiFi; NiFi aggregates KPIs and pushes updated configs (closed-loop).

7) Unity3D adjustments (C#)
- Keep dual endpoints per car (WiFi/Cell) and heartbeat; add handshake tag {carId, ifaceId}.
- Optional: expose queueDepth for future predictive logic.
- No gameplay changes; networking only.

8) Migration from MVP
- Map MVP main.cpp heartbeat/selection to:
  - InterfaceEndpoint: ping/pong, RTT/loss
  - InterfaceManager: selection rule → score + hysteresis
  - CarSession: buffer + retransmit during switch
- Replace file-based adapter with REST/WS service module; retain logs for debugging.

9) Testing
- Unit
  - score(): normalization and weights; threshold/delta logic.
  - dwell/cooldown guards; state transitions active → switching → active.
  - CarSession ordering, de-dupe, bounded buffer behavior.
- Integration
  - WiFi RTT spike: selectBest → applySwitch to Cell respecting minDwell/cooldown.
  - Loss burst on Cell: revert to WiFi; no flapping.
  - Both links degraded: stay on active until delta satisfied.
  - Scale: 19 cars; CPU < 30%, decision latency < 200 ms.
- Acceptance
  - Switch decision < 200 ms post breach; ≤1 retransmit per switch; zero duplicates.
  - All events exported; frontend reflects status and history.

10) Deliverables
- C++ modules: InterfaceEndpoint, InterfaceManager, CarSession + config loader.
- REST/WS service for metrics and overrides.
- Unity3D networking tags/heartbeat (minor).
- MiNiFi/NiFi flow definitions for metrics ingestion and policy updates.
- Tests and a short report aligned to acceptance criteria.

11) Notes for ROS2 (optional)
- InterfaceEndpoint variants wrap DDS transports (WiFi vs Cellular).
- InterfaceManager reuses scoring/hysteresis across transports.
- CarSession keeps topic-level continuity with QoS tuned for control vs telemetry.
