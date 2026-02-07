# Phase 1: Core Connectivity (Months 1 - 2)

## Part 2) 3. Intelligent Connection Management

### Definition (with OSI context): 

Intelligent connection management continuously monitors link quality across multiple available interfaces (WiFi, 5G, Ethernet) and automatically selects the optimal path using configurable policy rules, enabling predictive failover – switching connections before links fail rather than reacting to outages. For humanoids, this means seamless transitions between home WiFi, factory Ethernet, and cellular uplinks while preserving real-time control and telemetry. OSI responsibilities:

● L3/L4 (Network/Transport): Real-time metrics collection (RTT, packet loss, jitter, throughput) from TCP/UDP sockets and IP routes.
● L5 (Session): Maintaining stable robot sessions as active transport paths change.
● L7 (Application): Policy engine scoring links and automating switching decisions based on thresholds and weights.

### Unity3D and C++ Mapping:

Each Unity car maintains primary “WiFi” and backup “cellular” uWebSocket endpoints continuously monitored at L3/L4 for RTT, queue depth, and packet loss. The C++ backend’s L7 policy logic collects these metrics per endpoint, scores connections using weighted criteria (latency 60%, loss 30%, throughput 10%), and automatically switches to backup endpoints when primary degradation exceeds thresholds – maintaining L5 session continuity so the planner sees uninterrupted telemetry streams.

This logic is transport-agnostic: if cars were ROS2 nodes publishing /vehicle/state over DDS-on-WiFi vs DDS-on-cellular, the same L7 PolicyEngine would monitor topic latency, score DDS transports identically, and switch ROS2 network paths while preserving ROS2 node sessions at L5. Whether uWebSockets, ROS2/DDS, or MQTT, L3/L4 metrics feed L7 policy for automated path selection.

### MVP → Modular → MiNiFi/NiFi Evolution:

MVP (monolithic C++):

Single main.cpp tracks per-connection metrics and implements score = 0.6*latency + 0.3*loss + 0.1*throughput. Simple rule: “if primary score < 0.7, switch to backup” – basic L7 policy using L3/L4 metrics with hardcoded thresholds.

Monolithic C++:

● LinkMetrics (L3/L4): Collects/timestamps RTT, loss, queue depth per endpoint with clean getter API.
● PolicyEngine (L7): Reads JSON config {weights: {latency: 0.6, loss: 0.3}, thresholds: {minScore: 0.7}}, computes scores, makes switch decisions.
● ConnectionSession (L5): Routes application traffic through PolicyEngine-selected endpoint, hiding switches from planner.
Clean API: PolicyEngine::evaluateBestEndpoint(carId) returns optimal choice.

ROS2 extension: PolicyEngine scores “DDS-over-WiFi” vs “DDS-over-cellular” using ROS2 topic latency metrics, selecting best RMW transport path.

MiNiFi C++ and NiFi (Goal):

MiNiFi C++ collects LinkMetrics snapshots + PolicyEngine decisions (score history, switch events, failure reasons) as L7 flowfiles. NiFi analyzes fleet patterns: “Car 7 switches 3x/hour due to WiFi instability” or “LTE performs 20% better in Zone 3.” NiFi generates updated PolicyEngine JSON configs pushed via REST, enabling closed-loop policy evolution without per-robot reconfiguration.

### Development Steps (Ordered, OSI-aware):

1. Instrument L3/L4 metrics per endpoint:
Add RTT measurement (heartbeats), packet loss counters, queue depth monitoring to each uWebSocket connection (L3/L4 data collection).

2. Implement basic L7 scoring (MVP)
Create double scoreLink(LinkMetrics metrics) using fixed weights; switch endpoints if score drops below threshold (L7 policy activation).

3. Modularize into PolicyEngine + LinkMetrics
Extract to PolicyEngine class reading JSON config; LinkMetrics class for clean metric collection (L7 + L3/L4 separation of concerns).

4. Add L5 session abstraction
Implement ConnectionSession routing traffic through PolicyEngine-selected endpoint, hiding switches from application logic (L5 continuity).

5. MiNiFi integration for fleet telemetry
Export LinkMetrics + PolicyEngine decisions to MiNiFi C++ agent (L7); NiFi aggregates fleet analysis, generates policy updates.

6. React Native operator dashboard
Expose L7 REST API /api/connections/{carId} (current/best endpoints, scores, switch history). React Native visualizes link health, allows manual override.

7. ROS2 transport integration
Extend LinkMetrics/PolicyEngine to monitor ROS2 /vehicle/state topic latency over WiFi vs cellular transports; same scoring selects optimal DDS path.

### Interview Talking Points:

● “Intelligent connection management: Each Unity car has WiFi + cellular uWebSocket endpoints monitored at L3/L4 (RTT/loss); C++ PolicyEngine at L7 scores with 60% latency/30% loss weights and switches preemptively, maintaining L5 session continuity.”
● “ROS2 compatibility: Same PolicyEngine monitors /vehicle/state topic latency over DDS-on-WiFi vs DDS-on-cellular, automatically selecting optimal ROS2 transport – proves transport-agnostic design for humanoid stacks.”
● “MiNiFi/NiFi fleet optimization: Collects all scoring decisions + switch events across 19 cars; NiFi identifies patterns (‘Car 7 unstable on WiFi’) and pushes updated JSON policy configs, enabling closed-loop tuning without per-robot SSH.”
● “React Native dashboard consumes same L7 API to show operators real-time link scores/health per humanoid + manual override – directly addresses ‘phone app replacing SSH’ vision.”
● “This implements predictive failover (switch before failure) vs reactive recovery, critical for humanoids maintaining cloud control loops when moving between unreliable WiFi → stable 5G”
