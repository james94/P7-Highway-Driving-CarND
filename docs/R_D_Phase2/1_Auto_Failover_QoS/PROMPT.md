# Phase 2: Reliability & Observability (Months 3-4)

## Part 1) 4. Automatic Failover and Quality-of-Service (QoS)

### Definition (with OSI context): 

Automatic failover + QoS delivers sub-100ms transport path switching and traffic class prioritization so humanoid robots maintain real-time control loops when primary links (WiFi) fail. For humanoids, control commands must always reach the robot even during WiFi → 5G handoffs, while video streams can be deprioritized. OSI mapping:
● L1/L2: Physical/link diversity (WiFi radio vs cellular radio paths).
● L3/L4: DSCP marking, port prioritization, TCP RTT/loss monitoring for failover detection.
● L5: Session continuity – robot “stays connected” while transport path switches.
● L7: Application traffic classification (control = high-prio, telemetry = medium, video = best-effort).

### Unity3D and C++ Mapping:

Each car runs primary WiFi (port 4567) + backup cellular (port 4568) uWebSocket endpoints at L4. L7 traffic classification tags path planner decisions/control as high-priority, visualization/telemetry as best-effort. L3/L4 monitoring detects WiFi RTT spikes/loss; L5 failover logic redirects high-priority control traffic to cellular within 100ms while best-effort streams buffer.

ROS2: Same logic prioritizes /cmd_vel over /camera/image_raw – FailoverController switches “DDS-on-WiFi” → “DDS-on-cellular” seamlessly, preserving ROS2 node sessions at L5 while ensuring critical control topics survive transport path changes.

### MVP → Modular → MiNiFi/NiFi Evolution:

MVP (monolithic C++):
Hard-coded dual uWS sockets per car; RTT > 100ms → immediately move control messages to backup socket (basic L4 → L5 failover, no QoS).

Modular C++:
● QoSChannel (L7): Implements priority queues per traffic class (control, telemetry, video)
● FailoverController (L5): Monitors L4 metrics (RTT, loss), switches QoSChannel underlying transport < 100ms when primary degrades.

ROS2: FailoverController switches between DDS transports identically – /cmd_vel always gets highest QoS treatment regardless of WiFi/cellular path.

MiNiFi/NiFi: MiNiFi C++ captures failover events (timestamp, cause, traffic class affected, MTTR) + per-class jitter. NiFi dashboards show “Control traffic MTTR=47 ms across fleet” and identifies problematic cars/patterns for policy tuning.

### Development Steps (Ordered, OSI-aware):

1. L7 traffic classification: Implement QoSChannel with priority queues (control=1, telemetry=2, video=3) – L7 application categorization.

2. L4 dual endpoints + L3/L4 monitoring: Configure WiFi: 4567 + Cellular: 4568 per car; monitor RTT/loss per socket (L3/L4).

3. L5 FailoverController: <100ms switch logic – on WiFi degradation, redirect QoSChannel high-priority traffic to cellular (L5 session continuity).

4. MiNiFi metrics collection: Capture failover events/MTTR/per-class jitter to MiNiFi C++ agent (L7 observability) – NiFi fleet dashboards.

5. React Native dashboard: L7 REST API /api/failover/{carId} shows failover status, MTTR, traffic class health; manual override (force cellular).

6. ROS2 transport failover: Extend FailoverController to switch “DDS-WiFi” → “DDS-cellular”; /cmd_vel always highest QoS regardless of transport.

7. NiFi fleet MTTR analysis: NiFi correlates failover patterns across 19 cars, auto-generates policy updates (stricter thresholds for unstable cars).

### Interview Talking Points:

● “Automatic failover + QoS: QoSChannel classifies traffic at L7 (control high-prio, video best-effort); FailoverController monitors L4 RTT and switches <100ms to cellular, preserving L5 sessions during WiFi failure.”
● “ROS2 identical logic: Prioritizes /cmd_vel over /camera/image_raw across DDS transports – FailoverController switches ‘DDS-on-WiFi’ → ‘DDS-on-cellular’ seamlessly, proving transport-agnostic design for humanoids”
● “MiNiFi/NiFi fleet telemetry: Captures per-class MTTR/jitter across 19 cars; NiFi dashboards reveal ‘Car 7 control MTTR=82ms due to WiFi flaps,’ enabling targeted policy tuning without per-robot SSH.”
● “React Native dashboard via L7 API lets operators see real-time failover status per humanoid + manually force cellular for demos – directly implements ‘phone app replacing SSH’ vision”
● “Sub-100ms L5 failover + L7 control prioritization ensures humanoid safety-critical loops survive WiFi → 5G handoffs; tested with controlled packet loss injection to validate MTTR requirements.”

