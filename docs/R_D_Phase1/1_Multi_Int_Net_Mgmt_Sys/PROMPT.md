# Phase 1: Core Connectivity

## Part 2) 1. Multi-Interface Network Management Systems

### Definition (with OSI context): 

Multi-interface network management systems are application-layer controllers that monitor and coordinate multiple physical and logical interfaces (WiFi, Ethernet, LTE/5G, Bluetooth) to keep robots online while switching seamlessly between links based on policy and link health. For humanoid robots, this is critical to maintain uninterrupted cloud connectivity as they move between home WiFi networks, factory Ethernet drop, and cellular demos.
● Using Layer 3/4 (Network/Transport) for IP addressing, routing, and TCP/UDP sockets plus link performance metrics (e.g., latency, jitter, packet loss, throughput).
● Using Layer 5 (Session) to preserve a stable robot “session” as the active interface changes from WiFi to 5G or vice versa.
● Using Layer 7 (Application) to implement policies, prioritization rules, metrics aggregation (e.g., “prefer WiFi unless latency exceeds X ms, then switch to 5G”), configuration APIs, and operator controls that choose which interface each robot uses at any point in time.

### Unity3D and C++ Mapping:

In the Unity3D highway simulation, each of the 19 cars acts as a proxy humanoid and exposes one or more uWebSocket TCP endpoints that represent its different logical network interfaces: for example, one endpoint for a simulated “WiFi” link and another for a simulated “cellular” link. At Layer 4, each endpoint is a TCP-based uWebSockets connection; at Layer 3, you can conceptually bind these to different IPs or ports to emulate distinct networks. The C++ backend acts as a multi-interface connection manager for this fleet of “proxy humanoids,” subscribing to all endpoints, measuring per-instance metrics, and the C# Unity Command Server and C++ backend together implement the Layer 7 policy deciding which endpoint to treat as “active” for each car while a per-car session abstraction in C++ keeps telemetry and control streams consistent in session at Layer 5 even when the underlying interface changes.

The same idea extends naturally to ROS2: instead of (or in addition to) uWebSockets, each car could be a ROS2 node exposing like /vehicle/state and /cmd_vel over different ROS2 transports (DDS over WiFi vs DDS over cellular), with the multi-interface manager sitting above these transports to decide which ROS2 network path to use for each robot at any time. Multi-interface management is therefore transport-agnostic, sitting above both uWebSockets and ROS2/DDS while still relying on L3/L4 metrics and L5/L7 policy logic.

### MVP → Modular → MiNiFi/NiFi Evolution:

#### MVP (monolithic C++):

Start with a single main.cpp that:
● Opens two uWebSockets listeners per car (e.g., wifiPort, ltePort) to simulate WiFi and LTE interfaces at L4.
● Maintains a simple InterfaceState {double latency; double loss; bool active;} struct per endpoint, populated by ping/RTT measurements and packet loss to capture L3/L4 link health.
● Chooses the “best” endpoint per car using a simple latency threshold rule in a function such as selectBestInterface(carId) or “if WiFi latency < threshold, use WiFi; otherwise use LTE”, implementing a basic L7 policy while preserving a single logical car “session” at L5.

#### Modular C++:

Refactor into dedicated classes that separate OSI concerns:
● InterfaceEndpoint (L3/L4): wraps a uWebSocket connection, tracks IP/port, RTT, and loss statistics, and knows how to open/close the connection..
● InterfaceManager (L5/L7): holds a set of InterfaceEndpoints per car, scores endpoints per car based on metrics and policy rules (e.g., latency, loss, priority) and exposes selectBest(carId) to select the active interface for each car.
● CarSession (L5): maintains robot-level state (telemetry, control streams) so that switching the underlying InterfaceEndpoint does not break the logical session. Exposes stable send/receive APIs for each car so that telemetry and commands remain continuous even while the underlying InterfaceEndpoint changes. The main program simply wires these together, calling InterfaceManager::selectBest(carId) and CarSession::sendTelemetry(...), which makes the multi-interface behavior explicit and testable.

These abstractions can also wrap ROS2 transports: instead of one uWS socket, an InterfaceEndpoint could represent “ROS2 DDS over WiFi” vs “ROS2 DDS over cellular,” and the InterfaceManager would use the same scoring logic to pick which ROS2 transport to use per car.

#### MiNiFi C++ and NiFi (Goal):

Integrate Apache MiNiFi C++ as an edge agent next to your C++ backend to tap Layer 7 metrics without changing your core logic and Apache NiFi as the central flow engine for metrics and configuration.

● MiNiFi C++ processors ingest per-interface metrics and events from the InterfaceManager and InterfaceEndpoint objects at L7 (per-interface latency, packet loss, active/inactive state, number of switches, failure reasons) and send them as flowfiles upstream to NiFi.
● NiFi flows aggregate this across all 19 cars to compute fleet-wide reliability metrics (e.g., average switch frequency, mean downtime per interface type) and can generate updated policy configs and parameters (e.g., new latency thresholds or WiFi/LTE interface priority weights). 
● Updated policies are pushed back to the backend via a config file or REST APIs, allowing closed-loop tuning of the multi-interface manager without logging into each robot.

This mirrors how we could evolve from ad-hoc scripts into a robust, centrally observable policy-driven connection manager for humanoid fleets, with MiNiFi/NiFi acting as the edge-to-cloud backbone for network metrics and policy distribution, eliminating the need to SSH into each robot to debug connectivity. 

### Development Steps (Ordered, OSI-aware):

1. Add multiple L4 listeners per car (MVP Unity and C++):
● At Layer 4, extend the Unity C# Command Server and C++ backend so each car opens two uWebSockets TCP connections (one labeled “WiFi”, one “Cellular”) bound to distinct ports (and optionally IPs) at L3.

2. Collect L3/L4 metrics per interface:
● In C++, implement RTT and packet loss measurement per InterfaceEndpoint (e.g., by periodic heartbeat pings, sequence numbers) to build a per-interface metrics table representing link L3/L4 health data and store them in InterfaceState.
● Design this metrics API so it can also ingest link stats from ROS2/DDS transports if you later add ROS2 nodes.

3. Implement L7 policy-based selection and Model car session at L5:
● Create CarSession so all telemetry/control logic interacts with a stable session object while the underlying InterfaceEndpoint can change without disrupting the car’s behavior.
● Introduce InterfaceManager that uses the metrics to choose the active endpoint per car (e.g., “prefer WiFi unless latency > X ms, then switch to LTE”), representing L7 policy and L5 session continuity.
	● Score each interface using metrics (latency, loss) and policy (WiFi preferred unless degraded).
	● Select the active interface, switching CarSession’s underlying InterfaceEndpoint without breaking the session.
● Store thresholds and priorities in a JSON/YAML config file to allow runtime tuning.


4. Wire MiNiFi C++ edge metrics into NiFi flows for fleet analytics:
● Add a small adapter that exports per-instance metrics and switches events from InterfaceManager to a MiNiFi C++ agent at L7, e.g., via a local file, named pipe, or in-process callback.
● Configure NiFi to ingest MiNiFi metrics and compute fleet-wide KPIs (switch frequency, average WiFi vs LTE latency, per-environment reliability) and write back updated policy configs to your backend.

5. Iterate on policies with closed-loop updates:
● Wire your backend to reload policy configs at runtime so NiFi can act as a central policy brain, letting you test different interface-selection strategies recompiling.

6. Add React Native Phone App Integration (Operator Control):
● Expose a L7 REST or WebSocket API from the backend so a React Native App can:
	● View per-robot interface status (current interface, latency, loss, number of recent switches).
	● Request an override (e.g., force cellular for a live demo, lock to WiFi on a stable network).
● The app becomes a user-friendly front end on top of multi-interface manager, matching the vision of replacing SSH with phone-app based configuration.

7. Integrate ROS2 transports (optional step)
● Add ROS2 nodes for each car and create corresponding InterfaceEndpoint instances for “ROS2 over WiFi” and “ROS2 over cellular,” still scored and selected by InterfaceManager.
● This shows that the multi-interface manager is independent of whether the underlying transport is uWebSockets or DDS, reinforcing the abstraction and matching real humanoid communication stacks.

### Interview Talking Points:
● “For multi-interface network management, each Unity car exposes multiple uWebSockets endpoints at the transport/network layers (L4/L3) to represent WiFi and cellular, and a C++ InterfaceManager at the application/session layers (L7/L5) selects the best endpoint based on latency and loss.
● “A CarSession abstraction lets each ‘proxy humanoid’ keep a continuous session even while the active interface flips which is exactly a humanoids need when moving between WiFi, Ethernet, and 5G in real deployments”
● “The same design can wrap ROS2: each car can expose ROS2 topics over DDS on WiFi and DDS on cellular, and the InterfaceManager still scores and selects transports using the same OSI-aware policy engine.”
● “At the fleet level, I use MiNiFi C++ and NiFi so that per-interface metrics and switch events from all 19 cars are aggregated into fleet-wide reliability dashboards, and NiFi can push updated policy thresholds back to the backend instead of relying on SSH-based debugging.”
● “A React Native Phone App sits on top of the same L7 API, letting an operator see which interface each humanoid is using and adjust preferences on the fly, which ties the multi-interface manager directly to the goal of phone-app driven configuration rather than manual access.”
