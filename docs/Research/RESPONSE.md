The recommended architecture is to use NiFi’s built‑in JDBC processors for bulk/stream data movement into MySQL, and optionally introduce Spring Boot services where you need richer APIs, business logic, or domain-specific write paths for the robot fleet. [cdata](https://www.cdata.com/kb/tech/mysql-jdbc-apache-nifi.rst)

## Phase 1 – Core Connectivity

- React Native should use WebSockets over TLS (wss://) or HTTPS to talk to a single backend entrypoint (NiFi API, a Spring Boot API gateway, or both), with JSON as the initial message format for commands and telemetry. [reactnativeexpert](https://reactnativeexpert.com/blog/mqtt-with-react-native-for-efficient-communication/)
- MiNiFi C++ agents maintain persistent uWebSockets connections to Unity3D, using a compact JSON or protobuf schema for control/telemetry; uWebSockets gives you low‑latency, event‑driven transport on top of TCP. [stackoverflow](https://stackoverflow.com/questions/45889889/c-uwebsockets-integrate-event-loop-in-one-thread)
- At the OSI level:  
  - L1–2: WiFi/Cellular from phone and edge hosts.  
  - L3: IP routing between mobile, NiFi/Spring, and edge nodes.  
  - L4: TCP for WebSockets/uWebSockets.  
  - L5–7: Sessions, serialization, and application protocols (command/telemetry schemas, auth, TLS). [refine](https://refine.dev/blog/react-websocket-tutorial-nodejs/)

## Phase 2 – Reliability & Observability

- Use NiFi for flow-level reliability: backpressure, retry on failure, provenance for every flowfile, and DBCPConnectionPool + PutDatabaseRecord for robust MySQL writes with clear success/failure paths. [community.cloudera](https://community.cloudera.com/t5/Support-Questions/how-to-configure-and-connect-mysql-with-nifi-and-perform/m-p/109478)
- Add health-check endpoints in Spring Boot (if used) and expose them to the React Native app for status panels; for MiNiFi, use C2/EFM-style heartbeats and configuration control where possible. [docs.cloudera](https://docs.cloudera.com/cem/2.1.3/installation-minifi-cpp-agent/topics/cem-configure-minifi-cpp-agent.html)
- On the phone side, implement reconnect/backoff for WebSockets/MQTT, and show connection state in the UI; on the Unity/uWebSockets side, add periodic heartbeats and sequence numbers to detect dropped or out-of-order commands. [github](https://github.com/uNetworking/uWebSockets)

## Phase 3 – Scale & Orchestration

- Containerize NiFi, Spring Boot, and MySQL; then orchestrate NiFi and Spring Boot with Kubernetes for horizontal scaling and rolling upgrades, while MiNiFi agents remain on edge nodes or sim containers. [youtube](https://www.youtube.com/watch?v=oE3h-YNlqss)
- Place an API gateway (Kong, NGINX, or Spring Cloud Gateway) as the L7 entrypoint for React Native, handling auth, routing to NiFi vs Spring Boot, and rate limiting; it also provides a clean abstraction for future humanoid robot backends. [youtube](https://www.youtube.com/watch?v=oE3h-YNlqss)
- For data formats, keep JSON initially for development and operator visibility, then adopt protobuf or Avro for high‑rate telemetry paths once profiling shows JSON overhead is significant, especially between MiNiFi and NiFi or NiFi and MySQL. [cdata](https://www.cdata.com/kb/tech/mysql-jdbc-apache-nifi.rst)

### NiFi→MySQL vs Spring Boot JDBC

| Aspect                    | NiFi direct to MySQL                               | Spring Boot + JDBC middleware                            |
|---------------------------|----------------------------------------------------|----------------------------------------------------------|
| Primary role              | **Dataflow** orchestration, ETL, routing.  [cdata](https://www.cdata.com/kb/tech/mysql-jdbc-apache-nifi.rst) | **Business logic** and domain APIs.  [youtube](https://www.youtube.com/watch?v=oE3h-YNlqss)             |
| Schema evolution          | Easy for append-only telemetry; less rich modeling | Strong for versioned schemas, invariants in Java code.  [youtube](https://www.youtube.com/watch?v=oE3h-YNlqss) |
| Reliability semantics     | Backpressure, retries, provenance at flow level.  [cdata](https://www.cdata.com/kb/tech/mysql-jdbc-apache-nifi.rst) | Transaction control, domain-level validation.  [youtube](https://www.youtube.com/watch?v=oE3h-YNlqss)   |
| Operator visibility       | Visual flows and stats in NiFi UI.  [cdata](https://www.cdata.com/kb/tech/mysql-jdbc-apache-nifi.rst)        | Application logs/metrics; needs extra dashboards.  [youtube](https://www.youtube.com/watch?v=oE3h-YNlqss) |
| When to prefer            | High‑volume telemetry ingest, simple inserts.  [cdata](https://www.cdata.com/kb/tech/mysql-jdbc-apache-nifi.rst) | Complex commands, config APIs, multi-table logic.  [youtube](https://www.youtube.com/watch?v=oE3h-YNlqss) |

In practice, use NiFi→MySQL for high‑rate telemetry streams and Spring Boot→MySQL for operator actions, configuration, and any logic that must be unit‑tested and versioned like typical backend code. [community.cloudera](https://community.cloudera.com/t5/Support-Questions/how-to-configure-and-connect-mysql-with-nifi-and-perform/m-p/109478)

## Phase 4 – Production Deployment

- Run NiFi in a secure cloud cluster with TLS, per‑tenant/user auth, and role-based access; co‑locate MySQL or use a managed MySQL service; deploy Spring Boot as stateless services behind a load balancer/API gateway. [cdata](https://www.cdata.com/kb/tech/mysql-jdbc-apache-nifi.rst)
- MiNiFi C++ agents on physical humanoids mirror the simulated edge behavior (uWebSockets or similar), but add production concerns: credential rotation, offline buffering, and C2-based remote configuration. [docs.cloudera](https://docs.cloudera.com/cem/2.1.3/installation-minifi-cpp-agent/topics/cem-configure-minifi-cpp-agent.html)
- React Native becomes the primary operator UI, using MQTT-over-WebSocket or HTTPS+WebSocket for control and dashboards, secured via TLS plus token-based authentication. [stackoverflow](https://stackoverflow.com/questions/45510732/react-native-paho-mqtt-using-tcp-not-websocket)

## Integration Workflow Across Layers

- Frontend: React Native connects to the gateway (WebSocket/MQTT/HTTPS), sends commands and subscribes to telemetry topics. [reactnativeexpert](https://reactnativeexpert.com/blog/mqtt-with-react-native-for-efficient-communication/)
- Middleware:  
  - NiFi orchestrates flows between MiNiFi, MySQL, and Spring Boot, handling fan-in/fan-out and transformations. [community.cloudera](https://community.cloudera.com/t5/Support-Questions/how-to-configure-and-connect-mysql-with-nifi-and-perform/m-p/109478)
  - Spring Boot exposes REST/WebSocket APIs for fleet control, configuration, and complex DB operations. [youtube](https://www.youtube.com/watch?v=oE3h-YNlqss)
- Backend: MiNiFi C++ agents speak uWebSockets with Unity/robots, wrap messages in a normalized schema, and push/pull via NiFi; MySQL stores fleet state and history. [github](https://github.com/uNetworking/uWebSockets)
- Simulated edge → physical fleet: keep the same message contracts and OSI-layer patterns when moving from Unity3D cars to humanoids; only the edge implementation changes (simulation processes → robot computers), which preserves your React Native, NiFi, Spring Boot, and MySQL architecture. [github](https://github.com/uNetworking/uWebSockets)
