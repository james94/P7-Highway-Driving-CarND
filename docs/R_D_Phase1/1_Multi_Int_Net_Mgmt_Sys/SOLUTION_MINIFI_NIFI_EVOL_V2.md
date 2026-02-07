# Phase 1 - P1 MiNiFi C++ Edge Agent(s) and NiFi Evolution Path V2

Goal
- Leverage MiNiFi C++ custom processors to host Modular Backend logic (see SOLUTION_MODULAR_BACKEND.md), turning the connection manager into a managed edge data pipeline.
- Use NiFi for fleet-wide aggregation and policy distribution; keep React Native frontend (see SOLUTION_MODULAR_FRONTEND.md) via REST/WS bridging.
- Maintain OSI-aware design from PROMPT.md with minimal code duplication.

Why migrate Modular Backend into MiNiFi
- Orchestration: Flow-based wiring, backpressure, retries, provenance without bespoke code.
- Config and update: Centralized policy and flow updates via NiFi Registry; hot-reload through flow changes.
- Telemetry: Built-in processors for publishing metrics/events; secure transport (TLS/Kafka/S2S).
- Operations: Uniform lifecycle, logging, and monitoring across edge agents.

Migration approaches
1) Sidecar adapter (incremental)
- Keep Modular Backend as a service; MiNiFi tails JSONL events and forwards upstream; optional policy reload via REST.
- Pros: Lowest risk; no SDK constraints. Cons: Two processes to operate.

2) Hybrid processors (recommended)
- Extract core modules into a static lib (InterfaceEndpoint, InterfaceManager policy, CarSession send/recv).
- Build MiNiFi processors that call these libs; MiNiFi drives scheduling, routing, and telemetry.
- Pros: Gains MiNiFi orchestration while reusing tested code. Cons: Requires processor scaffolding.

3) Full processor migration
- Re-implement modules as pure MiNiFi processors; eliminate service binary.
- Pros: Single edge binary; maximal integration. Cons: Highest refactor cost; SDK feature parity required.

Processor design (Hybrid/Full)
- EndpointMetricsProcessor (L3/L4)
  - Input: none (source) or config.
  - Output FlowFile (application/json): metrics_tick {ts, carId, ifaceId, rttMs, lossPct, up}
  - Relationships: success, failure.
  - Scheduling: TIMER_DRIVEN 100 ms; per car/interface.

- PolicyDecisionProcessor (L7)
  - Input: metrics_tick FlowFiles.
  - Output: decision_eval {ts, carId, active, best, delta, reason}; interface_change {ts, carId, from, to, reason, dwellMs}
  - Relationships: decision_eval, interface_change, failure.
  - Config: weights, thresholds, minDwellMs, cooldownMs; hot-reload via NiFi controller service.

- SessionRouterProcessor (L5)
  - Input: app messages (telemetry/control) as FlowFiles with attributes {carId, class, seq}.
  - Output: routed FlowFiles to iface-specific queues; guarantees ≤1 retransmit per switch; de-dup via seq.
  - Relationships: wifi_out, cell_out, failure.
  - References InterfaceManager active endpoint via shared state/controller service.

- TransportSenderProcessor (L4)
  - Input: routed FlowFiles; sends over uWebSockets TCP per iface.
  - Output: ack FlowFiles or metrics updates; relationship: success, failure.
  - Config: host/port per car/iface; non-blocking IO.

- PolicyReloadProcessor (L7 config)
  - Input: policy JSON from NiFi.
  - Effect: updates controller service state; emits policy_change events.

Flow topology (per car)
- EndpointMetricsProcessor(wifi) → PolicyDecisionProcessor
- EndpointMetricsProcessor(cell) → PolicyDecisionProcessor
- PolicyDecisionProcessor → interface_change (to NiFi + local state update)
- App ingress (telemetry/control) → SessionRouterProcessor → TransportSenderProcessor(wifi/cell)
- Metrics_tick/decision_eval/interface_change → PublishKafka or InvokeHTTP to NiFi

Data contracts (JSON)
- metrics_tick: {type, ts, carId, ifaceId, rttMs, lossPct, up, score?}
- decision_eval: {type, ts, carId, active, best, delta, reason}
- interface_change: {type, ts, carId, from, to, reason, dwellMs}
- policy_change: {type, ts, version, weights, thresholds, guards, priorityBias}

Frontend API bridging
- Option A: Keep lightweight REST/WS microservice alongside MiNiFi (preferred initially).
  - Expose /api/connections, /ws/metrics by reading controller service state and processor queues.
- Option B: MiNiFi HTTP handlers (where supported) or proxy via NiFi ListenHTTP → Site-to-Site back to MiNiFi.
- React Native app remains unchanged; only API_HOST target changes.

Configuration and controller services
- PolicyControllerService
  - Holds weights/thresholds/guards; exposes get/set; versioned; secure updates from NiFi.
- EndpointRegistryService
  - Maps carId/ifaceId → host:port; supports dynamic fleet changes.
- StateStore
  - Active interface per car; dwell/cooldown timers; shared across processors.

Security and reliability
- TLS for NiFi communications; cert-based auth; limit processor privileges.
- Backpressure on sender queues; bounded buffer size; drop oldest non-critical telemetry if needed.
- Provenance for routed messages and switches; audit trail of policy changes.

Deployment options
- Single MiNiFi C++ agent with custom processors compiled in; mount policy/config.
- Docker compose: minifi-cpp + optional backend microservice for REST/WS; NiFi ingress via HTTPS/Kafka.
- Rolling updates through NiFi Registry; test flows in staging before production.

Testing plan
- Processor unit tests:
  - Scoring/hysteresis decisions; dwell/cooldown enforcement.
  - SessionRouter ordering and de-dup; ≤1 retransmit on switch.
- Integration:
  - WiFi RTT spike → interface_change emitted; SessionRouter reroutes; TransportSender delivers.
  - Loss burst on cellular → revert with cooldown; no flapping.
  - Scale: 19 cars; event latency ≤ 250 ms edge→NiFi; CPU < 30%.
- Fault injection:
  - Sender failure; buffer and retry; decision logic continues.
  - NiFi unreachable; local queueing; recovery preserves ordering.

Acceptance criteria
- Decisions reflect updated policies within one cycle; interface_change correctness with dwell/cooldown.
- End-to-end delivery: telemetry/control routed to selected iface; ≤1 retransmit; zero duplicates.
- MiNiFi→NiFi telemetry delivery ≥95% with ≤250 ms latency; policy updates applied and versioned.
- React Native UI shows live metrics and switches; overrides honored via backend or MiNiFi bridge.

Trade-offs and guidance
- Pros: Unified edge orchestration, remote-managed policies, reduced bespoke plumbing.
- Cons: SDK feature constraints (e.g., uWebSockets), debugging across flow graph, tighter coupling of control-plane in a dataflow.
- Recommendation: Start Hybrid; reuse Modular Backend libs inside processors. Move to Full migration after stabilizing flows and verifying SDK coverage.

References
- SOLUTION_MODULAR_BACKEND.md: module boundaries and APIs (InterfaceEndpoint, InterfaceManager, CarSession).
- SOLUTION_MODULAR_FRONTEND.md: REST/WS contracts and event types used by the app.
- PROMPT.md: OSI-aware responsibilities and development steps for multi-interface management.

