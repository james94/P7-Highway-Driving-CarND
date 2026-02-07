# Phase 1 - P1 MiNiFi C++ Edge Agent(s) and NiFi Evolution Path

Goals
- Tap L7/L5 metrics and events from InterfaceManager and CarSession without invasive code changes.
- Stream per-interface metrics, decisions, and switches from edge (MiNiFi C++) to NiFi for fleet analytics.
- Close the loop: NiFi computes updated policy configs and pushes them back to the backend for hot-reload.
- Maintain transport-agnostic design and secure telemetry channels.

Assumptions
- Backend exposes structured events (JSON) as described in SOLUTION_MODULAR_BACKEND.md:
  - metrics_tick, decision_eval, interface_change, endpoint_up/down.
- React Native frontend consumes REST/WS; NiFi publishes aggregated KPIs/dashboards (optional).
- 19 cars; heartbeat 100 ms; metrics evaluation 200 ms.

1) Edge architecture (MiNiFi C++)
- Sidecar MiNiFi C++ agent runs adjacent to the C++ backend process.
- Ingestion paths:
  - File tail: logs/multi_iface.jsonl produced by InterfaceManager (MVP and Modular).
  - Named pipe or local TCP: backend emits events to a local sink; MiNiFi listens.
  - In-process callback (optional): lightweight adapter writes events to a rotating file.
- Forwarding:
  - PublishKafka to a broker (preferred for scale) or InvokeHTTP to NiFi ingress.
  - Add site/car tags for fleet analytics (env, carId, host).

2) Data contracts (JSON payloads)
- metrics_tick
```json
{
  "type": "metrics_tick",
  "ts": 1712345678901,
  "carId": 7,
  "ifaceId": "wifi",
  "rttMs": 84.3,
  "lossPct": 0.02,
  "score": 0.31
}
```
- decision_eval
```json
{
  "type": "decision_eval",
  "ts": 1712345679955,
  "carId": 7,
  "active": "wifi",
  "best": "cell",
  "delta": 0.15,
  "reason": "wifi_score_worse_by_delta"
}
```
- interface_change
```json
{
  "type": "interface_change",
  "ts": 1712345680050,
  "carId": 7,
  "from": "wifi",
  "to": "cell",
  "reason": "threshold_breach_hysteresis_ok",
  "dwellMs": 1250
}
```

3) Backend hooks (minimal changes)
- InterfaceManager emits JSONL lines to logs/multi_iface.jsonl:
  - metrics_tick every 200 ms per endpoint.
  - decision_eval each evaluation cycle.
  - interface_change on switches with reason and dwell.
- Hot-reload endpoint (REST):
  - POST /api/policy/reload with JSON policy payload; returns {version, applied:true}.
- Optional status endpoint:
  - GET /api/policy → current weights, thresholds, guards, version.

4) MiNiFi C++ config (config.yml)
- TailFile + RouteOnAttribute + InvokeHTTP (or PublishKafka). Secure with TLS when possible.
```yaml
Flow Controller:
  name: multi-interface-edge
MiNiFi Config:
  Flow:
    Processors:
      - name: TailFile
        class: org.apache.nifi.minifi.processors.TailFile
        Properties:
          File to Tail: ./logs/multi_iface.jsonl
          Rolling Filename Pattern: .*\.jsonl
          Start at Beginning: true
        Scheduling Strategy: TIMER_DRIVEN
        Scheduling Period: 100 ms
      - name: RouteOnAttribute
        class: org.apache.nifi.processors.standard.RouteOnAttribute
        Properties:
          metrics_tick: ${json:$.type:equals('metrics_tick')}
          decision_eval: ${json:$.type:equals('decision_eval')}
          interface_change: ${json:$.type:equals('interface_change')}
      - name: InvokeHTTP
        class: org.apache.nifi.processors.standard.InvokeHTTP
        Properties:
          HTTP Method: POST
          Remote URL: https://nifi.local:8443/ingest
          Content-Type: application/json
          SSL Context Service: edge-ssl
        Scheduling Period: 0 ms
      # Alternatively use PublishKafkaRecord_2_0 for scale:
      - name: PublishKafka
        class: org.apache.nifi.processors.kafka.pubsub.PublishKafkaRecord_2_0
        Properties:
          Kafka Brokers: kafka:9092
          Topic: multi_iface_events
          Record Reader: json-tree-reader
          Record Writer: json-record-set-writer
    Connections:
      - name: tail->route
        source name: TailFile
        destination name: RouteOnAttribute
      - name: route->http
        source name: RouteOnAttribute
        destination name: InvokeHTTP
        Relationships: [ metrics_tick, decision_eval, interface_change ]
    Controller Services:
      - name: edge-ssl
        class: org.apache.nifi.ssl.StandardSSLContextService
        Properties:
          Keystore Filename: ./certs/edge-keystore.p12
          Keystore Password: changeit
          Keystore Type: PKCS12
          Truststore Filename: ./certs/edge-truststore.jks
          Truststore Password: changeit
      - name: json-tree-reader
        class: org.apache.nifi.json.JsonTreeReader
      - name: json-record-set-writer
        class: org.apache.nifi.json.JsonRecordSetWriter
```

5) NiFi flow (ingestion → analytics → config push)
- Ingestion
  - ListenHTTP /ingest or ConsumeKafka on multi_iface_events.
  - RouteOnAttribute by type; ConvertRecord with schema; add fleet tags (env, host).
- Aggregation
  - QueryRecord: compute per-car rolling averages and switch frequencies.
  - MergeRecord: windowed metrics per 5–10 s for dashboards.
- Analytics
  - ExecuteScript (Python/Groovy) or QueryRecord to identify unstable links and suggest updated weights/thresholds.
- Closed-loop config updates
  - GenerateFlowFile with policy JSON; InvokeHTTP POST → /api/policy/reload.
  - Record provenance of applied version; store to Registry for audit.

Example NiFi policy update payload
```json
{
  "version": "nifi-2024-01-15T12:00:00Z",
  "weights": { "latency": 0.75, "loss": 0.25 },
  "thresholds": { "rttMax": 220, "lossMax": 0.06, "switchDelta": 0.12 },
  "guards": { "minDwellMs": 1200, "cooldownMs": 3500 },
  "priorityBias": { "wifi": -0.03, "cell": 0.0 }
}
```

6) Security and reliability
- TLS on MiNiFi→NiFi HTTP/Kafka; rotate keys; pin NiFi certs.
- Backpressure: set queue sizes and retry policies in MiNiFi (InvokeHTTP retries with exponential backoff).
- Offline buffering: TailFile guarantees eventual delivery when NiFi is unavailable.
- Data minimization: only emit essential fields; redact PII if any.

7) Frontend alignment (optional)
- NiFi produces fleet KPIs via a lightweight REST:
  - GET /api/kpis → {avgSwitchFreq, avgRttWifi, avgRttCell, unstableCars:[...]}.
- React Native app can display fleet-level health in Settings or FleetScreen header.

8) Deployment plan
- Docker compose (edge + NiFi + Kafka optional):
  - miNiFi-cpp container bind-mounts ./logs and ./certs.
  - NiFi single-node with ListenHTTP or Kafka ingest; HTTPS enabled.
- Environments:
  - dev: localhost with InvokeHTTP over HTTP.
  - staging/prod: TLS, Kafka ingest, NiFi Registry backed templates.

9) Testing
- Edge functional
  - Generate synthetic metrics_tick/interface_change events; verify MiNiFi ingestion and NiFi receipt.
- Pipeline latency
  - Measure edge→NiFi end-to-end within ≤ 250 ms under normal load.
- Closed-loop
  - NiFi sends updated policy; backend applies and returns {applied:true, version}; observe change reflected in metrics within one cycle.
- Faults
  - NiFi down: MiNiFi queues and resumes; no data loss beyond configured window.
  - Large fleet burst: Kafka path absorbs spikes; NiFi backpressure respected.

Acceptance criteria
- ≥ 95% events delivered to NiFi with end-to-end latency ≤ 250 ms.
- Policy hot-reload succeeds; backend reports applied version; new decisions reflect updated config.
- Provenance recorded for ingest and policy updates; dashboards show per-car KPIs.

10) Deliverables
- MiNiFi C++ config.yml and certs instructions.
- Backend event emission (JSONL) and policy reload REST endpoint.
- NiFi flow definition (processors, controller services, templates).
- Test scripts, latency/throughput report, and a short runbook.

11) Future evolution
- Switch to Kafka-first ingestion for scale; add Schema Registry with Avro.
- Extend event set with jitter/throughput/queueDepth for predictive policies.
- ROS2 metrics integration: emit DDS latency for /vehicle/state and /cmd_vel.
- NiFi ML integration (Python) for adaptive thresholds per environment.

