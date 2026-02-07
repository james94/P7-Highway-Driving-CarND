# Full Stack Project Structure: React Native Frontend → MiNiFi C++ Edge Agent(s) → NiFi Backend

Context
- Aligns with QUESTION.md, SOLUTION_MODULAR_BACKEND.md, SOLUTION_MODULAR_FRONTEND.md, SOLUTION_MINIFI_NIFI_EVOL.md, SOLUTION_MINIFI_NIFI_EVOL_V2.md.
- Data planes: live per-car REST/WS from backend; fleet KPIs/policy via NiFi REST; MiNiFi forwards edge events and receives policy updates.

## Directory layout (c:\src)

c:\src\
- apps\
  - mobile\
    - FleetOperatorApp\
      - src\
        - api\            ← REST/WS client to backend; NiFi KPIs client
        - analytics\      ← NiFi KPIs/policy provider (see SOLUTION_MINIFI_NIFI_EVOL_FRONTEND.md)
        - state\          ← EventsProvider (WS + polling fallback)
        - screens\        ← Fleet, CarDetail, Dashboard, Policy
        - App.tsx
      - package.json
      - tsconfig.json
      - .env             ← BACKEND_HOST, NIFI_HOST
- backend\
  - connection-manager\
    - src\
      - InterfaceEndpoint.hpp/.cpp
      - InterfaceManager.hpp/.cpp
      - CarSession.hpp/.cpp
      - rest_ws_server.cpp   ← /api/connections, /ws/metrics, /api/policy/reload
      - logging.cpp          ← metrics_tick, decision_eval, interface_change (JSONL)
    - config\
      - policy.json          ← weights/thresholds/guards
    - CMakeLists.txt
    - README.md
- libs\
  - connectivity\
    - include\
      - InterfaceEndpoint.hpp
      - InterfaceManager.hpp
      - CarSession.hpp
    - src\
      - ...shared implementations reused by backend and MiNiFi processors...
    - CMakeLists.txt
- edge\
  - minifi-cpp\
    - processors\
      - EndpointMetricsProcessor.cpp  ← emits metrics_tick
      - PolicyDecisionProcessor.cpp   ← emits decision_eval/interface_change
      - SessionRouterProcessor.cpp    ← L5 continuity routing
      - TransportSenderProcessor.cpp  ← uWS sender
      - PolicyReloadProcessor.cpp     ← applies NiFi policy updates
    - config\
      - minifi-config.yml             ← TailFile/InvokeHTTP or Kafka (see SOLUTION_MINIFI_NIFI_EVOL.md)
      - certs\                        ← TLS assets
    - CMakeLists.txt
    - README.md
- nifi\
  - flows\
    - templates\
      - ingest_listenhttp.xml
      - ingest_kafka.xml
      - kpi_aggregation.xml
      - policy_closed_loop.xml
    - scripts\
      - provision_flow.sh
      - export_flow.sh
    - README.md
- unity\
  - command-server\
    - CSharp\
      - endpoints.cs           ← dual uWS endpoints per car; heartbeat payloads
      - cellular_status.cs     ← optional ROS2 mapping
- config\
  - env\
    - dev.env
    - staging.env
    - prod.env
  - ports.json                 ← wifiBase/cellBase, WS endpoints
- deploy\
  - docker-compose.yml         ← NiFi + Kafka (optional) + MiNiFi edge
  - k8s\                       ← optional manifests for NiFi/MiNiFi
  - runbook.md
- tests\
  - e2e\
    - rn_app_mock_backend.test.md
    - edge_ingest_latency.test.md
    - policy_reload_roundtrip.test.md
  - unit\
    - interface_manager_policy.test.cpp
    - session_router_switch.test.cpp

## Data contracts and APIs

Backend (REST/WS)
- GET /api/connections → [{carId, activeInterface, wifi:{rttMs,lossPct,up}, cell:{...}, score?}]
- GET /api/connections/{carId} → {status, events}
- POST /api/connections/{carId}/override {targetInterface:"wifi"|"cell"}
- WS /ws/metrics → {type:"metrics_tick"|"interface_change"|"decision_eval", payload:{...}}
- POST /api/policy/reload → {version, applied:true}

MiNiFi Edge events (JSONL)
- metrics_tick: {ts, carId, ifaceId, rttMs, lossPct, score}
- decision_eval: {ts, carId, active, best, delta, reason}
- interface_change: {ts, carId, from, to, reason, dwellMs}
- policy_change: {ts, version, weights, thresholds, guards}

NiFi REST (example)
- GET /api/kpis → {avgSwitchFreqPerHour, avgRttWifiMs, avgRttCellMs, unstableCars[], controlMttrMs}
- GET /api/policy → PolicyConfig
- POST /api/policy/proposals → Partial PolicyConfig

## Environment configuration

apps/mobile/FleetOperatorApp/.env
- BACKEND_HOST=http://localhost:8080
- NIFI_HOST=https://nifi.local:8443

backend/connection-manager/config/policy.json
- {weights:{latency:0.7,loss:0.3}, thresholds:{rttMax:250,lossMax:0.08,switchDelta:0.1}, guards:{minDwellMs:1000,cooldownMs:3000}}

edge/minifi-cpp/config/minifi-config.yml
- TailFile → InvokeHTTP or PublishKafka to NiFi; TLS via certs/

## Build and deployment

- libs/connectivity: cmake .. && make
- backend/connection-manager: cmake .. && make; run with policy.json and ports.json
- edge/minifi-cpp: build processors linked to libs/connectivity; start with minifi-config.yml
- nifi/flows: import templates; start NiFi; configure HTTPS/Kafka
- deploy/docker-compose.yml: bring up NiFi + Kafka + MiNiFi; bind-mount logs and certs

## Testing and acceptance

- E2E: RN shows live metrics via WS; KPIs via NiFi; per-car overrides reflected in backend decisions.
- Edge→NiFi latency ≤ 250 ms; ≥95% events delivered.
- Policy proposal via NiFi updates backend policy version within one cycle; UI reflects new version.
- Session continuity: ≤1 retransmit per switch; zero duplicates.

References
- See SOLUTION_MODULAR_BACKEND.md (modules/APIs), SOLUTION_MODULAR_FRONTEND.md (RN integration), SOLUTION_MINIFI_NIFI_EVOL.md/V2 (edge/flow), SOLUTION_MVP_BACKEND.md/SOLUTION_MVP_FRONTEND.md (baseline).
