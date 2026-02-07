# Full Stack Project Structure: React Native Frontend ↔ Modular C++ Backend

Context
- Aligns with QUESTION.md, SOLUTION_MODULAR_BACKEND.md, SOLUTION_MODULAR_FRONTEND.md, SOLUTION_MVP_BACKEND.md/SOLUTION_MVP_FRONTEND.md, and PROMPT.md.
- Scope: React Native app talks to modular C++ backend via REST and WebSocket. MiNiFi/NiFi is out-of-scope here.

## Directory layout (c:\src)

c:\src\
- apps\
  - mobile\
    - FleetOperatorApp\
      - src\
        - api\            ← REST/WS client (connections, car detail, overrides)
        - state\          ← EventsProvider (WS + polling fallback)
        - screens\        ← Fleet, CarDetail, Settings
        - types\          ← CarStatus, InterfaceMetrics, SwitchEvent
        - App.tsx
      - package.json
      - tsconfig.json
      - .env             ← API_HOST (http://localhost:8080)
- backend\
  - connection-manager\
    - src\
      - InterfaceEndpoint.hpp/.cpp   ← L3/L4: uWS socket + RTT/loss collection
      - InterfaceManager.hpp/.cpp    ← L7 policy + L5 coordination (scoring/hysteresis)
      - CarSession.hpp/.cpp          ← L5 continuity (buffer, seq, retransmit ≤1)
      - rest_ws_server.cpp           ← REST /api/connections, WS /ws/metrics, overrides
      - config_loader.cpp            ← JSON/YAML policy loader (weights/thresholds/guards)
      - logging.cpp                  ← metrics_tick, decision_eval, interface_change
    - config\
      - policy.json                  ← weights, thresholds, dwell/cooldown, priorityBias
      - ports.json                   ← wifiBase, cellBase, ws bind host/port
    - CMakeLists.txt
    - README.md
- libs\
  - connectivity\
    - include\                       ← shared headers (InterfaceEndpoint/Manager/Session)
    - src\                           ← shared implementations used by backend executable
    - CMakeLists.txt
- unity\
  - command-server\
    - CSharp\
      - endpoints.cs                 ← dual uWS endpoints per car + heartbeat ping/pong
      - cellular_status.cs           ← optional ROS2 mapping
- config\
  - env\
    - dev.env                        ← API_HOST, backend bind, ports
    - staging.env
    - prod.env
- deploy\
  - docker-compose.yml               ← optional: backend + unity server networking
  - run.sh                           ← start backend with config paths
  - runbook.md
- tests\
  - unit\
    - interface_manager_policy.test.cpp   ← score/threshold/delta logic
    - car_session_switch.test.cpp         ← continuity, retransmit cap, de-dupe
  - e2e\
    - rn_app_backend_ws.test.md           ← WS live metrics + polling fallback
    - overrides_roundtrip.test.md         ← POST override → backend → UI update

## Backend APIs (for RN app)

REST
- GET /api/connections → [{carId, activeInterface, wifi:{rttMs,lossPct,up,lastSeenTs,score?}, cell:{...}}]
- GET /api/connections/{carId} → {status, events:[{ts,from,to,reason,dwellMs?}]}
- POST /api/connections/{carId}/override { "targetInterface": "wifi"|"cell" }

WebSocket
- /ws/metrics → JSON messages:
  - {type:"metrics_tick", payload:{ts,carId,ifaceId,rttMs,lossPct,score?}}
  - {type:"interface_change", payload:{ts,carId,from,to,reason,dwellMs?}}
  - {type:"decision_eval", payload:{ts,carId,active,best,delta,reason}}

## RN app data contracts (TypeScript)

- InterfaceMetrics: { rttMs:number, lossPct:number, up:boolean, lastSeenTs:number, score?:number }
- CarStatus: { carId:number, activeInterface:"wifi"|"cell", wifi:InterfaceMetrics, cell:InterfaceMetrics }
- SwitchEvent: { ts:number, carId:number, from:"wifi"|"cell", to:"wifi"|"cell", reason:string, dwellMs?:number }

## Environment configuration

apps/mobile/FleetOperatorApp/.env
- API_HOST=http://localhost:8080

backend/connection-manager/config/policy.json (example)
- { "weights": {"latency":0.7,"loss":0.3}, "thresholds": {"rttMax":250,"lossMax":0.08,"switchDelta":0.1}, "guards": {"minDwellMs":1000,"cooldownMs":3000}, "priorityBias": {"wifi":-0.05,"cell":0.0} }

config/ports.json (example)
- { "wifiBase": 4600, "cellBase": 4700, "bindHost": "0.0.0.0", "restPort": 8080, "wsPath": "/ws/metrics" }

## Build and run (minimal)

Backend
- cmake .. && make
- ./connection-manager --policy ./config/policy.json --ports ./config/ports.json

Unity (dual endpoints)
- Run scene with updated endpoints.cs (WiFi/Cell per car, heartbeat ping/pong)

React Native
- cd apps/mobile/FleetOperatorApp
- npm install && npm run start
- Ensure API_HOST points to backend REST base

## Testing and acceptance

- Unit (backend): scoring/hysteresis guards; CarSession continuity with ≤1 retransmit; zero duplicates by seq.
- E2E (frontend ↔ backend): WS live updates at 100–200 ms cadence; REST fallback ≤ 2 s; override POST reflected in backend and UI.
- Acceptance:
  - Switch decision < 200 ms after breach.
  - Stable under 19 cars; CPU < 30%.
  - All transitions logged; RN app shows active interface and recent events.

References
- SOLUTION_MODULAR_BACKEND.md: module boundaries and APIs.
- SOLUTION_MODULAR_FRONTEND.md: RN EventsProvider and REST/WS client.
- SOLUTION_MVP_BACKEND.md/SOLUTION_MVP_FRONTEND.md: baseline behavior and payloads.
- PROMPT.md (Multi-Interface): OSI-aware responsibilities and development steps.