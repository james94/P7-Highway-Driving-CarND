# Full Stack Project Structure: React Native Frontend ↔ MVP C++ Backend

Context
- Based on QUESTION.md and SOLUTION_MVP_BACKEND.md/SOLUTION_MVP_FRONTEND.md.
- MVP backend is monolithic (main.cpp) and logs metrics/events to JSONL; optional adapter exposes REST for the RN app.

## Directory layout (c:\src)

c:\src\
- apps\
  - mobile\
    - FleetOperatorApp\
      - src\
        - api\                ← REST client (optional adapter) + mock
        - screens\            ← Fleet, CarDetail
        - state\              ← simple polling state
        - types\              ← CarStatus, InterfaceMetrics, SwitchEvent
        - App.tsx
      - package.json
      - tsconfig.json
      - .env                 ← API_HOST (http://localhost:8080)
- backend\
  - mvp-connection-manager\
    - src\
      - main.cpp             ← uWS endpoints, heartbeat RTT/loss, simple selection, JSONL logs
      - CMakeLists.txt
      - README.md
- adapter\
  - mvp-rest\
    - server.js              ← Node/Express: reads logs/multi_iface_mvp.jsonl; serves /fleet, /cars/{id}, /cars/{id}/override
    - package.json
    - README.md
- unity\
  - command-server\
    - CSharp\
      - endpoints.cs         ← dual uWS endpoints per car + ping/pong echo
- logs\
  - multi_iface_mvp.jsonl    ← backend metrics/events output (tail by adapter)
- config\
  - ports.json               ← wifiBase/cellBase; adapter and RN reference this
- deploy\
  - docker-compose.yml       ← optional: adapter + backend wiring
  - run.sh                   ← start backend and adapter locally
- tests\
  - e2e\
    - rn_adapter_roundtrip.test.md   ← RN → adapter → logs snapshot
  - unit\
    - mvp_selection_rule.test.cpp    ← latency/loss thresholds

## Adapter REST (optional)

- GET /fleet → [{carId, activeInterface, wifi:{rttMs,lossPct,up,lastSeenTs}, cell:{...}}]
- GET /cars/{carId} → {status, events:[{ts,from,to,reason}]}
- POST /cars/{carId}/override { "targetInterface": "wifi"|"cell" } → 200 OK (noop in MVP)

## RN app data contracts

- InterfaceMetrics: { rttMs:number, lossPct:number, up:boolean, lastSeenTs:number }
- CarStatus: { carId:number, activeInterface:"wifi"|"cell", wifi:InterfaceMetrics, cell:InterfaceMetrics }
- SwitchEvent: { ts:number, carId:number, from:"wifi"|"cell", to:"wifi"|"cell", reason:string }

## Build and run

Backend (MVP)
- cmake .. && make
- ./mvp-connection-manager --ports ./config/ports.json
- Outputs logs/multi_iface_mvp.jsonl

Adapter
- cd adapter/mvp-rest && npm install && npm run start
- Serves REST at API_HOST (http://localhost:8080)

React Native
- cd apps/mobile/FleetOperatorApp
- npm install && npm run start
- Ensure .env API_HOST=http://localhost:8080

Unity
- Run scene with endpoints.cs exposing WiFi/Cell per car and heartbeat echo

## Testing and acceptance

- RN Fleet/CarDetail render live snapshots from adapter; polling every 2 s.
- Backend selection switches within ~200 ms on threshold breach; events logged.
- No duplicates; ≤1 retransmit during switch (observed via logs).
- Adapter reachable; RN overrides POST accepted (noop).