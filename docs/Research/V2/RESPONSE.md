## Phase 1: Core Connectivity (Months 1-2)

### 1. Features Delivered
- **Multi-Interface Network Management**: C++ `MultiSocketManager` handles WiFi/cellular socket switching, ROS2 `/vehicle/{uuid}/interface` topics  
- **Intelligent Connection Management**: Policy engine selects optimal link (RSRP > -105dBm → WiFi, else cellular), <100ms failover  
- **Cellular Technologies**: Simulated 4G/5G link layers in Unity3D, React Native `/api/link_status` dashboard  
**Concrete Deliverables**: 19-car fleet (1 main + 18 AI) with multi-link connectivity matrix  

### 2. Dataflow + OSI
```
React Native MQTT-over-WebSocket(L4-5,TLS) 
→ NiFi REST API(L7) / Input Port(L5) 
→ MiNiFi Site-to-Site(L4-7,HTTP) 
→ MiNiFi C++ uWebSockets(L4,TCP) 
→ Unity3D C# WebSocketClient(L4-7)
← Telemetry back (GPS, velocity, battery)
→ NiFi JDBC(L4-7) → MySQL(fleet_state)
```

### 3. Implementation
```
**React Native**: mqtt-react-native + react-native-charts-wrapper
- Topic: fleet/{car_id}/command → JSON: {"action":"accelerate","target_speed":65}
- Subscribe: fleet/{car_id}/telemetry → real-time charts

**NiFi Flow**:
InputPort[react-native] → RouteOnAttribute[car_id] → PutSite2Site[edge-agent] 
ListenSite2Site[edge-agent] → PutDatabaseRecord[MySQL:fleet_telemetry]

**MiNiFi config.yml**:
flow:
  - ListenHTTP:port=8081
  - ExecuteProcess:./uWebSocketBridge --unity-endpoint=ws://localhost:9090
  - SiteToSiteReporting: nifi://central-nifi:10443

**Unity3D C#**:
WebSocketSharp client → uWebSockets server bridge → CarController.Move()
```

### 4. Success Criteria
- 19-car fleet operational (1 main + 18 AI cars highway driving)  
- Command roundtrip: React Native → Unity3D <500ms (95th percentile)  
- Telemetry delivery: 99% success rate to MySQL  
- Multi-interface switching: WiFi→cellular <150ms, no car disconnects  

### 5. Phase Checklist
- [ ] React Native sends "accelerate", Unity main car reaches 65mph, MySQL logs command  
- [ ] Toggle simulated WiFi outage → all 19 cars switch to cellular, no telemetry loss  
- [ ] NiFi UI shows 19 active flowfiles/sec, Input/Output ports healthy  
- [ ] MySQL query: `SELECT COUNT(*) FROM fleet_telemetry WHERE timestamp > NOW()-1h` → >10k rows  

***

## Phase 2: Reliability & Observability (Months 3-4)

### 1. Features Delivered
- **Automatic Failover/QoS**: NiFi backpressure + MiNiFi local buffering, ROS2 QoS `Reliable` profiles  
- **Traffic Routing/Bandwidth Management**: NiFi Prioritizers + bandwidth limits per car_id  
- **Network Monitoring/Diagnostics**: React Native health matrix + NiFi provenance UI  
- **Network Debugging Tools**: MiNiFi C2 heartbeat + packet capture integration  
**Concrete Deliverables**: 99.9% uptime across simulated network partitions  

### 2. Dataflow + OSI
```
React Native → NiFi Health Endpoint(L7,HTTPS)
↑ Health heartbeats every 5s (L5 session continuity)

Main dataflow with reliability:
Unity3D → MiNiFi uWebSockets(L4) [local buffer if NiFi down]
→ MiNiFi Site2Site(L4-7) [NiFi backpressure → queue]
→ NiFi RetryFlowFile(3x) → PutDatabaseRecord[MySQL]
→ NiFi PublishKafka[Prometheus metrics]
```

### 3. Implementation
```
**NiFi Reliability Flow**:
GenerateFlowFile[heartbeat] → UpdateAttribute[car_id] → RouteOnAttribute
↓
ListenSite2Site → ValidateJsonSchema → RetryFlowFile[3,max 1h] 
→ PutDatabaseRecord[MySQL] + PublishKafka[metrics]

**React Native Health Dashboard**:
useInterval(5s) → fetch('/api/health') → {
  "fleet_status": {
    "car_001": { "nifi_connected": true, "unity_ping": 42ms, "link": "cellular" }
  }
}

**MiNiFi C2 Heartbeat**:
c2:
  operation: heartbeat
  content: { "agent_id": "car_001", "interfaces": ["wifi_rssi:-72", "cellular_rsrp:-98"] }
```

### 4. Success Criteria
- NiFi backpressure handles 2x traffic spike without flowfile drops  
- React Native shows real-time health for all 19 cars (green/yellow/red)  
- Simulated NiFi outage → MiNiFi buffers 10k telemetry messages locally  
- MySQL catch-up after outage: 100% delivery within 5 minutes  

### 5. Phase Checklist
- [ ] Kill NiFi → MiNiFi buffers locally → Restart NiFi → 100% catch-up  
- [ ] React Native dashboard: 19/19 cars green, click car_001 → see interface metrics  
- [ ] NiFi provenance shows "fleet/car_001/telemetry" lineage from Unity → MySQL  
- [ ] `SELECT COUNT(*) FROM fleet_telemetry WHERE delivery_delay > 300s` → 0 rows  

***

## Phase 3: Fleet Scale & Orchestration (Months 5-6)

### 1. Features Delivered
- **Network Orchestration**: K8s NiFi cluster (3 nodes) + API Gateway (Kong)  
- **IoT/Fleet Scale**: 100 MiNiFi agents → clustered NiFi via Site-to-Site  
- **ROS2 Communication**: ROS2 `/fleet/config` → NiFi → `/vehicle/{uuid}/config_ack`  
- **Connection Reliability**: Horizontal scaling + auto-scaling policies  
**Concrete Deliverables**: 100-car fleet with <200ms E2E latency  

### 2. Dataflow + OSI
```
Scale Architecture:
React Native → Kong API Gateway(L7) → NiFi Cluster(L7 Load Balanced)
↓
NiFi Node1: Process 34 cars, Node2: 33 cars, Node3: 33 cars
↓ Site-to-Site Cluster Protocol(L4-7)
100 MiNiFi → NiFi Load Balancer → MySQL Cluster
```

### 3. Implementation
```
**Kubernetes NiFi Cluster**:
apiVersion: nifi.apache.org/v1alpha1
kind: NiFiCluster
spec:
  nodes: 3
  nodeSelector: {disk: ssd}
---
Kong Gateway:
routes:
- name: react-native
  paths: ["/api/health", "/api/command"]
  upstream: {service: nifi-cluster:8080}

**ROS2 Integration**:
ROS2 Topic: /fleet/config → Python Bridge → NiFi REST API
ROS2 DDS QoS: Reliable, KeepLast(10), L4-7 transport

**NiFi Fleet Routing**:
RouteOnAttribute: ${car_id:substring(0,2)} → partition_a/b/c
MergeContent[byte_count=1MB] → Compress → PutDatabaseRecord
```

### 4. Success Criteria
- 100 MiNiFi agents → NiFi cluster: balanced load (<10% skew)  
- API Gateway handles 1000 req/s from React Native  
- E2E latency p95: <200ms across 100 cars  
- NiFi cluster survives 1-node failure (no data loss)  

### 5. Phase Checklist
- [ ] Deploy 100 MiNiFi Docker containers → NiFi shows 100 healthy connections  
- [ ] `kubectl scale nifi --replicas=3` → traffic automatically load balanced  
- [ ] React Native sends fleet command → all 100 cars ack within 5s  
- [ ] Kill NiFi Node2 → Node1+3 handle full load, no dropped flowfiles  

***

## Phase 4: Production Deployment (Months 7-9)

### 1. Features Delivered
- **Mobile Platforms**: React Native App Store deployment, biometric auth  
- **Lab/Production**: Secure NiFi cluster (TLS/mTLS/RBAC), cellular-first humanoids  
- **Phone App Config**: OTA config push eliminates SSH forever  
- **Fleet Optimization/Adversarial**: RL collision prediction from telemetry  
**Concrete Deliverables**: Warehouse-ready humanoid fleet operations  

### 2. Dataflow + OSI
```
Production Dataflow:
React Native (App Store) → mTLS → Kong Gateway → NiFi Cluster
↓
Humanoid MiNiFi C++ [cellular-first, WiFi opportunistic]
↔ Robot Controller [replaces Unity3D physics]
↓ Site-to-Site + Local Buffer(1GB)
→ MySQL Aurora + S3 (cold telemetry → RL training)
```

### 3. Implementation
```
**Production React Native**:
- Biometric auth → JWT → mTLS to Kong
- Fleet view: 1000 humanoids, heatmaps, collision risk
- OTA config: tap → "v2.1 motion primitives" → 1000 acks

**Secure NiFi Cluster**:
nifi.properties:
  security.needClientAuth=true
  keystore=/path/keystore.jks
RBAC: operator → read provenance, admin → modify flows

**Humanoid Migration**:
Unity3D CarController → RobotController
Message schema unchanged: {"telemetry": {"pose", "velocity", "battery"}}
Only edge physics change, NiFi/React Native stack preserved
```

### 4. Success Criteria
- React Native App Store: 99.9% crash-free sessions  
- 1000 humanoids: 99.99% daily uptime, cellular-first  
- OTA config: 1000/1000 humanoids apply v2.1 within 60s  
- Collision prediction accuracy: 85% from NiFi telemetry streams  

### 5. Phase Checklist
- [ ] React Native passes App Store review, operators use biometric → fleet view  
- [ ] NiFi cluster audit: TLS/mTLS enforced, RBAC working  
- [ ] Humanoid boots cellular-first → NiFi telemetry flow healthy  
- [ ] Phone tap → "Deploy v2.1 motion" → 1000/1000 ack  

***

**Phase 4 complete = warehouse-ready humanoid fleet network**
