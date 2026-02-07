# Phase 1: Core Connectivity (Months 1 - 2)

## Part 3) 9. Cellular Technologies

### Definition (with OSI context): 

Humanoids robots MUST use cellular as primary connectivity because customer warehouses lack WiFi infrastructure and have no Ethernet drops – LTE/5G becomes the only viable option for production deployments. The cellular stack maps across OSI layers:
● L1/L2: LTE/5G PHY/MAC (NR bands, carrier aggregation, RSRP/RSRQ measurements, tower handovers)
● L3: IP continuity during cell handoffs, NAT traversal through carrier gateways
● L4/L5: UDP/TCP over cellular (higher base RTT 50-100 ms, 1-5% PLR, session continuity during handovers)
● L7: Application adaptation (throttle HD video to 480p, prioritize /cmd_vel control when RSRP drops below -105dBm)

### Unity3D and C++ Mapping:

Unity simulates cellular L1 - L3 through highway zones representing cell tower coverage – RSRP -100dBm = 100ms RTT + 5% loss, RSRP -90dBm = 50ms RTT + 1% loss. C++ backend subscribes to ROS2 /cellular_status topic (RSRP, handover events, SINR) alongside /vehicle_state, triggering CellularPolicyEngine at L7 to adapt path planning (conservative speeds, increased following distance) when signal drops trigger “poor coverage mode.” React Native dashboard displays per-car “Signal: 2 bars, RSRP: -112dBm, RTT: 127ms, Policy: Video throttled, Control prioritized.”

### MVP → Modular → MiNiFi/NiFi Evolution:

MVP (monolithic C++): Zone → latency mapping in main.cpp where Unity position determines “signal strength” scalar → artificial RTT/PLR injection.

Modular C++: RadioProfile class implements RSRP → RTT/PLR curves (-110dBm = 150 ms/8% loss); CellularPolicyEngine at L7 triggers conservative planning when RSRP < -105dBm. ROS2 /cellular_status fully integrated.

MiNiFi/NiFi: Cellular coverage analytics – MiNiFi tags all metrics with RSRP values; NiFi generates heatmaps correlating “Zone 3 RSRP -108dBm → 23% trajectory failures” for warehouse pre-deployment analysis.

### Development Steps (Ordered, OSI-aware):

1. L1/L2 simulation: Unity zones → RSRP values (-120dBm to -80dBm) → realistic latency/loss curves based on 4G/6G signal propagation models.

2. L3/L4 cellular realism: 50 - 150ms base RTT, 1-5% PLR, simulated tower handovers every 30-60s, IP continuity modeling.

3. L7 adaptation: Path planner enters “poor coverage mode” (50% max speed, 2x following distance) when RSRP < -105dBm.

4. ROS2 cellular topics: Publish /cellular_status (RSRP, SINR, handover events); adjust /cmd_vel QoS dynamically based on signal quality.

5. React Native cellular dashboard: RSRP signal bars, coverage heatmaps, per-car policy status, manual override (force video throttle)

6. MiNiFi cellular tagging: All metrics timestamped with RSRP values for signal → performance correlation analysis.

7. NiFi coverage analytics: “Zone 3 RSRP -105dBm → 23% planning failures, 18% handover drops” – warehouse pre-deployment insights.

### Interview Talking Points:

● “Cellular technologies: Unity zones simulates L1/L2 RSRP (-100dBm = 100ms RTT +5% loss); C++ RadioProfile maps signal → L4 metrics; CellularPolicyEngine triggers L7 conservative planning when RSRP drops –exactly a warehouse cellular reality.”
● “ROS2 /cellular_status topic drives dynamic QoS: poor RSRP → /cmd_vel reliable, /camera best-effort; React Native shows ‘Car 7: 2 bars, video throttled’ – production cellular adaptation for humanoid fleets.”
● “MiNiFi/NiFi cellular analytics: RSRP-tagged metrics reveal ‘Zone 3 -105dBm → 23% trajectory failures’; NiFi heatmaps predict warehouse dead zones before humanoid deployment – L1 physics → L7 mission impact.”
● “Customer sites have no WiFi/Ethernet – humanoids MUST run cellular-first; this simulation proves L7 path planner adaptation (50% speed limit on RSRP < -105dBm) maintains safety when L1/L2 cellular degrades.”
