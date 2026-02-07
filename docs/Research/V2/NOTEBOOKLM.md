## NotebookLM Prompt for Presentation Slides

**Copy-paste this directly into NotebookLM's "Generate" → "Slide Deck" panel** (upload/paste the Phase 1-4 content first):

***

```
You are creating a **production-grade slide deck** for **Robot Network Software Engineer interview** - showcasing a **9-month roadmap** from Unity3D AI car simulation → 1000+ warehouse-ready humanoid fleet.

**Audience**: staff engineers + hiring panel  
**Purpose**: Prove you can deliver their **16 technical concepts** through concrete C++/NiFi/React Native implementation with OSI-aware reasoning  
**Tone**: "I've built the prototype. Here's production deployment."

## Slide Structure (18-22 slides exactly)

### **Phase 1 Slides (Slides 1-6)**
```
1. TITLE: "Robot Network: Sim→Production Roadmap" 
   - Unity3D 19-car fleet → 1000 humanoid warehouse ops
   - React Native + NiFi + MiNiFi C++ stack
   - 9 months to technical requirements complete

2. WHY THIS ARCHITECTURE? "Cellular-first, No SSH, Phone Ops"
   - L1 WiFi drops → L7 mission success
   - Unity3D validates ALL patterns before humanoid risk
   - Preserves NiFi/React Native → only physics change

3. PHASE 1: Core Connectivity (M1-2)
   - Features: Multi-Interface(1), Connection Mgmt(3), Cellular(9)
   - 19-car fleet: 1 main + 18 AI highway driving
   - End-to-end: React→NiFi→MiNiFi→Unity3D→MySQL

4. PHASE 1 Dataflow + OSI [Diagram]
   - React MQTT(L4-5)→NiFi REST(L7)→MiNiFi S2S(L4-7)→Unity uWebSockets(L4)
   - Flow arrow diagram with OSI layer callouts
   - "500ms command roundtrip, 99% telemetry delivery"

5. PHASE 1 Implementation [Code blocks]
   - React Native: mqtt-react-native → fleet/{car_id}/command
   - NiFi: InputPort→RouteOnAttribute→PutSite2Site
   - MiNiFi config.yml + Unity3D C# WebSocketSharp

6. PHASE 1 Success ✓
   - [ ] React "accelerate" → Unity car 65mph → MySQL logged
   - [ ] WiFi outage → 19 cars cellular failover <150ms
   - Green checkmarks + metrics (10k MySQL rows/hour)
```

### **Phase 2 Slides (Slides 7-9)**
```
7. PHASE 2: Reliability (M3-4) → 99.9% Uptime
   - Features: Failover(4), QoS(5), Monitoring(6), Debug(10)
   - NiFi backpressure + MiNiFi local buffering

8. PHASE 2 Reliability Stack [Diagram]
   - Unity→MiNiFi [local buffer]→NiFi RetryFlowFile(3x)→MySQL
   - React Native health matrix (green/yellow/red)
   - "Kill NiFi → 100% catch-up in 5min"

9. PHASE 2 Checklist ✓
   - [ ] NiFi outage → MiNiFi buffers 10k messages locally
   - [ ] React dashboard: 19/19 cars green + interface RSSI
```

### **Phase 3 Slides (Slides 10-12)**
```
10. PHASE 3: Scale (M5-6) → 100 Cars <200ms
    - Features: Orchestration(11), IoT Scale(12), ROS2(13), Reliability(14)
    - K8s NiFi cluster(3 nodes) + Kong API Gateway

11. PHASE 3 Architecture [K8s Diagram]
    - React→Kong(L7)→NiFi Node1/2/3 → 100 MiNiFi agents
    - ROS2 /fleet/config → NiFi → /vehicle/{uuid}/config_ack
    - Load balanced Site-to-Site cluster protocol

12. PHASE 3 Scale Test ✓
    - [ ] 100 MiNiFi Docker → NiFi balanced load (<10% skew)
    - [ ] kubectl kill Node2 → Node1+3 handle full traffic
```

### **Phase 4 Slides (Slides 13-16)**
```
13. PHASE 4: Production (M7-9) → Warehouse Ready
    - Features: Mobile(2), Lab/Prod(7), Phone Config(15), Optimization(16)
    - React Native App Store + cellular-first humanoids

14. PHASE 4 Production Stack [Final Architecture]
    - React Native mTLS→Kong→NiFi TLS/mTLS→Humanoid MiNiFi
    - Unity3D→RobotController (schema preserved)
    - MySQL Aurora + S3 (RL collision prediction)

15. HUMAN OID MIGRATION PATH
    - Message schema identical: {"pose","velocity","battery"}
    - ONLY edge physics change → NiFi/React stack preserved
    - Phone tap → "v2.1 motion" → 1000/1000 ack in 60s

16. PHASE 4 Production Checklist ✓
    - [ ] React Native App Store: 99.9% crash-free
    - [ ] 1000 humanoids: 99.99% uptime, cellular-first
```

### **Conclusion Slides (Slides 17-20)**
```
17. FULL 9-MONTH TIMELINE [Gantt Chart]
    - M1-2: 19 cars connected
    - M3-4: 99.9% reliable  
    - M5-6: 100 cars scaled
    - M7-9: 1000 humanoids warehouse-ready

18. ALIGNMENT
    - ✓ Cellular-first L1 resilience
    - ✓ React Native eliminates SSH forever
    - ✓ NiFi scales to 1000+ IoT fleet
    - ✓ Phone-based mission-critical ops

19. NEXT STEPS
    - Week 1: Unity3D 19-car MVP demo
    - Month 1: Phase 1 complete, prototype
    - Month 9: Warehouse pilot ready

20. THANK YOU / Q&A
    - "Phase 4 complete = warehouse-ready humanoid fleet network"
    - Contact info + LinkedIn
```

## Visual Guidelines
```
**MANDATORY Diagrams (8+ slides):**
- Dataflow arrows with OSI layers (L4,L5,L7 callouts)
- 4-layer stack: React→NiFi→MiNiFi→Unity3D/Humanoids
- K8s NiFi cluster (3 nodes + load balancer)
- Gantt timeline M1→M9
- Green checklist visuals with checkmarks

**Colors:** 
- Blue=Connectivity, Green=Reliability, Orange=Scale, Purple=Production
- OSI layers: L1-2(red), L3(yellow), L4(green), L5-7(blue)

**Code blocks:** Monospace, syntax highlighted (YAML for NiFi/MiNiFi, JS for React)

**Speaker Notes:** 1-2 sentences per slide maximum:
"This proves L7 policy survives L1 cellular drops - warehouse critical."
```

**Generate exactly 20 slides in this structure.** Make it **interview whiteboard-ready** - will see production thinking from day one.

```

***

This prompt creates a **20-slide masterpiece** that walks through your complete production roadmap, from Unity3D prototype to warehouse deployment, with perfect technical alignment to their 16 requirements. Every slide has concrete deliverables, OSI reasoning, and green-checklist validation. Export as PDF for your interview portfolio.
