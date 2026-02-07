# Phase 1 - P1 MiNiFi/NiFi Evolution: React Native Frontend

Goals
- Combine live edge telemetry (Backend REST/WS) with fleet analytics and policy (NiFi REST).
- Visualize per-car metrics and switches; show fleet KPIs, coverage, and policy versions.
- Submit operator overrides and policy proposals to support closed-loop updates.

Assumptions
- Backend (see SOLUTION_MODULAR_BACKEND.md):
  - REST: GET /api/connections, GET /api/connections/{carId}, POST /api/connections/{carId}/override
  - WS: /ws/metrics → metrics_tick, interface_change, decision_eval
- NiFi (see SOLUTION_MINIFI_NIFI_EVOL.md, V2):
  - REST (example): 
    - GET /api/kpis → fleet KPIs
    - GET /api/policy → current policy/version
    - POST /api/policy/proposals → proposed weights/thresholds
    - GET /api/coverage → zone stats (optional)
- MiNiFi forwards edge events to NiFi; app never talks to MiNiFi directly.

1) Data planes and configuration
- BACKEND_HOST = http://localhost:8080 (live telemetry + overrides)
- NIFI_HOST = https://nifi.local:8443 (KPIs + policy)
- The app reads both; if NiFi unavailable, surfaces “analytics offline” while staying live via Backend WS.

2) Data models (TypeScript)
```ts
// analytics/types.ts
export type FleetKPIs = {
  ts: number;
  avgSwitchFreqPerHour: number;
  avgRttWifiMs: number;
  avgRttCellMs: number;
  unstableCars: number[]; // carIds
  controlMttrMs?: number;
};

export type PolicyConfig = {
  version: string;
  weights: { latency: number; loss: number };
  thresholds: { rttMax: number; lossMax: number; switchDelta: number };
  guards: { minDwellMs: number; cooldownMs: number };
  priorityBias: { wifi: number; cell: number };
};

export type CoverageCell = { zoneId: string; rsrpDbm: number; rttMs: number; lossPct: number };
export type CoverageReport = { ts: number; cells: CoverageCell[] };
```

3) API clients (Backend + NiFi)
```ts
// analytics/client.ts
const BACKEND_HOST = process.env.BACKEND_HOST ?? "http://localhost:8080";
const NIFI_HOST = process.env.NIFI_HOST ?? "https://nifi.local:8443";

export async function fetchKPIs(): Promise<FleetKPIs> {
  const res = await fetch(`${NIFI_HOST}/api/kpis`, { cache: "no-store" });
  if (!res.ok) throw new Error(`NiFi KPIs HTTP ${res.status}`);
  return (await res.json()) as FleetKPIs;
}

export async function fetchPolicy(): Promise<PolicyConfig> {
  const res = await fetch(`${NIFI_HOST}/api/policy`, { cache: "no-store" });
  if (!res.ok) throw new Error(`NiFi Policy HTTP ${res.status}`);
  return (await res.json()) as PolicyConfig;
}

export async function postPolicyProposal(body: Partial<PolicyConfig>): Promise<boolean> {
  const res = await fetch(`${NIFI_HOST}/api/policy/proposals`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  return res.ok;
}

// Reuse Modular Frontend backend client for fleet connections and overrides
// GET /api/connections, GET /api/connections/{id}, POST /api/connections/{id}/override
```

4) Global AnalyticsProvider
```tsx
// analytics/AnalyticsProvider.tsx
import React, { createContext, useContext, useEffect, useState } from "react";
import { fetchKPIs, fetchPolicy } from "./client";
import type { FleetKPIs, PolicyConfig } from "./types";

type AnalyticsState = {
  kpis: FleetKPIs | null;
  policy: PolicyConfig | null;
  nifiOnline: boolean;
  refresh: () => Promise<void>;
};

const Ctx = createContext<AnalyticsState | null>(null);
export const useAnalytics = () => {
  const ctx = useContext(Ctx);
  if (!ctx) throw new Error("AnalyticsProvider missing");
  return ctx;
};

export function AnalyticsProvider({ children }: { children: React.ReactNode }) {
  const [kpis, setKpis] = useState<FleetKPIs | null>(null);
  const [policy, setPolicy] = useState<PolicyConfig | null>(null);
  const [nifiOnline, setNifiOnline] = useState<boolean>(false);

  const refresh = async () => {
    try {
      const [k, p] = await Promise.all([fetchKPIs(), fetchPolicy()]);
      setKpis(k); setPolicy(p); setNifiOnline(true);
    } catch {
      setNifiOnline(false);
    }
  };

  useEffect(() => {
    refresh();
    const id = setInterval(refresh, 5000);
    return () => clearInterval(id);
  }, []);

  return <Ctx.Provider value={{ kpis, policy, nifiOnline, refresh }}>{children}</Ctx.Provider>;
}
```

5) Screens
- DashboardScreen (NiFi KPIs + live status banner)
- PolicyScreen (NiFi policy view + proposal submit)
- Integrate with existing FleetScreen/CarDetailScreen (see SOLUTION_MODULAR_FRONTEND.md)

```tsx
// screens/DashboardScreen.tsx
import React from "react";
import { View, Text, Button } from "react-native";
import { useAnalytics } from "../analytics/AnalyticsProvider";

export default function DashboardScreen({ navigation }: any) {
  const { kpis, policy, nifiOnline } = useAnalytics();

  return (
    <View style={{ padding: 12 }}>
      <View style={{ padding: 8, backgroundColor: nifiOnline ? "#dff0d8" : "#f2dede" }}>
        <Text>{nifiOnline ? "NiFi Online" : "NiFi Offline"}</Text>
      </View>
      <Text style={{ fontWeight: "bold", marginTop: 12 }}>Fleet KPIs</Text>
      <Text>Avg Switches/hr: {kpis?.avgSwitchFreqPerHour ?? "-"}</Text>
      <Text>Avg WiFi RTT: {kpis?.avgRttWifiMs ?? "-"} ms</Text>
      <Text>Avg Cell RTT: {kpis?.avgRttCellMs ?? "-"} ms</Text>
      <Text>Unstable Cars: {kpis?.unstableCars?.join(", ") ?? "-"}</Text>
      {!!kpis?.controlMttrMs && <Text>Control MTTR: {kpis.controlMttrMs} ms</Text>}

      <Text style={{ fontWeight: "bold", marginTop: 12 }}>Policy</Text>
      <Text>Version: {policy?.version ?? "-"}</Text>
      <Text>Weights: latency={policy?.weights.latency ?? "-"} loss={policy?.weights.loss ?? "-"}</Text>
      <Text>RTT Max: {policy?.thresholds.rttMax ?? "-"} ms · Loss Max: {policy?.thresholds.lossMax ?? "-"}</Text>
      <Button title="View Policy" onPress={() => navigation.navigate("Policy")} />
      <Button title="View Fleet" onPress={() => navigation.navigate("Fleet")} />
    </View>
  );
}
```

```tsx
// screens/PolicyScreen.tsx
import React, { useState } from "react";
import { View, Text, TextInput, Button, Alert } from "react-native";
import { useAnalytics } from "../analytics/AnalyticsProvider";
import { postPolicyProposal } from "../analytics/client";

export default function PolicyScreen() {
  const { policy } = useAnalytics();
  const [latW, setLatW] = useState(String(policy?.weights.latency ?? 0.7));
  const [lossW, setLossW] = useState(String(policy?.weights.loss ?? 0.3));
  const [rttMax, setRttMax] = useState(String(policy?.thresholds.rttMax ?? 250));
  const [lossMax, setLossMax] = useState(String(policy?.thresholds.lossMax ?? 0.08));
  const [delta, setDelta] = useState(String(policy?.thresholds.switchDelta ?? 0.1));

  const submit = async () => {
    const ok = await postPolicyProposal({
      weights: { latency: Number(latW), loss: Number(lossW) },
      thresholds: { rttMax: Number(rttMax), lossMax: Number(lossMax), switchDelta: Number(delta) },
    } as any);
    Alert.alert(ok ? "Policy proposal submitted" : "Submission failed");
  };

  return (
    <View style={{ padding: 12 }}>
      <Text style={{ fontWeight: "bold" }}>Propose Policy Update</Text>
      <Text>Weights</Text>
      <TextInput value={latW} onChangeText={setLatW} keyboardType="numeric" style={{ borderWidth: 1, marginVertical: 4 }} />
      <TextInput value={lossW} onChangeText={setLossW} keyboardType="numeric" style={{ borderWidth: 1, marginVertical: 4 }} />
      <Text>Thresholds</Text>
      <TextInput value={rttMax} onChangeText={setRttMax} keyboardType="numeric" style={{ borderWidth: 1, marginVertical: 4 }} />
      <TextInput value={lossMax} onChangeText={setLossMax} keyboardType="numeric" style={{ borderWidth: 1, marginVertical: 4 }} />
      <Text>Switch Delta</Text>
      <TextInput value={delta} onChangeText={setDelta} keyboardType="numeric" style={{ borderWidth: 1, marginVertical: 4 }} />
      <Button title="Submit Proposal" onPress={submit} />
      <Text style={{ marginTop: 8 }}>
        Note: NiFi reviews proposals and pushes approved configs to backend (hot-reload), as described in SOLUTION_MINIFI_NIFI_EVOL_V2.md.
      </Text>
    </View>
  );
}
```

```tsx
// App.tsx (augment existing app wiring)
import React from "react";
import { NavigationContainer } from "@react-navigation/native";
import { createNativeStackNavigator } from "@react-navigation/native-stack";
import { AnalyticsProvider } from "./analytics/AnalyticsProvider";
// ...existing code...
import DashboardScreen from "./screens/DashboardScreen";
import PolicyScreen from "./screens/PolicyScreen";
// ...existing code...

const Stack = createNativeStackNavigator();
export default function App() {
  return (
    <AnalyticsProvider>
      {/* ...existing code... EventsProvider, NavigationContainer, Screens ... */}
      {/* Add routes: */}
      // ...existing code...
      // <Stack.Screen name="Dashboard" component={DashboardScreen} />
      // <Stack.Screen name="Policy" component={PolicyScreen} />
      // ...existing code...
    </AnalyticsProvider>
  );
}
```

6) UI behavior
- Dashboard shows NiFi Online/Offline, fleet KPIs, current policy; links to Policy and Fleet.
- Policy screen submits proposals; NiFi validates and pushes approved policy to backend (hot-reload).
- Fleet/Car Detail remain live via Backend WS; KPIs refresh every 5 s.

7) Overrides vs. Policy
- Per-car override:
  - POST BACKEND /api/connections/{carId}/override {targetInterface} (immediate L7 override; see SOLUTION_MODULAR_FRONTEND.md).
- Fleet policy proposal:
  - POST NiFi /api/policy/proposals with partial PolicyConfig; NiFi may auto-approve or route for review, then POSTs backend /api/policy/reload (see SOLUTION_MINIFI_NIFI_EVOL.md).

8) Security and deployment
- Use tokens/TLS for NiFi endpoints; store secrets via RN secure storage or runtime injection.
- CORS/reverse-proxy in front of NiFi for mobile access.
- ENV:
  - BACKEND_HOST, NIFI_HOST
- Build flavors for dev/staging/prod with distinct hosts.

9) Testing
- WS fallback: if WS disconnects, Fleet stays updated via REST in ≤2 s.
- NiFi offline: Dashboard shows offline; app still functional for fleet.
- Policy proposal round-trip: submit → NiFi flow logs receipt; backend policy version increments on approval.
- Performance: UI remains smooth at 100–200 ms WS cadence; KPIs polling 5 s has no jank.

10) Acceptance
- Live fleet views plus NiFi KPIs visible and consistent.
- Overrides work per-car; proposals reach NiFi and are acknowledged.
- Policy version change reflected in Dashboard within one refresh cycle.
- App handles NiFi/Backend outages gracefully.

References
- QUESTION.md: OSI-aware requirements and L7/L5 goals for multi-interface management.
- SOLUTION_MINIFI_NIFI_EVOL_V2.md: Hybrid/Full processor migration and closed-loop policy updates.
- SOLUTION_MODULAR_BACKEND.md: REST/WS contracts and event types.
- SOLUTION_MODULAR_FRONTEND.md: EventsProvider, Fleet/Detail screens integration.