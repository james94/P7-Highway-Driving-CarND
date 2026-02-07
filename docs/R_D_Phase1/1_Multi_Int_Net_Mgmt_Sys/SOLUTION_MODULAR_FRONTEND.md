# Phase 1 - P1 Modular Solution: React Native Frontend

Goals
- Consume backend REST + WebSocket APIs to visualize multi-interface status per car.
- Show real-time metrics, interface changes, and event timelines; issue operator overrides.
- Maintain transport-agnostic UI ready for ROS2 endpoints; align with InterfaceManager and CarSession.

Assumptions
- Backend exposes:
  - REST: GET /api/connections, GET /api/connections/{carId}, POST /api/connections/{carId}/override
  - WebSocket: /ws/metrics streaming metrics_tick and interface_change
- See SOLUTION_MODULAR_BACKEND.md for API details. See SOLUTION_MVP_FRONTEND.md for MVP references.

1) Data models (TypeScript)
```ts
export type InterfaceMetrics = {
  rttMs: number;
  lossPct: number;
  up: boolean;
  lastSeenTs: number;
  score?: number; // optional from InterfaceManager
};

export type CarStatus = {
  carId: number;
  activeInterface: "wifi" | "cell";
  wifi: InterfaceMetrics;
  cell: InterfaceMetrics;
};

export type SwitchEvent = {
  ts: number;
  carId: number;
  from: "wifi" | "cell";
  to: "wifi" | "cell";
  reason: string;
  dwellMs?: number;
};

export type MetricsTick = {
  ts: number;
  carId: number;
  ifaceId: "wifi" | "cell";
  rttMs: number;
  lossPct: number;
  score?: number;
};

export type DecisionEval = {
  ts: number;
  carId: number;
  active: "wifi" | "cell";
  best: "wifi" | "cell";
  delta: number;
  reason: string;
};
```

2) API client (REST + WebSocket)
```ts
// api/client.ts
const HOST = process.env.API_HOST ?? "http://localhost:8080";

export async function fetchFleet(): Promise<CarStatus[]> {
  const res = await fetch(`${HOST}/api/connections`, { cache: "no-store" });
  if (!res.ok) throw new Error(`HTTP ${res.status}`);
  return (await res.json()) as CarStatus[];
}

export async function fetchCarDetail(carId: number): Promise<{ status: CarStatus; events: SwitchEvent[] }> {
  const res = await fetch(`${HOST}/api/connections/${carId}`, { cache: "no-store" });
  if (!res.ok) throw new Error(`HTTP ${res.status}`);
  return (await res.json()) as { status: CarStatus; events: SwitchEvent[] };
}

export async function postOverride(carId: number, target: "wifi" | "cell"): Promise<boolean> {
  const res = await fetch(`${HOST}/api/connections/${carId}/override`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ targetInterface: target }),
  });
  return res.ok;
}

// WebSocket: live metrics/events
export function connectMetricsWS(onMessage: (msg: any) => void, onError: (e: any) => void) {
  const wsUrl = HOST.replace("http", "ws") + "/ws/metrics";
  const ws = new WebSocket(wsUrl);
  ws.onmessage = (ev) => {
    try {
      const msg = JSON.parse(ev.data);
      onMessage(msg);
    } catch (e) {
      onError(e);
    }
  };
  ws.onerror = onError;
  return ws;
}
```

3) EventsProvider (global state with WS + polling fallback)
```tsx
// state/EventsProvider.tsx
import React, { createContext, useContext, useEffect, useRef, useState } from "react";
import { CarStatus, SwitchEvent, MetricsTick, DecisionEval } from "../api/types";
import { connectMetricsWS, fetchFleet } from "../api/client";

type FleetState = {
  fleet: CarStatus[];
  events: Record<number, SwitchEvent[]>;
  lastUpdatedTs: number;
  connected: boolean;
  refresh: () => Promise<void>;
  overrideIntent: (carId: number, target: "wifi" | "cell") => Promise<void>;
};

const Ctx = createContext<FleetState | null>(null);
export const useFleet = () => {
  const ctx = useContext(Ctx);
  if (!ctx) throw new Error("EventsProvider missing");
  return ctx;
};

export function EventsProvider({ children }: { children: React.ReactNode }) {
  const [fleet, setFleet] = useState<CarStatus[]>([]);
  const [events, setEvents] = useState<Record<number, SwitchEvent[]>>({});
  const [connected, setConnected] = useState(false);
  const [lastUpdatedTs, setLastUpdatedTs] = useState<number>(0);
  const wsRef = useRef<WebSocket | null>(null);

  const refresh = async () => {
    try {
      const f = await fetchFleet();
      setFleet(f);
      setLastUpdatedTs(Date.now());
    } catch {
      // silent; UI can show stale badge
    }
  };

  useEffect(() => {
    let pollId: any;
    const ws = connectMetricsWS(
      (msg) => {
        setConnected(true);
        if (msg.type === "metrics_tick") {
          const m = msg.payload as MetricsTick;
          setFleet((prev) =>
            prev.map((c) =>
              c.carId === m.carId
                ? {
                    ...c,
                    [m.ifaceId]: { rttMs: m.rttMs, lossPct: m.lossPct, up: true, lastSeenTs: m.ts, score: m.score },
                  }
                : c
            )
          );
        } else if (msg.type === "interface_change") {
          const ev = msg.payload as SwitchEvent;
          setFleet((prev) => prev.map((c) => (c.carId === ev.carId ? { ...c, activeInterface: ev.to } : c)));
          setEvents((prev) => ({
            ...prev,
            [ev.carId]: [ev, ...(prev[ev.carId] ?? [])].slice(0, 100),
          }));
        } else if (msg.type === "decision_eval") {
          const d = msg.payload as DecisionEval;
          // Optional: surface decision eval in UI, or attach to events
        }
        setLastUpdatedTs(Date.now());
      },
      () => {
        setConnected(false);
      }
    );
    wsRef.current = ws;

    // Polling fallback
    pollId = setInterval(() => {
      if (!connected) refresh();
    }, 2000);

    return () => {
      if (wsRef.current) wsRef.current.close();
      clearInterval(pollId);
    };
  }, []);

  const overrideIntent = async (carId: number, target: "wifi" | "cell") => {
    // Optimistic UI: update activeInterface, backend enforces policy/hysteresis
    setFleet((prev) => prev.map((c) => (c.carId === carId ? { ...c, activeInterface: target } : c)));
    // Real request handled by screen (to show success/failure); kept here for convenience as well
  };

  return (
    <Ctx.Provider value={{ fleet, events, connected, lastUpdatedTs, refresh, overrideIntent }}>
      {children}
    </Ctx.Provider>
  );
}
```

4) Screens (Fleet, Car Detail, Settings)
```tsx
// screens/FleetScreen.tsx
import React from "react";
import { View, Text, FlatList, TouchableOpacity } from "react-native";
import { useFleet } from "../state/EventsProvider";

export default function FleetScreen({ navigation }: any) {
  const { fleet, connected, lastUpdatedTs } = useFleet();

  const Item = ({ item }: any) => {
    const active = item.activeInterface;
    const metrics = item[active];
    return (
      <TouchableOpacity onPress={() => navigation.navigate("CarDetail", { carId: item.carId })}>
        <View style={{ padding: 12, borderBottomWidth: 1, borderColor: "#eee", flexDirection: "row", justifyContent: "space-between" }}>
          <Text>Car {item.carId}</Text>
          <Text>{active.toUpperCase()}</Text>
          <Text>RTT {Math.round(metrics?.rttMs ?? 0)} ms</Text>
          <Text>Loss {((metrics?.lossPct ?? 0) * 100).toFixed(1)}%</Text>
        </View>
      </TouchableOpacity>
    );
  };

  return (
    <View style={{ flex: 1 }}>
      <View style={{ padding: 8, backgroundColor: connected ? "#dff0d8" : "#f2dede" }}>
        <Text>{connected ? "Live (WS)" : "Polling fallback"} · Updated {new Date(lastUpdatedTs).toLocaleTimeString()}</Text>
      </View>
      <FlatList data={fleet} keyExtractor={(x) => String(x.carId)} renderItem={Item} />
    </View>
  );
}
```

```tsx
// screens/CarDetailScreen.tsx
import React, { useEffect, useState } from "react";
import { View, Text, Button, ScrollView, Alert } from "react-native";
import { useFleet } from "../state/EventsProvider";
import { fetchCarDetail, postOverride } from "../api/client";

export default function CarDetailScreen({ route }: any) {
  const { carId } = route.params;
  const { events, overrideIntent } = useFleet();
  const [detail, setDetail] = useState<any>(null);

  const load = async () => {
    try {
      const d = await fetchCarDetail(carId);
      setDetail(d);
    } catch {
      // ignore
    }
  };
  useEffect(() => {
    load();
    const id = setInterval(load, 3000);
    return () => clearInterval(id);
  }, [carId]);

  if (!detail) return <Text>Loading...</Text>;
  const { status } = detail;
  const evts = events[carId] ?? [];

  const onOverride = async (target: "wifi" | "cell") => {
    overrideIntent(carId, target);
    const ok = await postOverride(carId, target);
    Alert.alert(ok ? "Override sent" : "Override failed");
  };

  return (
    <ScrollView style={{ padding: 12 }}>
      <Text style={{ fontWeight: "bold" }}>Car {status.carId}</Text>
      <View style={{ marginTop: 8 }}>
        <Text>Active: {status.activeInterface}</Text>
        <Text>WiFi RTT: {Math.round(status.wifi.rttMs)} ms · Loss: {(status.wifi.lossPct * 100).toFixed(1)}%</Text>
        <Text>Cell RTT: {Math.round(status.cell.rttMs)} ms · Loss: {(status.cell.lossPct * 100).toFixed(1)}%</Text>
      </View>

      <View style={{ flexDirection: "row", gap: 8, marginTop: 12 }}>
        <Button title="Force WiFi" onPress={() => onOverride("wifi")} />
        <Button title="Force Cellular" onPress={() => onOverride("cell")} />
      </View>

      <View style={{ marginTop: 16 }}>
        <Text style={{ fontWeight: "bold" }}>Recent Events</Text>
        {evts.slice(0, 30).map((e, i) => (
          <Text key={i}>
            {new Date(e.ts).toLocaleTimeString()} {e.from} → {e.to} ({e.reason})
          </Text>
        ))}
      </View>
    </ScrollView>
  );
}
```

```tsx
// screens/SettingsScreen.tsx
import React, { useState } from "react";
import { View, Text, TextInput } from "react-native";

export default function SettingsScreen() {
  const [host, setHost] = useState(process.env.API_HOST ?? "http://localhost:8080");
  return (
    <View style={{ padding: 12 }}>
      <Text style={{ fontWeight: "bold" }}>Backend Host</Text>
      <TextInput value={host} onChangeText={setHost} style={{ borderWidth: 1, borderColor: "#ccc", padding: 8, marginTop: 8 }} />
      <Text style={{ marginTop: 12 }}>
        Update API_HOST via env for production. Future: visualize policy weights/thresholds from backend config.
      </Text>
    </View>
  );
}
```

```tsx
// App.tsx
import React from "react";
import { NavigationContainer } from "@react-navigation/native";
import { createNativeStackNavigator } from "@react-navigation/native-stack";
import { EventsProvider } from "./state/EventsProvider";
import FleetScreen from "./screens/FleetScreen";
import CarDetailScreen from "./screens/CarDetailScreen";
import SettingsScreen from "./screens/SettingsScreen";

const Stack = createNativeStackNavigator();
export default function App() {
  return (
    <EventsProvider>
      <NavigationContainer>
        <Stack.Navigator initialRouteName="Fleet">
          <Stack.Screen name="Fleet" component={FleetScreen} />
          <Stack.Screen name="CarDetail" component={CarDetailScreen} />
          <Stack.Screen name="Settings" component={SettingsScreen} />
        </Stack.Navigator>
      </NavigationContainer>
    </EventsProvider>
  );
}
```

5) UI behavior
- FleetScreen shows live status with WS indicator; falls back to polling when WS disconnected.
- CarDetailScreen displays per-interface metrics and recent events; override buttons call backend and update UI optimistically.
- SettingsScreen allows basic host configuration; future: show policy weights/thresholds.

6) Testing
- WS connectivity: simulate disconnect, ensure polling fallback updates fleet within 2s.
- Override flow: POST success/failure surfaces via alert; UI remains consistent.
- Event timeline: ensure interface_change events append and cap per-car history at 100 items.
- Performance: verify smooth updates at 100–200 ms event cadence without UI jank.

7) Acceptance
- Live metrics and interface changes visible across fleet and detail views.
- Overrides reachable via POST and reflected in UI; backend enforces policy/hysteresis (no flapping).
- Works with REST-only environments via polling fallback.
- No crashes on WS reconnects; event history maintained.

8) Future alignment (ROS2/NiFi)
- Add topic-level views (e.g., /vehicle/state, /cmd_vel) mapped to transports when ROS2 enabled.
- Subscribe to NiFi policy updates; visualize thresholds and weights; allow operator review.
- Replace polling fallback with exponential backoff and reconnection jitter for production stability.
