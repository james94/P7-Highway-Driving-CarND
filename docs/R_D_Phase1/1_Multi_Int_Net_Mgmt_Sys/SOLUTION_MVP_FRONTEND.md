# Phase 1 - P1 MVP Solution: React Native Frontend

Goal
- Visualize per-car multi-interface status (WiFi vs Cellular), L3/L4 metrics (RTT/loss), and switching events.
- Provide a simple operator override (force Cellular/WiFi) compatible with MVP backend limitations.
- Keep transport-agnostic and ready for future REST/WebSocket APIs from the backend.

Assumptions
- Backend MVP writes metrics/switch events to logs/multi_iface_mvp.jsonl (see SOLUTION_MVP_BACKEND.md).
- Optional lightweight adapter exposes:
  - GET http://localhost:8080/fleet (summary snapshot)
  - GET http://localhost:8080/cars/{carId} (detail + history)
  - POST http://localhost:8080/cars/{carId}/override { targetInterface: "wifi"|"cell" } (noop/file-based for MVP)
- If adapter not available, app uses mock data generator for dev.

1) Screens and Flows
- FleetScreen:
  - Grid/list of 19 cars with badges: Active Interface, RTT, Loss, Up/Down state.
  - Pull-to-refresh every 2s (configurable).
- CarDetailScreen:
  - Metrics cards for WiFi/Cell (RTT, Loss, Last Seen).
  - Event timeline (interface_change, endpoint_up/down).
  - Override controls: Force WiFi/Cellular (MVP: writes intent to adapter or local store).
- SettingsScreen (optional):
  - Poll interval, threshold display, backend host config (http://localhost:8080).

2) Data Model (TypeScript)
```ts
export type InterfaceMetrics = {
  rttMs: number;
  lossPct: number;
  up: boolean;
  lastSeenTs: number;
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
};
export type CarDetail = {
  status: CarStatus;
  events: SwitchEvent[];
};
```

3) API Client (poll + fallback to mock)
```ts
// api/client.ts
const HOST = process.env.API_HOST ?? "http://localhost:8080";

export async function fetchFleet(): Promise<CarStatus[]> {
  try {
    const res = await fetch(`${HOST}/fleet`, { cache: "no-store" });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return (await res.json()) as CarStatus[];
  } catch {
    return mockFleet(); // dev fallback
  }
}

export async function fetchCarDetail(carId: number): Promise<CarDetail> {
  try {
    const res = await fetch(`${HOST}/cars/${carId}`, { cache: "no-store" });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return (await res.json()) as CarDetail;
  } catch {
    return mockCarDetail(carId); // dev fallback
  }
}

export async function postOverride(carId: number, target: "wifi" | "cell"): Promise<boolean> {
  try {
    const res = await fetch(`${HOST}/cars/${carId}/override`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ targetInterface: target }),
    });
    return res.ok;
  } catch {
    return true; // noop success in dev
  }
}
```

4) UI Components (simplified)
```tsx
// screens/FleetScreen.tsx
import React, { useEffect, useState } from "react";
import { View, Text, FlatList, RefreshControl, TouchableOpacity } from "react-native";
import { fetchFleet, CarStatus } from "../api/client";

export default function FleetScreen({ navigation }: any) {
  const [fleet, setFleet] = useState<CarStatus[]>([]);
  const [refreshing, setRefreshing] = useState(false);

  const load = async () => {
    setRefreshing(true);
    const data = await fetchFleet();
    setFleet(data);
    setRefreshing(false);
  };

  useEffect(() => {
    load();
    const id = setInterval(load, 2000);
    return () => clearInterval(id);
  }, []);

  const Item = ({ item }: { item: CarStatus }) => (
    <TouchableOpacity onPress={() => navigation.navigate("CarDetail", { carId: item.carId })}>
      <View style={{ padding: 12, borderBottomWidth: 1, borderColor: "#eee", flexDirection: "row", justifyContent: "space-between" }}>
        <Text>Car {item.carId}</Text>
        <Text>{item.activeInterface.toUpperCase()}</Text>
        <Text>RTT {Math.round(item[item.activeInterface].rttMs)} ms</Text>
        <Text>Loss {(item[item.activeInterface].lossPct * 100).toFixed(1)}%</Text>
      </View>
    </TouchableOpacity>
  );

  return (
    <FlatList
      data={fleet}
      keyExtractor={(x) => String(x.carId)}
      renderItem={Item}
      refreshControl={<RefreshControl refreshing={refreshing} onRefresh={load} />}
    />
  );
}
```

```tsx
// screens/CarDetailScreen.tsx
import React, { useEffect, useState } from "react";
import { View, Text, Button, ScrollView } from "react-native";
import { fetchCarDetail, postOverride, CarDetail } from "../api/client";

export default function CarDetailScreen({ route }: any) {
  const { carId } = route.params;
  const [detail, setDetail] = useState<CarDetail | null>(null);

  const load = async () => setDetail(await fetchCarDetail(carId));
  useEffect(() => {
    load();
    const id = setInterval(load, 2000);
    return () => clearInterval(id);
  }, [carId]);

  if (!detail) return <Text>Loading...</Text>;
  const { status, events } = detail;

  return (
    <ScrollView style={{ padding: 12 }}>
      <Text style={{ fontWeight: "bold" }}>Car {status.carId}</Text>
      <View style={{ marginTop: 8 }}>
        <Text>Active: {status.activeInterface}</Text>
        <Text>WiFi RTT: {Math.round(status.wifi.rttMs)} ms, Loss: {(status.wifi.lossPct * 100).toFixed(1)}%</Text>
        <Text>Cell RTT: {Math.round(status.cell.rttMs)} ms, Loss: {(status.cell.lossPct * 100).toFixed(1)}%</Text>
      </View>

      <View style={{ flexDirection: "row", gap: 8, marginTop: 12 }}>
        <Button title="Force WiFi" onPress={() => postOverride(carId, "wifi")} />
        <Button title="Force Cellular" onPress={() => postOverride(carId, "cell")} />
      </View>

      <View style={{ marginTop: 16 }}>
        <Text style={{ fontWeight: "bold" }}>Switch Events</Text>
        {events.slice(0, 20).map((e, i) => (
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
// App.tsx
import React from "react";
import { NavigationContainer } from "@react-navigation/native";
import { createNativeStackNavigator } from "@react-navigation/native-stack";
import FleetScreen from "./screens/FleetScreen";
import CarDetailScreen from "./screens/CarDetailScreen";

const Stack = createNativeStackNavigator();
export default function App() {
  return (
    <NavigationContainer>
      <Stack.Navigator initialRouteName="Fleet">
        <Stack.Screen name="Fleet" component={FleetScreen} />
        <Stack.Screen name="CarDetail" component={CarDetailScreen} />
      </Stack.Navigator>
    </NavigationContainer>
  );
}
```

5) Adapter (dev-only, out of scope to implement here)
- Reads logs/multi_iface_mvp.jsonl and serves snapshots via /fleet and /cars/{id}.
- Writes overrides to a simple file or named pipe for backend to consume later.
- Replace with real backend REST/WebSocket in Modular phase.

6) Testing
- Mock data: ensure FleetScreen renders 19 cars; activeInterface matches lowest latency when WiFi below thresholds (per MVP).
- Override buttons: verify POST fired; reflect intent in UI (optimistically) until backend supports actual switching.
- Polling stability: no UI jank at 2s refresh; proper cleanup on navigation.

7) Acceptance criteria
- Fleet overview shows correct active interface and live metrics per car.
- Car detail displays WiFi/Cell metrics and recent switch events.
- Override intents are accepted and logged by adapter (or mocked).
- Works without backend by using mock generator; seamlessly uses adapter when present.

8) Deliverables
- React Native app (TypeScript) with Fleet and CarDetail screens.
- API client with adapter/mocks.
- Basic navigation and styling; no heavy dependencies.
- README with adapter instructions and ENV config (API_HOST).

9) Future (Modular refactor alignment)
- Swap poll to WebSocket for metrics_tick and interface_change events.
- Add NiFi-driven configs visualization; show thresholds/weights.
- Implement real overrides via backend L7 API (InterfaceManager policy changes).
