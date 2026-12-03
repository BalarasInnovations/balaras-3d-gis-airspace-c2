# UAV Tracking & 3D GIS C2 Platform — Phase 1: Simulation POC

> **Reconciled, Machine-Actionable Implementation Plan**
> Incorporates the Phase 1 Blueprint with geospatial, real-time filtering, stateful alerting, and browser-readiness refinements.

---

## 1. Objective & Scope

Deliver a self-contained, single-repository Proof of Concept (POC) that demonstrates:
1. **Real-Time 3D Airspace Situational Awareness** on a dark-mode CesiumJS globe centered on Hyderabad (`17.4435° N, 78.3772° E`), running cleanly with OpenStreetMap imagery and no Cesium Ion token required.
2. **Dual Cooperative / Non-Cooperative Target Tracking** with a 6-state local-ENU 3D constant-velocity Kalman filter smoothing noisy radar measurements and estimating velocity vectors.
3. **Stateful 3D Geofence Incursion Detection** using Shapely (2D polygon + altitude ceiling/floor) with hysteresis, flashing UI banners, Web Audio alert chimes, and cooperative patrol corridor advisories.
4. **Zero-Hardware Simulation & PX4 SITL Readiness** via an async dual-mode bridge (`USE_PX4_SITL = False` by default, connecting to `udp://:14540` via `mavsdk` when enabled) pushing over the identical `POST /telemetry` contract.

---

## 2. Monorepo Directory Structure

```text
uav-gis-c2-poc/
├── IMPLEMENTATION_PLAN.md      # This specification & execution blueprint
├── README.md                   # Quickstart, API docs, and PX4 SITL / WSL2 guide
├── requirements.txt            # Core runtime dependencies (FastAPI, Shapely, NumPy, httpx)
├── requirements-px4.txt        # Optional PX4 SITL dependency (mavsdk)
├── backend/
│   ├── __init__.py
│   ├── models.py               # Pydantic v2 schemas for telemetry, tracks, geofences, alerts, WS events
│   ├── kalman.py               # Per-track 6-state ENU 3D constant-velocity Kalman filter
│   ├── geofence.py             # Stateful Shapely 2D/3D geofence & corridor evaluation engine
│   └── app.py                  # FastAPI REST + WebSocket hub + static frontend host + track aging
├── frontend/
│   └── index.html              # Dark-mode CesiumJS 3D tactical display + alert/telemetry sidebar
├── simulator/
│   ├── __init__.py
│   └── sim_bridge.py           # Async dual-mode Synthetic + PX4 SITL MAVLink bridge
└── tests/
    └── test_backend.py         # Automated unit & integration verification suite
```

---

## 3. Architectural Refinements Over Baseline Draft

| Area | Refinement Implemented | Rationale |
| :--- | :--- | :--- |
| **Kalman Coordinate Frame** | WGS84 `(lat, lon, alt)` -> local **ENU (meters)** anchored at `(17.4435, 78.3772)` -> 6-state `[e, n, u, ve, vn, vu]` filter with variable `dt` -> WGS84 | Eliminates ~10⁵ degree-vs-meter scaling mismatch; produces true m/s velocity vectors and accurate covariance tuning. |
| **Altitude Datum** | Standardize `alt_m` as **meters AGL** relative to local operational ground datum (`0m` on flat OSM ellipsoid); PX4 SITL reads `relative_altitude_m` | Prevents Hyderabad's ~520m AMSL elevation from breaking the `300m AGL` ceiling or floating tracks 500m above the globe. |
| **Stateful Geofence Alerts** | Per-`(track_id, geofence_id)` state machine (`ENTERED` -> `ACTIVE` -> `EXITED`) with boundary hysteresis | Prevents 2–5 Hz alert & audio chime spam and suppresses radar-jitter edge flapping. |
| **CesiumJS Smoothness & Zero Errors** | Client-side 60 FPS velocity/position interpolation, explicit `OpenStreetMapImageryProvider` + `EllipsoidTerrainProvider` (Ion disabled), served via FastAPI | Ensures smooth marker motion at 2–5 Hz input rates and zero console/CORS/401 errors. |
| **Audio Autoplay Compliance** | Web Audio synthesized chime behind an explicit sidebar **Audio On/Off** toggle (auto-unlocks on click) | Avoids browser autoplay exceptions while providing audible intrusion alerts. |
| **Async Simulator & Optional MAVSDK** | `httpx.AsyncClient` instead of blocking `requests`; lazy `mavsdk` import when `USE_PX4_SITL = True` | Keeps `asyncio` loop non-blocking and avoids heavy native MAVSDK binary issues in zero-hardware mode. |
| **WebSocket Snapshot & Track TTL** | Immediate `SNAPSHOT` frame on `/ws` connect; stale flagging at 8s and pruning at 30s | Late-joining browsers hydrate immediately; vanished tracks do not linger indefinitely. |
| **Demo Controls & Raw-vs-Kalman** | Sidebar controls (`Trigger Intruder`, `Pause/Resume`, `Reset Trails`, `Raw Radar Overlay`, camera presets) | Lets stakeholders inspect Kalman smoothing visually and trigger incursions on demand. |

---

## 4. Data Contracts

### 4.1 Telemetry Ingestion (`POST /telemetry`)

```json
{
  "track_id": "UNID-RADAR-99",
  "track_type": "NON_COOPERATIVE",
  "sensor_source": "RADAR_SIM",
  "lat": 17.443500,
  "lon": 78.377200,
  "alt_m": 85.0,
  "speed_mps": 18.0,
  "heading_deg": 45.0,
  "timestamp": "2026-12-03T07:45:00Z"
}
```

- `track_type`: `"COOPERATIVE"` | `"NON_COOPERATIVE"`
- `alt_m`: Altitude in meters AGL relative to the local operational datum.

### 4.2 REST Endpoints

- `GET /` — Serves `frontend/index.html` (no CORS or `file://` issues).
- `GET /health` — Service health, active track count, connected WebSocket clients.
- `POST /telemetry` — Ingests raw telemetry, runs Kalman smoother + geofence engine, updates ring buffers (last 50 positions), broadcasts over `/ws`.
- `GET /geofences` — Returns GeoJSON `FeatureCollection` of active 3D airspace zones (`RESTRICTED` polygon centered at `17.4435, 78.3772`, ceiling `300m AGL`, plus `AUTHORIZED_CORRIDOR` outer ring).
- `GET /tracks` — Current active track states and breadcrumbs.
- `GET /alerts` — Currently active intrusions, alert history, and cooperative advisories.
- `GET /sim/control` & `POST /sim/control` — Shared simulation control state (`paused`, `intruder_trigger_nonce`, `reset_nonce`) polled by `sim_bridge.py` and triggered from the UI.

### 4.3 WebSocket Protocol (`WS /ws`)

All server-to-client messages share an envelope: `{"type": "<EVENT_TYPE>", "data": { ... }}`.

- `SNAPSHOT`: Full initial state (`tracks`, `geofences`, `active_alerts`, `alert_history`, `advisories`, `sim_control`).
- `TRACK_UPDATE`: Single updated `TrackState` containing both `raw` and `filtered` coordinates, estimated 3D velocity, last 50 breadcrumbs, and geofence status.
- `INTRUSION_ALERT`: Emitted once when a `NON_COOPERATIVE` track transitions into a `RESTRICTED` zone (`status: "ENTERED"`).
- `INTRUSION_UPDATE`: Periodic dwell-time/position refresh while inside (`status: "ACTIVE"`).
- `INTRUSION_CLEARED`: Emitted when an intruder exits the restricted zone (`status: "EXITED"`).
- `ADVISORY_LOG`: Cooperative corridor monitoring events (entry, departure, proximity advisory).
- `TRACK_REMOVED`: Emitted when a track ages past TTL.
- `SIM_CONTROL`: Broadcast when demo control state changes (pause/resume/reset).

---

## 5. Visual Encoding Rules

| Attribute | Cooperative Track (Friendly UAV) | Non-Cooperative Track (Intruder) |
| :--- | :--- | :--- |
| **Source Protocol** | MAVLink (PX4 SITL / Open Hardware) or Remote ID | Simulated Radar / RF DF / Acoustic |
| **`track_type`** | `COOPERATIVE` | `NON_COOPERATIVE` |
| **CesiumJS Symbology** | Cyan/Blue directional aircraft icon + solid cyan 3D trail | Pulsing Red tactical target marker + dashed red 3D trail (+ optional raw radar dots) |
| **Geofence Behavior** | Authorized flight corridor monitoring (`ADVISORY_LOG`) | Immediate `INTRUSION_ALERT` flashing banner + optional Web Audio chime |

---

## 6. Verification & Definition of Done (POC Exit Criteria)

1. **Automated Tests (`pytest`)**: Verify ENU Kalman noise reduction & velocity estimation, stateful geofence `ENTERED`/`ACTIVE`/`EXITED` transitions + altitude ceiling check, REST endpoints, and WebSocket snapshot/alert delivery.
2. **Live 3D Visualization**: Browser renders the dark-mode 3D globe centered on Hyderabad (`17.4435° N, 78.3772° E`) with **zero console errors**, translucent red 3D restricted volume, and smooth 60 FPS interpolated motion from 2–5 Hz updates.
3. **Target Differentiation**: Friendly cyan UAV and pulsing red intruder are visually and programmatically distinct, with live telemetry in the sidebar.
4. **Geofence Breach Detection**: Intruder crossing the restricted polygon immediately triggers the flashing `INTRUSION_ALERT` banner with track ID, timestamp, and coordinates, and clears cleanly upon exit.
5. **PX4 SITL Readiness**: `USE_PX4_SITL = True` cleanly switches cooperative track acquisition to `udp://:14540` via `mavsdk` without modifying backend or frontend code.
