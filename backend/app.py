"""FastAPI REST & WebSocket C2 hub for UAV Tracking & 3D GIS Platform (Phase 1 POC)."""

from __future__ import annotations

import asyncio
import os
from collections import deque
from contextlib import asynccontextmanager, suppress
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.encoders import jsonable_encoder
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from backend.geofence import GeofenceEngine
from backend.kalman import KalmanTrackerRegistry
from backend.models import (
    AdvisoryEvent,
    GeoPoint,
    IntrusionAlert,
    SimControlState,
    SimControlUpdate,
    TelemetryAck,
    TelemetryIn,
    TrackState,
)

PROJECT_ROOT = Path(__file__).resolve().parent.parent
FRONTEND_DIR = PROJECT_ROOT / "frontend"
FRONTEND_INDEX = FRONTEND_DIR / "index.html"
FRONTEND_ASSETS = FRONTEND_DIR / "assets"

BREADCRUMB_MAXLEN = 50
ALERT_HISTORY_MAXLEN = 100
ADVISORY_HISTORY_MAXLEN = 100
STALE_AFTER_SEC = 8.0
EXPIRE_AFTER_SEC = 30.0


class ConnectionManager:
    """Manages active WebSocket clients and broadcasts JSON envelopes."""

    def __init__(self) -> None:
        self._clients: set[WebSocket] = set()

    @property
    def count(self) -> int:
        return len(self._clients)

    async def connect(self, websocket: WebSocket) -> None:
        await websocket.accept()
        self._clients.add(websocket)

    def disconnect(self, websocket: WebSocket) -> None:
        self._clients.discard(websocket)

    async def send_event(self, websocket: WebSocket, event_type: str, data: Any) -> None:
        payload = jsonable_encoder({"type": event_type, "data": data})
        await websocket.send_json(payload)

    async def broadcast(self, event_type: str, data: Any) -> None:
        if not self._clients:
            return
        payload = jsonable_encoder({"type": event_type, "data": data})
        dead: list[WebSocket] = []
        for ws in list(self._clients):
            try:
                await ws.send_json(payload)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self._clients.discard(ws)


class C2StateStore:
    """In-memory live state store for tracks, trails, alerts, and simulation controls."""

    def __init__(self) -> None:
        self.kalman = KalmanTrackerRegistry()
        self.geofence = GeofenceEngine()
        self.tracks: dict[str, TrackState] = {}
        self.filtered_trails: dict[str, deque[GeoPoint]] = {}
        self.raw_trails: dict[str, deque[GeoPoint]] = {}
        self.alert_history: deque[IntrusionAlert] = deque(maxlen=ALERT_HISTORY_MAXLEN)
        self.advisories: deque[AdvisoryEvent] = deque(maxlen=ADVISORY_HISTORY_MAXLEN)
        self.sim_control = SimControlState()

    def build_snapshot(self) -> dict[str, Any]:
        return {
            "tracks": [t.model_dump() for t in self.tracks.values()],
            "geofences": self.geofence.to_geojson(),
            "active_alerts": [a.model_dump() for a in self.geofence.get_active_alerts()],
            "alert_history": [a.model_dump() for a in self.alert_history],
            "advisories": [e.model_dump() for e in self.advisories],
            "sim_control": self.sim_control.model_dump(),
        }

    def reset_tracking(self) -> None:
        self.kalman.reset()
        self.geofence.reset()
        self.tracks.clear()
        self.filtered_trails.clear()
        self.raw_trails.clear()
        self.alert_history.clear()
        self.advisories.clear()


store = C2StateStore()
ws_manager = ConnectionManager()


async def _track_aging_loop() -> None:
    """Marks tracks stale after STALE_AFTER_SEC and prunes after EXPIRE_AFTER_SEC."""
    while True:
        await asyncio.sleep(2.0)
        now = datetime.now(timezone.utc)
        to_remove: list[str] = []

        for track_id, track in list(store.tracks.items()):
            age = (now - track.last_seen).total_seconds()
            if age >= EXPIRE_AFTER_SEC:
                to_remove.append(track_id)
            elif age >= STALE_AFTER_SEC and not track.stale:
                updated = track.model_copy(update={"stale": True})
                store.tracks[track_id] = updated
                await ws_manager.broadcast("TRACK_UPDATE", updated)

        for track_id in to_remove:
            store.tracks.pop(track_id, None)
            store.filtered_trails.pop(track_id, None)
            store.raw_trails.pop(track_id, None)
            store.kalman.remove(track_id)
            cleared = store.geofence.clear_track(track_id)
            for alert in cleared:
                store.alert_history.appendleft(alert)
                await ws_manager.broadcast("INTRUSION_CLEARED", alert)
            await ws_manager.broadcast("TRACK_REMOVED", {"track_id": track_id})


async def _embedded_simulator_loop() -> None:
    """Optional in-process synthetic simulator for single-container cloud deploys (AUTO_START_SIM=true)."""
    from simulator.sim_bridge import SyntheticScenario

    scenario = SyntheticScenario()
    last_trigger = 0
    while True:
        rate_hz = max(0.5, min(store.sim_control.rate_hz, 10.0))
        dt = 1.0 / rate_hz
        scenario.radar_noise_m = store.sim_control.radar_noise_m
        if store.sim_control.intruder_trigger_nonce > last_trigger:
            last_trigger = store.sim_control.intruder_trigger_nonce
            scenario.trigger_intruder_now()

        if not store.sim_control.paused:
            for payload in (scenario.step_cooperative(dt), scenario.step_intruder(dt)):
                await ingest_telemetry(TelemetryIn(**payload))
        await asyncio.sleep(dt)


@asynccontextmanager
async def lifespan(_app: FastAPI):
    aging_task = asyncio.create_task(_track_aging_loop())
    sim_task: asyncio.Task | None = None
    if os.getenv("AUTO_START_SIM", "false").lower() in ("1", "true", "yes"):
        sim_rate = float(os.getenv("SIM_RATE_HZ", "2.5"))
        store.sim_control.rate_hz = sim_rate
        sim_task = asyncio.create_task(_embedded_simulator_loop())
    try:
        yield
    finally:
        aging_task.cancel()
        with suppress(asyncio.CancelledError):
            await aging_task
        if sim_task is not None:
            sim_task.cancel()
            with suppress(asyncio.CancelledError):
                await sim_task


app = FastAPI(
    title="Balaras 3D GIS Airspace C2 — Phase 1 POC",
    version="1.0.0",
    lifespan=lifespan,
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

if FRONTEND_ASSETS.exists():
    app.mount("/assets", StaticFiles(directory=str(FRONTEND_ASSETS)), name="assets")


@app.get("/favicon.ico", include_in_schema=False)
async def serve_favicon() -> FileResponse:
    return FileResponse(FRONTEND_ASSETS / "balaras-logo.png", media_type="image/png")


@app.get("/", include_in_schema=False)
async def serve_frontend() -> FileResponse:
    return FileResponse(FRONTEND_INDEX)


@app.get("/health")
async def health() -> dict[str, Any]:
    return {
        "status": "ok",
        "active_tracks": len(store.tracks),
        "active_alerts": len(store.geofence.get_active_alerts()),
        "ws_clients": ws_manager.count,
        "timestamp": datetime.now(timezone.utc).isoformat(),
    }


@app.get("/geofences")
async def get_geofences() -> dict[str, Any]:
    return store.geofence.to_geojson()


@app.get("/tracks")
async def get_tracks() -> list[TrackState]:
    return list(store.tracks.values())


@app.get("/alerts")
async def get_alerts() -> dict[str, Any]:
    return {
        "active": store.geofence.get_active_alerts(),
        "history": list(store.alert_history),
        "advisories": list(store.advisories),
    }


@app.get("/sim/control", response_model=SimControlState)
async def get_sim_control() -> SimControlState:
    return store.sim_control


@app.post("/sim/control", response_model=SimControlState)
async def update_sim_control(update: SimControlUpdate) -> SimControlState:
    if update.paused is not None:
        store.sim_control.paused = update.paused
    if update.trigger_intruder:
        store.sim_control.intruder_trigger_nonce += 1
    if update.rate_hz is not None:
        store.sim_control.rate_hz = update.rate_hz
    if update.radar_noise_m is not None:
        store.sim_control.radar_noise_m = update.radar_noise_m
    if update.reset_trails:
        store.sim_control.reset_nonce += 1
        store.reset_tracking()
        await ws_manager.broadcast("SNAPSHOT", store.build_snapshot())
    else:
        await ws_manager.broadcast("SIM_CONTROL", store.sim_control)
    return store.sim_control


@app.post("/telemetry", response_model=TelemetryAck)
async def ingest_telemetry(telemetry: TelemetryIn) -> TelemetryAck:
    ts = (
        telemetry.timestamp
        if telemetry.timestamp.tzinfo is not None
        else telemetry.timestamp.replace(tzinfo=timezone.utc)
    )

    filtered = store.kalman.update(
        track_id=telemetry.track_id,
        track_type=telemetry.track_type,
        lat=telemetry.lat,
        lon=telemetry.lon,
        alt_m=telemetry.alt_m,
        timestamp=ts,
        speed_mps=telemetry.speed_mps,
        heading_deg=telemetry.heading_deg,
    )

    raw_pt = GeoPoint(
        lat=round(telemetry.lat, 7),
        lon=round(telemetry.lon, 7),
        alt_m=round(telemetry.alt_m, 2),
        timestamp=ts,
    )
    filtered_pt = GeoPoint(
        lat=filtered.lat,
        lon=filtered.lon,
        alt_m=filtered.alt_m,
        timestamp=ts,
    )

    f_trail = store.filtered_trails.setdefault(
        telemetry.track_id, deque(maxlen=BREADCRUMB_MAXLEN)
    )
    r_trail = store.raw_trails.setdefault(
        telemetry.track_id, deque(maxlen=BREADCRUMB_MAXLEN)
    )
    f_trail.append(filtered_pt)
    r_trail.append(raw_pt)

    prev = store.tracks.get(telemetry.track_id)
    update_count = (prev.update_count + 1) if prev else 1

    track = TrackState(
        track_id=telemetry.track_id,
        track_type=telemetry.track_type,
        sensor_source=telemetry.sensor_source,
        raw=raw_pt,
        filtered=filtered,
        breadcrumbs=list(f_trail),
        raw_breadcrumbs=list(r_trail),
        last_seen=ts,
        stale=False,
        update_count=update_count,
    )

    eval_result = store.geofence.evaluate(track)
    track.in_restricted_zone = eval_result.in_restricted_zone
    track.in_authorized_corridor = eval_result.in_authorized_corridor
    track.active_geofence_ids = eval_result.active_geofence_ids
    store.tracks[telemetry.track_id] = track

    # Broadcast live track update
    await ws_manager.broadcast("TRACK_UPDATE", track)

    # Broadcast geofence state transitions
    emitted_alerts: list[IntrusionAlert] = []
    for alert in eval_result.entered_alerts:
        store.alert_history.appendleft(alert)
        emitted_alerts.append(alert)
        await ws_manager.broadcast("INTRUSION_ALERT", alert)

    for alert in eval_result.active_alerts:
        emitted_alerts.append(alert)
        await ws_manager.broadcast("INTRUSION_UPDATE", alert)

    for alert in eval_result.cleared_alerts:
        store.alert_history.appendleft(alert)
        emitted_alerts.append(alert)
        await ws_manager.broadcast("INTRUSION_CLEARED", alert)

    for advisory in eval_result.advisories:
        store.advisories.appendleft(advisory)
        await ws_manager.broadcast("ADVISORY_LOG", advisory)

    return TelemetryAck(
        track=track,
        alerts=emitted_alerts,
        advisories=eval_result.advisories,
    )


@app.websocket("/ws")
async def websocket_hub(websocket: WebSocket) -> None:
    await ws_manager.connect(websocket)
    try:
        await ws_manager.send_event(websocket, "SNAPSHOT", store.build_snapshot())
        while True:
            # Keep connection alive; ignore optional client pings/text
            await websocket.receive_text()
    except WebSocketDisconnect:
        ws_manager.disconnect(websocket)
    except Exception:
        ws_manager.disconnect(websocket)
