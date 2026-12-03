"""Automated verification suite for Backend, ENU Kalman Filter, Geofence Engine, and WebSocket hub."""

from __future__ import annotations

import math
import random
from datetime import datetime, timedelta, timezone

from fastapi.testclient import TestClient

from backend.app import app, store
from backend.geofence import GeofenceEngine
from backend.kalman import (
    DEFAULT_ANCHOR_LAT,
    DEFAULT_ANCHOR_LON,
    KalmanTrackerRegistry,
    LocalENUProjector,
)
from backend.models import AlertStatus, TrackType


def test_enu_projector_roundtrip() -> None:
    proj = LocalENUProjector(DEFAULT_ANCHOR_LAT, DEFAULT_ANCHOR_LON)
    e, n, u = 450.0, -320.0, 125.5
    lat, lon, alt = proj.to_wgs84(e, n, u)
    e2, n2, u2 = proj.to_enu(lat, lon, alt)
    assert math.isclose(e, e2, abs_tol=1e-4)
    assert math.isclose(n, n2, abs_tol=1e-4)
    assert math.isclose(u, u2, abs_tol=1e-4)


def test_kalman_reduces_radar_noise_and_estimates_velocity() -> None:
    registry = KalmanTrackerRegistry()
    proj = registry.projector
    rng = random.Random(123)

    t0 = datetime(2026, 12, 3, 7, 45, 0, tzinfo=timezone.utc)
    true_vx, true_vy = 18.0, 10.0  # m/s NE
    raw_errors: list[float] = []
    filt_errors: list[float] = []

    last_state = None
    for step in range(40):
        t = t0 + timedelta(seconds=step * 0.4)
        true_e = -300.0 + true_vx * (step * 0.4)
        true_n = -200.0 + true_vy * (step * 0.4)
        true_u = 90.0

        noisy_e = true_e + rng.gauss(0.0, 12.0)
        noisy_n = true_n + rng.gauss(0.0, 12.0)
        noisy_u = true_u + rng.gauss(0.0, 5.0)
        lat, lon, alt = proj.to_wgs84(noisy_e, noisy_n, noisy_u)

        last_state = registry.update(
            track_id="RADAR-TEST-1",
            track_type=TrackType.NON_COOPERATIVE,
            lat=lat,
            lon=lon,
            alt_m=alt,
            timestamp=t,
        )

        if step >= 10:
            fe, fn, _ = proj.to_enu(last_state.lat, last_state.lon, last_state.alt_m)
            raw_errors.append(math.hypot(noisy_e - true_e, noisy_n - true_n))
            filt_errors.append(math.hypot(fe - true_e, fn - true_n))

    assert last_state is not None
    mean_raw = sum(raw_errors) / len(raw_errors)
    mean_filt = sum(filt_errors) / len(filt_errors)
    assert mean_filt < mean_raw * 0.72, f"Expected Kalman smoothing: {mean_filt:.2f} vs {mean_raw:.2f}"
    expected_speed = math.hypot(true_vx, true_vy)
    assert abs(last_state.speed_mps - expected_speed) < 4.5


def test_geofence_stateful_enter_active_exit_and_altitude_ceiling() -> None:
    store.reset_tracking()
    client = TestClient(app)
    t0 = datetime(2026, 12, 3, 7, 45, 0, tzinfo=timezone.utc)

    # 1. Above ceiling (350m > 300m AGL) at polygon center -> NO breach
    r0 = client.post(
        "/telemetry",
        json={
            "track_id": "UNID-HIGH-01",
            "track_type": "NON_COOPERATIVE",
            "sensor_source": "RADAR_SIM",
            "lat": DEFAULT_ANCHOR_LAT,
            "lon": DEFAULT_ANCHOR_LON,
            "alt_m": 350.0,
            "speed_mps": 18.0,
            "heading_deg": 45.0,
            "timestamp": t0.isoformat(),
        },
    )
    assert r0.status_code == 200
    assert r0.json()["alerts"] == []
    assert r0.json()["track"]["in_restricted_zone"] is False

    # 2. Intruder enters restricted polygon at 85m AGL -> ENTERED alert
    r1 = client.post(
        "/telemetry",
        json={
            "track_id": "UNID-RADAR-99",
            "track_type": "NON_COOPERATIVE",
            "sensor_source": "RADAR_SIM",
            "lat": DEFAULT_ANCHOR_LAT,
            "lon": DEFAULT_ANCHOR_LON,
            "alt_m": 85.0,
            "speed_mps": 18.0,
            "heading_deg": 45.0,
            "timestamp": t0.isoformat(),
        },
    )
    assert r1.status_code == 200
    body1 = r1.json()
    assert len(body1["alerts"]) == 1
    assert body1["alerts"][0]["status"] == AlertStatus.ENTERED.value
    assert body1["track"]["in_restricted_zone"] is True

    # 3. Second tick inside -> ACTIVE (no duplicate ENTERED)
    r2 = client.post(
        "/telemetry",
        json={
            "track_id": "UNID-RADAR-99",
            "track_type": "NON_COOPERATIVE",
            "sensor_source": "RADAR_SIM",
            "lat": DEFAULT_ANCHOR_LAT + 0.0002,
            "lon": DEFAULT_ANCHOR_LON + 0.0002,
            "alt_m": 88.0,
            "speed_mps": 18.0,
            "heading_deg": 45.0,
            "timestamp": (t0 + timedelta(seconds=1.5)).isoformat(),
        },
    )
    assert r2.status_code == 200
    body2 = r2.json()
    assert len(body2["alerts"]) == 1
    assert body2["alerts"][0]["status"] == AlertStatus.ACTIVE.value
    assert body2["alerts"][0]["dwell_sec"] >= 1.0

    # 4. Exit well outside polygon -> EXITED alert
    # Send a couple updates outside so Kalman state crosses outside the 400m polygon
    exited_seen = False
    for i in range(1, 10):
        r_out = client.post(
            "/telemetry",
            json={
                "track_id": "UNID-RADAR-99",
                "track_type": "NON_COOPERATIVE",
                "sensor_source": "RADAR_SIM",
                "lat": DEFAULT_ANCHOR_LAT + 0.012,
                "lon": DEFAULT_ANCHOR_LON + 0.012,
                "alt_m": 85.0,
                "speed_mps": 18.0,
                "heading_deg": 45.0,
                "timestamp": (t0 + timedelta(seconds=2.0 + i * 0.5)).isoformat(),
            },
        )
        assert r_out.status_code == 200
        for al in r_out.json()["alerts"]:
            if al["status"] == AlertStatus.EXITED.value:
                exited_seen = True
                break
        if exited_seen:
            break
    assert exited_seen, "Expected intruder to emit EXITED alert once clear of NFZ"


def test_rest_and_websocket_snapshot_and_intrusion_broadcast() -> None:
    store.reset_tracking()
    client = TestClient(app)

    # Check GET /geofences returns GeoJSON FeatureCollection with NFZ + corridor
    gf = client.get("/geofences")
    assert gf.status_code == 200
    gf_json = gf.json()
    assert gf_json["type"] == "FeatureCollection"
    assert len(gf_json["features"]) >= 2

    # Connect WS -> receive SNAPSHOT -> post intrusion -> receive TRACK_UPDATE + INTRUSION_ALERT
    with client.websocket_connect("/ws") as ws:
        snap = ws.receive_json()
        assert snap["type"] == "SNAPSHOT"
        assert "geofences" in snap["data"]

        resp = client.post(
            "/telemetry",
            json={
                "track_id": "UNID-WS-01",
                "track_type": "NON_COOPERATIVE",
                "sensor_source": "RADAR_SIM",
                "lat": DEFAULT_ANCHOR_LAT,
                "lon": DEFAULT_ANCHOR_LON,
                "alt_m": 95.0,
                "speed_mps": 20.0,
                "heading_deg": 90.0,
                "timestamp": datetime.now(timezone.utc).isoformat(),
            },
        )
        assert resp.status_code == 200

        msg1 = ws.receive_json()
        msg2 = ws.receive_json()
        types = {msg1["type"], msg2["type"]}
        assert "TRACK_UPDATE" in types
        assert "INTRUSION_ALERT" in types


def test_frontend_served_and_sim_control_endpoints() -> None:
    client = TestClient(app)
    html = client.get("/")
    assert html.status_code == 200
    assert "Cesium.Viewer" in html.text
    assert "/assets/balaras-logo.png" in html.text

    logo = client.get("/assets/balaras-logo.png")
    assert logo.status_code == 200
    assert logo.headers["content-type"].startswith("image/png")

    fav = client.get("/favicon.ico")
    assert fav.status_code == 200

    ctrl = client.post("/sim/control", json={"paused": True, "trigger_intruder": True})
    assert ctrl.status_code == 200
    assert ctrl.json()["paused"] is True
    assert ctrl.json()["intruder_trigger_nonce"] >= 1

    # Reset back to unpaused
    ctrl2 = client.post("/sim/control", json={"paused": False, "reset_trails": True})
    assert ctrl2.status_code == 200
    assert ctrl2.json()["paused"] is False
