"""Stateful Shapely 2D/3D geofence & corridor evaluation engine.

Features:
- Default restricted hexagonal airspace around Hyderabad (17.4435° N, 78.3772° E)
  with 0m–300m AGL vertical volume.
- Outer authorized patrol corridor for cooperative UAV advisory monitoring.
- Stateful ENTERED -> ACTIVE -> EXITED alert lifecycle with boundary hysteresis
  to prevent radar-jitter flapping and 2–5 Hz alert spam.
"""

from __future__ import annotations

import math
import uuid
from dataclasses import dataclass, field
from datetime import datetime
from typing import Any

from shapely.geometry import Point, Polygon

from backend.kalman import DEFAULT_ANCHOR_LAT, DEFAULT_ANCHOR_LON, LocalENUProjector
from backend.models import (
    AdvisoryEvent,
    AlertStatus,
    GeofenceRole,
    IntrusionAlert,
    TrackState,
    TrackType,
)


@dataclass
class GeofenceZone:
    geofence_id: str
    name: str
    role: GeofenceRole
    floor_m: float
    ceiling_m: float
    coordinates_lonlat: list[tuple[float, float]]
    polygon: Polygon
    exit_polygon: Polygon
    hysteresis_alt_m: float = 5.0

    def contains_entry(self, lon: float, lat: float, alt_m: float) -> bool:
        if not (self.floor_m <= alt_m <= self.ceiling_m):
            return False
        return bool(self.polygon.covers(Point(lon, lat)))

    def still_inside(self, lon: float, lat: float, alt_m: float) -> bool:
        if not (
            (self.floor_m - self.hysteresis_alt_m)
            <= alt_m
            <= (self.ceiling_m + self.hysteresis_alt_m)
        ):
            return False
        return bool(self.exit_polygon.covers(Point(lon, lat)))

    def to_geojson_feature(self) -> dict[str, Any]:
        return {
            "type": "Feature",
            "id": self.geofence_id,
            "properties": {
                "geofence_id": self.geofence_id,
                "name": self.name,
                "role": self.role.value,
                "floor_m": self.floor_m,
                "ceiling_m": self.ceiling_m,
                "altitude_reference": "AGL",
            },
            "geometry": {
                "type": "Polygon",
                "coordinates": [[[lon, lat] for lon, lat in self.coordinates_lonlat]],
            },
        }


@dataclass
class GeofenceEvaluationResult:
    in_restricted_zone: bool = False
    in_authorized_corridor: bool = False
    active_geofence_ids: list[str] = field(default_factory=list)
    entered_alerts: list[IntrusionAlert] = field(default_factory=list)
    active_alerts: list[IntrusionAlert] = field(default_factory=list)
    cleared_alerts: list[IntrusionAlert] = field(default_factory=list)
    advisories: list[AdvisoryEvent] = field(default_factory=list)


def _make_metric_polygon(
    projector: LocalENUProjector,
    radius_m: float,
    sides: int,
    rotation_deg: float = 0.0,
) -> list[tuple[float, float]]:
    """Build a closed GeoJSON [lon, lat] regular polygon with true metric radius."""
    coords: list[tuple[float, float]] = []
    for i in range(sides):
        angle_rad = math.radians(rotation_deg + (360.0 * i / sides))
        east = radius_m * math.cos(angle_rad)
        north = radius_m * math.sin(angle_rad)
        lat, lon, _ = projector.to_wgs84(east, north, 0.0)
        coords.append((round(lon, 7), round(lat, 7)))
    coords.append(coords[0])
    return coords


class GeofenceEngine:
    """Evaluates filtered 3D track positions against airspace polygons."""

    def __init__(
        self,
        anchor_lat: float = DEFAULT_ANCHOR_LAT,
        anchor_lon: float = DEFAULT_ANCHOR_LON,
    ) -> None:
        self.projector = LocalENUProjector(anchor_lat, anchor_lon)
        self.zones: list[GeofenceZone] = self._create_default_zones()

        # Active intruder alerts keyed by (track_id, geofence_id)
        self._active_intrusions: dict[tuple[str, str], IntrusionAlert] = {}
        # Cooperative zone membership state keyed by (track_id, geofence_id)
        self._coop_membership: dict[tuple[str, str], bool] = {}

    def _create_default_zones(self) -> list[GeofenceZone]:
        # ~12m hysteresis buffer in degrees (conservative at 17.44° N)
        hyst_deg = 12.0 / self.projector.meters_per_deg_lat

        restricted_coords = _make_metric_polygon(
            self.projector, radius_m=400.0, sides=6, rotation_deg=30.0
        )
        restricted_poly = Polygon(restricted_coords)
        restricted_zone = GeofenceZone(
            geofence_id="GF-HYD-NFZ-01",
            name="Hyderabad Restricted Airspace (NFZ Alpha)",
            role=GeofenceRole.RESTRICTED,
            floor_m=0.0,
            ceiling_m=300.0,
            coordinates_lonlat=restricted_coords,
            polygon=restricted_poly,
            exit_polygon=restricted_poly.buffer(hyst_deg),
        )

        corridor_coords = _make_metric_polygon(
            self.projector, radius_m=920.0, sides=24, rotation_deg=0.0
        )
        corridor_poly = Polygon(corridor_coords)
        corridor_zone = GeofenceZone(
            geofence_id="GF-HYD-CORRIDOR-01",
            name="Authorized Patrol Corridor (Sector Alpha)",
            role=GeofenceRole.AUTHORIZED_CORRIDOR,
            floor_m=20.0,
            ceiling_m=350.0,
            coordinates_lonlat=corridor_coords,
            polygon=corridor_poly,
            exit_polygon=corridor_poly.buffer(hyst_deg),
        )

        return [restricted_zone, corridor_zone]

    def to_geojson(self) -> dict[str, Any]:
        return {
            "type": "FeatureCollection",
            "metadata": {
                "center": [self.projector.anchor_lon, self.projector.anchor_lat],
                "altitude_reference": "AGL",
            },
            "features": [z.to_geojson_feature() for z in self.zones],
        }

    def get_active_alerts(self) -> list[IntrusionAlert]:
        return list(self._active_intrusions.values())

    def evaluate(self, track: TrackState) -> GeofenceEvaluationResult:
        result = GeofenceEvaluationResult()
        lon = track.filtered.lon
        lat = track.filtered.lat
        alt_m = track.filtered.alt_m
        ts: datetime = track.last_seen

        for zone in self.zones:
            key = (track.track_id, zone.geofence_id)

            if zone.role == GeofenceRole.RESTRICTED:
                if track.track_type == TrackType.NON_COOPERATIVE:
                    existing = self._active_intrusions.get(key)
                    if existing is None:
                        if zone.contains_entry(lon, lat, alt_m):
                            alert = IntrusionAlert(
                                alert_id=f"ALT-{uuid.uuid4().hex[:8].upper()}",
                                status=AlertStatus.ENTERED,
                                track_id=track.track_id,
                                track_type=track.track_type,
                                sensor_source=track.sensor_source,
                                geofence_id=zone.geofence_id,
                                geofence_name=zone.name,
                                lat=lat,
                                lon=lon,
                                alt_m=alt_m,
                                speed_mps=track.filtered.speed_mps,
                                entered_at=ts,
                                timestamp=ts,
                                dwell_sec=0.0,
                                message=(
                                    f"INTRUSION: Non-cooperative target {track.track_id} "
                                    f"breached {zone.name} at {alt_m:.1f}m AGL"
                                ),
                            )
                            self._active_intrusions[key] = alert
                            result.entered_alerts.append(alert)
                            result.in_restricted_zone = True
                            result.active_geofence_ids.append(zone.geofence_id)
                    else:
                        if zone.still_inside(lon, lat, alt_m):
                            dwell = max(0.0, (ts - existing.entered_at).total_seconds())
                            updated = existing.model_copy(
                                update={
                                    "status": AlertStatus.ACTIVE,
                                    "lat": lat,
                                    "lon": lon,
                                    "alt_m": alt_m,
                                    "speed_mps": track.filtered.speed_mps,
                                    "timestamp": ts,
                                    "dwell_sec": round(dwell, 1),
                                }
                            )
                            self._active_intrusions[key] = updated
                            result.active_alerts.append(updated)
                            result.in_restricted_zone = True
                            result.active_geofence_ids.append(zone.geofence_id)
                        else:
                            dwell = max(0.0, (ts - existing.entered_at).total_seconds())
                            cleared = existing.model_copy(
                                update={
                                    "status": AlertStatus.EXITED,
                                    "lat": lat,
                                    "lon": lon,
                                    "alt_m": alt_m,
                                    "speed_mps": track.filtered.speed_mps,
                                    "timestamp": ts,
                                    "dwell_sec": round(dwell, 1),
                                    "message": (
                                        f"CLEARED: Target {track.track_id} exited {zone.name} "
                                        f"after {dwell:.1f}s dwell"
                                    ),
                                }
                            )
                            del self._active_intrusions[key]
                            result.cleared_alerts.append(cleared)
                else:
                    # Cooperative track inside restricted zone -> advisory log
                    was_inside = self._coop_membership.get(key, False)
                    now_inside = (
                        zone.still_inside(lon, lat, alt_m)
                        if was_inside
                        else zone.contains_entry(lon, lat, alt_m)
                    )
                    if now_inside:
                        result.in_restricted_zone = True
                        result.active_geofence_ids.append(zone.geofence_id)
                    if now_inside != was_inside:
                        self._coop_membership[key] = now_inside
                        result.advisories.append(
                            AdvisoryEvent(
                                event_id=f"ADV-{uuid.uuid4().hex[:8].upper()}",
                                track_id=track.track_id,
                                track_type=track.track_type,
                                geofence_id=zone.geofence_id,
                                geofence_name=zone.name,
                                severity="CAUTION" if now_inside else "INFO",
                                message=(
                                    f"Cooperative UAV {track.track_id} "
                                    f"{'entered' if now_inside else 'exited'} {zone.name}"
                                ),
                                lat=lat,
                                lon=lon,
                                alt_m=alt_m,
                                timestamp=ts,
                            )
                        )

            elif zone.role == GeofenceRole.AUTHORIZED_CORRIDOR:
                if track.track_type == TrackType.COOPERATIVE:
                    was_inside = self._coop_membership.get(key)
                    now_inside = (
                        zone.still_inside(lon, lat, alt_m)
                        if was_inside
                        else zone.contains_entry(lon, lat, alt_m)
                    )
                    if now_inside:
                        result.in_authorized_corridor = True
                        result.active_geofence_ids.append(zone.geofence_id)
                    if was_inside is None or now_inside != was_inside:
                        self._coop_membership[key] = now_inside
                        result.advisories.append(
                            AdvisoryEvent(
                                event_id=f"ADV-{uuid.uuid4().hex[:8].upper()}",
                                track_id=track.track_id,
                                track_type=track.track_type,
                                geofence_id=zone.geofence_id,
                                geofence_name=zone.name,
                                severity="INFO" if now_inside else "CAUTION",
                                message=(
                                    f"Cooperative UAV {track.track_id} "
                                    f"{'operating within' if now_inside else 'departed'} "
                                    f"{zone.name} ({alt_m:.0f}m AGL)"
                                ),
                                lat=lat,
                                lon=lon,
                                alt_m=alt_m,
                                timestamp=ts,
                            )
                        )

        return result

    def clear_track(self, track_id: str) -> list[IntrusionAlert]:
        """Remove any active alert/membership state when a track expires."""
        cleared: list[IntrusionAlert] = []
        for key in [k for k in self._active_intrusions if k[0] == track_id]:
            alert = self._active_intrusions.pop(key)
            cleared.append(
                alert.model_copy(
                    update={
                        "status": AlertStatus.EXITED,
                        "message": f"CLEARED: Track {track_id} lost/expired",
                    }
                )
            )
        for key in [k for k in self._coop_membership if k[0] == track_id]:
            del self._coop_membership[key]
        return cleared

    def reset(self) -> None:
        self._active_intrusions.clear()
        self._coop_membership.clear()
