"""Pydantic data contracts for telemetry ingestion, tracks, geofences, and alerts."""

from __future__ import annotations

from datetime import datetime, timezone
from enum import Enum
from typing import Any, Literal, Optional

from pydantic import BaseModel, Field


class TrackType(str, Enum):
    COOPERATIVE = "COOPERATIVE"
    NON_COOPERATIVE = "NON_COOPERATIVE"


class GeofenceRole(str, Enum):
    RESTRICTED = "RESTRICTED"
    AUTHORIZED_CORRIDOR = "AUTHORIZED_CORRIDOR"


class AlertStatus(str, Enum):
    ENTERED = "ENTERED"
    ACTIVE = "ACTIVE"
    EXITED = "EXITED"


class TelemetryIn(BaseModel):
    """Standard telemetry payload accepted by POST /telemetry.

    Note: In Phase 1, `alt_m` represents altitude in meters AGL relative to the
    local operational datum (0m on the flat OSM/WGS84 ellipsoid).
    """

    track_id: str = Field(..., min_length=1, max_length=64)
    track_type: TrackType
    sensor_source: str = Field(default="UNKNOWN", min_length=1, max_length=64)
    lat: float = Field(..., ge=-90.0, le=90.0)
    lon: float = Field(..., ge=-180.0, le=180.0)
    alt_m: float = Field(..., ge=-500.0, le=50000.0)
    speed_mps: Optional[float] = Field(default=None, ge=0.0, le=2000.0)
    heading_deg: Optional[float] = Field(default=None, ge=0.0, le=360.0)
    altitude_reference: Literal["AGL", "AMSL"] = "AGL"
    timestamp: datetime = Field(default_factory=lambda: datetime.now(timezone.utc))


class GeoPoint(BaseModel):
    lat: float
    lon: float
    alt_m: float
    timestamp: datetime


class FilteredState(BaseModel):
    lat: float
    lon: float
    alt_m: float
    vx_mps: float
    vy_mps: float
    vz_mps: float
    speed_mps: float
    heading_deg: float


class TrackState(BaseModel):
    track_id: str
    track_type: TrackType
    sensor_source: str
    raw: GeoPoint
    filtered: FilteredState
    breadcrumbs: list[GeoPoint] = Field(default_factory=list)
    raw_breadcrumbs: list[GeoPoint] = Field(default_factory=list)
    in_restricted_zone: bool = False
    in_authorized_corridor: bool = False
    active_geofence_ids: list[str] = Field(default_factory=list)
    last_seen: datetime
    stale: bool = False
    update_count: int = 0


class IntrusionAlert(BaseModel):
    alert_id: str
    status: AlertStatus
    track_id: str
    track_type: TrackType
    sensor_source: str
    geofence_id: str
    geofence_name: str
    lat: float
    lon: float
    alt_m: float
    speed_mps: float
    entered_at: datetime
    timestamp: datetime
    dwell_sec: float = 0.0
    message: str


class AdvisoryEvent(BaseModel):
    event_id: str
    track_id: str
    track_type: TrackType
    geofence_id: str
    geofence_name: str
    severity: Literal["INFO", "CAUTION"] = "INFO"
    message: str
    lat: float
    lon: float
    alt_m: float
    timestamp: datetime


class SimControlState(BaseModel):
    paused: bool = False
    intruder_trigger_nonce: int = 0
    reset_nonce: int = 0
    rate_hz: float = 2.5
    radar_noise_m: float = 12.0


class SimControlUpdate(BaseModel):
    paused: Optional[bool] = None
    trigger_intruder: Optional[bool] = None
    reset_trails: Optional[bool] = None
    rate_hz: Optional[float] = Field(default=None, ge=0.5, le=10.0)
    radar_noise_m: Optional[float] = Field(default=None, ge=0.0, le=50.0)


class TelemetryAck(BaseModel):
    status: Literal["ok"] = "ok"
    track: TrackState
    alerts: list[IntrusionAlert] = Field(default_factory=list)
    advisories: list[AdvisoryEvent] = Field(default_factory=list)


class WsEnvelope(BaseModel):
    type: str
    data: Any
