"""Lightweight 3D Constant-Velocity Kalman Filter operating in local ENU meters.

Projecting WGS84 (lat, lon, alt) into a local East-North-Up tangent plane
anchored at the operational zone avoids the ~10^5 degree-to-meter scaling
mismatch and produces physically meaningful velocity vectors in m/s.
"""

from __future__ import annotations

import math
from datetime import datetime, timezone
from typing import Optional

import numpy as np

from backend.models import FilteredState, TrackType

# Operational origin: Hyderabad (HITEC City area)
DEFAULT_ANCHOR_LAT = 17.443500
DEFAULT_ANCHOR_LON = 78.377200

# WGS84 ellipsoid constants
_WGS84_A = 6378137.0
_WGS84_E2 = 0.00669437999014


class LocalENUProjector:
    """Fast, accurate local tangent-plane converter around a WGS84 anchor."""

    def __init__(
        self,
        anchor_lat: float = DEFAULT_ANCHOR_LAT,
        anchor_lon: float = DEFAULT_ANCHOR_LON,
    ) -> None:
        self.anchor_lat = anchor_lat
        self.anchor_lon = anchor_lon
        lat_rad = math.radians(anchor_lat)
        sin_lat = math.sin(lat_rad)
        cos_lat = math.cos(lat_rad)
        denom = math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
        # Prime vertical (N) and meridional (M) radii of curvature
        self._n_radius = _WGS84_A / denom
        self._m_radius = _WGS84_A * (1.0 - _WGS84_E2) / (denom**3)
        self._meters_per_deg_lat = math.radians(1.0) * self._m_radius
        self._meters_per_deg_lon = math.radians(1.0) * self._n_radius * cos_lat

    def to_enu(self, lat: float, lon: float, alt_m: float) -> tuple[float, float, float]:
        east = (lon - self.anchor_lon) * self._meters_per_deg_lon
        north = (lat - self.anchor_lat) * self._meters_per_deg_lat
        return east, north, alt_m

    def to_wgs84(self, east: float, north: float, up: float) -> tuple[float, float, float]:
        lat = self.anchor_lat + (north / self._meters_per_deg_lat)
        lon = self.anchor_lon + (east / self._meters_per_deg_lon)
        return lat, lon, up

    @property
    def meters_per_deg_lat(self) -> float:
        return self._meters_per_deg_lat

    @property
    def meters_per_deg_lon(self) -> float:
        return self._meters_per_deg_lon


class TrackKalmanFilter3D:
    """6-state [e, n, u, ve, vn, vu] linear Kalman filter with variable dt."""

    def __init__(
        self,
        track_type: TrackType,
        projector: LocalENUProjector,
    ) -> None:
        self.track_type = track_type
        self.projector = projector

        # Sensor noise characteristics (meters) and process accel noise (m/s^2)
        if track_type == TrackType.COOPERATIVE:
            self.sigma_xy = 2.0
            self.sigma_z = 2.0
            self.sigma_a_xy = 2.8
            self.sigma_a_z = 1.2
        else:
            # Non-cooperative radar/RF tracks exhibit higher positional jitter
            self.sigma_xy = 12.0
            self.sigma_z = 6.0
            self.sigma_a_xy = 2.2
            self.sigma_a_z = 1.0

        self.x: Optional[np.ndarray] = None  # shape (6,)
        self.P: Optional[np.ndarray] = None  # shape (6, 6)
        self._last_ts: Optional[datetime] = None
        self._last_heading: float = 0.0

        self._H = np.zeros((3, 6), dtype=np.float64)
        self._H[0, 0] = 1.0
        self._H[1, 1] = 1.0
        self._H[2, 2] = 1.0

        self._R = np.diag(
            [self.sigma_xy**2, self.sigma_xy**2, self.sigma_z**2]
        ).astype(np.float64)
        self._I6 = np.eye(6, dtype=np.float64)

    def update(
        self,
        lat: float,
        lon: float,
        alt_m: float,
        timestamp: datetime,
        speed_mps: Optional[float] = None,
        heading_deg: Optional[float] = None,
    ) -> FilteredState:
        ts = (
            timestamp
            if timestamp.tzinfo is not None
            else timestamp.replace(tzinfo=timezone.utc)
        )
        east, north, up = self.projector.to_enu(lat, lon, alt_m)
        z = np.array([east, north, up], dtype=np.float64)

        if self.x is None or self.P is None or self._last_ts is None:
            ve, vn = 0.0, 0.0
            vel_var = 25.0**2
            if speed_mps is not None and heading_deg is not None:
                hdg_rad = math.radians(heading_deg)
                ve = speed_mps * math.sin(hdg_rad)
                vn = speed_mps * math.cos(hdg_rad)
                vel_var = 6.0**2
                self._last_heading = heading_deg % 360.0
            self.x = np.array([east, north, up, ve, vn, 0.0], dtype=np.float64)
            self.P = np.diag(
                [
                    self.sigma_xy**2,
                    self.sigma_xy**2,
                    self.sigma_z**2,
                    vel_var,
                    vel_var,
                    9.0**2,
                ]
            ).astype(np.float64)
            self._last_ts = ts
            return self._to_filtered_state(heading_deg)

        dt = (ts - self._last_ts).total_seconds()
        # Guard against duplicate/out-of-order timestamps or long pauses
        if dt <= 0.0:
            dt = 0.05
        else:
            dt = min(dt, 10.0)
        self._last_ts = ts

        # 1. Predict step
        F = self._I6.copy()
        F[0, 3] = dt
        F[1, 4] = dt
        F[2, 5] = dt

        Q = self._build_process_noise(dt)

        x_pred = F @ self.x
        P_pred = F @ self.P @ F.T + Q

        # 2. Measurement update step (Joseph stabilized form)
        y = z - (self._H @ x_pred)
        S = self._H @ P_pred @ self._H.T + self._R
        K = P_pred @ self._H.T @ np.linalg.inv(S)

        self.x = x_pred + K @ y
        I_KH = self._I6 - (K @ self._H)
        self.P = I_KH @ P_pred @ I_KH.T + K @ self._R @ K.T

        return self._to_filtered_state(heading_deg)

    def _build_process_noise(self, dt: float) -> np.ndarray:
        """Continuous white-noise acceleration process covariance in 3D."""
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt3 * dt

        q_xy = self.sigma_a_xy**2
        q_z = self.sigma_a_z**2

        Q = np.zeros((6, 6), dtype=np.float64)
        # East
        Q[0, 0] = 0.25 * dt4 * q_xy
        Q[0, 3] = 0.5 * dt3 * q_xy
        Q[3, 0] = 0.5 * dt3 * q_xy
        Q[3, 3] = dt2 * q_xy
        # North
        Q[1, 1] = 0.25 * dt4 * q_xy
        Q[1, 4] = 0.5 * dt3 * q_xy
        Q[4, 1] = 0.5 * dt3 * q_xy
        Q[4, 4] = dt2 * q_xy
        # Up
        Q[2, 2] = 0.25 * dt4 * q_z
        Q[2, 5] = 0.5 * dt3 * q_z
        Q[5, 2] = 0.5 * dt3 * q_z
        Q[5, 5] = dt2 * q_z
        return Q

    def _to_filtered_state(self, fallback_heading: Optional[float]) -> FilteredState:
        assert self.x is not None
        e, n, u, ve, vn, vu = (float(v) for v in self.x)
        lat, lon, alt_m = self.projector.to_wgs84(e, n, max(0.0, u))
        horiz_speed = math.hypot(ve, vn)

        if horiz_speed > 0.5:
            heading = math.degrees(math.atan2(ve, vn)) % 360.0
            self._last_heading = heading
        elif fallback_heading is not None:
            heading = fallback_heading % 360.0
            self._last_heading = heading
        else:
            heading = self._last_heading

        return FilteredState(
            lat=round(lat, 7),
            lon=round(lon, 7),
            alt_m=round(alt_m, 2),
            vx_mps=round(ve, 2),
            vy_mps=round(vn, 2),
            vz_mps=round(vu, 2),
            speed_mps=round(horiz_speed, 2),
            heading_deg=round(heading, 1),
        )


class KalmanTrackerRegistry:
    """Manages one 3D Kalman filter per active track_id."""

    def __init__(
        self,
        anchor_lat: float = DEFAULT_ANCHOR_LAT,
        anchor_lon: float = DEFAULT_ANCHOR_LON,
    ) -> None:
        self.projector = LocalENUProjector(anchor_lat, anchor_lon)
        self._filters: dict[str, TrackKalmanFilter3D] = {}

    def update(
        self,
        track_id: str,
        track_type: TrackType,
        lat: float,
        lon: float,
        alt_m: float,
        timestamp: datetime,
        speed_mps: Optional[float] = None,
        heading_deg: Optional[float] = None,
    ) -> FilteredState:
        kf = self._filters.get(track_id)
        if kf is None or kf.track_type != track_type:
            kf = TrackKalmanFilter3D(track_type=track_type, projector=self.projector)
            self._filters[track_id] = kf
        return kf.update(
            lat=lat,
            lon=lon,
            alt_m=alt_m,
            timestamp=timestamp,
            speed_mps=speed_mps,
            heading_deg=heading_deg,
        )

    def remove(self, track_id: str) -> None:
        self._filters.pop(track_id, None)

    def reset(self) -> None:
        self._filters.clear()
