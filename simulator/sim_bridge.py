"""Dual-mode async telemetry simulator (Synthetic + PX4 SITL MAVLink bridge).

Default mode (`USE_PX4_SITL = False`):
  - Cooperative patrol UAV (`UAV-FRIENDLY-01`) orbiting the Hyderabad perimeter
    at ~660m radius, ~115m AGL, inside the authorized corridor.
  - Non-cooperative intruder (`UNID-RADAR-99`) flying periodic incursion passes
    across the restricted NFZ polygon at ~85m AGL with simulated radar jitter.

PX4 SITL mode (`USE_PX4_SITL = True` or `--px4`):
  - Connects to local PX4 SITL over MAVLink UDP (`udp://:14540`) via `mavsdk`
    (lazy-imported) and forwards live cooperative UAV telemetry to `POST /telemetry`
    using the exact same schema—no backend or frontend changes required.
"""

from __future__ import annotations

import argparse
import asyncio
import math
import os
import random
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional

import httpx

# Allow running directly as `python simulator/sim_bridge.py`
PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from backend.kalman import DEFAULT_ANCHOR_LAT, DEFAULT_ANCHOR_LON, LocalENUProjector

# Configuration toggle matching Phase 1 Specification
USE_PX4_SITL: bool = os.getenv("USE_PX4_SITL", "false").lower() in ("1", "true", "yes")
PX4_MAVLINK_URL: str = os.getenv("PX4_MAVLINK_URL", "udp://:14540")
DEFAULT_API_URL: str = os.getenv("C2_API_URL", "http://127.0.0.1:8000")


class SyntheticScenario:
    """Generates smooth cooperative orbit + noisy non-cooperative intruder passes."""

    def __init__(
        self,
        anchor_lat: float = DEFAULT_ANCHOR_LAT,
        anchor_lon: float = DEFAULT_ANCHOR_LON,
        radar_noise_m: float = 12.0,
    ) -> None:
        self.projector = LocalENUProjector(anchor_lat, anchor_lon)
        self.radar_noise_m = radar_noise_m
        self.rng = random.Random(42)

        # Cooperative patrol orbit state
        self.coop_angle_rad: float = math.radians(35.0)
        self.coop_radius_m: float = 660.0
        self.coop_speed_mps: float = 15.0
        self.sim_time_s: float = 0.0

        # Intruder piecewise loop:
        # Phase 0 (0..58s): Incursion pass from SW (-540, -340) -> NE (+540, +340) crossing NFZ!
        # Phase 1 (58..82s): Return arc outside southern boundary back to SW staging point
        # Start slightly ahead at t=4.0s so first breach occurs within ~8 seconds of launch.
        self.intruder_phase_s: float = 4.0
        self.pass_duration_s: float = 58.0
        self.return_duration_s: float = 24.0
        self.loop_duration_s: float = self.pass_duration_s + self.return_duration_s

    def trigger_intruder_now(self) -> None:
        """Reset intruder right outside the SW boundary for immediate demo incursion."""
        self.intruder_phase_s = 6.0

    def step_cooperative(self, dt: float) -> dict:
        self.sim_time_s += dt
        omega = self.coop_speed_mps / self.coop_radius_m
        # Clockwise orbit around NFZ
        self.coop_angle_rad = (self.coop_angle_rad - omega * dt) % (2.0 * math.pi)

        east = self.coop_radius_m * math.cos(self.coop_angle_rad)
        north = self.coop_radius_m * math.sin(self.coop_angle_rad)
        alt_m = 115.0 + 12.0 * math.sin(self.sim_time_s * 0.14)

        # Tangent velocity vector (clockwise)
        ve = self.coop_speed_mps * math.sin(self.coop_angle_rad)
        vn = -self.coop_speed_mps * math.cos(self.coop_angle_rad)
        heading_deg = math.degrees(math.atan2(ve, vn)) % 360.0

        # Light GPS noise (~1.5m)
        noisy_e = east + self.rng.gauss(0.0, 1.5)
        noisy_n = north + self.rng.gauss(0.0, 1.5)
        noisy_alt = max(25.0, alt_m + self.rng.gauss(0.0, 0.8))
        lat, lon, alt = self.projector.to_wgs84(noisy_e, noisy_n, noisy_alt)

        return {
            "track_id": "UAV-FRIENDLY-01",
            "track_type": "COOPERATIVE",
            "sensor_source": "MAVLINK_SIM",
            "lat": round(lat, 7),
            "lon": round(lon, 7),
            "alt_m": round(alt, 2),
            "speed_mps": round(self.coop_speed_mps, 2),
            "heading_deg": round(heading_deg, 1),
            "timestamp": datetime.now(timezone.utc).isoformat().replace("+00:00", "Z"),
        }

    def step_intruder(self, dt: float) -> dict:
        self.intruder_phase_s = (self.intruder_phase_s + dt) % self.loop_duration_s
        p = self.intruder_phase_s

        start_e, start_n = -540.0, -340.0
        end_e, end_n = 540.0, 340.0

        if p <= self.pass_duration_s:
            frac = p / self.pass_duration_s
            east = start_e + (end_e - start_e) * frac
            north = start_n + (end_n - start_n) * frac
            alt_m = 82.0 + 26.0 * math.sin(frac * math.pi)
            ve = (end_e - start_e) / self.pass_duration_s
            vn = (end_n - start_n) / self.pass_duration_s
        else:
            # Smooth southern return arc outside the 400m NFZ back to SW entry point
            ret_frac = (p - self.pass_duration_s) / self.return_duration_s
            # Angle sweeps from NE (~32 deg) clockwise through South (-90 deg) to SW (-148 deg)
            ang_start = math.atan2(end_n, end_e)
            ang_end = math.atan2(start_n, start_e)  # negative (~ -2.58 rad)
            ang = ang_start + (ang_end - ang_start) * ret_frac
            radius = math.hypot(end_e, end_n)
            east = radius * math.cos(ang)
            north = radius * math.sin(ang)
            alt_m = 78.0
            d_ang = (ang_end - ang_start) / self.return_duration_s
            ve = -radius * math.sin(ang) * d_ang
            vn = radius * math.cos(ang) * d_ang

        speed_mps = math.hypot(ve, vn)
        heading_deg = math.degrees(math.atan2(ve, vn)) % 360.0

        # Simulated radar jitter (smoothed on the backend by the ENU 3D Kalman filter)
        sigma_xy = max(0.0, self.radar_noise_m)
        sigma_z = sigma_xy * 0.38
        noisy_e = east + self.rng.gauss(0.0, sigma_xy)
        noisy_n = north + self.rng.gauss(0.0, sigma_xy)
        noisy_alt = max(15.0, alt_m + self.rng.gauss(0.0, sigma_z))
        lat, lon, alt = self.projector.to_wgs84(noisy_e, noisy_n, noisy_alt)

        return {
            "track_id": "UNID-RADAR-99",
            "track_type": "NON_COOPERATIVE",
            "sensor_source": "RADAR_SIM",
            "lat": round(lat, 7),
            "lon": round(lon, 7),
            "alt_m": round(alt, 2),
            "speed_mps": round(speed_mps, 2),
            "heading_deg": round(heading_deg, 1),
            "timestamp": datetime.now(timezone.utc).isoformat().replace("+00:00", "Z"),
        }


async def _poll_sim_control(
    client: httpx.AsyncClient,
    api_url: str,
    shared: dict,
    scenario: SyntheticScenario,
) -> None:
    """Sync pause/trigger/noise/rate controls from backend /sim/control."""
    last_trigger = 0
    while True:
        try:
            resp = await client.get(f"{api_url}/sim/control", timeout=2.0)
            if resp.status_code == 200:
                ctrl = resp.json()
                shared["paused"] = bool(ctrl.get("paused", False))
                shared["rate_hz"] = float(ctrl.get("rate_hz", shared["rate_hz"]))
                scenario.radar_noise_m = float(ctrl.get("radar_noise_m", 12.0))
                trig = int(ctrl.get("intruder_trigger_nonce", 0))
                if trig > last_trigger:
                    last_trigger = trig
                    scenario.trigger_intruder_now()
                    print("[sim_bridge] Intruder incursion triggered via C2 UI")
        except Exception:
            pass
        await asyncio.sleep(0.5)


async def _run_px4_sitl_cooperative(
    client: httpx.AsyncClient,
    api_url: str,
    mavlink_url: str,
    shared: dict,
) -> None:
    """Connects to PX4 SITL via mavsdk (lazy-imported) and forwards cooperative telemetry."""
    try:
        from mavsdk import System  # type: ignore[import-not-found]
    except ImportError as exc:
        raise RuntimeError(
            "USE_PX4_SITL=True requires `mavsdk`. Install via: "
            "pip install -r requirements-px4.txt"
        ) from exc

    drone = System()
    print(f"[sim_bridge] Connecting to PX4 SITL on {mavlink_url} ...")
    await drone.connect(system_address=mavlink_url)

    async for conn_state in drone.core.connection_state():
        if conn_state.is_connected:
            print("[sim_bridge] PX4 SITL connected!")
            break

    latest_vel: dict[str, float] = {"speed_mps": 0.0, "heading_deg": 0.0}

    async def _vel_reader() -> None:
        async for vel in drone.telemetry.velocity_ned():
            vn = float(vel.north_m_s)
            ve = float(vel.east_m_s)
            spd = math.hypot(ve, vn)
            latest_vel["speed_mps"] = spd
            if spd > 0.3:
                latest_vel["heading_deg"] = math.degrees(math.atan2(ve, vn)) % 360.0

    vel_task = asyncio.create_task(_vel_reader())
    try:
        last_sent = 0.0
        async for pos in drone.telemetry.position():
            now_mono = asyncio.get_running_loop().time()
            min_interval = 1.0 / max(0.5, shared["rate_hz"])
            if shared["paused"] or (now_mono - last_sent) < min_interval:
                continue
            last_sent = now_mono

            payload = {
                "track_id": "PX4-SITL-01",
                "track_type": "COOPERATIVE",
                "sensor_source": "MAVLINK_PX4_SITL",
                "lat": round(float(pos.latitude_deg), 7),
                "lon": round(float(pos.longitude_deg), 7),
                # Use relative altitude (AGL above home) for Phase 1 datum alignment
                "alt_m": round(max(0.0, float(pos.relative_altitude_m)), 2),
                "speed_mps": round(latest_vel["speed_mps"], 2),
                "heading_deg": round(latest_vel["heading_deg"], 1),
                "timestamp": datetime.now(timezone.utc).isoformat().replace("+00:00", "Z"),
            }
            try:
                await client.post(f"{api_url}/telemetry", json=payload, timeout=2.0)
            except Exception as err:
                print(f"[sim_bridge] PX4 telemetry post failed: {err}")
    finally:
        vel_task.cancel()


async def run_simulator(
    api_url: str = DEFAULT_API_URL,
    rate_hz: float = 2.5,
    use_px4_sitl: bool = USE_PX4_SITL,
    mavlink_url: str = PX4_MAVLINK_URL,
    include_intruder_with_px4: bool = True,
) -> None:
    scenario = SyntheticScenario()
    shared = {"paused": False, "rate_hz": rate_hz}

    mode_label = f"PX4 SITL ({mavlink_url})" if use_px4_sitl else "Synthetic Dual-Track"
    print(f"[sim_bridge] Starting {mode_label} -> {api_url}/telemetry @ {rate_hz:.1f} Hz")

    async with httpx.AsyncClient() as client:
        poll_task = asyncio.create_task(
            _poll_sim_control(client, api_url, shared, scenario)
        )
        px4_task: Optional[asyncio.Task] = None
        if use_px4_sitl:
            px4_task = asyncio.create_task(
                _run_px4_sitl_cooperative(client, api_url, mavlink_url, shared)
            )

        try:
            while True:
                dt = 1.0 / max(0.5, min(shared["rate_hz"], 10.0))
                if not shared["paused"]:
                    payloads = []
                    if not use_px4_sitl:
                        payloads.append(scenario.step_cooperative(dt))
                    if (not use_px4_sitl) or include_intruder_with_px4:
                        payloads.append(scenario.step_intruder(dt))

                    for payload in payloads:
                        try:
                            await client.post(
                                f"{api_url}/telemetry", json=payload, timeout=2.0
                            )
                        except Exception as err:
                            print(f"[sim_bridge] Backend unreachable ({err}); retrying...")
                await asyncio.sleep(dt)
        finally:
            poll_task.cancel()
            if px4_task is not None:
                px4_task.cancel()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Dual-mode UAV Telemetry Simulator (Synthetic + PX4 SITL MAVLink)"
    )
    parser.add_argument("--api", default=DEFAULT_API_URL, help="FastAPI backend base URL")
    parser.add_argument("--rate", type=float, default=2.5, help="Telemetry rate in Hz (2–5 Hz)")
    parser.add_argument(
        "--px4",
        action="store_true",
        default=USE_PX4_SITL,
        help="Connect cooperative track to PX4 SITL via MAVSDK",
    )
    parser.add_argument(
        "--mavlink-url",
        default=PX4_MAVLINK_URL,
        help="PX4 SITL MAVLink connection URL (default: udp://:14540)",
    )
    parser.add_argument(
        "--no-intruder",
        action="store_true",
        help="Disable synthetic intruder when running in --px4 mode",
    )
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    try:
        asyncio.run(
            run_simulator(
                api_url=args.api.rstrip("/"),
                rate_hz=args.rate,
                use_px4_sitl=args.px4,
                mavlink_url=args.mavlink_url,
                include_intruder_with_px4=not args.no_intruder,
            )
        )
    except KeyboardInterrupt:
        print("\n[sim_bridge] Stopped.")
