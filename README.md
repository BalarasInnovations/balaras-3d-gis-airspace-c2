# UAV Tracking & 3D GIS C2 Platform — Phase 1: Simulation POC

Self-contained, single-repository Proof of Concept demonstrating real-time 3D airspace situational awareness, dual cooperative / non-cooperative target tracking with a 3D ENU Kalman filter, stateful Shapely geofence intrusion alerts, and zero-hardware / PX4 SITL emulation.

See [`IMPLEMENTATION_PLAN.md`](./IMPLEMENTATION_PLAN.md) for the complete reconciled architecture and data contracts.

---

## Quickstart (Zero-Hardware Synthetic Mode)

### 1. Create virtual environment & install dependencies

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

### 2. Start the FastAPI C2 Backend (Terminal 1)

```powershell
uvicorn backend.app:app --host 127.0.0.1 --port 8000
```

### 3. Start the Dual-Track Telemetry Simulator (Terminal 2)

```powershell
python simulator/sim_bridge.py --rate 2.5
```

### 4. Open the 3D Tactical C2 UI

Navigate to **http://127.0.0.1:8000** in your browser.

- **Cyan UAV (`UAV-FRIENDLY-01`)**: Cooperative patrol orbit inside the authorized corridor with advisory logging.
- **Pulsing Red Target (`UNID-RADAR-99`)**: Non-cooperative intruder crossing the 0–300m AGL restricted NFZ (`17.4435° N, 78.3772° E`), smoothed by the 3D ENU Kalman filter (toggle **Raw Radar: ON/OFF** to compare noisy returns vs. filtered trajectory).
- **Interactive Controls**: Trigger immediate intruder incursion, pause/resume, reset trails, toggle Web Audio intrusion chime, and switch 3D camera views.

---

## Running Automated Tests

```powershell
pytest -v
```

---

## Switching to Live PX4 SITL (`USE_PX4_SITL = True`)

No backend or frontend changes are required.

1. Install optional MAVSDK dependency:
   ```powershell
   pip install -r requirements-px4.txt
   ```
2. Run PX4 SITL (on Windows, run PX4 SITL inside **WSL2** or **Docker** exposing UDP port `14540`).
3. Launch the simulator in PX4 mode:
   ```powershell
   python simulator/sim_bridge.py --px4 --mavlink-url udp://:14540
   ```
   *(Or set `USE_PX4_SITL = True` in `simulator/sim_bridge.py` / environment variable `USE_PX4_SITL=true`.)*
