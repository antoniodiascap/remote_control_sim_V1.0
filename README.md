# Remote Control Simulation (WebSocket) + CARLA Bridge — English Version

This project provides a **continuous-intent remote control** simulation over **WebSocket** with:

- Messages `CONTROL_INPUT` and `SET_OPERATOR_STATE` (dead‑man switch)
- Server replies `ACK` and `EVENT`
- REST: `GET /control/constraints` and `POST /control/emergency-stop`
- Safety rules (clamping, timeout watchdog, mutually exclusive accel/brake)
- **Network degradation simulation** (latency, jitter, packet loss)
- **MJPEG video streaming** from a CARLA camera at `/video`
- Optional **CARLA bridge** to apply steer/throttle/brake to a simulated vehicle

> Message shapes and behavior follow your draft API and flow documents. (See alignment notes in this README.)

## Requirements

- Python 3.10+
- (Optional) CARLA simulator running locally (often `127.0.0.1:2000`).

## Quick start (server only)

```bash
cd server
python -m venv .venv
# Windows: .venv\Scripts\activate
# Linux/Mac: source .venv/bin/activate
pip install -r requirements.txt
uvicorn app:app --reload --host 0.0.0.0 --port 8080
```

Then open `frontend/index.html` in your browser and use:
- WebSocket URL: `ws://localhost:8080/control`
- Token: any value (the demo accepts `?token=...` query param)
- Video URL: `http://localhost:8080/video`

## Run with CARLA (optional)

1. Launch CARLA.
2. (Optional) Spawn a vehicle with a fixed `role_name`:

```bash
cd ..  # project root
pip install carla==0.9.15  # or the wheel matching your CARLA build
python scripts/spawn_vehicle.py
```

3. Set environment variables for the server and start it:

```bash
cd server
export USE_CARLA=1
export CARLA_HOST=127.0.0.1
export CARLA_PORT=2000
export CARLA_ROLE_NAME=remote_ego
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
uvicorn app:app --reload --host 0.0.0.0 --port 8080
```

When the server connects to CARLA, it will locate the vehicle by `role_name`, spawn and attach a front camera to it, and expose an **MJPEG stream** at `/video`.

## Frontend controls

- **Left/Right Arrow** — steering
- **W / S** — accelerate / brake
- **Space (hold)** — dead‑man switch (`ENGAGED` while pressed)

The client sends `CONTROL_INPUT` at ~30 Hz while the WebSocket is open. Releasing **Space** or missing packets > `LINK_TIMEOUT_MS` (default **200 ms**) triggers **safe mode** (neutral commands or hard brake depending on the situation).

## Network degradation simulation

You can simulate poor links with environment variables:

```bash
export SIM_LATENCY_MS=150   # base latency (ms)
export SIM_JITTER_MS=60     # extra random delay (0..60ms)
export SIM_PACKET_LOSS=0.1  # 10% random drops
export LINK_TIMEOUT_MS=250  # watchdog timeout
```

## Alignment with your draft

- Continuous intent, WebSocket channel, normalized percentages, `ACK/EVENT`, constraints endpoint, emergency stop: **implemented**.
- Safe‑mode on link degradation/loss and notifications: **implemented**.
- MJPEG video stream to operator: **implemented**.

## Notes & sources

- CARLA simulator (open source) is widely used for autonomous driving research and supports vehicle control and sensors (camera). This project uses CARLA’s Python API for steering/throttle/brake and RGB camera streaming.  
- Teleoperation architecture and continuous-intent control patterns align with state‑of‑the‑art open source teleoperation stacks.

