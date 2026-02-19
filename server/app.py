from __future__ import annotations
import os
import time
import asyncio
import random
import threading
from typing import Dict, Optional

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Header
from fastapi.responses import JSONResponse, StreamingResponse
from pydantic import BaseModel, Field

# Optional CARLA imports will be attempted only if USE_CARLA=1
# OpenCV/Numpy are used to encode frames as JPEG for MJPEG streaming
import numpy as np
import cv2

# ---------------------------
# Config (environment-driven)
# ---------------------------
COMMAND_RATE_HZ = int(os.getenv("COMMAND_RATE_HZ", "30"))
MAX_STEERING_PERCENT = float(os.getenv("MAX_STEERING_PERCENT", "60"))
MAX_ACCELERATION_PERCENT = float(os.getenv("MAX_ACCELERATION_PERCENT", "20"))
MAX_BRAKE_PERCENT = float(os.getenv("MAX_BRAKE_PERCENT", "100"))
LINK_TIMEOUT_MS = int(os.getenv("LINK_TIMEOUT_MS", "200"))

# demo auth: allow browsers to send token via query string
RELAX_AUTH = os.getenv("RELAX_AUTH", "1") == "1"

# simulated degraded link
SIM_PACKET_LOSS = float(os.getenv("SIM_PACKET_LOSS", "0.0"))
SIM_JITTER_MS = int(os.getenv("SIM_JITTER_MS", "0"))
SIM_LATENCY_MS = int(os.getenv("SIM_LATENCY_MS", "0"))

# CARLA bridge
USE_CARLA = os.getenv("USE_CARLA", "0") == "1"
CARLA_HOST = os.getenv("CARLA_HOST", "127.0.0.1")
CARLA_PORT = int(os.getenv("CARLA_PORT", "2000"))
CARLA_ROLE_NAME = os.getenv("CARLA_ROLE_NAME", "remote_ego")

# ---------------------------
# Models
# ---------------------------
class ControlInputs(BaseModel):
    steeringPercent: float = Field(..., ge=-100, le=100)
    accelerationPercent: float = Field(..., ge=0, le=100)
    brakePercent: float = Field(..., ge=0, le=100)

class ControlInputMsg(BaseModel):
    type: str = "CONTROL_INPUT"
    sessionId: str
    seq: int
    timestamp: str
    inputs: ControlInputs

class OperatorStateMsg(BaseModel):
    type: str = "SET_OPERATOR_STATE"
    sessionId: str
    state: str  # ENGAGED / DISENGAGED
    timestamp: str

class SessionState:
    def __init__(self, session_id: str):
        self.session_id = session_id
        self.engaged = False
        self.last_seq = -1
        self.last_rx_time = time.time()
        self.safe_mode = False
        self.last_applied = {"steeringPercent": 0.0, "accelerationPercent": 0.0, "brakePercent": 0.0}

# ---------------------------
# Helpers
# ---------------------------
app = FastAPI(title="Remote Control Service (Sim)")
sessions: Dict[str, SessionState] = {}

latest_frame = None
frame_lock = threading.Lock()


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def normalize_for_carla(applied: Dict[str, float]) -> Dict[str, float]:
    return {
        "steer": applied["steeringPercent"] / 100.0,
        "throttle": applied["accelerationPercent"] / 100.0,
        "brake": applied["brakePercent"] / 100.0,
    }

async def simulate_network_conditions() -> bool:
    if SIM_LATENCY_MS > 0:
        await asyncio.sleep(SIM_LATENCY_MS / 1000)
    if SIM_JITTER_MS > 0:
        await asyncio.sleep(random.randint(0, SIM_JITTER_MS) / 1000)
    if SIM_PACKET_LOSS > 0 and random.random() < SIM_PACKET_LOSS:
        return False
    return True

async def watchdog(ws: WebSocket, state: SessionState):
    timeout_s = LINK_TIMEOUT_MS / 1000.0
    while True:
        await asyncio.sleep(max(0.05, timeout_s / 2))
        now = time.time()
        if now - state.last_rx_time > timeout_s and not state.safe_mode:
            state.safe_mode = True
            applied = {"steeringPercent": 0.0, "accelerationPercent": 0.0, "brakePercent": 100.0}
            state.last_applied = applied
            try:
                carla_apply(applied)
            except Exception:
                pass
            await ws.send_json({
                "type": "EVENT",
                "event": "LINK_DEGRADED",
                "details": {"reason": "timeout", "timeoutMs": LINK_TIMEOUT_MS},
                "timestamp": time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
            })
        elif state.safe_mode and (now - state.last_rx_time) <= timeout_s and state.engaged:
            state.safe_mode = False
            await ws.send_json({
                "type": "EVENT",
                "event": "SAFE_MODE",
                "details": {"active": False},
                "timestamp": time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
            })

# ---------------------------
# CARLA bridge (lazy-init)
# ---------------------------
carla_client = None
carla_world = None
carla_vehicle = None
carla_camera = None


def carla_connect_if_needed():
    global carla_client, carla_world, carla_vehicle, carla_camera
    if not USE_CARLA:
        return
    if carla_client is not None:
        return
    try:
        import carla  # type: ignore
    except Exception as e:
        raise RuntimeError("CARLA Python API not installed or not found") from e

    carla_client = carla.Client(CARLA_HOST, CARLA_PORT)
    carla_client.set_timeout(3.0)
    carla_world = carla_client.get_world()

    # find vehicle by role_name
    actors = carla_world.get_actors().filter('vehicle.*')
    for a in actors:
        try:
            if a.attributes.get('role_name') == CARLA_ROLE_NAME:
                carla_vehicle = a
                break
        except Exception:
            continue
    if carla_vehicle is None:
        raise RuntimeError(f"Vehicle with role_name='{CARLA_ROLE_NAME}' not found. Use scripts/spawn_vehicle.py")

    # spawn & attach RGB camera
    bp_lib = carla_world.get_blueprint_library()
    cam_bp = bp_lib.find('sensor.camera.rgb')
    cam_bp.set_attribute('image_size_x', '640')
    cam_bp.set_attribute('image_size_y', '360')
    cam_bp.set_attribute('fov', '110')

    cam_transform = carla.Transform(carla.Location(x=1.2, z=1.6))
    carla_camera = carla_world.spawn_actor(cam_bp, cam_transform, attach_to=carla_vehicle)

    def _on_image(image):
        global latest_frame
        try:
            arr = np.frombuffer(image.raw_data, dtype=np.uint8)
            arr = arr.reshape((image.height, image.width, 4))[:, :, :3]
            ok, jpeg = cv2.imencode('.jpg', arr)
            if ok:
                with frame_lock:
                    latest_frame = jpeg.tobytes()
        except Exception:
            pass

    carla_camera.listen(_on_image)


def carla_apply(applied: Dict[str, float]):
    if not USE_CARLA:
        return
    if carla_client is None:
        carla_connect_if_needed()
    if carla_vehicle is None:
        return
    import carla  # type: ignore
    ctrl = carla.VehicleControl()
    n = normalize_for_carla(applied)
    ctrl.steer = float(max(-1.0, min(1.0, n['steer'])))
    ctrl.throttle = float(max(0.0, min(1.0, n['throttle'])))
    ctrl.brake = float(max(0.0, min(1.0, n['brake'])))
    carla_vehicle.apply_control(ctrl)

# ---------------------------
# Lifecycle
# ---------------------------
@app.on_event("startup")
async def on_startup():
    if USE_CARLA:
        try:
            carla_connect_if_needed()
            print("[CARLA] Bridge initialized, vehicle and camera ready.")
        except Exception as e:
            print(f"[CARLA] Bridge disabled: {e}")

# ---------------------------
# REST endpoints
# ---------------------------
@app.get("/control/constraints")
def get_constraints():
    return {
        "maxSteeringPercent": MAX_STEERING_PERCENT,
        "maxAccelerationPercent": MAX_ACCELERATION_PERCENT,
        "maxBrakePercent": MAX_BRAKE_PERCENT,
        "commandRateHz": COMMAND_RATE_HZ,
    }

@app.post("/control/emergency-stop")
def emergency_stop(sessionId: Optional[str] = None):
    if sessionId and sessionId in sessions:
        st = sessions[sessionId]
        st.safe_mode = True
        st.last_applied = {"steeringPercent": 0.0, "accelerationPercent": 0.0, "brakePercent": 100.0}
    try:
        carla_apply({"steeringPercent": 0.0, "accelerationPercent": 0.0, "brakePercent": 100.0})
    except Exception:
        pass
    return JSONResponse({"status": "OK", "applied": {"steeringPercent": 0, "accelerationPercent": 0, "brakePercent": 100}})

@app.get("/video")
async def video_feed():
    async def frame_gen():
        while True:
            # If no camera yet, yield a small black frame to keep the connection alive
            with frame_lock:
                frame = latest_frame
            if frame is None:
                # 640x360 black JPEG
                img = np.zeros((360, 640, 3), dtype=np.uint8)
                ok, jpeg = cv2.imencode('.jpg', img)
                frame_out = jpeg.tobytes() if ok else b''
            else:
                frame_out = frame
            yield (b"--frame\r\n" b"Content-Type: image/jpeg\r\n\r\n" + frame_out + b"\r\n")
            await asyncio.sleep(0.033)  # ~30 FPS

    return StreamingResponse(frame_gen(), media_type="multipart/x-mixed-replace; boundary=frame")

# ---------------------------
# WebSocket endpoint
# ---------------------------
@app.websocket("/control")
async def control_ws(
    ws: WebSocket,
    authorization: Optional[str] = Header(default=None),
    x_session_id: Optional[str] = Header(default=None),
):
    await ws.accept()

    # Authorization policy (demo): accept header OR ?token=... OR RELAX_AUTH
    token_qs = ws.query_params.get('token')
    if authorization is None and token_qs is None and not RELAX_AUTH:
        await ws.send_json({
            "type": "EVENT",
            "event": "SESSION_TERMINATED",
            "details": {"reason": "missing Authorization"},
            "timestamp": time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
        })
        await ws.close(code=4401)
        return

    state: Optional[SessionState] = None
    watchdog_task: Optional[asyncio.Task] = None

    try:
        while True:
            msg = await ws.receive_json()
            mtype = msg.get("type")

            sid = msg.get("sessionId")
            if sid and sid not in sessions:
                sessions[sid] = SessionState(sid)
            if sid:
                state = sessions[sid]
                state.last_rx_time = time.time()
                if watchdog_task is None:
                    watchdog_task = asyncio.create_task(watchdog(ws, state))

            # simulate degraded network *before* processing
            ok_link = await simulate_network_conditions()
            if not ok_link:
                # drop packet silently to emulate real loss
                continue

            if mtype == "SET_OPERATOR_STATE":
                parsed = OperatorStateMsg.model_validate(msg)
                if state is None:
                    continue
                state.engaged = (parsed.state == "ENGAGED")
                if not state.engaged:
                    applied = {"steeringPercent": 0.0, "accelerationPercent": 0.0, "brakePercent": 0.0}
                    state.last_applied = applied
                    try:
                        carla_apply(applied)
                    except Exception:
                        pass
                await ws.send_json({
                    "type": "ACK",
                    "sessionId": parsed.sessionId,
                    "seq": msg.get("seq", -1),
                    "accepted": True,
                    "applied": state.last_applied,
                })

            elif mtype == "CONTROL_INPUT":
                parsed = ControlInputMsg.model_validate(msg)
                if state is None:
                    continue

                if parsed.seq <= state.last_seq:
                    await ws.send_json({
                        "type": "ACK",
                        "sessionId": parsed.sessionId,
                        "seq": parsed.seq,
                        "accepted": False,
                        "applied": state.last_applied,
                    })
                    continue
                state.last_seq = parsed.seq

                if not state.engaged:
                    applied = {"steeringPercent": 0.0, "accelerationPercent": 0.0, "brakePercent": 0.0}
                    state.last_applied = applied
                    await ws.send_json({
                        "type": "ACK",
                        "sessionId": parsed.sessionId,
                        "seq": parsed.seq,
                        "accepted": False,
                        "applied": applied,
                    })
                    continue

                applied = {
                    "steeringPercent": clamp(parsed.inputs.steeringPercent, -MAX_STEERING_PERCENT, MAX_STEERING_PERCENT),
                    "accelerationPercent": clamp(parsed.inputs.accelerationPercent, 0.0, MAX_ACCELERATION_PERCENT),
                    "brakePercent": clamp(parsed.inputs.brakePercent, 0.0, MAX_BRAKE_PERCENT),
                }
                if applied["brakePercent"] > 0 and applied["accelerationPercent"] > 0:
                    applied["accelerationPercent"] = 0.0

                state.last_applied = applied
                state.safe_mode = False

                try:
                    carla_apply(applied)
                except Exception:
                    pass

                await ws.send_json({
                    "type": "ACK",
                    "sessionId": parsed.sessionId,
                    "seq": parsed.seq,
                    "accepted": True,
                    "applied": applied,
                })

            else:
                await ws.send_json({
                    "type": "EVENT",
                    "event": "SESSION_TERMINATED",
                    "details": {"reason": f"unknown message type: {mtype}"},
                    "timestamp": time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
                })
                await ws.close(code=4400)
                return

    except WebSocketDisconnect:
        return
    except Exception as e:
        try:
            await ws.send_json({
                "type": "EVENT",
                "event": "SESSION_TERMINATED",
                "details": {"reason": str(e)},
                "timestamp": time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
            })
        except Exception:
            pass
        try:
            await ws.close(code=1011)
        except Exception:
            pass
    finally:
        if watchdog_task:
            watchdog_task.cancel()
