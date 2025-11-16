from __future__ import annotations

import asyncio
import json
import logging
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Optional

from fastapi import Depends, FastAPI, HTTPException, WebSocket, WebSocketDisconnect, status
from fastapi.responses import JSONResponse

from .config import Settings, get_settings
from .pipeline import process_session_audio
from .session_manager import session_manager

logger = logging.getLogger("voice_ws_server")
logging.basicConfig(level=logging.INFO)

app = FastAPI(title="Voice WS Server", version="0.1.0")


async def _receive_hello(websocket: WebSocket, settings: Settings) -> Dict[str, Any]:
    try:
        raw = await asyncio.wait_for(websocket.receive_text(), timeout=settings.hello_timeout_s)
    except asyncio.TimeoutError as exc:
        raise HTTPException(status_code=status.WS_1008_POLICY_VIOLATION, detail="Hello frame timeout") from exc
    try:
        payload = json.loads(raw)
    except json.JSONDecodeError as exc:
        raise HTTPException(status_code=status.WS_1003_UNSUPPORTED_DATA, detail="Invalid JSON hello") from exc

    required_fields = {"type", "device_id", "sample_rate", "channels", "frame_bytes", "confidence", "command_id"}
    if not required_fields.issubset(payload):
        raise HTTPException(status_code=status.WS_1003_UNSUPPORTED_DATA, detail="Hello frame missing fields")
    if payload.get("type") != "hello":
        raise HTTPException(status_code=status.WS_1003_UNSUPPORTED_DATA, detail="First frame must be hello")
    return payload


def _open_pcm_sink(settings: Settings, device_id: str) -> Optional[Path]:
    if not settings.save_audio:
        return None
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    path = settings.save_root / f"{device_id}_{timestamp}.pcm"
    path.open("wb").close()
    return path


@app.get("/health", response_class=JSONResponse)
async def health_check() -> Dict[str, str]:
    return {"status": "ok"}


@app.get("/sessions", response_class=JSONResponse)
async def list_sessions() -> Dict[str, Any]:
    return {"active": session_manager.active_sessions()}


@app.get("/sessions/history", response_class=JSONResponse)
async def session_history(limit: int = 20) -> Dict[str, Any]:
    return {"history": session_manager.session_history(limit=limit)}


@app.websocket("/ws/audio")
async def audio_stream(websocket: WebSocket, settings: Settings = Depends(get_settings)) -> None:
    device_id = websocket.headers.get("device-id")
    auth_header = websocket.headers.get("authorization")
    expected_token = settings.auth_token

    if expected_token and auth_header != expected_token:
        await websocket.close(code=status.WS_1008_POLICY_VIOLATION)
        logger.warning("Rejected session from %s due to auth mismatch", device_id or "unknown")
        return
    if not device_id:
        await websocket.close(code=status.WS_1008_POLICY_VIOLATION)
        logger.warning("Rejected session with missing device-id header")
        return

    await websocket.accept()

    try:
        hello = await _receive_hello(websocket, settings)
    except HTTPException as exc:
        await websocket.close(code=exc.status_code)
        logger.warning("Invalid hello from %s: %s", device_id, exc.detail)
        return

    record = session_manager.start_session(
        device_id=device_id,
        command_id=int(hello["command_id"]),
        sample_rate=int(hello["sample_rate"]),
        channels=int(hello["channels"]),
        frame_bytes=int(hello["frame_bytes"]),
        confidence=float(hello["confidence"]),
    )
    logger.info(
        "Started session %s cmd=%s conf=%.2f", record.device_id, record.command_id, record.confidence
    )

    sink_path = _open_pcm_sink(settings, device_id)
    sink_handle = sink_path.open("ab") if sink_path else None
    audio_buffer = bytearray()

    await websocket.send_json({"type": "hello_ack", "device_id": device_id})

    try:
        while True:
            message = await websocket.receive()
            if message.get("type") == "websocket.disconnect":
                break
            data = message.get("bytes")
            if data is not None:
                session_manager.increment(device_id, bytes_received=len(data))
                audio_buffer.extend(data)
                if sink_handle:
                    sink_handle.write(data)
            elif message.get("text"):
                logger.debug("Received text frame from %s: %s", device_id, message["text"])
    except WebSocketDisconnect:
        logger.info("Session %s disconnected", device_id)
    finally:
        if sink_handle:
            sink_handle.close()
        if record:
            try:
                await process_session_audio(record, bytes(audio_buffer))
            except Exception as exc:  # pragma: no cover - defensive logging
                logger.exception("Failed to process session %s: %s", device_id, exc)
            finally:
                session_manager.stop_session(device_id)
        logger.info("Stopped session %s", device_id)
