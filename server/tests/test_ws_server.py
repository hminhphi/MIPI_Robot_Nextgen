from __future__ import annotations

import json
import os

from fastapi.testclient import TestClient

from server.app.config import get_settings
from server.app.main import app
from server.app.session_manager import session_manager
from server.app.stt_service import get_stt_service
from server.app.llm_service import get_llm_service


def setup_function() -> None:  # pytest hook
    session_manager.reset()
    os.environ["VOICE_WS_AUTH_TOKEN"] = "secret-token"
    os.environ["VOICE_WS_SAVE_AUDIO"] = "0"
    os.environ["VOICE_WS_PATH"] = "/ws/audio"
    os.environ["VOICE_WS_STT_BACKEND"] = "mock"
    os.environ["VOICE_WS_LLM_BACKEND"] = "mock"
    get_settings.cache_clear()
    get_stt_service.cache_clear()
    get_llm_service.cache_clear()


def test_ws_hello_and_binary_stream(tmp_path, monkeypatch) -> None:
    monkeypatch.setenv("VOICE_WS_SAVE_AUDIO", "0")
    monkeypatch.setenv("VOICE_WS_AUTH_TOKEN", "secret-token")
    get_settings.cache_clear()
    assert get_settings().llm_backend == "mock"
    assert get_settings().stt_backend == "mock"

    client = TestClient(app)

    headers = {"Authorization": "secret-token", "Device-Id": "ABC123"}
    hello = {
        "type": "hello",
        "device_id": "ABC123",
        "sample_rate": 16000,
        "channels": 1,
        "frame_bytes": 320,
        "confidence": 0.9,
        "command_id": 42,
    }

    with client.websocket_connect("/ws/audio", headers=headers) as websocket:
        websocket.send_text(json.dumps(hello))
        ack = websocket.receive_json()
        assert ack["type"] == "hello_ack"
        websocket.send_bytes(b"\x01" * 320)

    history = session_manager.session_history(limit=1)
    assert len(history) == 1
    record = history[0]
    assert record["device_id"] == "ABC123"
    assert record["frames_received"] == 1
    assert record["bytes_received"] == 320
    assert record["transcript"] == "mock transcript"
    assert record["llm_response"].startswith("mock response to:")
