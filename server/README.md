# Voice WebSocket Server

FastAPI-based reference server that accepts PCM audio from the ESP32 voice client (`voice_ws_client.c`). It validates the hello frame, enforces an optional auth token, keeps session statistics, and now performs speech-to-text plus local LLM inference on every completed session. Binary frames can optionally be persisted to disk for later inspection.

## Features
- `/ws/audio` WebSocket endpoint compatible with the ESP firmware headers and hello payload.
- Optional token check via the `Authorization` header (set `VOICE_WS_AUTH_TOKEN`).
- Active and historical session summaries via `GET /sessions` and `GET /sessions/history` (now with transcripts + LLM replies).
- Optional raw PCM recording of every session (enable with `VOICE_WS_SAVE_AUDIO=1`).
- Speech-to-text via [faster-whisper](https://github.com/SYSTRAN/faster-whisper) (default tiny model fits easily in <1 GB RAM).
- Local LLM replies through [llama.cpp](https://github.com/ggerganov/llama.cpp) bindings using a sub-3 GB chat model (default TinyLlama 1.1B).

## Model setup (fits within 3 GB RAM)

```bash
# Speech-to-text: tiny faster-whisper (~150 MB)
mkdir -p models
wget -O models/faster-whisper-tiny "https://huggingface.co/guillaumekln/faster-whisper-tiny/resolve/main/model.bin"

# Local LLM: TinyLlama 1.1B Chat GGUF (~0.8 GB)
wget -O models/TinyLlama-1.1B-Chat.gguf \
	https://huggingface.co/TheBloke/TinyLlama-1.1B-Chat-v0.6-GGUF/resolve/main/tinyllama-1.1b-chat-v0.6.Q4_K_M.gguf
```

Override paths via `VOICE_WS_STT_MODEL_PATH` and `VOICE_WS_LLM_MODEL_PATH`. When experimenting without large downloads, set `VOICE_WS_STT_BACKEND=mock` and `VOICE_WS_LLM_BACKEND=mock` to use lightweight deterministic stubs (tests default to this).

## Quick start
```bash
cd server
# Lightweight dev/test install (mock STT/LLM backends)
../venv/bin/pip install -e .[dev]

# Install speech extras when you want real faster-whisper + llama.cpp
../venv/bin/pip install -e .[speech]
../venv/bin/uvicorn server.app.main:app --reload --port 8000
```
Set these environment variables as needed:
- `VOICE_WS_AUTH_TOKEN`: token that must match the ESP's `CONFIG_VOICE_WS_AUTH_TOKEN`.
- `VOICE_WS_SAVE_AUDIO`: set to `1` to dump every stream to `server_sessions/<device>-<timestamp>.pcm`.
- `VOICE_WS_SAVE_ROOT`: override directory for PCM dumps.
- `VOICE_WS_STT_*`: configure the STT backend/model/language (see `app/config.py`).
- `VOICE_WS_LLM_*`: configure the llama.cpp backend, max tokens, and system prompt.
- For local/offline testing without the large models, set `VOICE_WS_STT_BACKEND=mock` and `VOICE_WS_LLM_BACKEND=mock` (this is what the pytest suite uses).

## Running tests
```bash
cd server
../venv/bin/pytest
```
Tests connect to the WebSocket endpoint via FastAPI's test client, run through the mocked STT/LLM pipeline, and assert that transcripts plus responses are stored in the session history.
