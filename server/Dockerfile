# syntax=docker/dockerfile:1.7
FROM python:3.11-slim AS runtime

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PYTHONPATH=/app

WORKDIR /app

# Install system dependencies required for llama.cpp and faster-whisper backends
RUN apt-get update && \
    apt-get install -y --no-install-recommends build-essential cmake git && \
    rm -rf /var/lib/apt/lists/*

COPY . /app/server

WORKDIR /app/server

RUN pip install --upgrade pip && \
    pip install -e '.[dev,speech]'

EXPOSE 8000

ENV VOICE_WS_AUTH_TOKEN=devtoken \
    VOICE_WS_SAVE_AUDIO=0 \
    VOICE_WS_STT_BACKEND=mock \
    VOICE_WS_LLM_BACKEND=mock

CMD ["uvicorn", "server.app.main:app", "--host", "0.0.0.0", "--port", "8000"]
