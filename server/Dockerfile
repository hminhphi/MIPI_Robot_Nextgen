# syntax=docker/dockerfile:1.7
FROM python:3.11-slim AS base

COPY --from=ghcr.io/astral-sh/uv:latest /uv /uvx /bin/

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    UV_LINK_MODE=copy

WORKDIR /app

# Install build essentials for native deps while keeping apt artifacts off the image layers
RUN --mount=type=cache,target=/var/lib/apt/lists \
    --mount=type=cache,target=/var/cache/apt \
    apt-get update && \
    apt-get install -y --no-install-recommends build-essential cmake git && \
    apt-get clean

FROM base AS deps

# Pre-build dependency layer per uv Docker caching guide
RUN --mount=type=cache,target=/root/.cache/uv \
    --mount=type=bind,source=pyproject.toml,target=pyproject.toml,ro \
    --mount=type=bind,source=uv.lock,target=uv.lock,ro \
    uv sync --locked --no-install-project

FROM base AS runtime

COPY --from=deps /app/.venv /app/.venv
COPY . /app

RUN --mount=type=cache,target=/root/.cache/uv \
    uv sync --locked

# Download models at build time so the container is ready to run
RUN --mount=type=cache,target=/root/.cache/huggingface \
    uv run python scripts/download_models.py

EXPOSE 8000

ENV VOICE_WS_AUTH_TOKEN=devtoken \
    VOICE_WS_SAVE_AUDIO=0 \
    VOICE_WS_STT_BACKEND=faster_whisper \
    VOICE_WS_LLM_BACKEND=llama_cpp \
    PATH="/app/.venv/bin:$PATH"

CMD ["uv", "run", "uvicorn", "app.main:app", "--host", "0.0.0.0", "--port", "8000"]
