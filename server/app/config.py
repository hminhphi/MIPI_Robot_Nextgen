from __future__ import annotations

import os
from functools import lru_cache
from pathlib import Path
from pydantic import BaseModel, Field


class Settings(BaseModel):
    """Runtime configuration for the WebSocket server."""

    ws_path: str = Field(default="/ws/audio")
    auth_token: str | None = Field(default=None)
    hello_timeout_s: float = Field(default=5.0)
    save_audio: bool = Field(default=False)
    save_root: Path = Field(default_factory=lambda: Path("server_sessions"))
    stt_backend: str = Field(default="faster_whisper")
    stt_model_path: Path = Field(default_factory=lambda: Path("models/faster-whisper-tiny"))
    stt_language: str = Field(default="en")
    llm_backend: str = Field(default="llama_cpp")
    llm_model_path: Path = Field(default_factory=lambda: Path("models/TinyLlama-1.1B-Chat.gguf"))
    llm_max_tokens: int = Field(default=256)
    llm_temperature: float = Field(default=0.1)
    llm_system_prompt: str = Field(
        default="You are a concise robotics assistant. Reply with one helpful sentence."
    )

    @classmethod
    def from_environment(cls) -> "Settings":
        save_audio = os.getenv("VOICE_WS_SAVE_AUDIO", "0") in {"1", "true", "TRUE"}
        save_root = Path(os.getenv("VOICE_WS_SAVE_ROOT", "server_sessions"))
        auth_token = os.getenv("VOICE_WS_AUTH_TOKEN")
        ws_path = os.getenv("VOICE_WS_PATH", "/ws/audio")
        hello_timeout_s = float(os.getenv("VOICE_WS_HELLO_TIMEOUT", "5.0"))
        stt_backend = os.getenv("VOICE_WS_STT_BACKEND", "faster_whisper")
        stt_model_path = Path(os.getenv("VOICE_WS_STT_MODEL_PATH", "models/faster-whisper-tiny"))
        stt_language = os.getenv("VOICE_WS_STT_LANGUAGE", "en")
        llm_backend = os.getenv("VOICE_WS_LLM_BACKEND", "llama_cpp")
        llm_model_path = Path(
            os.getenv("VOICE_WS_LLM_MODEL_PATH", "models/TinyLlama-1.1B-Chat.gguf")
        )
        llm_max_tokens = int(os.getenv("VOICE_WS_LLM_MAX_TOKENS", "256"))
        llm_temperature = float(os.getenv("VOICE_WS_LLM_TEMPERATURE", "0.1"))
        llm_system_prompt = os.getenv(
            "VOICE_WS_LLM_SYSTEM_PROMPT",
            "You are a concise robotics assistant. Reply with one helpful sentence.",
        )
        settings = cls(
            ws_path=ws_path,
            auth_token=auth_token,
            hello_timeout_s=hello_timeout_s,
            save_audio=save_audio,
            save_root=save_root,
            stt_backend=stt_backend,
            stt_model_path=stt_model_path,
            stt_language=stt_language,
            llm_backend=llm_backend,
            llm_model_path=llm_model_path,
            llm_max_tokens=llm_max_tokens,
            llm_temperature=llm_temperature,
            llm_system_prompt=llm_system_prompt,
        )
        if settings.save_audio:
            settings.save_root.mkdir(parents=True, exist_ok=True)
        return settings


@lru_cache
def get_settings() -> Settings:
    """Retrieve cached settings instance (cleared in tests when needed)."""

    return Settings.from_environment()
