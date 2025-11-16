from __future__ import annotations

import logging
from functools import lru_cache
from typing import Protocol

import numpy as np

from .config import Settings, get_settings

logger = logging.getLogger("voice_ws_server.stt")


class SpeechToTextBackend(Protocol):
    def transcribe(self, pcm16: bytes, sample_rate: int, channels: int) -> str:
        ...


class MockSpeechToTextBackend:
    def __init__(self, response: str = "mock transcript") -> None:
        self._response = response

    def transcribe(self, pcm16: bytes, sample_rate: int, channels: int) -> str:
        return self._response


class FasterWhisperBackend:
    def __init__(self, settings: Settings) -> None:
        from faster_whisper import WhisperModel

        self._model = WhisperModel(
            settings.stt_model_name,
            device="auto",
            compute_type="int8",
            download_root="models",
        )
        self._language = settings.stt_language

    def transcribe(self, pcm16: bytes, sample_rate: int, channels: int) -> str:
        if not pcm16:
            return ""
        audio = np.frombuffer(pcm16, dtype=np.int16)
        if channels > 1:
            audio = audio.reshape((-1, channels)).mean(axis=1)
        audio = (audio.astype(np.float32) / 32768.0).copy()
        segments, _ = self._model.transcribe(
            audio,
            language=self._language,
            beam_size=1,
            vad_filter=True,
        )
        text_parts = [segment.text.strip() for segment in segments if segment.text]
        return " ".join(text_parts).strip()


class SpeechToTextService:
    def __init__(self, backend: SpeechToTextBackend) -> None:
        self._backend = backend

    def transcribe(self, pcm16: bytes, sample_rate: int, channels: int) -> str:
        return self._backend.transcribe(pcm16, sample_rate, channels)


@lru_cache
def get_stt_service() -> SpeechToTextService:
    settings = get_settings()
    if settings.stt_backend == "mock":
        backend = MockSpeechToTextBackend()
    else:
        backend = FasterWhisperBackend(settings)
        logger.info("Loaded Faster-Whisper model '%s'", settings.stt_model_name)
    return SpeechToTextService(backend)
