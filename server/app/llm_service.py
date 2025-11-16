from __future__ import annotations

import logging
from functools import lru_cache
from typing import Protocol

from .config import Settings, get_settings

logger = logging.getLogger("voice_ws_server.llm")


class LLMBackend(Protocol):
    def respond(self, message: str) -> str:
        ...


class MockLLMBackend:
    def respond(self, message: str) -> str:
        return f"mock response to: {message.strip()}"


class LlamaCppBackend:
    def __init__(self, settings: Settings) -> None:
        from llama_cpp import Llama

        self._settings = settings
        self._llama = Llama(
            model_path=str(settings.llm_model_path),
            n_ctx=2048,
            n_gpu_layers=0,
            logits_all=False,
        )
        logger.info("Loaded llama.cpp model from %s", settings.llm_model_path)

    def respond(self, message: str) -> str:
        prompt_messages = [
            {"role": "system", "content": self._settings.llm_system_prompt},
            {"role": "user", "content": message},
        ]
        result = self._llama.create_chat_completion(
            messages=prompt_messages,
            max_tokens=self._settings.llm_max_tokens,
            temperature=self._settings.llm_temperature,
        )
        return result["choices"][0]["message"]["content"].strip()


class LLMService:
    def __init__(self, backend: LLMBackend) -> None:
        self._backend = backend

    def respond(self, prompt: str) -> str:
        return self._backend.respond(prompt)


@lru_cache
def get_llm_service() -> LLMService:
    settings = get_settings()
    logger.info("Initializing LLM service with backend: %s", settings.llm_backend)
    if settings.llm_backend == "mock":
        backend = MockLLMBackend()
    else:
        backend = LlamaCppBackend(settings)
    return LLMService(backend)
