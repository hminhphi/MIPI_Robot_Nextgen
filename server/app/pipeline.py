from __future__ import annotations

import asyncio
import logging
from typing import Optional, Tuple

from .config import get_settings
from .llm_service import get_llm_service
from .session_manager import SessionRecord, session_manager
from .stt_service import get_stt_service

logger = logging.getLogger("voice_ws_server.pipeline")


async def process_session_audio(record: SessionRecord, audio_bytes: bytes) -> Tuple[Optional[str], Optional[str]]:
    if not audio_bytes:
        logger.warning("No audio captured for device %s", record.device_id)
        return None, None

    loop = asyncio.get_running_loop()
    settings = get_settings()
    stt_service = get_stt_service()
    transcript = await loop.run_in_executor(
        None,
        stt_service.transcribe,
        audio_bytes,
        record.sample_rate,
        record.channels,
    )
    if transcript:
        record.transcript = transcript
        session_manager.update_analysis(record.device_id, transcript=transcript)
        logger.info("Transcript for %s: %s", record.device_id, transcript)
    else:
        logger.info("Empty transcript for %s", record.device_id)

    llm_response: Optional[str] = None
    if transcript:
        llm_service = get_llm_service()
        prompt = f"User said: {transcript}\nProvide guidance for the robot."
        if settings.llm_backend == "mock":
            llm_response = llm_service.respond(prompt)
        else:
            llm_response = await loop.run_in_executor(None, llm_service.respond, prompt)
        record.llm_response = llm_response
        session_manager.update_analysis(record.device_id, llm_response=llm_response)
        logger.info("LLM response for %s: %s", record.device_id, llm_response)

    return transcript, llm_response
