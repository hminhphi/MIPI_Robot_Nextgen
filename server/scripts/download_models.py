#!/usr/bin/env python3
"""Download Whisper and TinyLlama models if they're missing.

This script runs once at container build or startup to ensure the models
exist in the expected paths before the server tries to load them.
"""
from __future__ import annotations

import logging
import sys
from pathlib import Path

logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
logger = logging.getLogger(__name__)


def download_whisper_model(model_dir: Path, model_name: str = "tiny") -> None:
    """Download faster-whisper model if not already cached."""
    # Check if model.bin exists in the target directory
    model_bin = model_dir / "model.bin"
    if model_bin.exists():
        logger.info("Whisper model already exists at %s", model_dir)
        return

    logger.info("Downloading faster-whisper model '%s' to %s...", model_name, model_dir)
    model_dir.parent.mkdir(parents=True, exist_ok=True)

    try:
        from faster_whisper import WhisperModel

        # Download to models directory which acts as cache_dir
        # This will create models/models--Systran--faster-whisper-{model_name}
        _ = WhisperModel(model_name, download_root=str(model_dir.parent))
        logger.info("✅ Whisper model downloaded successfully")
    except Exception as exc:
        logger.exception("Failed to download Whisper model: %s", exc)
        sys.exit(1)


def download_tinyllama_model(model_path: Path) -> None:
    """Download TinyLlama GGUF if not already present."""
    if model_path.exists():
        logger.info("LLM model already exists at %s", model_path)
        return

    logger.info("Downloading TinyLlama GGUF to %s...", model_path)
    model_path.parent.mkdir(parents=True, exist_ok=True)

    try:
        import urllib.request

        url = "https://huggingface.co/TheBloke/TinyLlama-1.1B-Chat-v1.0-GGUF/resolve/main/tinyllama-1.1b-chat-v1.0.Q4_K_M.gguf"
        urllib.request.urlretrieve(url, model_path)
        logger.info("✅ TinyLlama model downloaded successfully")
    except Exception as exc:
        logger.exception("Failed to download TinyLlama model: %s", exc)
        sys.exit(1)


def main() -> None:
    models_root = Path("models")
    whisper_dir = models_root / "faster-whisper-tiny"
    llama_path = models_root / "TinyLlama-1.1B-Chat.gguf"

    download_whisper_model(whisper_dir, "tiny")
    download_tinyllama_model(llama_path)

    logger.info("All models ready")


if __name__ == "__main__":
    main()
