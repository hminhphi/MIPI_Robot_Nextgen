#!/usr/bin/env python3
"""Quick WebSocket smoke test against the voice WS server.

The script connects to the FastAPI endpoint, sends the required hello frame,
streams a few fake PCM frames, and reports success/failure. Use it to verify
that the dockerized server responds before pointing the ESP32 at it.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import secrets
from typing import Optional

import websockets
from websockets.client import ClientConnection
from websockets.exceptions import InvalidStatusCode


def _build_cli() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--url",
        default=os.environ.get("VOICE_WS_URL", "ws://127.0.0.1:8000/ws/audio"),
        help="WebSocket endpoint to probe",
    )
    parser.add_argument(
        "--device-id",
        default=os.environ.get("VOICE_WS_DEVICE_ID", secrets.token_hex(6)),
        help="Device-Id header value (defaults to random hex)",
    )
    parser.add_argument(
        "--auth-token",
        default=os.environ.get("VOICE_WS_AUTH_TOKEN", ""),
        help="Authorization header (optional)",
    )
    parser.add_argument(
        "--frames",
        type=int,
        default=10,
        help="How many fake PCM frames to stream",
    )
    parser.add_argument(
        "--frame-bytes",
        type=int,
        default=320,
        help="PCM payload bytes per frame (must match server expectation)",
    )
    parser.add_argument(
        "--sample-rate",
        type=int,
        default=16000,
        help="Sample rate advertised in hello frame",
    )
    parser.add_argument(
        "--channels",
        type=int,
        default=1,
        help="Number of channels advertised in hello frame",
    )
    parser.add_argument(
        "--command-id",
        type=int,
        default=0,
        help="Dummy command id to send in hello frame",
    )
    parser.add_argument(
        "--confidence",
        type=float,
        default=0.5,
        help="Dummy confidence score to send in hello frame",
    )
    return parser


async def _send_hello(ws: ClientConnection, args: argparse.Namespace) -> None:
    hello_payload = {
        "type": "hello",
        "device_id": args.device_id,
        "sample_rate": args.sample_rate,
        "channels": args.channels,
        "frame_bytes": args.frame_bytes,
        "confidence": args.confidence,
        "command_id": args.command_id,
    }
    await ws.send(json.dumps(hello_payload))
    hello_ack = await ws.recv()
    if isinstance(hello_ack, bytes):
        raise RuntimeError("Server responded with binary hello ack: %r" % hello_ack)
    data = json.loads(hello_ack)
    if data.get("type") != "hello_ack":
        raise RuntimeError(f"Unexpected hello ack payload: {data}")


async def _stream_audio(ws: ClientConnection, frames: int, frame_bytes: int) -> None:
    for idx in range(frames):
        payload = secrets.token_bytes(frame_bytes)
        await ws.send(payload)
        await asyncio.sleep(0)  # yield control so server can keep up


async def run_health_check(args: argparse.Namespace) -> None:
    headers = [("Device-Id", args.device_id)]
    if args.auth_token:
        headers.append(("Authorization", args.auth_token))

    try:
        async with websockets.connect(args.url, additional_headers=headers, close_timeout=5) as ws:
            await _send_hello(ws, args)
            await _stream_audio(ws, args.frames, args.frame_bytes)
    except InvalidStatusCode as exc:
        raise SystemExit(f"WebSocket handshake failed with HTTP {exc.status_code}")
    except Exception as exc:  # pragma: no cover - debugging helper
        raise SystemExit(f"WebSocket health check failed: {exc}") from exc
    else:
        print(
            "✅ Voice WS endpoint responded: url=%s frames=%d device_id=%s"
            % (args.url, args.frames, args.device_id)
        )


def main() -> None:
    parser = _build_cli()
    args = parser.parse_args()
    asyncio.run(run_health_check(args))


if __name__ == "__main__":
    main()
