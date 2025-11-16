from __future__ import annotations

from dataclasses import dataclass, field, asdict
from datetime import datetime, timezone
from threading import Lock
from typing import Dict, List, Optional


@dataclass
class SessionRecord:
    device_id: str
    command_id: int
    sample_rate: int
    channels: int
    frame_bytes: int
    confidence: float
    started_at: datetime = field(default_factory=lambda: datetime.now(timezone.utc))
    last_frame_at: Optional[datetime] = None
    frames_received: int = 0
    bytes_received: int = 0
    transcript: Optional[str] = None
    llm_response: Optional[str] = None

    def to_dict(self) -> Dict[str, object]:
        record = asdict(self)
        record["started_at"] = self.started_at.isoformat()
        record["last_frame_at"] = self.last_frame_at.isoformat() if self.last_frame_at else None
        return record


class SessionManager:
    def __init__(self) -> None:
        self._active: Dict[str, SessionRecord] = {}
        self._history: List[SessionRecord] = []
        self._lock = Lock()

    def start_session(
        self,
        *,
        device_id: str,
        command_id: int,
        sample_rate: int,
        channels: int,
        frame_bytes: int,
        confidence: float,
    ) -> SessionRecord:
        record = SessionRecord(
            device_id=device_id,
            command_id=command_id,
            sample_rate=sample_rate,
            channels=channels,
            frame_bytes=frame_bytes,
            confidence=confidence,
        )
        with self._lock:
            self._active[device_id] = record
        return record

    def increment(self, device_id: str, *, bytes_received: int) -> Optional[SessionRecord]:
        with self._lock:
            record = self._active.get(device_id)
            if not record:
                return None
            record.frames_received += 1
            record.bytes_received += bytes_received
            record.last_frame_at = datetime.now(timezone.utc)
            return record

    def stop_session(self, device_id: str) -> Optional[SessionRecord]:
        with self._lock:
            record = self._active.pop(device_id, None)
            if record:
                self._history.append(record)
            return record

    def active_sessions(self) -> List[Dict[str, object]]:
        with self._lock:
            return [record.to_dict() for record in self._active.values()]

    def session_history(self, limit: int = 20) -> List[Dict[str, object]]:
        with self._lock:
            return [record.to_dict() for record in self._history[-limit:]]

    def update_analysis(
        self,
        device_id: str,
        *,
        transcript: Optional[str] = None,
        llm_response: Optional[str] = None,
    ) -> Optional[SessionRecord]:
        with self._lock:
            record = self._active.get(device_id)
            if not record:
                return None
            if transcript is not None:
                record.transcript = transcript
            if llm_response is not None:
                record.llm_response = llm_response
            return record

    def reset(self) -> None:
        with self._lock:
            self._active.clear()
            self._history.clear()


session_manager = SessionManager()
