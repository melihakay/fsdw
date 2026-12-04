"""MCAP recording writer backed by the official `mcap` package with zstd chunk compression."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from mcap.writer import CompressionType, Writer


class McapWriter:
    """Thin convenience wrapper around `mcap.writer.Writer` for FSD Workbench runs."""

    def __init__(
        self,
        path: Path,
        profile: str = "ros2",
        library: str = "fsdw-core-0.1.0",
        compression: CompressionType = CompressionType.ZSTD,
    ) -> None:
        self._path = Path(path)
        self._path.parent.mkdir(parents=True, exist_ok=True)
        self._fp = self._path.open("wb")
        self._writer = Writer(self._fp, compression=compression)
        self._writer.start(profile=profile, library=library)
        self._topic_to_channel: dict[str, int] = {}
        self._closed = False

    def add_metadata(self, name: str, metadata: dict[str, str]) -> None:
        self._writer.add_metadata(name=name, data=metadata)

    def register_json_channel(
        self,
        topic: str,
        schema_name: str,
        json_schema: dict[str, Any] | None = None,
    ) -> int:
        if topic in self._topic_to_channel:
            return self._topic_to_channel[topic]

        schema_id = self._writer.register_schema(
            name=schema_name,
            encoding="jsonschema",
            data=json.dumps(json_schema or {"type": "object"}).encode("utf-8"),
        )
        channel_id = self._writer.register_channel(
            schema_id=schema_id,
            topic=topic,
            message_encoding="json",
        )
        self._topic_to_channel[topic] = channel_id
        return channel_id

    def write_json_message(
        self,
        channel_id: int,
        time_ns: int,
        payload: dict[str, Any],
        sequence: int = 0,
    ) -> None:
        raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        self._writer.add_message(
            channel_id=channel_id,
            log_time=time_ns,
            publish_time=time_ns,
            data=raw,
            sequence=sequence,
        )

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._writer.finish()
        self._fp.close()

    def __enter__(self) -> "McapWriter":
        return self

    def __exit__(self, *args: object) -> None:
        self.close()
