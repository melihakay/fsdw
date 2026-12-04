"""MCAP recording reader backed by the official `mcap` package."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Iterator

from mcap.reader import make_reader


class McapReader:
    """Reads metadata, channels, and decoded JSON messages via `mcap.reader.make_reader`."""

    def __init__(self, path: Path) -> None:
        self.path = Path(path)
        self.metadata: dict[str, dict[str, str]] = {}
        self.channels: dict[int, dict[str, Any]] = {}
        self._load_header_info()

    def _load_header_info(self) -> None:
        with self.path.open("rb") as fp:
            reader = make_reader(fp)
            summary = reader.get_summary()
            if summary is not None:
                for ch_id, ch in summary.channels.items():
                    self.channels[ch_id] = {
                        "schema_id": ch.schema_id,
                        "topic": ch.topic,
                        "encoding": ch.message_encoding,
                    }
            for meta in reader.iter_metadata():
                self.metadata[meta.name] = dict(meta.metadata)

    def iter_messages(self, log_time_order: bool = True) -> Iterator[tuple[str, int, dict[str, Any]]]:
        """Yields (topic, log_time_ns, decoded_json_payload) for all JSON-encoded channels."""
        with self.path.open("rb") as fp:
            reader = make_reader(fp)
            for _schema, channel, message in reader.iter_messages(log_time_order=log_time_order):
                if channel.message_encoding == "json":
                    payload = json.loads(message.data.decode("utf-8"))
                    yield channel.topic, int(message.log_time), payload

    def read_by_topic(self, log_time_order: bool = True) -> dict[str, list[tuple[int, dict[str, Any]]]]:
        grouped: dict[str, list[tuple[int, dict[str, Any]]]] = {}
        for topic, t_ns, payload in self.iter_messages(log_time_order=log_time_order):
            grouped.setdefault(topic, []).append((t_ns, payload))
        return grouped
