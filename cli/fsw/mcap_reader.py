"""Zero-dependency MCAP v0 reader for JSON-encoded FS Workbench recordings."""

from __future__ import annotations

import json
import struct
from pathlib import Path
from typing import Any, Iterator

from fsw.mcap_writer import (
    MCAP_MAGIC,
    OP_CHANNEL,
    OP_DATA_END,
    OP_HEADER,
    OP_MESSAGE,
    OP_METADATA,
    OP_SCHEMA,
)


def _unpack_str(buf: bytes, off: int) -> tuple[str, int]:
    (n,) = struct.unpack_from("<I", buf, off)
    off += 4
    return buf[off : off + n].decode("utf-8"), off + n


def _unpack_map(buf: bytes, off: int) -> tuple[dict[str, str], int]:
    (byte_len,) = struct.unpack_from("<I", buf, off)
    off += 4
    end = off + byte_len
    out: dict[str, str] = {}
    while off < end:
        k, off = _unpack_str(buf, off)
        v, off = _unpack_str(buf, off)
        out[k] = v
    return out, end


class McapReader:
    """Reads channels, metadata, and JSON messages from an MCAP v0 file."""

    def __init__(self, path: Path) -> None:
        self.path = Path(path)
        self._raw = self.path.read_bytes()
        if len(self._raw) < 16 or self._raw[:8] != MCAP_MAGIC or self._raw[-8:] != MCAP_MAGIC:
            raise ValueError(f"Invalid MCAP magic in {self.path}")
        self.channels: dict[int, dict[str, Any]] = {}
        self.metadata: dict[str, dict[str, str]] = {}

    def iter_messages(self) -> Iterator[tuple[str, int, dict[str, Any]]]:
        """Yields (topic, log_time_ns, decoded_json_payload) across the data section."""
        buf = self._raw
        off = 8  # skip leading magic
        end = len(buf) - 8
        while off + 9 <= end:
            opcode, rec_len = struct.unpack_from("<BQ", buf, off)
            off += 9
            body = buf[off : off + rec_len]
            off += rec_len

            if opcode == OP_DATA_END:
                break
            elif opcode == OP_HEADER or opcode == OP_SCHEMA:
                continue
            elif opcode == OP_METADATA:
                name, p = _unpack_str(body, 0)
                kv, _ = _unpack_map(body, p)
                self.metadata[name] = kv
            elif opcode == OP_CHANNEL:
                ch_id, schema_id = struct.unpack_from("<HH", body, 0)
                topic, p = _unpack_str(body, 4)
                encoding, p = _unpack_str(body, p)
                self.channels[ch_id] = {
                    "schema_id": schema_id,
                    "topic": topic,
                    "encoding": encoding,
                }
            elif opcode == OP_MESSAGE:
                ch_id, _seq, log_time_ns, _pub_time_ns = struct.unpack_from("<HIQQ", body, 0)
                ch = self.channels.get(ch_id)
                if ch is not None and ch["encoding"] == "json":
                    payload = json.loads(body[22:].decode("utf-8"))
                    yield ch["topic"], log_time_ns, payload

    def read_by_topic(self) -> dict[str, list[tuple[int, dict[str, Any]]]]:
        grouped: dict[str, list[tuple[int, dict[str, Any]]]] = {}
        for topic, t_ns, payload in self.iter_messages():
            grouped.setdefault(topic, []).append((t_ns, payload))
        return grouped
