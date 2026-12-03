"""Minimal, zero-dependency standard MCAP v0 writer (JSON message encoding).

Produces valid MCAP files readable by Lichtblick, Foxglove Studio, and the
official `mcap` CLI, complete with Header, Metadata (spec_version), Schema,
Channel, Message, DataEnd, Summary (Schemas, Channels, Statistics), SummaryOffset,
and Footer records with CRC32 checksums.
"""

from __future__ import annotations

import json
import struct
import zlib
from pathlib import Path
from typing import Any

MCAP_MAGIC = b"\x89MCAP0\r\n"

# MCAP v0 opcodes
OP_HEADER = 0x01
OP_FOOTER = 0x02
OP_SCHEMA = 0x03
OP_CHANNEL = 0x04
OP_MESSAGE = 0x05
OP_DATA_END = 0x0F
OP_STATISTICS = 0x0B
OP_METADATA = 0x0C
OP_SUMMARY_OFFSET = 0x0E


def _pack_str(s: str) -> bytes:
    b = s.encode("utf-8")
    return struct.pack("<I", len(b)) + b


def _pack_bytes(b: bytes) -> bytes:
    return struct.pack("<I", len(b)) + b


def _pack_map(mapping: dict[str, str]) -> bytes:
    body = b"".join(_pack_str(k) + _pack_str(v) for k, v in mapping.items())
    return struct.pack("<I", len(body)) + body


def _pack_record(opcode: int, body: bytes) -> bytes:
    return struct.pack("<BQ", opcode, len(body)) + body


class McapWriter:
    def __init__(self, path: Path, profile: str = "ros2", library: str = "fsw-core-0.1.0") -> None:
        self._path = Path(path)
        self._path.parent.mkdir(parents=True, exist_ok=True)
        self._fp = self._path.open("wb")
        self._data_crc = 0
        self._schemas: dict[int, bytes] = {}
        self._channels: dict[int, bytes] = {}
        self._topic_to_channel: dict[str, int] = {}
        self._next_schema_id = 1
        self._next_channel_id = 1
        self._channel_counts: dict[int, int] = {}
        self._msg_count = 0
        self._metadata_count = 0
        self._min_time = 0
        self._max_time = 0

        self._write_raw(MCAP_MAGIC, crc=True)
        header_body = _pack_str(profile) + _pack_str(library)
        self._write_record(OP_HEADER, header_body, crc=True)

    def _write_raw(self, data: bytes, crc: bool = False) -> int:
        pos = self._fp.tell()
        self._fp.write(data)
        if crc:
            self._data_crc = zlib.crc32(data, self._data_crc) & 0xFFFFFFFF
        return pos

    def _write_record(self, opcode: int, body: bytes, crc: bool = False) -> int:
        rec = _pack_record(opcode, body)
        return self._write_raw(rec, crc=crc)

    def add_metadata(self, name: str, metadata: dict[str, str]) -> None:
        body = _pack_str(name) + _pack_map(metadata)
        self._write_record(OP_METADATA, body, crc=True)
        self._metadata_count += 1

    def register_json_channel(self, topic: str, schema_name: str, json_schema: dict[str, Any] | None = None) -> int:
        if topic in self._topic_to_channel:
            return self._topic_to_channel[topic]

        schema_id = self._next_schema_id
        self._next_schema_id += 1
        schema_bytes = json.dumps(json_schema or {"type": "object"}).encode("utf-8")
        schema_body = (
            struct.pack("<H", schema_id)
            + _pack_str(schema_name)
            + _pack_str("jsonschema")
            + _pack_bytes(schema_bytes)
        )
        self._schemas[schema_id] = _pack_record(OP_SCHEMA, schema_body)
        self._write_raw(self._schemas[schema_id], crc=True)

        channel_id = self._next_channel_id
        self._next_channel_id += 1
        channel_body = (
            struct.pack("<HH", channel_id, schema_id)
            + _pack_str(topic)
            + _pack_str("json")
            + _pack_map({})
        )
        self._channels[channel_id] = _pack_record(OP_CHANNEL, channel_body)
        self._write_raw(self._channels[channel_id], crc=True)

        self._topic_to_channel[topic] = channel_id
        self._channel_counts[channel_id] = 0
        return channel_id

    def write_json_message(self, channel_id: int, time_ns: int, payload: dict[str, Any], sequence: int = 0) -> None:
        raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        body = struct.pack("<HIQQ", channel_id, sequence, time_ns, time_ns) + raw
        self._write_record(OP_MESSAGE, body, crc=True)

        if self._msg_count == 0:
            self._min_time = time_ns
            self._max_time = time_ns
        else:
            if time_ns < self._min_time:
                self._min_time = time_ns
            if time_ns > self._max_time:
                self._max_time = time_ns
        self._msg_count += 1
        self._channel_counts[channel_id] = self._channel_counts.get(channel_id, 0) + 1

    def close(self) -> None:
        if self._fp.closed:
            return

        # DataEnd (CRC covers everything up to and including DataEnd header? Per MCAP spec,
        # data_section_crc covers all bytes from start of file up to the DataEnd record itself.)
        data_crc_final = self._data_crc
        self._write_record(OP_DATA_END, struct.pack("<I", data_crc_final), crc=False)

        # Summary section
        summary_start = self._fp.tell()
        summary_buf = bytearray()

        schema_offset = summary_start
        for rec in self._schemas.values():
            summary_buf.extend(rec)
        schema_len = len(summary_buf)

        channel_offset = summary_start + len(summary_buf)
        for rec in self._channels.values():
            summary_buf.extend(rec)
        channel_len = (summary_start + len(summary_buf)) - channel_offset

        stats_offset = summary_start + len(summary_buf)
        counts_bytes = b"".join(struct.pack("<HQ", cid, cnt) for cid, cnt in self._channel_counts.items())
        stats_body = (
            struct.pack(
                "<QHHIIIQQ",
                self._msg_count,
                len(self._schemas),
                len(self._channels),
                0,  # attachment_count
                self._metadata_count,
                0,  # chunk_count
                self._min_time,
                self._max_time,
            )
            + struct.pack("<I", len(counts_bytes))
            + counts_bytes
        )
        stats_rec = _pack_record(OP_STATISTICS, stats_body)
        summary_buf.extend(stats_rec)
        stats_len = len(stats_rec)

        self._fp.write(summary_buf)

        # Summary offset section
        summary_offset_start = self._fp.tell()
        offset_buf = bytearray()
        for opcode, start, length in (
            (OP_SCHEMA, schema_offset, schema_len),
            (OP_CHANNEL, channel_offset, channel_len),
            (OP_STATISTICS, stats_offset, stats_len),
        ):
            if length > 0:
                offset_buf.extend(_pack_record(OP_SUMMARY_OFFSET, struct.pack("<BQQ", opcode, start, length)))
        self._fp.write(offset_buf)

        # Summary CRC covers Summary + SummaryOffset + Footer up to summary_crc field
        footer_prefix = struct.pack("<BQQQ", OP_FOOTER, 20, summary_start, summary_offset_start)
        summary_crc = zlib.crc32(summary_buf)
        summary_crc = zlib.crc32(offset_buf, summary_crc)
        summary_crc = zlib.crc32(footer_prefix, summary_crc) & 0xFFFFFFFF

        self._fp.write(footer_prefix + struct.pack("<I", summary_crc))
        self._fp.write(MCAP_MAGIC)
        self._fp.close()

    def __enter__(self) -> "McapWriter":
        return self

    def __exit__(self, *args: object) -> None:
        self.close()
