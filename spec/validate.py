#!/usr/bin/env python3
"""Validate FSD Workbench spec schemas, examples, OpenAPI spec, and version alignment.

Uses `jsonschema` (Draft 2020-12) when installed (e.g. in CI), and falls back to a
built-in recursive Draft 2020-12 subset validator so local checks work offline.
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path
from typing import Any

import yaml

SPEC_DIR = Path(__file__).resolve().parent
REPO_ROOT = SPEC_DIR.parent

EXAMPLES: list[tuple[str, str]] = [
    ("schemas/vehicle_profile.schema.json", "examples/vehicle_profile.yaml"),
    ("schemas/run_metadata.schema.json", "examples/run_metadata.json"),
    ("schemas/track.schema.json", "examples/track_acceleration.yaml"),
    ("schemas/track.schema.json", "examples/track_skidpad.yaml"),
    ("schemas/track.schema.json", "examples/track_trackdrive.yaml"),
    ("schemas/rules.schema.json", "examples/rules_fsg_2026.yaml"),
    ("schemas/rules.schema.json", "examples/rules_fs_ai_2026.yaml"),
]


def load_doc(path: Path) -> Any:
    text = path.read_text(encoding="utf-8")
    if path.suffix == ".json":
        return json.loads(text)
    return yaml.safe_load(text)


def _check_type(value: Any, expected: str | list[str]) -> bool:
    types = [expected] if isinstance(expected, str) else expected
    for t in types:
        if t == "object" and isinstance(value, dict):
            return True
        if t == "array" and isinstance(value, list):
            return True
        if t == "string" and isinstance(value, str):
            return True
        if t == "boolean" and isinstance(value, bool):
            return True
        if t == "integer" and isinstance(value, int) and not isinstance(value, bool):
            return True
        if t == "number" and isinstance(value, (int, float)) and not isinstance(value, bool):
            return True
        if t == "null" and value is None:
            return True
    return False


def _resolve_ref(ref: str, root: dict[str, Any]) -> dict[str, Any]:
    if not ref.startswith("#/"):
        raise ValueError(f"Unsupported external $ref in fallback validator: {ref}")
    node: Any = root
    for part in ref[2:].split("/"):
        node = node[part]
    return node


def _validate_fallback(data: Any, schema: dict[str, Any], root: dict[str, Any], path: str = "$") -> list[str]:
    errors: list[str] = []
    if "$ref" in schema:
        schema = _resolve_ref(schema["$ref"], root)

    if "type" in schema and not _check_type(data, schema["type"]):
        return [f"{path}: expected type {schema['type']}, got {type(data).__name__}"]

    if "enum" in schema and data not in schema["enum"]:
        errors.append(f"{path}: value {data!r} not in enum {schema['enum']}")

    if isinstance(data, str):
        if "minLength" in schema and len(data) < schema["minLength"]:
            errors.append(f"{path}: string length {len(data)} < minLength {schema['minLength']}")
        if "pattern" in schema and re.search(schema["pattern"], data) is None:
            errors.append(f"{path}: string {data!r} does not match pattern {schema['pattern']!r}")

    if isinstance(data, (int, float)) and not isinstance(data, bool):
        if "minimum" in schema and data < schema["minimum"]:
            errors.append(f"{path}: {data} < minimum {schema['minimum']}")
        if "exclusiveMinimum" in schema and data <= schema["exclusiveMinimum"]:
            errors.append(f"{path}: {data} <= exclusiveMinimum {schema['exclusiveMinimum']}")
        if "maximum" in schema and data > schema["maximum"]:
            errors.append(f"{path}: {data} > maximum {schema['maximum']}")

    if isinstance(data, list):
        if "minItems" in schema and len(data) < schema["minItems"]:
            errors.append(f"{path}: list length {len(data)} < minItems {schema['minItems']}")
        if "items" in schema:
            for idx, item in enumerate(data):
                errors.extend(_validate_fallback(item, schema["items"], root, f"{path}[{idx}]"))

    if isinstance(data, dict):
        for req in schema.get("required", []):
            if req not in data:
                errors.append(f"{path}: missing required property {req!r}")
        props = schema.get("properties", {})
        additional = schema.get("additionalProperties", True)
        for key, val in data.items():
            if key in props:
                errors.extend(_validate_fallback(val, props[key], root, f"{path}.{key}"))
            elif additional is False:
                errors.append(f"{path}: unexpected property {key!r}")
            elif isinstance(additional, dict):
                errors.extend(_validate_fallback(val, additional, root, f"{path}.{key}"))

    return errors


def validate_instance(data: Any, schema: dict[str, Any]) -> tuple[list[str], str]:
    try:
        import jsonschema  # type: ignore[import-not-found]

        validator_cls = jsonschema.Draft202012Validator
        validator_cls.check_schema(schema)
        validator = validator_cls(schema)
        errs = [f"{'.'.join(str(p) for p in e.absolute_path) or '$'}: {e.message}" for e in validator.iter_errors(data)]
        return errs, "jsonschema"
    except ImportError:
        return _validate_fallback(data, schema, schema), "builtin-fallback"


def check_fsdw_msgs_syntax(msgs_dir: Path) -> list[str]:
    """Static sanity checks on fsdw_msgs if checked out locally under ros/src/fsdw_msgs."""
    errors: list[str] = []
    if not msgs_dir.exists():
        return errors

    cmake_text = (msgs_dir / "CMakeLists.txt").read_text(encoding="utf-8")
    for kind in ("msg", "srv"):
        for f in sorted((msgs_dir / kind).glob(f"*.{kind}")):
            rel = f"{kind}/{f.name}"
            if rel not in cmake_text:
                errors.append(f"fsdw_msgs: {rel} is not listed in CMakeLists.txt")
            text = f.read_text(encoding="utf-8")
            if kind == "srv" and "\n---\n" not in text:
                errors.append(f"fsdw_msgs: {rel} missing '---' separator")
            for lineno, raw in enumerate(text.splitlines(), 1):
                line = raw.split("#", 1)[0].strip()
                if not line or line == "---":
                    continue
                if line.endswith(";") or line.endswith(","):
                    errors.append(f"fsdw_msgs: {rel}:{lineno} trailing punctuation not allowed")
    return errors


def main() -> int:
    spec_version = (SPEC_DIR / "VERSION").read_text(encoding="utf-8").strip()
    if not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", spec_version):
        print(f"ERROR: invalid spec/VERSION: {spec_version!r}", file=sys.stderr)
        return 1

    all_errors: list[str] = []
    engine_used = ""

    for schema_rel, example_rel in EXAMPLES:
        schema = load_doc(SPEC_DIR / schema_rel)
        example = load_doc(SPEC_DIR / example_rel)
        errs, engine_used = validate_instance(example, schema)
        if example.get("spec_version") != spec_version:
            errs.append(f"spec_version mismatch: example has {example.get('spec_version')!r}, VERSION is {spec_version!r}")
        if errs:
            for e in errs:
                all_errors.append(f"{example_rel}: {e}")
        else:
            print(f"OK   {example_rel} against {schema_rel} ({engine_used})")

    openapi = load_doc(SPEC_DIR / "api/openapi.yaml")
    if openapi.get("info", {}).get("version") != spec_version:
        all_errors.append(
            f"api/openapi.yaml: info.version {openapi.get('info', {}).get('version')!r} != {spec_version!r}"
        )
    else:
        print(f"OK   api/openapi.yaml (version {spec_version})")

    msgs_dir = REPO_ROOT / "ros/src/fsdw_msgs"
    if msgs_dir.exists():
        pkg_xml = (msgs_dir / "package.xml").read_text(encoding="utf-8")
        m = re.search(r"<version>([^<]+)</version>", pkg_xml)
        pkg_ver = m.group(1).strip() if m else None
        if pkg_ver != spec_version:
            all_errors.append(f"fsdw_msgs/package.xml version {pkg_ver!r} != spec/VERSION {spec_version!r}")
        msg_errs = check_fsdw_msgs_syntax(msgs_dir)
        all_errors.extend(msg_errs)
        if not msg_errs and pkg_ver == spec_version:
            print(f"OK   ros/src/fsdw_msgs static checks (version {pkg_ver})")

    if all_errors:
        print("\nValidation failed:", file=sys.stderr)
        for err in all_errors:
            print(f"  - {err}", file=sys.stderr)
        return 1

    print(f"\nAll spec v{spec_version} checks passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
