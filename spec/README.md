# FSD Workbench Interface Specification (`v0.1.0` Draft)

This directory defines the five contracts that make FSD Workbench a platform:

1. **ROS 2 Topics, Services, QoS & Frames** — [topics.md](topics.md) (paired with the standalone `fsdw_msgs` package).
2. **Vehicle Profile** — [schemas/vehicle_profile.schema.json](schemas/vehicle_profile.schema.json) ([example](examples/vehicle_profile.yaml)).
3. **Run Metadata** — [schemas/run_metadata.schema.json](schemas/run_metadata.schema.json) ([example](examples/run_metadata.json)).
4. **Track & Competition Rules** — [schemas/track.schema.json](schemas/track.schema.json) ([acceleration](examples/track_acceleration.yaml), [skidpad](examples/track_skidpad.yaml)) and [schemas/rules.schema.json](schemas/rules.schema.json) ([FSG 2026](examples/rules_fsg_2026.yaml), [FS-AI 2026](examples/rules_fs_ai_2026.yaml)). See [docs/rules-reference.md](../docs/rules-reference.md) for the regulatory summary.
5. **Platform API** — [api/openapi.yaml](api/openapi.yaml).

## Semantic Versioning

All five contracts and `fsdw_msgs` share one semantic version (`spec/VERSION`).

- **Patch** (`0.1.x`) — documentation and non-breaking fixes only.
- **Minor** (`0.x.0`) — additive optional fields, topics, or messages; existing stacks and recordings continue working.
- **Major** (`x.0.0`) — renamed/removed fields or changed semantics; ships with a migration script for recordings and vehicle profiles, at most once per season.

> **Status:** `0.1.0` is the pre-v1 draft for partner team review. Breaking edits are allowed until `1.0.0` is frozen at the Phase 0 exit gate.

## Validation

```bash
python3 spec/validate.py
```
