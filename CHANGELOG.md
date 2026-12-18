# Changelog

## 2026-12-18

- Added the MIT licence (`LICENSE`, and the `license` field in `Cargo.toml`).

## 2026-12-17

- Added the design document (`docs/design.md`).
- Added the recording side: MCAP reader, message definition parser, CDR
  decoder, the `rfl info`, `rfl check` and `rfl dump` commands, and thirteen
  checks that need only the recording.
- Added test tooling: generated robot recordings with one fault each, random
  message recordings, and comparison against the `mcap` Python packages.
