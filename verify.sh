#!/bin/sh
# Runs every check: unit tests, expected findings, and decoding against the
# reference library. Set PYTHON to use a different interpreter.
set -e
cd "$(dirname "$0")"
PY=${PYTHON:-.venv/bin/python}
cargo test --quiet
cargo build --release --quiet
"$PY" tools/make_fixtures.py
"$PY" tools/check_fixtures.py
"$PY" tools/compare_decode.py
