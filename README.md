# rfl: ROS 2 fault localiser

Finds what is misconfigured in a ROS 2 setup from files alone. ROS 2 does not
need to be installed. The full plan is in [docs/design.md](docs/design.md).

## What works today

The recording side. `rfl` reads a ROS 2 bag in MCAP format with its own reader
and message decoder, and runs the checks that need only the recording.

| Code | Meaning |
|---|---|
| `TF_MULTIPLE_PARENTS` | a frame is published under two parents |
| `TF_LOOP` | frames form a loop |
| `TF_DISCONNECTED` | the transform tree is in separate pieces |
| `FRAME_NOT_IN_TF` | a topic's messages name a frame no transform mentions |
| `NO_TF_RECORDED` | topics name frames but the recording has no transforms |
| `TOPIC_SILENT` | a topic exists but carried no messages |
| `TOPIC_STOPPED` | a stream stops well before the recording ends |
| `TOPIC_GAPS` | a stream has pauses |
| `CLOCK_MIXED` | some topics are stamped with a different clock than others |
| `STAMP_ZERO` | every stamp on a topic is zero |
| `TYPE_CONFLICT` | one topic carries two message types |
| `QOS_MIXED_PUBLISHERS` | publishers on one topic use different delivery settings |
| `DECODE_FAILED` | messages on a topic could not be read |

## What is not built yet

- Reading the workspace source (launch files, parameter files, xacro, node code).
  Until then a finding names a topic or frame, not a file and line.
- The fault injector and the recording synthesiser used for scoring.
- Recordings in the older sqlite3 format, `wstring` fields, IDL schemas.
- The web page.

## Build and use

```sh
cargo build --release
./target/release/rfl info  <recording>       # topics, rates, settings, frames
./target/release/rfl check <recording>       # findings; exit code 1 if any
./target/release/rfl dump  <recording> --topic /tf --limit 5
```

`<recording>` is an `.mcap` file or a folder of them. Add `--json` to `info`
and `check` for machine-readable output.

## Verify

```sh
python3 -m venv .venv && .venv/bin/pip install -r tools/requirements.txt
./verify.sh
```

This runs the unit tests, writes the test recordings into `fixtures/`, checks
that each gives exactly the expected findings, and checks that every message
decodes the same as with the `mcap` and `mcap-ros2-support` packages. Those
packages are used only by the test scripts, never by `rfl` itself.

## Layout

| Path | Contents |
|---|---|
| `src/mcap.rs` | MCAP reader |
| `src/msgdef.rs` | message definition parser |
| `src/cdr.rs` | message decoder |
| `src/observed.rs` | what a recording shows: topics, rates, settings, frames |
| `src/rules.rs` | the checks |
| `src/main.rs` | command line |
| `tools/make_fixtures.py` | writes healthy, broken and random test recordings |
| `tools/check_fixtures.py` | expected findings per recording |
| `tools/compare_decode.py` | decoding against the reference library |
