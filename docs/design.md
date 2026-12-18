# ROS 2 fault localiser: design, first draft

Status: draft, 2026-12-17. Work step 1 is built, plus the checks that need only a recording
(see the README). Everything that reads the workspace source is still to do.

## What it is

A command-line tool with a local web page. You give it two things:

- a ROS 2 workspace as source (packages, launch files, parameter files, robot description)
- a recording from the robot (a ROS 2 bag)

It reports what is misconfigured, most likely cause first, and points to the file and line.
It works from files alone. ROS 2 is not installed and nothing is run on a robot.

## Why

Configuration mistakes cost days on real robots. The robot does not move and nothing says why.
The usual tools (`ros2 doctor`, `ros2 topic info`, `rqt_graph`) need the live system. This tool
works on a laptop from a folder and a recording, for example one a customer sent.

## Goals

- Name the cause of a fault with the file and line to change.
- Stay silent on a healthy workspace.
- Need nothing but the files: no ROS 2 install, no network, no GPU.
- Give the same answer every time for the same input.

## Not goals

- No learned models and no language model anywhere. Every finding comes from a written rule.
- No fixing. The tool reports; a person edits.
- No live connection to a running robot.
- No ROS 1.

## What would make it a failure

- It raises alarms on working setups, so people stop reading it.
- It guesses when it could not work something out. Unknown must be reported as unknown.

## How it works

```
workspace source ──> readers ──> expected graph ─┐
                                                 ├──> rules ──> ranked findings (file, line, reason)
bag recording ─────> readers ──> observed graph ─┘
```

**Expected graph** (from source): which nodes start, with which names and parameters, what each
publishes and subscribes to, with which message type and QoS settings, and which coordinate
frames each one provides.

**Observed graph** (from the bag): which topics carried messages, at what rate, with which
publisher QoS, which frames appeared on `/tf` and `/tf_static`, and what was logged on `/rosout`.

**Rules** compare the two and also check each graph on its own.

## Parts to write

| Part | What it does | Notes |
|---|---|---|
| Bag reader | Reads MCAP files and `metadata.yaml` | MCAP first. The older sqlite3 format is a later step |
| Message decoder | Turns the stored bytes (CDR) into values | Uses the message definitions stored in the MCAP file |
| Message definition parser | Reads `.msg` text | Needed by the decoder |
| Launch evaluator | Works out which nodes a launch file starts | Python, XML and YAML launch files. Python ones are run against stand-in `launch` and `launch_ros` modules that record instead of starting anything |
| Parameter reader | Reads parameter YAML, with namespaces and wildcards | |
| Xacro expander | Expands robot description files into URDF | Macros, properties, includes, conditions |
| Source scanner | Finds publishers, subscribers, parameters and frames in C++ and Python node code | Pattern-based. Anything it cannot resolve is marked unknown |
| Rule engine | Runs the checks and ranks the findings | |
| Fault injector | Breaks a working workspace in one known way | Gives the ground truth for scoring |
| Bag synthesiser | Writes a bag that matches a given workspace, with or without a fault | Needed because nothing can be recorded on the desktop |
| Web page | Shows the graph, the findings and the source line | |

## Fault classes, first list

Target is 25. Draft list:

- **Names:** misspelled topic, wrong remap, wrong namespace, wrong node name in a parameter file.
- **Types:** publisher and subscriber disagree on message type.
- **QoS:** reliability mismatch, durability mismatch, deadline mismatch, liveliness mismatch.
- **Frames:** missing transform, two parents for one frame, loop in the tree, disconnected tree,
  wrong `frame_id` on a sensor, static transform published as dynamic.
- **Parameters:** missing required parameter, wrong type, value under the wrong node, misspelled
  parameter name.
- **Time:** `use_sim_time` set on some nodes only, stale timestamps, clock missing.
- **Data flow:** topic with a subscriber but no publisher, sensor stops mid-recording, rate far
  below what the consumer needs.
- **Startup:** node missing from launch, lifecycle node never activated, include of a file that
  does not exist.

## How success is checked

1. **Localisation.** The injector makes 2,000 broken copies of open-source workspaces (Nav2,
   MoveIt 2, ros2_control demos). The right file and line must be the first finding in 90 % and
   in the first three in 98 %.
2. **No false alarms.** Zero findings on the unmodified workspaces.
3. **Bag reading.** 500 bags decode to the same values as the `mcap` and `rosbags` pip packages,
   which are used only as checkers.
4. **Speed.** A 1 GB bag is indexed in under 10 seconds.
5. **Repeatability.** Two runs on the same input give byte-identical reports.

Known weakness: the test bags come from this project's own synthesiser, so check 1 partly tests
the tool against its own idea of a robot. Two things limit that: the synthesiser is kept separate
from the rule engine and shares no code with it, and a small set of real, openly licensed bags
is uploaded to test the reader and the no-false-alarm check.

## Work order

1. Bag reader, message definition parser, decoder. Check against the pip packages.
2. Launch evaluator, parameter reader, xacro expander. Output: expected graph without topics.
3. Source scanner. Output: full expected graph.
4. Rule engine and ranking, first ten fault classes.
5. Fault injector, bag synthesiser, scoring harness.
6. Remaining fault classes, timing rules, sqlite3 bags.
7. Web page and report.

## Stack

- Rust for the bag reader, decoder, graph and rule engine.
- Python for the launch evaluator (Python launch files have to be run by Python) and for the
  checkers.
- TypeScript for the web page.
- Inputs arrive as an uploaded zip: workspace sources and sample bags, all openly licensed.

## Approaches considered

- **Files only, rule-based (chosen).** Runs anywhere, gives a repeatable answer, and fits a
  desktop with no ROS 2. Costs: every reader has to be written, and code the scanner cannot
  resolve stays unknown.
- **Run on a live ROS 2 graph.** Sees the true system, so no source scanning. Not possible
  without ROS 2 installed, and it is what the existing tools already do.
- **Score a language model on real closed bug reports.** The original idea. Dropped: it is
  evaluation of an AI model, which the Alignerr rules exclude, and it needs internet.

## Open decisions

1. **Where it gets built.** Decided 2026-12-17: a first version is written here, then the work
   continues on a desktop with no ROS 2. To be uploaded there, this code has to be public and
   permissively licensed. It is under the MIT licence (`LICENSE`).
2. **ROS 2 versions.** Proposal: Jazzy first, Humble after (Humble bags default to sqlite3).
3. **Sample workspaces.** Proposal: Nav2, MoveIt 2, ros2_control demos, TurtleBot 4. Licences to
   be checked for each.
4. **Rust and Python split.** Proposal as in Stack. All-Python is simpler but may miss the speed
   bar.
