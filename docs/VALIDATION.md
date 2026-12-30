# Continuous MPPI validation

Old baseline: MPPI `7a1f912a557410056bcfea9d34d2a704e2b563ae` with chassis
`9358c96884d7fa4866cea7c053daa7a7cec82d8f`. New chassis pin is in dependencies.repos.
No old/new physical performance improvement is claimed without matched recordings.

## Automated layers

1. Standalone core: shared next-step target equivalence, continuous translation
   plus rotation, lateral presteering, invalid snapshots, invalid input, injected
   no-solution critics, zero planner limit and installed CMake consumer.
2. Portable caller contracts: ordered progress, closed/out-and-back path handling,
   stopped goal checks, grid bounds, footprint edge and between-sample collisions.
3. Portable closed loops: straight, lateral, reverse, terminal spin, combined movement,
   S curves, square and return paths, with execution steering rate reduced to 80%
   of nominal, with independent 100 ms and 120 ms servo plants against the
   100 ms prediction. Fourteen scenarios per plant include negative final heading.
   Intermediate body-heading error is deliberately not gated; final heading remains
   part of goal completion.
   These are numerical model tests, not independent physical evidence.
4. ROS plugin tests: plugin loading/cleanup, lifecycle, speed caps, continuous
   output, fault zero/recovery, physical configuration mismatch, TF/map errors,
   stale input and ordered goal completion.
5. Gazebo/Nav2 FollowPath: 32 independent physical scenarios and one continuous
   100 m route measured by independent Gazebo poses. The
   [physical tracking criteria](#physical-tracking-criteria) cover ordered
   checkpoints, path error, goal pose and stopping. Each case logs path RMS/peak,
   stopped sample fraction, wall duration and compute percentile diagnostics.

Portable prediction tests and Gazebo tracking tests measure different layers.
CI runs native Noble and Jazzy builds on amd64 and arm64. The physical regression
suite and long route run on amd64. The arm64 integration job exercises one
FollowPath scenario on Harmonic. The benchmark uses ideal truth localization
for map paths and raw wheel odometry for execution feedback.

## Developer checks

Source Jazzy and install the lint CLI dependencies before running the check.
`actionlint` is also required. CI pins the version and verifies the download
checksum in the [workflow](https://github.com/zz990099/swerve_mppi/blob/main/.github/workflows/ci.yaml).

```bash
sudo apt-get install yamllint ros-jazzy-ament-cpplint ros-jazzy-ament-flake8 \
  ros-jazzy-ament-lint-cmake ros-jazzy-ament-pep257 ros-jazzy-ament-uncrustify \
  ros-jazzy-ament-xmllint
source /opt/ros/jazzy/setup.bash
python3 tools/lint.py --check
```

For a standalone core regression, use CTest as in [Install](install.md#standalone-c-core).
For the Nav2 adapter, build the Jazzy workspace with tests enabled and run
`colcon test --packages-select swerve_mppi_ros --return-code-on-test-failure`
followed by `colcon test-result --all --verbose`.

## Physical trajectory recordings (32 cases, one round)

Install `ros-jazzy-rmw-cyclonedds-cpp` for CI parity. With the workspace built
and sourced, use the same environment for both physical benchmarks:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 swerve_mppi_ros/tests/run_trajectory_rounds.py \
  --chassis-root /path/to/swerve_gazebo_sim --output artifacts --rounds 1 \
  --domain-base 40 --seed-base 42 --min-path-length 12 --max-speed 1.0 --path-frame map
```

Install Python matplotlib, PyYAML and psutil. The default is one round with
fixed seed 42. It independently launches 32 fresh Gazebo/Nav2 cases, including
20 added diagonal, corner, zigzag, U-turn, circular, figure-eight, slalom,
spiral, cloverleaf and body-rotation trajectories. See
[TRAJECTORY_CASES.md](TRAJECTORY_CASES.md) for the full ordered list.
Use `--cases` to select a subset and `--seed-base` to change the fixed seed.
For a sensitivity check, select `check_seeds` in the manual workflow or put
`[check-seeds]` in the PR body before opening or pushing. After the standard
round, the same gates run on cloverleaf, slalom, rounded_rectangle and
lateral_zigzag with seeds 7 and 113. Inspect the separate
`mppi-seed-sensitivity` artifact for endpoint margin, wall time and presteering.
The standard round is still one pass with seed 42.

CI assigns domains 40–71 and a fresh Gazebo partition per case. With
`--domain-base`, all cases across the requested rounds must fit in domains
0–101. Omit the option to inherit the caller's domain. Each case records its
domain, partition and shared memory usage in `resources.json`. Check
`startup.json` for readiness timings and unmet conditions and `cleanup.json`
for exit codes, escalation and surviving processes. If cleanup fails, the
runner stops before launching another case. No case is retried.
The physical runner passes `controller_autostart:=false` and waits for the
simulation clock, wheel odometry, truth, TF and the management service before
requesting Nav2 STARTUP once. The probe requires a successful manager response,
the action server and a fresh ACTIVE state within the original 90 s window.
An unanswered GetState read expires after 1 s. The launcher still autostarts
by default outside the physical runner.
An existing round directory is rejected rather than overwritten.

Every case streams independent Gazebo observations and wheel odometry to
`trajectory.csv`, with original source timestamps and requested velocity. A fixed
startup transform expresses both observed tracks and the reference in the initial
body frame; this makes perpendicular/reverse starts explicit. Body-yaw arrows
show orientation independently of travel direction. `result.json` retains the
reference, seed, status, errors and compute percentiles. The montage and
`summary.json` count complete cases passing all gates separately from geometric
tracking successes. The runner reads the saved summary back and requires the
exact requested case list, complete coverage and both counts to pass.
Failed cases retain the reported reason and gate failures.
Missing, interrupted or malformed recordings appear as INCOMPLETE and keep
any readable trajectory prefix. SIGINT and SIGTERM during a case trigger bounded
cleanup of both sessions and stop the round before rendering. Re-render the
partial round offline to see all available observations. A round produces one
`round_NN.png`, four eight-case detail pages and a `summary.json`; no simulated/reconstructed track is substituted
for missing observations. Re-render without ROS using:

```bash
python3 swerve_mppi_ros/tests/plot_trajectories.py artifacts/round_01
```

The recordings workflow runs one serial round of all 32 cases with seed 42;
there is no round/seed matrix. It uploads the PNGs, CSV, JSON and process logs.
Core and ROS interface checks run in the main CI workflow. The recorded results
characterize tracking in simulation for the fixed seed and configuration above.

All translational routes have 12 m reference length in CI. Interior checkpoints
at 0.75 m arc-length spacing must be visited in order using independent truth
(within 0.20 m), so a closed or self-crossing path cannot pass simply by ending
near its start. Action success without ordered route completion is a failure.

### Continuous 100 m route

Use the same Jazzy workspace, dependency revision, and sourced setup. Run
from the MPPI repository root with a new output directory.

```bash
python3 swerve_mppi_ros/tests/run_long_route.py \
  --chassis-root /path/to/swerve_gazebo_sim --output artifacts-100m
```

This runs one continuous Nav2 FollowPath goal with seed 42, a 1.0 m/s speed cap,
and the same map/odom frames. The case saves `experiment.json`, `route.json`,
and the per-scenario observations and results under `realistic_100m/`.

## Physical tracking criteria

The recorded physical cases use `tracking_quality.py` for the final metrics.
Nav2 must complete the goal and visit the ordered checkpoints. Actuator
feedback, source times, predictions, and diagnostic values are retained.

For each truth stamp the recorder selects the latest chassis header stamp at or
before it. It buffers up to 512 chassis samples and waits for feedback until
the stream catches up, 64 truth samples accumulate, or the case closes. Rows
without a predecessor have blank chassis fields. The stopped fraction uses
matched samples only and fails without any matches. Inspect
`unmatched_chassis_samples` and `max_chassis_age_s` for coverage and lag.

The recorder checks all five saved streams from the first motion command or
measured wheel motion through settling. Pre-motion startup latency remains
visible but is excluded from these checks. Each stream must provide at least
two active samples. The 250 ms gap bound matches the configured state timeout.
The 50 ms feedback and wheel odometry age bound is one 20 Hz control period. See `coverage` in
`result.json` for sample counts, gaps and maximum age. Re-rendering rechecks
the saved coverage for new recordings. Each truth row uses the latest wheel
odometry stamp at or before its source time, even after batched delivery.
Version 2 recordings require startup, resource and cleanup reports. Both the
round and the 100 m runner recompute path and endpoint errors, checkpoint
order and stopped fraction from the saved samples before accepting a result.
They compare the recorded local odometry pose against the raw wheel pose
transformed by the initial odometry origin. Accepted timestamps must advance
with the command sequence. The recorder cross-checks the selected feedback
stamp, peak wheel speed and accepted request against the input streams.

`diagnostics.csv` splits wall time into mutex wait (`lock_wait_ms`), input and
TF preparation (`prepare_ms`), costmap snapshot (`costmap_ms`), controller
evaluation (`optimize_ms`) and transition recovery or retiming (`retime_ms`).
`to_report_ms` covers entry up to reporting, excluding publication and the
remaining Nav2 loop. `compute_ms` retains the core timer including retiming.

For batches of eight or more the controller reuses one helper thread for
independent rollouts. The caller still generates all samples, scores them and
reduces the costs in order. Thread resource exhaustion falls back to serial
evaluation. Rebuild consumers together with the updated core. During prediction
the chassis subscription can update a separate buffer. A detected fault, invalid
sample or clock rewind invalidates the in-flight batch before handoff.

| Gate | Limit |
| --- | --- |
| Peak path error | 0.10 m |
| Endpoint position and yaw | 0.05 m and 5° |
| Fraction of observations with all wheels below 0.05 rad/s | 0.55 |
| Duplicate or non-increasing accepted command timestamps | 0 |
| Chassis faults after motion starts | 0 |
| Independent observations | At least 2 |
| Motion commands | At least one nonzero request |
| Truth, commands, diagnostics, execution and odometry | Maximum gap 0.25 s per stream |
| Chassis, feedback and odometry age at each active truth observation | 0 to 0.05 s |

The workflow runs cancellation separately in domain 39 before the standard
round and uploads `mppi-cancellation`. Use `run_gazebo.py --cancel-only` with
`--chassis-root` and `--logs` to reproduce it. Commands and diagnostics must
cover the action until the cancel request. A stop command, canceled result and
fresh stopped wheels are required. At 20 Hz, allow two cycles (100 ms) for the
first zero request, for chassis acceptance and between stop refreshes through
measured standstill. A nonzero request after the first stop fails the case.
Truth, odometry and chassis coverage
continue through braking. During cancellation the Jazzy controller returns
zero commands while moving until a newer, healthy wheel sample confirms
standstill. After three wall seconds without confirmation it reports a
controller error. The chassis command watchdog remains enabled.
Endpoint gates do not apply to cancellation.
Compute P99, requested linear and angular rates, and wall
duration remain diagnostics in the physical recordings. The portable suites
have their own numerical assertions. See [the recorded results](https://github.com/zz990099/swerve_mppi/actions)
and [A/B implementation history](AB_IMPLEMENTATION.md).
