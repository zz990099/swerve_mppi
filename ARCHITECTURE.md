# Continuous controller architecture

## State and prediction

Core input contains ordered local path, terminal goal, current pose, measured
steering angles and wheel speeds (rad/s), and the complete shared generator state
(previous target steering/speed arrays and valid flag), plus the last accepted
requested velocity. Pose/velocity measurements
and generator targets are deliberately distinct. A missing/invalid snapshot does
not silently become an ideal holonomic chassis.

Physical geometry and limits live in `Config::geometry` / `Config::limits` using
the shared core types. Planner speed caps may only tighten physical caps. ROS
checks every physical field against the chassis status before permitting motion.

Every prediction substep calls the same `Generator::step` as the executor, then
advances nominal actuator response and exact constant-twist SE(2) integration.
Steering uses a first-order servo with configurable `steering_time_constant`
(default 0.10 s, identified against recorded target/encoder timestamps), followed by the shared rate limits. This models the finite
position-servo settling time; targets and measured steering remain distinct.
The time constant is a prediction parameter to calibrate for the actual servo,
not an extra physical limit or an execution mode.
Predicted measured wheel inconsistency is bounded by `max_residual` (RMS m/s);
invalid trajectories cannot become valid merely because a later critic writes a
finite score. The forward wheel solution is an estimate, not a tire/slip model.
Pose is integrated from the prior measured nominal wheel state before advancing
response. Substep actuator effort and residual costs cover the entire horizon.

## Sampling and costs

One continuous three-dimensional sample batch replaces mode branches. Structured
candidates include warm start, arc-length path guidance, zero request and slower
guidance. Temporally correlated noise explores vx/vy/wz together. Softmax updates
are rolled out and rescored; a feasible weighted update within 0.02 normalized
cost of the best candidate is preferred, with the best candidate as fallback.
Noise attenuates continuously with wheel alignment; effective sample count is
reported. Requests obey vector/angular slew from the last accepted request. Near
steering representation boundaries, twist half-space projection preserves the
current rolling branch; unavoidable changes brake first. This never extends the
physical +/-90 degree steering range. Warm start advances with elapsed model intervals and is reanchored to
fresh measured/target state on every compute. Invalid state, new tasks and clock
resets clear it; ordinary presteering does not.

Path samples are geometric positions. Intermediate waypoint yaw is ignored by
reference construction, controller seeds and tracking costs; changing it cannot
change ordinary path-following behavior. A finite geometric-heading critic softly
prefers the ordered path direction on simple segments and releases orientation as
local turning demand grows. One structured proposal supports gradual yaw correction;
it is scored alongside orientation-free, braking and recovery proposals. The final pose yaw is
activated by the goal critic after measured ordered progress enters the terminal
region, with an endpoint-position anchor and a structured final-pose candidate.
The geometric preference fades over the preceding metre. See
[Geometric heading](docs/GEOMETRIC_HEADING.md) for its parameters and limits.
Curvature/corner preview reduces speed before actuator demands become infeasible.
Ordered progress is geometric arc length, with no waypoint
acceptance-radius pruning of a dense curve. Terminal activation uses remaining
arc length, and the local path retains later turns for preview. Critics cover
normalized path errors, ordered progress/remaining distance, command effort,
cross-cycle request smoothness, normalized steering/drive changes and consistency.
The path corridor adds a continuous slack penalty instead of rejecting
recoverable tracking errors. Collision, actuator and ordered-checkpoint checks
remain independent. Direct Euclidean terminal attraction cannot buy shortcuts
through a curve. A fresh slew-limited braking candidate is always rolled out and
checked against the same critics. If every candidate is rejected, NoSolution returns
a zero request; it does not guarantee instantaneous stopping of a moving vehicle.

`ReferenceProfile` constructs an arc-speed envelope using geometric tangent,
each wheel's steering and speed changes, servo tracking error and acceleration preview.
Sharp corners are explicit stop/reorientation knots. Prediction must reach a
5 mm checkpoint before changing legs; the caller's measured checkpoint remains
15 mm, leaving model-mismatch margin. Velocity tracking and presteering alignment
costs discourage parking before a turn. Reference motion pauses only for an
active nonzero reorientation intent; a zero command cannot claim that pause.
The external command remains continuous vx/vy/wz; no motion-mode API is added.

Diagnostics distinguish invalid inputs, model rejection reasons, collision/custom
critic rejection and critic/controller exceptions. Rejections are counted once
per candidate by their first cause. ROS reports failed computes as well as successes.

The grid critic samples the current footprint along translation and rotation at half-cell
spacing. Lethal cells and blocked unknown cells are checked against the polygon interior and
edges. Inscribed inflation is a hard rejection at the center. Lower center costs score clearance.
Physical obstacle navigation requires scene-level acceptance.

The Nav2 local_path_length parameter controls the local crop in metres (default 3).
It replaces the unused lookahead option. A replacement plan clears path-derived state and
keeps the last publication for slew limiting. A tighter speed target takes effect immediately
in planning and the output decelerates from the previous request within physical limits.

## ROS boundary

Nav2 owns action lifecycle, command frequency, cancellation and final speed
publication. The controller only returns TwistStamped to Nav2; it has no direct
wheel publisher or command-context side channel. The default Jazzy server emits
stamped cmd_vel directly to the continuous chassis. Any downstream smoothing must
preserve vy and be separately included in prediction/validation.

The plugin checks both state publication and encoder source times, steady receive
silence, geometry/limits, fault flags and generator validity. A healthy fresh
faulted chassis receives a zero request via Nav2 for recovery; motion is retried
only after a valid snapshot arrives. Missing feedback fails control instead of
inventing an execution state. Replayed publication stamps do not refresh receive
silence; simulation clock rollback clears old snapshot and warm start.

Ordered path progress still prevents early completion on closed/out-and-back
paths. OrderedGoalChecker additionally subscribes to chassis health/stopped
feedback, so stale data or a fault cannot be hidden by a previous ready flag.
Core contains no task server or task completion output.
