# Soft geometric body-heading preference

Intermediate path yaw remains ignored. Ordered path positions define a local
geometric direction; the final goal yaw remains an independent task objective.

`ReferenceProfile` caches a one-metre arc window at its speed-profile knots.
Sixteen uniformly spaced arc intervals estimate a chord direction, directional
coherence, absolute accumulated turning and signed average curvature. Opposite
turns do not cancel the complexity measure. Coherence and fourth-power turning
and angular-rate demand factors continuously reduce the preference. A degenerate
chord, a pure rotation or zero weight has no geometric-heading objective.

The tracking critic adds a normalized running Huber cost with a separate 0.35 rad
scale and weight 0.4. Misaligned candidates remain finite. Candidate speed and
candidate yaw error do not turn off the preference. In the final ordered segment,
the preference fades smoothly across one metre before the existing 0.08 m terminal
heading activation region. It never reads intermediate waypoint quaternion yaw.

`geometric_heading_allow_reverse` defaults to `false`, which prefers aligning the
body's forward axis with the ordered path. When enabled, the critic also accepts
alignment with the opposite tangent and gives forward a small tie-breaking
advantage around ±90°. Both choices advance along the ordered path. This is a
soft cost, so lateral motion and short reverse corrections remain feasible.

One additional structured candidate combines geometric yaw feedback and curvature
feedforward with the existing path-position feedback. It retains normal command
conditioning, actuator dynamics, collision checks and critic selection. Existing
free-heading, braking and recovery proposals remain. It is not injected during
latched wheel alignment, departure or terminal hold. Setting
`geometric_heading_weight` to zero also restores the previous proposal allocation.
At the start of a simple path with a large yaw error, the candidate can turn
before driving. The critic temporarily reduces the cost of missing cruise speed.
Once translation exceeds 0.04 m/s outside initial alignment or a steering
maneuver, subsequent stops keep the normal velocity cost and the moving yaw
proposal. The controller no longer treats every outgoing leg as a new start.
Resetting the controller restores the initial behavior.

On a tight curve, wheels may stop before a steering representation change
enters the usual 0.10 m range. If the nominal travel over the prediction horizon
fits in the 0.35 m ordered recovery window, the controller may start aligning
for a wrap within that horizon. The short chord must also fit in the window,
stay in the existing corridor and respect mandatory corners. Terminal yaw
correction takes priority over initiating another chord. All proposals still
pass through the actuator model and hard critics.

The example Nav2 configuration targets 0.05 m and 4 degrees, leaving one degree
of yaw margin against the independent 5 degree acceptance limit. The ordered goal checker
supplies these tolerances to MPPI for terminal braking. The goal checker still
requires fresh, stopped chassis and wheel feedback and its configured settle time.

The geometric preference does not establish a strict task hierarchy. Position,
progress, effort and actuator costs can outweigh it. The shared speed profile
assumes a fixed body frame. It estimates steering demand from tangents over
0.10 m on either side of each knot to reduce fluctuations from uneven waypoint
spacing. Chords never cross a mandatory corner. When the two chord windows
contain only one bend or include both left and right turns, the larger of
the local and wide steering demands sets the speed cap. Collinear samples
and repeated positions do not count as additional turns. Local tracking and
measured wheel-branch detection keep their 0.03 m half-window. Steering limits and
acceleration envelopes remain unchanged. Collision checks still use a
conservative swept circumscribed disk, so they do not model the passage
benefit of rotating a rectangular body in a tight obstacle corridor.

Validation includes geometry/density/yaw invariance, cusps and opposite turns,
ordered crossings, soft rejection semantics, terminal fade and parameter checks.
Physical PR jobs retain the existing 32-case gates and add a continuous 100 m
route, seed 42, maximum 1 m/s, map path and odom control. Partial recordings are
retained when a case fails; failures do not relax any geometric or timing gate.
