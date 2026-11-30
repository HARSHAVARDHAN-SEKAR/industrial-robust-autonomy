# Pose-graph SLAM back end

Package: `ira_slam` · Maths: `src/ira_core/include/ira_core/pose_graph.hpp`

## Why a back end at all

The EKF in `ira_localization` is a filter: it has no memory beyond its current
state and covariance. That is enough to track a pose, and it is what runs in
the control loop. It cannot do the one thing a cleaning robot doing a second
pass over the same floor needs — recognise that it has been here before, and
retroactively correct everything since.

That is what the pose graph adds, and it is also what makes the health
supervisor's `loop_closure_quality` input real rather than approximated.

## Two back ends, one interface

```
                     PoseGraphBackend (abstract)
                      /                      \
         GtsamBackend                      FallbackBackend
         GTSAM iSAM2                       ira_core::PoseGraph2D
         incremental, Huber kernel         sparse Gauss-Newton, Huber kernel
         chosen when find_package(GTSAM)   chosen otherwise
```

`CMakeLists.txt` uses `find_package(GTSAM QUIET)`. Found, it compiles with
`-DIRA_HAVE_GTSAM` and links iSAM2; absent, it prints a status line and builds
the fallback. **The build never fails for want of GTSAM**, and CI tests both
paths — one job without GTSAM asserting the fallback was selected, one with it
asserting iSAM2 was.

The node logs which back end it has on startup, and so does the container
entrypoint, because "which optimiser am I actually running" should never be a
guess.

## Factor graph

| Factor | Source | Noise |
|---|---|---|
| Anchor prior on node 0 | first keyframe | σ = 0.01 m, 0.01 rad |
| Between | consecutive keyframe poses | `odom_sigma_xy`, `odom_sigma_theta` |
| Between (loop closure) | scan match against a past keyframe | `loop_sigma_*`, Huber |
| Prior (position only) | GNSS fix, outdoor profile | reported GNSS σ |

The GNSS prior is **position-only**: a fix constrains x and y and says nothing
about heading. In GTSAM that is a 1e3 sigma on θ; in the fallback the θ row of
the residual, Jacobian and information matrix is zeroed. Getting this wrong
drags the robot's heading toward an arbitrary value, which is the sort of bug
that only shows up as slow drift in the field, so there is a unit test for it:
`PoseGraph.GnssPriorConstrainsPositionButNotHeading`.

## Loop closure

```
new keyframe
     │
     ├─ candidates: near in space, far in graph index
     │    (loop_search_radius, loop_min_node_gap)
     │
     ├─ scan match current scan against the map, seeded at each candidate
     │
     ├─ reject if score < loop_accept_score
     ├─ reject if implied correction > loop_max_correction
     │
     └─ accept ONE, add a Huber-robust between-factor
```

Three guards, because a false positive loop closure is far more damaging than
a missed one — it does not degrade the estimate, it warps the whole trajectory:

1. **Index gap.** Never close against a recent keyframe; that is odometry, not
   a revisit.
2. **Correction limit.** A closure implying the robot was 5 m from where it
   thought is almost certainly a wrong match, not a brilliant one.
3. **Huber kernel.** Whatever still gets through is down-weighted once its
   residual exceeds the threshold, so a single bad constraint cannot dominate.
   Test: `PoseGraph.RobustKernelResistsOneBadLoopClosure` — after a closure
   falsely claiming node 20 sits at the origin, node 20 is still past x = 6 m.

The crop-row profile uses a larger `loop_min_node_gap` (20 vs 12) for a reason
specific to agriculture: every row looks like every other row, so the scan
matcher will happily match the wrong one.

## Measured behaviour

From `PoseGraph.SingleLoopClosureEliminatesEndpointDrift` and
`PoseGraph.RepeatedVisitsCollapseAccumulatedDrift`, on a 40-step square loop
with σ = 1 cm per-step translation noise and σ = 0.012 rad per-step rotation
noise:

| Scenario | Closures | Mean error | Endpoint error | χ² |
|---|---|---|---|---|
| One lap, 41 nodes | 1 | 0.207 → 0.214 m | **0.507 → 0.0003 m** | 356 → 0.81 |
| Two laps, 81 nodes | 9 | **0.482 → 0.024 m** | 0.618 → 0.005 m | 1737 → 3.0 |

Both converge in 4–5 iterations.

The first row is worth reading carefully, because it looks like a failure and
is not. A *single* closure pins the revisited pose almost exactly, but it has
only one constraint with which to redistribute the accumulated error around
the whole loop, so the mean absolute error barely moves. The second row is the
operationally realistic case — a robot covering the same area twice — and
there the mean error drops by a factor of 20.

The test asserts exactly that distinction rather than asserting "error goes
down", which would have been the easy, wrong assertion.

## Implementation notes

- **Sparse, not dense.** The normal equations are assembled as Eigen triplets
  and solved with `SimplicialLDLT`. A dense solve is O(n³) in the number of
  nodes and unusable past a few hundred keyframes.
- **Analytic Jacobians.** `betweenJacobians()` derives ∂r/∂xᵢ and ∂r/∂xⱼ in
  closed form. Numerical differentiation would be three extra residual
  evaluations per factor per iteration.
- **Gauge fix.** Node 0 gets a 1e6 information block so the system is never
  rank deficient, even with no prior supplied — otherwise the graph is free to
  translate and rotate as a whole and the solve is singular.
- **Levenberg damping** on the diagonal for numerical safety near convergence.
- Angles are wrapped on every residual and every state update. Forgetting this
  anywhere near ±π is the classic SE(2) bug.

## Limitations

- Loop closures are found by scan matching against the occupancy map rather
  than by a place-recognition descriptor, so a genuinely ambiguous environment
  (identical aisles, identical crop rows) relies on the index gap and the
  correction limit rather than on appearance.
- The fallback optimiser is batch: it re-solves the whole graph each cycle.
  That is fine at the keyframe rates here (sub-millisecond for 81 nodes) but
  iSAM2 is the right answer for a long-duration lifelong map, which is exactly
  why GTSAM is the preferred back end.
- There is no map deformation. Optimised keyframe poses are published and feed
  the health supervisor, but the occupancy grid is not re-rendered from the
  corrected trajectory.
