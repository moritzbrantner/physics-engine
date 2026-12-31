# Physics tests and benchmarks

A public operation is the unit of measurement. For example, a CCD projectile test exercises
swept bounds, candidate admission, time of impact, effective mass, response and integration.
The physics assertions check the hit and final motion. Counting candidate pairs, narrow tests
and sweeps distinguishes those costs when the world grows.

| Physics operation | Behavioral checks | Work or timing workloads |
| --- | --- | --- |
| Body handles, storage and lifecycle | `body_ids`, `body_storage`, `remove_bodies`, retirement and rollback in `floating_step_atomicity` | `body-handle-lookup`, `failed-step-journal`, body churn, middle insert, world setup and transient debris lanes |
| Velocity, force, impulse, damping, mass and inertia | `mass_properties`, `halfspace`, `fixed_step_approximation`, `sleeping_debris` and the response module tests | `awake-body-inputs`, `step`, the debris and props Rapier scenarios |
| Contact generation, materials, impulses and events | Primitive dispatch and bounds tests, `primitive_capabilities`, `contact_materials`, `restitution`, `contact_events`, `contact_impulses` | Dense step, capsule row work, Rapier materials, bounce and collision damage |
| Islands, support, wake and sleep | Bookkeeping and island reference tests, `joints`, `sleeping_debris`, support removal and layer changes | `parked-support`, `cold-joint-wake`, `awake-halfspace-removal`, `contact-cache-traversal`, awake and sleeping variants of `step` |
| Velocity solve, convergence and position correction | Convergence reference rows, position scan parity, `additional_solver_iterations`, residual penetration against authored geometry | `step-additional-iterations`, `fixed-position-pass`, the position preparation timing test |
| CCD scheduling and retirement | `floating_ccd_remaining_time`, `ccd_margin_start`, `ccd_relative_gap`, dense and simultaneous impact suites, failure atomicity | `ccd-scheduled-step`, `ccd-dense-step`, Rapier projectile and synchronized impact scenarios |
| Rays, shape casts, overlaps and query-tree maintenance | Exhaustive query and ray references, `floating_shape_queries`, tie and filter tests, conservative bounds | First/all rays, overlap, cast, post-relayout query and warm allocation contracts |
| Meshes, hulls, heightfields and half-spaces | `static_triangle_mesh`, `convex_hull`, `heightfield`, `halfspace`, `prepared_geometry`, `sphere_static_contacts` | Terrain cell and triangle visits, `terrain-support`, `sphere-hull-ccd`, hull planes, mesh traversal and preparation, authored rock and cave scenarios |
| Character sweeps, separation, support, step-up, pushes and tethers | `character_move`, rebuild, tether, crease (overhang included), hold, mesh edge, terrain fold and steep push suites | `overlap-batch-partner`, crowd, placement, standing and blocked-move contracts. Rapier stairs, push, grapple, crease, pocket, overhang and terrain scenarios exercise the full move |
| Kinematic poses, media and compound bodies | `kinematic_pose`, `medium`, `compound_bodies`, including off-centre impulses and waking a supported child | `step-kinematic-pose`, `step-medium`, `step-compound` and corresponding Rapier scenarios |
| Rope and revolute joints | `joints` and `revolute_joints` cover canonical row order, limits, motors, sleep, state queries, removal and rollback | `joint-id-lookup`, `step-joints`, `step-revolute-joints`, Rapier rope and robot scenarios |
| Physical checkpoints and exact continuation | `floating_checkpoints`, `checkpoint_zone`, rollback and cross-target hash suites | `checkpoint-geometry-lookup`, the explicit zone checkpoint timing test, and the steady-state zone step work contract |

Integration suites live in [tests](../tests). The
[work contracts](../.performance/contract.json) specify the dimensions and counter bounds.
The [work tests](../tests/work_complexity.rs) exercise them through the engine API.
The [oracle scenarios](../oracle/src/scenarios) time complete consumer operations against
Rapier on native and WASM. The [repository commands](../AGENTS.md#layout-and-commands)
run each suite.

To inspect function execution locally, run
`cargo llvm-cov --locked --features checkpoints,work-counters --html` with
`cargo-llvm-cov` and the Rust `llvm-tools` component installed. Inspect missed physics
decisions through their callers. A zero count for the stale query-tree fallback is expected
in public workloads and has its own oracle check. Formatting errors, constant accessors
and rejection paths have different verification needs from the normal step and query paths.
