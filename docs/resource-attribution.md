# Physics resource attribution for Greyhaven

The engine-side diagnostic for [physics-engine#619](https://github.com/moritzbrantner/physics-engine/issues/619)
supports [MMORPG's Greyhaven capacity study](https://github.com/moenarch-games/mmorpg/issues/1359).
It can explain an engine cost after the host identifies the expensive call or phase. Its
worlds run in one native process on one thread. Use the capacity run for player capacity,
whole-host memory, contention and the cost of the transport, persistence and gameplay layers.

## Sampling from a consumer

- Use the successful `World::step` report for rigid steps. `pair_tests` and `narrow_tests`
  include remaining-time CCD pairs. `convergence.constraint_visits` counts row visits across
  solver iterations. The bookkeeping and position reports describe broad bounds updates,
  support/wake traversal and position correction. `woken_bodies` counts contact wakes in
  the step. The transaction report describes journal work and its vector capacities.
- For a diagnostic build, enable `physics-engine/work-counters`. Take
  `work::read()` before and after the operation on the same thread, and use
  `Counter::ALL` to label the deltas. A reset is also available for an exclusive sampling
  window. The engine keeps a fixed number of integers per thread, without world state or
  per-call records. Reads cover every engine world on that thread, so sample separately
  around a character batch, rigid response lane, standalone query or geometry admission
  when their costs need to be isolated. Ordinary builds compile the increments out.
- `TreeNodes`, `TreeInserts`, `TreeBuilds` and `WideTreeLeaves` describe different
  broad-phase operations. `CharacterMoves`, `CharacterCasts` and `CharacterOverlaps`
  describe requested motion and the shape queries it issues. `ExactTests` counts query
  bodies after pruning. `CcdPairs` and `CcdNarrowTests` isolate the remaining-time CCD
  work within a successful step's aggregate pair and narrow-phase counts.
  `SleptBodies` and `WokenBodies` count transition attempts, including game-owned sleep and
  wakes outside rigid steps. Direct work counters can include work from rejected calls or
  a step rolled back on error. Keep those windows separate from successful-step totals.
  `MeshPreparations`, `HeightfieldPreparations` and `HullPreparations` count prepared mesh
  triangles, prepared heightfield triangles and input hull vertices respectively.
  `MeshNodes` and `MeshTriangles` track actual search work.
- Sample `World::triangle_mesh_memory` outside the tick. Its unique payload counts the
  actual prepared mesh and topology allocations reachable from the sampled worlds.
  Its referenced payload counts each admission, including multiple admissions of the
  same preparation. The gap measures sharing already present in the sample. Two equal
  descriptions prepared independently count twice. Slot capacity is world-owned and
  stays allocated after removing a mesh, while a removed body releases its geometry
  reference. Heightfields and hulls have separate representations.
- `World::character_scratch_bytes`, the retained capacities in `World::last_report`
  and `World::last_step_transaction` cover specific reusable buffers. The oracle keeps
  these capacities separate from allocator accounting. Sampled capacities exclude malloc
  overhead, memory held outside the measured worlds, and other world allocations such as
  the body store and query trees. No memory field is an RSS estimate.

## Reproduce the engine measurements

Build both release variants before timing. Select a stable CPU and keep its sibling quiet when
comparing the two builds. Each row contains seven matched-duration samples with the lane order
rotated. Build and tick times are separately reported as medians. An additional replay collects
operation and heap counts, with the trace buffer reserved outside the sample. The Rapier rows
provide equivalent workload controls and report engine-specific counters as unavailable.

```sh
export CARGO_BUILD_JOBS=2
cargo build --release --locked -p physics-oracle --features resources,work-counters --bin resources
cp target/release/resources target/release/resources-counted
cargo build --release --locked -p physics-oracle --features resources --bin resources
taskset -c 6 target/release/resources --timing-only > /tmp/physics-plain.jsonl
taskset -c 6 target/release/resources-counted > /tmp/physics-counted.jsonl
```

Use `--only dispersed`, `--only crowd`, `--only mmorpg-tick`, `--only rubble-wake`,
`--only redbrand-cave` or `--only ccd-ricochet` to rerun one workload. The corpus uses
MMORPG's retained capsule batches and per-operation query patterns, current Rapier's rebuild and
per-character update pattern, and the existing sleeping-rubble and CCD oracle lanes. The
dispersed control uses the crowd's population, duration, floor and speed with parallel
lanes clear of one another. The Redbrand routes use the actual authored cave meshes already
in the oracle. The four-world comparison gives each world its own bodies, characters and trees
and holds the source geometry constant. The diagnostic sharing lane changes only preparation
and admission through the existing prepared-mesh API. All worlds must reproduce their respective
oracle traces, and shared meshes must give the same engine trace as independent preparation.

The heap sample records successful alloc, zeroed alloc and realloc calls. Requested volume
includes the full new size of a realloc. Net live bytes are the change from the start of the
sample. Peak live bytes above the start describe temporary capacity in use at one time, and
peak above the end also shows temporary headroom over what was left by the phase. The peaks
include any retained storage grown in that window. The allocator sample includes the scenario
driver along with the engine and excludes allocator metadata, system page behavior and RSS.
Construction includes fixture decoding, and both engine Redbrand variants decode the source
once per sample. First tick, middle ticks and the final 30 ticks separate warm-up from the steady
tail. The regular timing replays disable heap counting and do not sample capacities.

## Measured results

The run used this change over Physics Engine `4034b36`, the Greyhaven capacity call sites at
MMORPG `e8b9072`, the shared conventions at `d3f519264c4de4f086d19a1c704de47fba37c5a4`
and the locked Rapier 0.36.1. The Linux x86-64 release builds used rustc 1.100.1
(`20ddd0171`), an AMD Ryzen 7 5700X and CPU affinity to logical CPU 6 (sibling 14).
This was a shared workstation with frequency scaling enabled.

- The 80-character dispersed and clustered controls requested 21,520 moves each over ticks
  1–269. Clustered motion made 23,824 casts and 52,674 exact query body tests, compared with
  21,520 casts and 43,040 tests dispersed. Both ran with zero heap requests after the first
  tick and 9,504 bytes of character scratch capacity. More local search work explains the
  extra work during the encounters, and warm allocation churn is ruled out for this control.
- The rubble control ended with 54 sleeping bodies. During its last 30 ticks the engine
  recorded zero pair tests, solver row visits and wake/sleep transitions. It still retained
  116,490 bytes of bookkeeping scratch, 8,944 bytes of geometry cache and 27,792 bytes of
  journal vector capacity. The driver also rebuilds a live-piece vector every tick, so heap
  counts from this lane include a harness allocation even while engine work counters are idle.
- Of 188 narrow-phase pair tests on the ricochet control, 120 belonged to the remaining-time
  CCD search. That is a share of pair tests only. Query costs per pair can differ.

Four worlds admitted 56 chunks from the 14-chunk, 168-triangle Redbrand Cave fixture.

| Construction metric | Independently prepared | Shared preparation |
| --- | ---: | ---: |
| Triangles prepared | 672 | 168 |
| Unique immutable geometry payload | 236,320 B | 59,080 B |
| World-owned mesh slot capacity | 1,024 B | 1,024 B |
| Net live heap bytes | 350,368 B | 162,712 B |
| Allocation and resize requests | 1,436 | 835 |
| Requested heap volume | 519,210 B | 296,106 B |
| Peak live bytes above phase end | 4,480 B | 5,488 B |

Both engine lanes visited 448,840 mesh nodes and tested 52,640 mesh triangles across
all four worlds' 300 ticks, and every observation matched. An earlier oracle already
checks independently prepared and shared meshes in Redbrand's rigid response lanes
(`redbrand-rigid-mesh` and `redbrand-rigid-mesh-shared`). The new counts identify duplicated
retained preparation as a construction cost and compare it with scratch and allocation
volume.

MMORPG's engine adapter already uses prepared heightfields across retained worlds. It
admits authored triangle meshes independently through `insert_response_body`, including
when constructing response worlds. The 177,240 B saved in the four-world Redbrand sample
makes shared prepared admission a candidate for the existing #1359 host experiments. Measure
complete world assembly and recovery with the actual mix of static shapes before changing
that owner path. The current engine already supplies the shared immutable representation.

### Sampled timing and counter cost

Native time is in microseconds per world tick. The first three timing columns are
medians with counters disabled. The last column gives the median paired change with
counters enabled and the range across three pairs of runs. Each run takes seven
samples. The short dispersed, crowd and Redbrand workloads were alternated by
workload to reduce drift. The others were paired across full-corpus runs.

| Workload | Engine | Rapier adapter | Bare Rapier | Engine counter delta |
| --- | ---: | ---: | ---: | ---: |
| Dispersed | 52.50 | 158.41 | 89.79 | −2.3% (−2.3% to −2.1%) |
| Crowd | 63.42 | 165.78 | 105.75 | −0.5% (−1.9% to −0.4%) |
| Redbrand, four worlds | 16.23 | 73.96 | 64.17 | +0.4% (−0.4% to +1.7%) |
| Town tick | 100.57 | 1,010.16 | 418.05 | +1.0% (−12.8% to +3.3%) |
| Sleeping rubble | 28.05 | 30.03 | — | +2.8% (−0.9% to +4.1%) |
| CCD ricochet | 2.15 | 100.06 | 3.22 | +7.0% (−3.7% to +7.8%) |

For the four-world Redbrand lane, counters-off construction measured 189 µs independently
prepared and 116 µs shared. Ticks took 16.23 and 16.22 µs per world respectively. The most
repeatable measured benefit is immutable retained payload and construction work. The
short-run time deltas include noise and compiler layout effects. The counter-free Rapier
controls also moved between builds. Keep profiler builds and ordinary builds in separate
timing baselines, and use the work counters for diagnosis rather than timing claims.
