# Agent guidance

## Authority

The current direction is in [technical decisions](docs/technical-decisions.md): MMORPG's production native, server and WASM builds use Physics Engine only (mmorpg#648); Rapier compiles there only under its optional `physics-ab` A/B feature, so there is no production fallback and engine gaps MMORPG hits must be closed in the engine. ARPG keeps Rapier as its production backend, with Physics Engine only behind its test/bench `physics-ab` feature. Rapier remains the independent behavioural oracle and performance baseline. Implement missing capabilities ad hoc for actual consumer needs through one performance-oriented f32 `approximate::World`; park work not backed by a concrete consumer scenario. Keep the games' backend selection and gameplay outcomes in their own repositories.

Domain-neutral geometry and algorithm kernels belong in `rust-kernels`; Physics Engine consumes them and owns body/world state, contact persistence, CCD admission, wake/sleep policy, response and character movement. Keep ECS, rendering, game-loop, scene, editor and UI concepts outside the engine.

## Numerical policy

- Physical state is `f32` (`approximate::Real`); time is `f64` (`numeric::Scalar`). There is one build and no f64 reference build; Rapier is the reference.
- Keep `geometry-kernels` calls behind the conservative widen/narrow boundary in `src/approximate/primitive.rs`; see `docs/numerics.md`.
- Integers are for ids, flags and counters, not continuous physical quantities.
- Validate finite values and ranges, use scale-aware tolerances, and keep swept bounds conservative. Never hide numerical failures with saturating casts.

## Determinism

- Order pairs, events and query ties by stable body id. Results must be identical across worker counts on the same build and target. Across targets the engine's own code avoids the platform libm: transcendental functions come from the `libm` crate (`clippy.toml` bans std's in `src/`), and a pinned state hash is checked natively and on WASM (#576); there is no general cross-target bit-identity claim (`geometry-kernels` still uses std's in media and heightfield preparation).
- Keep authoritative state and collision decisions independent of JavaScript and rendering.
- A collision repair must fix tunneling/contact semantics, not hide a failing test.

## Continuous collision detection

Fast-moving bodies must be tested across the requested interval. Do not replace swept time-of-impact checks with frame-end overlap checks.

## Layout and commands

| Path | Role |
| --- | --- |
| `src/` | The `physics-engine` crate: `approximate::World`, queries, opt-in checkpoints; `fluid` steps liquids and gases beside a world ([fluids](docs/fluids.md)) |
| `demo-wasm/` | Narrow WASM adapter for the Pages sandbox; owns no physics rules |
| `site/` | Pages UI over `demo-wasm`; never reconstructs collision truth in JavaScript |
| `oracle/` | Rapier oracle: every parity scenario on Rapier (`rapier3d =0.36.1`) and Physics Engine |

All three crates are one Cargo workspace with one `Cargo.lock` and one `target/`. Plain `cargo build`/`test` cover only `physics-engine` (`default-members`); select the others with `-p physics-oracle` / `-p physics-engine-demo` or `--workspace`.

```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --all-features --locked -- -D warnings   # crate, oracle, demo-wasm
cargo clippy --workspace --all-targets --locked -- -D warnings
cargo build --workspace --locked
cargo test --profile quick --locked --test joints   # edit loop on one test file: unoptimized, so it builds several times faster
cargo test --workspace --locked --features physics-engine/checkpoints,physics-engine/parallel
cargo test --locked --features checkpoints,indexed-storage   # every suite on BodyStorage::Indexed
bash scripts/build-pages.sh                  # Pages build + WASM smoke test
bash scripts/cross-target-wasm.sh            # pinned state hash of tests/cross_target_hash.rs on WASM (also run by build-pages.sh)
cargo run --release --locked -p physics-oracle   # Rapier oracle: invariants + native perf gate
cargo run --release --locked -p physics-oracle -- --only stairs --no-timing --dump /tmp/traces   # debugging; --list, --keep-going
cargo run --release --locked -p physics-oracle --bin probe -- --floor --box 2,1,0,0.25,1,2 --at 0,0.8025,0 --desired 2,0,0   # one move on both engines
node scripts/oracle-wasm.mjs                 # Rapier oracle on WASM: invariants + 1.10× perf gate
bash scripts/size-budget.sh                  # the WASM oracle (blocking), then each engine's WASM size against .performance/size.json (advisory, PRINCIPLE-015)
cargo test --release --features work-counters,checkpoints --test work_complexity   # Big-O work contracts (self-checking)
bun <coding-tooling>/src/router.ts performance work --root .            # the same, judged by coding-tooling as in CI
cargo test --release --locked -p physics-oracle --features work-counters --test full_scan   # oracle scenarios: no stale-tree fallback scan
scripts/local-kernels.sh on [../rust-kernels] | off                  # test against a local rust-kernels change
```

CI (`.github/workflows/validate.yml`) runs these on plain Ubuntu with the `rust-toolchain.toml` toolchain; the `fast` tier is declared in `.coding-tooling.json`.

## Execution scope

- **One task = one branch = one PR**, targeting `main`. A task is one eligible issue. Deliver its scope, its oracle scenario and the docs it changes on that branch.
- **Stay inside the task.** Note unrelated findings in one line of the PR description.
- **Check behaviour against Rapier first.** Before filing or fixing a character-movement gap, reproduce it with the single-move probe (`oracle/src/probe.rs`, `--bin probe`): what Rapier does from the same pose is the answer, not a whole-scenario trace.
- **Rapier oracle.** Every parity PR adds its scenario to the shared Rapier harness; CI checks behaviour invariants and fails when Physics Engine is slower than Rapier (native 1.05×, WASM 1.10×, against the consumer pattern and bare Rapier; adapter lanes that re-add every body each tick gate on the consumer pattern only, see D4 in technical decisions). Do not add other ratchets, evidence packaging or attestation.
- **Complexity contracts.** A change that alters an operation's work class updates `.performance/contract.json` in the same PR with the reason in the metric's `notes`; new operations add their world family to `tests/work_complexity.rs`.
- **Experimental API.** Pick the cleanest API for the consumers; no deprecation windows, shims or back-compat layers. Update `docs/world-api-contract.md` and `docs/consumer-capabilities.md` when the API or a capability's status changes.
- **Checkpoints** are an opt-in debugging/logging feature. When a change alters their wire layout or continuation semantics, bump the format or algorithm version once and update `docs/floating-checkpoints.md`; no new checkpoint features.
- **Validate in tiers.** Run focused tests while iterating; CI is the full gate. A red check blocks merge; fix it.
- **Short PR descriptions.** What changed, API changes, the checks that ran, anything not verified.
