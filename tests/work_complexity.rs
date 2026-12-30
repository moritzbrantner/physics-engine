#![allow(unsafe_code)] // The counting global allocator below; the library forbids unsafe code.
//! Complexity contracts (`.performance/contract.json` schemaVersion 2 `operations`): each test
//! builds one world family, scales one dimension at doubling points while holding the others,
//! checks results against simple references, and records deterministic work counters. With
//! `PHYSICS_ENGINE_WORK_EVIDENCE_DIR` set (`scripts/collect-work-evidence.sh`), samples go to
//! `<operation>.json` for `coding-tooling performance work`; otherwise the test asserts the
//! declared bounds itself.
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use physics_engine::{
    BodyId, CollisionLayers3d,
    approximate::{
        Autostep, Body, BodyStorage, CharacterMove, CharacterMoveResult, CheckpointContext,
        CompoundChild, Config, DistanceJoint, Error, HeightfieldDesc, Medium, Motor,
        PreparedCompound, Quaternion, QueryFilter, QueryHit, QueryPose, RayCast, RayHit,
        RevoluteJoint, Shape, ShapeCast, Vector as V, World,
    },
    work::{self, Counter},
};

#[path = "support/ccd_scaling.rs"]
mod ccd_fixture;
#[path = "support/ccd_dense.rs"]
mod dense_fixture;

// ---- counting allocator (this test binary only) ----
struct Counting;
std::thread_local! { static ALLOCATIONS: Cell<Option<u64>> = const { Cell::new(None) }; }
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCATIONS.with(|a| {
            if let Some(n) = a.get() {
                a.set(Some(n + 1));
            }
        });
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        ALLOCATIONS.with(|a| {
            if let Some(n) = a.get() {
                a.set(Some(n + 1));
            }
        });
        unsafe { System.realloc(ptr, layout, size) }
    }
}
#[global_allocator]
static ALLOCATOR: Counting = Counting;

/// Heap allocations (alloc + realloc) made by `f` on this thread.
fn allocations(f: impl FnOnce()) -> u64 {
    ALLOCATIONS.with(|a| a.set(Some(0)));
    f();
    ALLOCATIONS.with(Cell::take).unwrap()
}

// ---- evidence ----
type Sample = (Vec<(&'static str, u64)>, Vec<(&'static str, u64)>);

fn evidence_dir() -> Option<std::path::PathBuf> {
    std::env::var_os("PHYSICS_ENGINE_WORK_EVIDENCE_DIR").map(Into::into)
}

fn write(operation: &str, samples: &[Sample]) {
    let fields = |pairs: &[(&str, u64)]| {
        pairs
            .iter()
            .map(|(k, v)| format!("\"{k}\":{v}"))
            .collect::<Vec<_>>()
            .join(",")
    };
    let body = samples
        .iter()
        .map(|(d, m)| {
            format!(
                "{{\"dimensions\":{{{}}},\"metrics\":{{{}}}}}",
                fields(d),
                fields(m)
            )
        })
        .collect::<Vec<_>>()
        .join(",");
    let dir = evidence_dir().expect("evidence directory");
    std::fs::write(
        dir.join(format!("{operation}.json")),
        format!("{{\"id\":\"{operation}\",\"samples\":[{body}]}}\n"),
    )
    .expect("writable evidence directory");
}

/// Self-check when not collecting: the exact classes `constant` and `linear` (marginal work
/// never increases); the tolerant classes (`logarithmic`, `polynomial`, products) are judged by
/// `coding-tooling performance work` in CI. Groups agree on the other dimensions, as there.
fn judge(operation: &str, samples: &[Sample], bounds: &[(&str, &str, &str)]) {
    if std::env::var_os("WORK_PRINT").is_some() {
        eprintln!("{operation}: {samples:?}");
    }
    if evidence_dir().is_some() {
        write(operation, samples);
        return;
    }
    for &(metric, dimension, bound) in bounds {
        let value = |s: &Sample, name: &str| {
            s.0.iter()
                .chain(&s.1)
                .find(|(k, _)| *k == name)
                .map(|(_, v)| *v)
                .unwrap()
        };
        // The contract's `budget.max: 0`, at every point.
        if bound == "zero" {
            for s in samples {
                assert_eq!(value(s, metric), 0, "{operation}.{metric} at {:?}", s.0);
            }
            continue;
        }
        let mut groups: Vec<Vec<&Sample>> = Vec::new();
        for s in samples {
            let key: Vec<_> = s.0.iter().filter(|(k, _)| *k != dimension).collect();
            match groups.iter_mut().find(|g| {
                g[0].0
                    .iter()
                    .filter(|(k, _)| *k != dimension)
                    .collect::<Vec<_>>()
                    == key
            }) {
                Some(g) => g.push(s),
                None => groups.push(vec![s]),
            }
        }
        for mut g in groups.into_iter().filter(|g| g.len() > 1) {
            g.sort_by_key(|s| value(s, dimension));
            let x: Vec<i128> = g.iter().map(|s| value(s, dimension) as i128).collect();
            let v: Vec<i128> = g.iter().map(|s| value(s, metric) as i128).collect();
            match bound {
                "constant" => assert!(
                    v.iter().all(|&y| y <= v[0]),
                    "{operation}.{metric} grows with {dimension}: {v:?}"
                ),
                _ => {
                    let first = (v[1] - v[0]).max(0);
                    for i in 1..v.len() - 1 {
                        assert!(
                            (v[i + 1] - v[i]) * (x[1] - x[0]) <= first * (x[i + 1] - x[i]),
                            "{operation}.{metric} grows faster than linear in {dimension}: {v:?} at {x:?}"
                        );
                    }
                }
            }
        }
    }
}

// ---- world families ----

const SPACING: f32 = 2.0;
const BOX: f32 = 0.5;

/// `2^log2` unit boxes on a regular 2 m grid (constant density), keyed by grid index.
fn town(log2: u32) -> World {
    town_with(log2, BodyStorage::Ordered, 1)
}

/// `town` on `storage`, with keys `stride` apart (gaps for inserts in the middle of the order).
fn town_with(log2: u32, storage: BodyStorage, stride: u64) -> World {
    let mut w = World::new(Config {
        gravity: V::ZERO,
        body_storage: storage,
        ..Config::default()
    })
    .unwrap();
    let (cols, rows) = (1usize << log2.div_ceil(2), 1usize << (log2 / 2));
    for j in 0..rows {
        for i in 0..cols {
            let key = (j * cols + i) as u64 * stride;
            let p = V(i as f32 * SPACING, BOX, j as f32 * SPACING);
            w.add_body(Body::keyed(key, Shape::Box(V(BOX, BOX, BOX)), p, 0.0))
                .unwrap();
        }
    }
    w
}

/// A box centre on the grid (always inside the smallest town).
fn cell(i: usize, j: usize) -> V {
    V(i as f32 * SPACING, BOX, j as f32 * SPACING)
}

/// (tree nodes, exact tests, full-scan bodies) of `f`.
fn counted(f: impl FnOnce()) -> (u64, u64, u64) {
    work::reset();
    f();
    (
        work::get(Counter::TreeNodes),
        work::get(Counter::ExactTests),
        work::get(Counter::FullScanBodies),
    )
}

/// Budget 0 (#414): no query or character operation takes the stale-tree fallback scan.
const NO_FULL_SCAN: (&str, &str, &str) = ("full-scan-bodies", "", "zero");
/// Contact-free churn does not traverse retained contact pairs (#448).
const NO_CACHED_PAIR_VISITS: (&str, &str, &str) = ("cached-pair-visits", "", "zero");

const SIZES: [u32; 6] = [9, 10, 11, 12, 13, 14];
const HITS: [u64; 5] = [1, 2, 4, 8, 16];
const QUERIES: u64 = 64;

/// Rays along a grid row crossing exactly `hits` boxes, from a few starting columns.
fn row_ray(start: usize, hits: u64) -> RayCast {
    let o = cell(start, 3) - V(SPACING * 0.5, 0.0, 0.0);
    RayCast::new(o, V(SPACING * hits as f32, 0.0, 0.0))
}

#[test]
fn ray_casts_are_log_n_plus_k() {
    let mut first = Vec::new();
    let mut all = Vec::new();
    let mut hits_out: Vec<RayHit> = Vec::with_capacity(64);
    for (log2, hits) in SIZES
        .iter()
        .map(|&s| (s, 4))
        .chain(HITS.iter().filter(|&&k| k != 4).map(|&k| (12, k)))
    {
        let w = town(log2);
        let (mut n_first, mut e_first, mut n_all, mut e_all) = (0, 0, 0, 0);
        let (mut b_first, mut b_all) = (0, 0);
        // Full-scan bodies are totals over every query, so a single fallback shows.
        let (mut f_first, mut f_all) = (0, 0);
        for q in 0..QUERIES as usize {
            let cast = row_ray(q % 8, hits);
            let (n, e, f) = counted(|| {
                let hit = w
                    .cast_ray_first(cast, QueryFilter::default())
                    .unwrap()
                    .unwrap();
                assert_eq!(
                    w.body(hit.body).unwrap().key,
                    Some(3 * ((1 << log2.div_ceil(2)) as u64) + (q % 8) as u64)
                );
            });
            n_first += n;
            e_first += e;
            b_first += work::get(Counter::BoundTests);
            f_first += f;
            let (n, e, f) = counted(|| {
                w.cast_ray(cast, QueryFilter::default(), &mut hits_out)
                    .unwrap();
            });
            assert_eq!(hits_out.len() as u64, hits);
            n_all += n;
            e_all += e;
            b_all += work::get(Counter::BoundTests);
            f_all += f;
        }
        if hits == 4 {
            first.push((
                vec![("bodies", 1u64 << log2)],
                vec![
                    ("tree-nodes", n_first / QUERIES),
                    ("exact-tests", e_first / QUERIES),
                    ("bound-tests", b_first / QUERIES),
                    ("full-scan-bodies", f_first),
                ],
            ));
        }
        all.push((
            vec![("bodies", 1u64 << log2), ("hits", hits)],
            vec![
                ("tree-nodes", n_all / QUERIES),
                ("exact-tests", e_all / QUERIES),
                ("bound-tests", b_all / QUERIES),
                ("full-scan-bodies", f_all),
            ],
        ));
    }
    judge(
        "ray-first",
        &first,
        &[
            ("exact-tests", "bodies", "constant"),
            ("bound-tests", "bodies", "constant"),
            NO_FULL_SCAN,
        ],
    );
    judge(
        "ray-all",
        &all,
        &[
            ("exact-tests", "bodies", "constant"),
            ("exact-tests", "hits", "linear"),
            ("bound-tests", "bodies", "constant"),
            ("bound-tests", "hits", "linear"),
            NO_FULL_SCAN,
        ],
    );
}

#[test]
fn shape_queries_are_log_n_plus_k() {
    let mut overlap = Vec::new();
    let mut sweep = Vec::new();
    let mut out: Vec<QueryHit> = Vec::with_capacity(256);
    // Overlap squares of side s boxes give s² hits; sweeps along a row give `hits` hits.
    for (log2, side) in SIZES
        .iter()
        .map(|&s| (s, 2u64))
        .chain([1u64, 4, 8, 16].iter().map(|&s| (12, s)))
    {
        let w = town(log2);
        let (mut n, mut e, mut scans) = (0, 0, 0);
        for q in 0..QUERIES as usize {
            let corner = cell(q % 8, 2);
            let half = SPACING * side as f32 * 0.5 - 0.6;
            let centre = corner
                + V(
                    SPACING * (side as f32 - 1.0) * 0.5,
                    0.0,
                    SPACING * (side as f32 - 1.0) * 0.5,
                );
            let (a, b, f) = counted(|| {
                w.overlap_shape(
                    QueryPose::new(Shape::Box(V(half, 0.4, half)), centre),
                    QueryFilter::default(),
                    &mut out,
                )
                .unwrap();
            });
            assert_eq!(out.len() as u64, side * side);
            n += a;
            e += b;
            scans += f;
        }
        overlap.push((
            vec![("bodies", 1u64 << log2), ("hits", side * side)],
            vec![
                ("tree-nodes", n / QUERIES),
                ("exact-tests", e / QUERIES),
                ("full-scan-bodies", scans),
            ],
        ));
    }
    for (log2, hits) in SIZES
        .iter()
        .map(|&s| (s, 4))
        .chain(HITS.iter().filter(|&&k| k != 4).map(|&k| (12, k)))
    {
        let w = town(log2);
        let (mut n, mut e, mut scans) = (0, 0, 0);
        for q in 0..QUERIES as usize {
            let cast = row_ray(q % 8, hits);
            let pose = QueryPose::new(Shape::Sphere(0.2), cast.origin);
            let (a, b, f) = counted(|| {
                w.cast_shape(
                    ShapeCast::new(pose, cast.displacement),
                    QueryFilter::default(),
                    &mut out,
                )
                .unwrap();
            });
            assert_eq!(out.len() as u64, hits);
            n += a;
            e += b;
            scans += f;
        }
        sweep.push((
            vec![("bodies", 1u64 << log2), ("hits", hits)],
            vec![
                ("tree-nodes", n / QUERIES),
                ("exact-tests", e / QUERIES),
                ("full-scan-bodies", scans),
            ],
        ));
    }
    let bounds = [
        ("exact-tests", "bodies", "constant"),
        ("exact-tests", "hits", "linear"),
        NO_FULL_SCAN,
    ];
    judge("overlap-shape", &overlap, &bounds);
    judge("cast-shape", &sweep, &bounds);
}

/// A body far away, alive or removed, leaves queries elsewhere their work (#646): each lookup
/// pads for its own coordinates and each leaf for its own.
#[test]
fn a_body_far_away_costs_queries_elsewhere_nothing() {
    let mut w = town(12);
    let mover = {
        let settings = w.character_settings();
        let at = cell(5, 5) + V(SPACING * 0.5, 0.0, SPACING * 0.5);
        let mut body = Body::keyed(1_000_000, Shape::capsule(0.2, 0.1), at, 1.0);
        body.external = true;
        let id = w.add_body(body).unwrap();
        w.add_character(id, settings).unwrap();
        id
    };
    let mut hits: Vec<QueryHit> = Vec::new();
    let mut out: Vec<CharacterMoveResult> = Vec::new();
    let mut work = |w: &mut World| {
        let ray = RayCast::new(cell(3, 3) + V(1.0, 2.0, 1.0), V(0.0, -4.0, 0.0));
        let pose = QueryPose::new(Shape::Sphere(0.3), cell(9, 4) + V(1.0, 0.0, 1.0));
        let step = CharacterMove {
            body: mover,
            desired: V(0.05, 0.0, 0.0),
            exclude: None,
            autostep: None,
        };
        let first = |c: (u64, u64, u64)| (c.0 + work::get(Counter::BoundTests), c.1);
        [
            first(counted(|| {
                w.cast_ray_first(ray, QueryFilter::default()).unwrap();
            })),
            first(counted(|| {
                w.overlap_shape(pose, QueryFilter::default(), &mut hits)
                    .unwrap();
            })),
            first(counted(|| w.move_characters(&[step], &mut out).unwrap())),
        ]
    };
    let before = work(&mut w);
    for depth in [1e5, 1e7, 1e9] {
        let far = w
            .add_body(Body::new(Shape::Sphere(0.5), V(0.0, -depth, 0.0), 1.0))
            .unwrap();
        for (now, before) in work(&mut w).iter().zip(&before) {
            // The moving tree has one leaf more to pass: two nodes a descent.
            assert!(
                now.0 <= before.0 + 8 && now.1 == before.1,
                "beside a body at -{depth}: {now:?}, without it {before:?}"
            );
        }
        w.remove_body(far).unwrap();
        for (now, before) in work(&mut w).iter().zip(&before) {
            assert!(
                now.0 <= before.0 + 2 && now.1 == before.1,
                "after a body at -{depth}: {now:?}, without it {before:?}"
            );
        }
    }
}

/// The relayouts after which [`queries_after_a_relayout_use_the_tree`] queries: a checkpoint
/// restore, a step whose transaction rolled back, and a step that retired a body.
const RELAYOUTS: [u64; 3] = [1, 2, 3];

/// `town(log2)` after relayout `kind` (see [`RELAYOUTS`]). The extra bodies sit at z ≤ -20,
/// away from every query below.
fn relaid_town(log2: u32, kind: u64) -> World {
    let mut w = town(log2);
    match kind {
        1 => {
            let context = CheckpointContext {
                build: [1; 32],
                content: [2; 32],
            };
            w.checkpoint(context).unwrap().restore(&[]).unwrap()
        }
        2 => {
            // A non-finite sweep input fails the collision search (as in
            // tests/floating_sweep_failures.rs): the step's transaction rolls back.
            let at = V(0.0, 0.0, -20.0);
            w.add_body(Body::keyed(1 << 40, Shape::Sphere(1.0), at, 0.0))
                .unwrap();
            let capsule = Body::keyed(
                1 << 41,
                Shape::capsule(0.0, 1.0),
                at - V(4.0, 0.0, 0.0),
                0.1,
            );
            let capsule = w.add_body(capsule).unwrap();
            w.step(0.01).unwrap();
            w.add_force(capsule, V(f32::MAX, 0.0, 0.0)).unwrap();
            assert!(matches!(
                w.step(0.1),
                Err(Error::CollisionSearchFailed { .. })
            ));
            w
        }
        _ => {
            let at = V(0.0, 0.0, -40.0);
            w.add_body(Body::keyed(1 << 40, Shape::Box(V(0.1, 2.0, 2.0)), at, 0.0))
                .unwrap();
            let mut shot = Body::keyed(1 << 41, Shape::Sphere(0.1), at - V(1.0, 0.0, 0.0), 0.3);
            shot.ccd = true;
            shot.retire_on_impact = true;
            shot.velocity = V(40.0, 0.0, 0.0);
            let shot = w.add_body(shot).unwrap();
            assert_eq!(w.step(0.1).unwrap().retired, [shot]);
            w
        }
    }
}

/// Queries straight after a restore, a rolled-back step or a retirement still descend the query
/// tree: no O(n) stale-tree fallback scan (#414).
#[test]
fn queries_after_a_relayout_use_the_tree() {
    let mut samples = Vec::new();
    let mut rays: Vec<RayHit> = Vec::with_capacity(64);
    let mut out: Vec<QueryHit> = Vec::with_capacity(64);
    for kind in RELAYOUTS {
        for log2 in SIZES {
            let w = relaid_town(log2, kind);
            let (mut nodes, mut scans) = (0, 0);
            // Spread over the whole town, so the counts average the tree's shape.
            let (cols, rows) = (1usize << log2.div_ceil(2), 1usize << (log2 / 2));
            for q in 0..QUERIES as usize {
                let (i, j) = ((q * 7) % (cols - 6), 1 + (q * 5) % (rows - 3));
                let start = cell(i, j) - V(SPACING * 0.5, 0.0, 0.0);
                let cast = RayCast::new(start, V(SPACING * 4.0, 0.0, 0.0));
                let (n, _, f) = counted(|| {
                    w.cast_ray_first(cast, QueryFilter::default())
                        .unwrap()
                        .unwrap();
                    w.cast_ray(cast, QueryFilter::default(), &mut rays).unwrap();
                    let centre = cell(i, j) + V(SPACING * 0.5, 0.0, SPACING * 0.5);
                    w.overlap_shape(
                        QueryPose::new(Shape::Box(V(SPACING - 0.6, 0.4, SPACING - 0.6)), centre),
                        QueryFilter::default(),
                        &mut out,
                    )
                    .unwrap();
                    assert_eq!(out.len(), 4);
                    let pose = QueryPose::new(Shape::Sphere(0.2), cast.origin);
                    w.cast_shape(
                        ShapeCast::new(pose, cast.displacement),
                        QueryFilter::default(),
                        &mut out,
                    )
                    .unwrap();
                    assert_eq!(out.len(), 4);
                });
                assert_eq!(rays.len(), 4);
                nodes += n;
                scans += f;
            }
            samples.push((
                vec![("bodies", 1u64 << log2), ("relayout", kind)],
                vec![("tree-nodes", nodes / QUERIES), ("full-scan-bodies", scans)],
            ));
        }
    }
    judge("query-after-relayout", &samples, &[NO_FULL_SCAN]);
}

/// Per-operation work of `op` over `count` operations: (storage moves, tree inserts, order
/// comparisons) averaged, and the worst single operation's total work.
fn churn(
    w: &mut World,
    count: u64,
    mut op: impl FnMut(&mut World, u64),
) -> Vec<(&'static str, u64)> {
    work::reset();
    let mut worst = 0;
    for k in 0..count {
        let before = work::read();
        op(w, k);
        let after = work::read();
        worst = worst.max(after.iter().zip(before).map(|(a, b)| a - b).sum());
    }
    vec![
        (
            "storage-shifts-per-op",
            work::get(Counter::StorageShifts) / count,
        ),
        (
            "tree-inserts-per-op",
            work::get(Counter::TreeInserts) / count,
        ),
        (
            "order-comparisons-per-op",
            work::get(Counter::OrderComparisons) / count,
        ),
        ("cached-pair-visits", work::get(Counter::CachedPairVisits)),
        ("worst-op-work", worst),
    ]
}

fn churn_box(key: u64) -> Body {
    Body::keyed(
        key,
        Shape::Box(V(BOX, BOX, BOX)),
        cell(1, 1) + V(0.0, 5.0, 0.0),
        0.0,
    )
}

/// A scrambled key: consecutive `k` land all over the key range.
fn scramble(k: u64, n: u64) -> u64 {
    (k.wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 20) % n
}

#[test]
fn body_churn_is_amortized_over_a_long_sequence() {
    let mut ordered = Vec::new();
    let mut middle = Vec::new();
    let mut indexed = Vec::new();
    for &log2 in &SIZES {
        let n = 1u64 << log2;
        // Ordered: remove from the middle of the order, add after every body. 4n operations,
        // so the tombstone compactions (at half the records) are part of the average.
        let mut w = town_with(log2, BodyStorage::Ordered, 1);
        let mut live = (0..n).collect::<Vec<_>>();
        let metrics = churn(&mut w, 4 * n, |w, k| {
            let victim = live.swap_remove(scramble(k, live.len() as u64) as usize);
            w.remove_body(w.body_id(victim).unwrap()).unwrap();
            w.add_body(churn_box(n + k)).unwrap();
            live.push(n + k);
        });
        ordered.push((vec![("bodies", n)], metrics));
        // Ordered: add in the middle of the order (keys between existing ones).
        let mut w = town_with(log2, BodyStorage::Ordered, 2);
        let metrics = churn(&mut w, 64, |w, k| {
            w.add_body(churn_box(n + 2 * k + 1)).unwrap();
        });
        middle.push((vec![("bodies", n)], metrics));
        // Indexed: add and remove anywhere in the order.
        let mut w = town_with(log2, BodyStorage::Indexed, 2);
        let mut live = (0..n).map(|i| 2 * i).collect::<Vec<_>>();
        let metrics = churn(&mut w, 4 * n, |w, k| {
            let victim = live.swap_remove(scramble(k, live.len() as u64) as usize);
            w.remove_body(w.body_id(victim).unwrap()).unwrap();
            // Fresh keys in scrambled order: a bijection on each block of n (n is a power of
            // two), shifted per block so keys stay unique and land all over the order.
            let key = 2 * (k.wrapping_mul(2_654_435_761) % n) + 1 + 2 * n * (k / n);
            w.add_body(churn_box(key)).unwrap();
            live.push(key);
        });
        indexed.push((vec![("bodies", n)], metrics));
    }
    judge(
        "body-churn",
        &ordered,
        &[
            ("storage-shifts-per-op", "bodies", "constant"),
            ("tree-inserts-per-op", "bodies", "constant"),
            ("worst-op-work", "bodies", "linear"),
            NO_CACHED_PAIR_VISITS,
        ],
    );
    judge(
        "body-insert-middle",
        &middle,
        &[
            ("storage-shifts-per-op", "bodies", "linear"),
            ("tree-inserts-per-op", "bodies", "constant"),
            NO_CACHED_PAIR_VISITS,
        ],
    );
    judge(
        "body-churn-indexed",
        &indexed,
        &[
            ("storage-shifts-per-op", "bodies", "constant"),
            ("tree-inserts-per-op", "bodies", "constant"),
            NO_CACHED_PAIR_VISITS,
        ],
    );
}

/// One tick of the MMORPG lane pattern (#523): `pieces` keyless transient bodies appended, one
/// step, all removed at once. Every fourth piece is the resting kind: a fixed box.
fn lane_tick(w: &mut World, pieces: u64, cols: usize) -> u64 {
    let ids = (0..pieces)
        .map(|k| {
            let top = cell(k as usize % cols, k as usize / cols);
            let body = if k % 4 == 3 {
                Body::new(
                    Shape::Box(V(0.2, 0.1, 0.2)),
                    top + V(0.0, BOX + 0.1, 0.0),
                    0.0,
                )
            } else {
                Body::new(Shape::Sphere(0.3), top + V(0.0, BOX + 0.3, 0.0), 1.0)
            };
            w.add_body(body).unwrap()
        })
        .collect::<Vec<_>>();
    let report = w.step(1.0 / 60.0).unwrap();
    w.remove_bodies(&ids).unwrap();
    report.position.index_body_scans + report.bookkeeping.active_body_scans
}

#[test]
fn transient_lane_work_follows_the_pieces_not_the_town() {
    for (storage, operation) in [
        (BodyStorage::Ordered, "transient-lane"),
        (BodyStorage::Indexed, "transient-lane-indexed"),
    ] {
        let mut samples = Vec::new();
        let points = SIZES
            .iter()
            .map(|&s| (s, 32u64))
            .chain([16u64, 64, 128, 256].iter().map(|&k| (12, k)))
            // A small town, where the fixed pieces reach 1/16 of it: they must not rebuild
            // its wide tree every tick.
            .chain([64u64, 128, 256].iter().map(|&k| (9, k)));
        for (log2, pieces) in points {
            let statics = 1usize << log2;
            let cols = 1 << log2.div_ceil(2);
            let mut w = World::new(Config {
                body_storage: storage,
                ..Config::default()
            })
            .unwrap();
            for k in 0..statics {
                let p = cell(k % cols, k / cols);
                w.add_body(Body::keyed(k as u64, Shape::Box(V(BOX, BOX, BOX)), p, 0.0))
                    .unwrap();
            }
            // Warm up: the first ticks size the scratch and settle storage.
            for _ in 0..3 {
                lane_tick(&mut w, pieces, cols);
            }
            work::reset();
            let scans = lane_tick(&mut w, pieces, cols);
            assert_eq!(w.body_count(), statics);
            samples.push((
                vec![("statics", statics as u64), ("pieces", pieces)],
                vec![
                    ("body-visits", work::get(Counter::BodyVisits)),
                    ("storage-shifts", work::get(Counter::StorageShifts)),
                    ("cached-pair-visits", work::get(Counter::CachedPairVisits)),
                    ("derived-body-scans", scans),
                    ("wide-tree-leaves", work::get(Counter::WideTreeLeaves)),
                ],
            ));
        }
        judge(
            operation,
            &samples,
            &[
                ("body-visits", "statics", "constant"),
                ("body-visits", "pieces", "linear"),
                ("storage-shifts", "", "zero"),
                ("derived-body-scans", "", "zero"),
                ("wide-tree-leaves", "", "zero"),
                ("cached-pair-visits", "statics", "constant"),
                ("cached-pair-visits", "pieces", "linear"),
            ],
        );
    }
}

/// Independent sphere-on-box contacts (rather than the contact-free churn town), plus a
/// separate unsupported sphere, movable fixed box and removable fixed box. Only `pairs`
/// bodies touch: adding inert fixed bodies changes the world size, not the cached pair count.
fn contact_cache_world(
    pairs: u64,
    inert_statics: u64,
    storage: BodyStorage,
) -> (World, BodyId, BodyId, BodyId) {
    let mut w = World::new(Config {
        body_storage: storage,
        ..Config::default()
    })
    .unwrap();
    for k in 0..pairs {
        let at = V((k % 32) as f32 * 4.0, BOX, (k / 32) as f32 * 4.0);
        w.add_body(Body::keyed(2 * k, Shape::Box(V(BOX, BOX, BOX)), at, 0.0))
            .unwrap();
        let mut sphere = Body::keyed(2 * k + 1, Shape::Sphere(0.3), at + V(0.0, 0.8, 0.0), 1.0);
        // Keep contacts live through warm steps, independent of the sleep policy.
        sphere.sleep_allowed = false;
        w.add_body(sphere).unwrap();
    }
    for k in 0..inert_statics {
        w.add_body(Body::keyed(
            100_000 + k,
            Shape::Box(V(BOX, BOX, BOX)),
            V(10_000.0 + (k % 50) as f32 * 4.0, BOX, (k / 50) as f32 * 4.0),
            0.0,
        ))
        .unwrap();
    }
    let unsupported = w
        .add_body(Body::keyed(
            200_000,
            Shape::Sphere(0.3),
            V(-100.0, 20.0, 0.0),
            1.0,
        ))
        .unwrap();
    let movable = w
        .add_body(Body::keyed(
            200_001,
            Shape::Box(V(BOX, BOX, BOX)),
            V(-110.0, BOX, 0.0),
            0.0,
        ))
        .unwrap();
    let removable = w
        .add_body(Body::keyed(
            200_002,
            Shape::Box(V(BOX, BOX, BOX)),
            V(-120.0, BOX, 0.0),
            0.0,
        ))
        .unwrap();

    for tick in 0..3 {
        let report = w.step(1.0 / 60.0).unwrap();
        if tick > 0 {
            assert!(
                report.contact_points >= pairs,
                "{storage:?}: only {} contact points for {pairs} pairs at tick {tick}",
                report.contact_points
            );
        }
    }
    // Verify that the contacts are persistent and correctly oriented, independently of the
    // unsupported lookup used to measure the exact cache size below.
    for k in [0, pairs / 2, pairs.saturating_sub(1)] {
        if k < pairs {
            assert!(w.has_support(w.body_id(2 * k + 1).unwrap()));
        }
    }
    (w, unsupported, movable, removable)
}

/// Three operations that scan the contact cache (#448). The empty P=0 fixtures are checked
/// directly but excluded from emitted growth evidence (the contract schema requires positive
/// dimension values). `inertCase` selects 0 or 1,150 unrelated statics, and `storage` selects
/// Ordered or Indexed; both are 1-based categorical dimensions in the contract.
#[test]
fn cached_pair_traversal_follows_contacts_not_inert_statics() {
    let mut samples = Vec::new();
    for storage in [BodyStorage::Ordered, BodyStorage::Indexed] {
        for inert_statics in [0, 1150] {
            for pairs in [0, 16, 64, 256, 1024] {
                let (mut w, unsupported, movable, removable) =
                    contact_cache_world(pairs, inert_statics, storage);
                work::reset();
                assert!(!w.has_support(unsupported));
                let support_visits = work::get(Counter::CachedPairVisits);
                assert_eq!(
                    support_visits, pairs,
                    "support lookup must visit every live pair"
                );

                work::reset();
                let old_position = w.body(movable).unwrap().position;
                w.set_static_position(movable, old_position + V(0.0, 0.1, 0.0))
                    .unwrap();
                assert_eq!(w.body(movable).unwrap().position.1, old_position.1 + 0.1);
                let move_visits = work::get(Counter::CachedPairVisits);
                assert_eq!(move_visits, pairs, "static move must visit every live pair");

                work::reset();
                w.set_layers(movable, CollisionLayers3d::new(1, u32::MAX))
                    .unwrap();
                let layer_visits = work::get(Counter::CachedPairVisits);
                assert_eq!(
                    layer_visits, pairs,
                    "a layer change must visit every live pair"
                );

                work::reset();
                assert!(w.remove_body(removable).is_some());
                assert!(w.body(removable).is_none());
                let remove_visits = work::get(Counter::CachedPairVisits);
                assert_eq!(
                    remove_visits,
                    2 * pairs,
                    "removal must count both neighbor and retain traversals"
                );
                if pairs > 0 {
                    let supported = w.body_id(1).unwrap();
                    assert!(w.has_support(supported), "unrelated edits preserve support");
                    // Removing an incident platform discards exactly its pair, without
                    // changing the other independent cached contacts.
                    work::reset();
                    w.remove_body(w.body_id(0).unwrap()).unwrap();
                    assert_eq!(work::get(Counter::CachedPairVisits), 2 * pairs);
                    assert!(!w.has_support(supported));
                    work::reset();
                    assert!(!w.has_support(unsupported));
                    assert_eq!(work::get(Counter::CachedPairVisits), pairs - 1);
                }
                if pairs > 0 {
                    samples.push((
                        vec![
                            ("pairs", pairs),
                            ("inertCase", 1 + u64::from(inert_statics > 0)),
                            ("storage", 1 + u64::from(storage == BodyStorage::Indexed)),
                        ],
                        vec![
                            ("support-cache-pair-visits", support_visits),
                            ("move-cache-pair-visits", move_visits),
                            ("layers-cache-pair-visits", layer_visits),
                            ("remove-cache-pair-visits", remove_visits),
                        ],
                    ));
                }
            }
        }
    }
    let mut bounds = Vec::new();
    for metric in [
        "support-cache-pair-visits",
        "move-cache-pair-visits",
        "layers-cache-pair-visits",
        "remove-cache-pair-visits",
    ] {
        bounds.push((metric, "pairs", "linear"));
        bounds.push((metric, "inertCase", "constant"));
    }
    judge("contact-cache-traversal", &samples, &bounds);
}

/// The same contacts must still wake only their actual neighbors when a fixed support moves
/// or disappears; the work counter must not alter island or contact-removal semantics.
#[test]
fn cached_pair_traversal_preserves_wake_and_removal_semantics() {
    for storage in [BodyStorage::Ordered, BodyStorage::Indexed] {
        let mut w = World::new(Config {
            body_storage: storage,
            ..Config::default()
        })
        .unwrap();
        for (k, x) in [(0, 0.0), (2, 10.0)] {
            w.add_body(Body::keyed(
                k,
                Shape::Box(V(2.0, 0.25, 2.0)),
                V(x, 0.25, 0.0),
                0.0,
            ))
            .unwrap();
            w.add_body(Body::keyed(
                k + 1,
                Shape::Sphere(0.25),
                V(x, 0.75, 0.0),
                1.0,
            ))
            .unwrap();
        }
        for _ in 0..240 {
            w.step(1.0 / 60.0).unwrap();
        }
        let (first, second) = (w.body_id(1).unwrap(), w.body_id(3).unwrap());
        assert!(w.body(first).unwrap().is_sleeping());
        assert!(w.body(second).unwrap().is_sleeping());
        assert!(w.has_support(first) && w.has_support(second));

        work::reset();
        w.set_static_position(w.body_id(0).unwrap(), V(0.0, 0.1, 0.0))
            .unwrap();
        assert_eq!(work::get(Counter::CachedPairVisits), 2);
        assert!(!w.body(first).unwrap().is_sleeping());
        assert!(w.body(second).unwrap().is_sleeping());

        work::reset();
        w.remove_body(w.body_id(2).unwrap()).unwrap();
        assert_eq!(work::get(Counter::CachedPairVisits), 4);
        assert!(!w.body(second).unwrap().is_sleeping());
        assert!(!w.has_support(second));
        assert!(w.has_support(first));
    }
}

/// `characters` characters in 4 × 4 m blocks of the town's free lanes, `per_block` of them
/// scattered (deterministically) inside each block.
fn crowd(log2: u32, characters: u64, per_block: u64) -> (World, Vec<BodyId>) {
    let mut w = town(log2);
    let ids = add_crowd(&mut w, characters, per_block);
    (w, ids)
}

/// The characters of [`crowd`], added to `w`.
fn add_crowd(w: &mut World, characters: u64, per_block: u64) -> Vec<BodyId> {
    let settings = CharacterSettingsHelper::plane(w);
    let mut ids = Vec::new();
    let mut seed = 0x51u64;
    let mut next = || {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (seed >> 40) as f32 / (1u64 << 24) as f32
    };
    for c in 0..characters {
        let block = c / per_block;
        let (bx, bz) = (block % 8, block / 8);
        // Lanes between box columns: x and z in (0.5, 1.5) mod 2 m.
        let p = V(
            1.0 + bx as f32 * 4.0 + (next() - 0.5) * 0.6 + if next() < 0.5 { 0.0 } else { 2.0 },
            BOX + 0.8 + 0.0025,
            1.0 + bz as f32 * 4.0 + (next() - 0.5) * 0.6 + if next() < 0.5 { 0.0 } else { 2.0 },
        );
        let mut body = Body::keyed(1_000_000 + c, Shape::capsule(0.2, 0.1), p, 1.0);
        body.external = true;
        let id = w.add_body(body).unwrap();
        w.add_character(id, settings).unwrap();
        ids.push(id);
    }
    ids
}

struct CharacterSettingsHelper;
impl CharacterSettingsHelper {
    fn plane(w: &World) -> physics_engine::approximate::CharacterSettings {
        physics_engine::approximate::CharacterSettings {
            plane: Some(BOX + 0.8 + 0.0025),
            ..w.character_settings()
        }
    }
}

#[test]
fn character_batches_scale_with_movers_and_density_not_with_the_world() {
    let mut samples = Vec::new();
    let mut out: Vec<CharacterMoveResult> = Vec::new();
    let points = SIZES
        .iter()
        .map(|&s| (s, 32u64, 1u64))
        .chain([8u64, 16, 64, 128].iter().map(|&m| (12, m, 1)))
        .chain([2u64, 4, 8].iter().map(|&d| (12, 32, d)));
    for (log2, m, density) in points {
        let (mut w, ids) = crowd(log2, m, density);
        // Long moves (1 m) so the swept bounds reach the neighbours a crowd has.
        let moves: Vec<_> = ids
            .iter()
            .map(|&body| CharacterMove {
                body,
                desired: V(0.7, 0.0, 0.7),
                exclude: None,
                autostep: None,
            })
            .collect();
        w.move_characters(&[], &mut out).unwrap();
        let (n, e, f) = counted(|| w.move_characters(&moves, &mut out).unwrap());
        samples.push((
            vec![
                ("bodies", 1u64 << log2),
                ("characters", m),
                ("density", density),
            ],
            vec![
                ("tree-nodes", n),
                ("exact-tests", e),
                ("tree-nodes-per-character", n / m),
                ("full-scan-bodies", f),
            ],
        ));
    }
    judge(
        "move-characters",
        &samples,
        &[("exact-tests", "characters", "linear"), NO_FULL_SCAN],
    );
}

/// A move that runs into another character never steps: only static surfaces are stepped onto,
/// so no step test is made against the character and stepping costs a walker in a press nothing.
#[test]
fn a_walker_pressed_against_a_character_asks_no_step_test() {
    let work = |autostep: Option<Autostep>| {
        let mut w = World::new(Config {
            gravity: V::ZERO,
            ..Config::default()
        })
        .unwrap();
        w.add_body(Body::keyed(
            1,
            Shape::Box(V(10.0, 0.5, 10.0)),
            V(0.0, -0.5, 0.0),
            0.0,
        ))
        .unwrap();
        let settings = w.character_settings();
        let rest = 0.9 + settings.offset;
        let [walker, _] = [(2, 0.0), (3, 0.6 + settings.offset)].map(|(key, x)| {
            let mut body = Body::keyed(key, Shape::capsule(0.6, 0.3), V(x, rest, 0.3), 1.0);
            body.external = true;
            let id = w.add_body(body).unwrap();
            w.add_character(id, settings).unwrap();
            id
        });
        let step = CharacterMove {
            body: walker,
            desired: V(0.05, -0.004, 0.0),
            exclude: None,
            autostep,
        };
        let mut out: Vec<CharacterMoveResult> = Vec::new();
        let (_, exact, _) = counted(|| w.move_characters(&[step], &mut out).unwrap());
        assert!(out[0].contacts >= 2, "{:?}", out[0]);
        exact
    };
    let stepping = Autostep {
        max_height: 0.45,
        min_width: 0.2,
    };
    assert_eq!(work(Some(stepping)), work(None));
}

/// Lattice spacing of a cluster: characters 0.2 m wide, so 0.09 m apart; four in a row span
/// 0.87 m, inside the 0.905 m a 1 m diagonal move's swept bounds reach.
const CLUSTER_SPACING: f32 = 0.29;

/// `characters` in clusters of `density` on a lattice (rows of four, or of √density beyond
/// 16, `CLUSTER_SPACING` apart), one cluster per 4 x 4 m block of the town; a remainder forms
/// a smaller last cluster. Up to 16 per cluster, every character's 1 m diagonal move reaches
/// exactly the `density - 1` others of its cluster and no other cluster.
fn add_clusters(w: &mut World, characters: u64, density: u64) -> Vec<BodyId> {
    let settings = CharacterSettingsHelper::plane(w);
    let mut ids = Vec::new();
    for c in 0..characters {
        let (cluster, k) = (c / density, c % density);
        let (bx, bz) = (cluster % 8, cluster / 8);
        let row = density.isqrt().max(4);
        let p = V(
            0.6 + bx as f32 * 4.0 + (k % row) as f32 * CLUSTER_SPACING,
            BOX + 0.8 + 0.0025,
            0.6 + bz as f32 * 4.0 + (k / row) as f32 * CLUSTER_SPACING,
        );
        let mut body = Body::keyed(1_000_000 + c, Shape::capsule(0.2, 0.1), p, 1.0);
        body.external = true;
        let id = w.add_body(body).unwrap();
        w.add_character(id, settings).unwrap();
        ids.push(id);
    }
    ids
}

/// Ordered pairs (mover, other character) whose swept bounds overlap: each mover's start and
/// end bounds, padded by the character offset. The neighbours a batch's casts can meet.
fn neighbours_in_reach(w: &World, moves: &[CharacterMove]) -> u64 {
    let pad = w.character_settings().offset;
    let swept: Vec<_> = moves
        .iter()
        .map(|m| {
            let b = w.body(m.body).unwrap();
            let r = b.shape.radius() + pad;
            let (p, q) = (b.position, b.position + m.desired);
            (
                [p.0.min(q.0) - r, p.2.min(q.2) - r],
                [p.0.max(q.0) + r, p.2.max(q.2) + r],
            )
        })
        .collect();
    let mut pairs = 0;
    for (i, a) in swept.iter().enumerate() {
        for (j, b) in swept.iter().enumerate() {
            if i != j && (0..2).all(|k| a.0[k] <= b.1[k] && b.0[k] <= a.1[k]) {
                pairs += 1;
            }
        }
    }
    pairs
}

#[test]
fn crowded_batches_scale_with_movers_times_neighbours() {
    crowded_batches("move-characters-crowd", World::move_characters);
}

/// Finding the moves side by side, and again where they meet, stays within the same bounds.
#[test]
fn crowded_parallel_batches_scale_with_movers_times_neighbours() {
    crowded_batches(
        "move-characters-parallel-crowd",
        World::move_characters_parallel,
    );
}

type Batch = fn(&mut World, &[CharacterMove], &mut Vec<CharacterMoveResult>) -> Result<(), Error>;

fn crowded_batches(operation: &str, run: Batch) {
    let mut samples = Vec::new();
    let mut out: Vec<CharacterMoveResult> = Vec::new();
    // Movers at density 4, then densities at 32 movers, then MMORPG's crowd: 139 movers with
    // 64 in each fight.
    let points = [8u64, 16, 32, 64, 128]
        .map(|m| (m, 4u64))
        .into_iter()
        .chain([1u64, 2, 8, 16].map(|d| (32, d)))
        .chain([(139, 64)]);
    for (m, density) in points {
        let mut w = town(12);
        let ids = add_clusters(&mut w, m, density);
        let moves: Vec<_> = ids
            .iter()
            .map(|&body| CharacterMove {
                body,
                desired: V(0.7, 0.0, 0.7),
                exclude: None,
                autostep: None,
            })
            .collect();
        run(&mut w, &[], &mut out).unwrap();
        let near = neighbours_in_reach(&w, &moves);
        if density <= 16 && m % density == 0 {
            assert_eq!(
                near,
                m * (density - 1),
                "lattice neighbours at {m}/{density}"
            );
        }
        let (n, e, f) = counted(|| run(&mut w, &moves, &mut out).unwrap());
        samples.push((
            vec![("characters", m), ("density", density)],
            vec![
                ("tree-nodes", n),
                ("exact-tests", e),
                ("neighbours-in-reach", near),
                ("full-scan-bodies", f),
            ],
        ));
    }
    judge(
        operation,
        &samples,
        &[("exact-tests", "characters", "linear"), NO_FULL_SCAN],
    );
}

/// Placement scale points: crowd sizes in a 4096-box town, then town sizes with 32 characters.
fn placement_points() -> impl Iterator<Item = (u32, u64)> {
    [8u64, 16, 32, 64, 128]
        .map(|m| (12, m))
        .into_iter()
        .chain(SIZES.into_iter().filter(|&s| s != 12).map(|s| (s, 32)))
}

/// Placing one character makes only it and its neighbours check for overlap again (#337).
#[test]
fn placing_a_character_rechecks_its_neighbourhood_not_the_crowd() {
    let mut samples = Vec::new();
    let mut out: Vec<CharacterMoveResult> = Vec::new();
    for (log2, m) in placement_points() {
        let (mut w, ids) = crowd(log2, m, 1);
        let rest: Vec<_> = ids
            .iter()
            .map(|&body| CharacterMove {
                body,
                desired: V::ZERO,
                exclude: None,
                autostep: None,
            })
            .collect();
        // Settle once so every character is known free of overlap.
        w.move_characters(&rest, &mut out).unwrap();
        w.move_characters(&rest, &mut out).unwrap();
        let p = w.body(ids[0]).unwrap().position + V(0.01, 0.0, 0.0);
        let (n, e, f) = counted(|| {
            w.set_kinematic_position(ids[0], p).unwrap();
            w.move_characters(&rest, &mut out).unwrap();
        });
        samples.push((
            vec![("bodies", 1u64 << log2), ("characters", m)],
            vec![
                ("tree-nodes", n),
                ("exact-tests", e),
                ("full-scan-bodies", f),
            ],
        ));
    }
    judge(
        "place-character",
        &samples,
        &[
            ("tree-nodes", "bodies", "constant"),
            ("exact-tests", "characters", "constant"),
            ("exact-tests", "bodies", "constant"),
            NO_FULL_SCAN,
        ],
    );
}

/// Zero-motion moves of characters standing on the town's boxes reuse their support test
/// while nothing static changed (#526): a repeated batch does no shape query, and the first
/// batch after a step only checks each character's pose for overlap (a moving-body tree descent
/// that meets no body: the box below is `offset` away).
#[test]
fn zero_motion_moves_skip_queries_while_statics_stand() {
    let mut samples = Vec::new();
    let mut out: Vec<CharacterMoveResult> = Vec::new();
    for (log2, m) in placement_points() {
        let mut w = town(log2);
        let settings = w.character_settings();
        let ids: Vec<_> = (0..m as usize)
            .map(|c| {
                let p = cell(c % 8, c / 8) + V(0.0, BOX + 0.3 + settings.offset, 0.0);
                let mut body = Body::keyed(1_000_000 + c as u64, Shape::capsule(0.2, 0.1), p, 1.0);
                body.external = true;
                let id = w.add_body(body).unwrap();
                w.add_character(id, settings).unwrap();
                id
            })
            .collect();
        let rest: Vec<_> = ids
            .iter()
            .map(|&body| CharacterMove {
                body,
                desired: V::ZERO,
                exclude: None,
                autostep: None,
            })
            .collect();
        w.move_characters(&rest, &mut out).unwrap();
        assert!(out.iter().all(|r| r.grounded), "standing on the boxes");
        let first = out.clone();
        let (n, e, f) = counted(|| w.move_characters(&rest, &mut out).unwrap());
        assert_eq!(out, first);
        w.step(1.0 / 60.0).unwrap();
        let (stepped, _, _) = counted(|| w.move_characters(&rest, &mut out).unwrap());
        assert_eq!(out, first);
        samples.push((
            vec![("bodies", 1u64 << log2), ("characters", m)],
            vec![
                ("tree-nodes", n),
                ("exact-tests", e),
                ("tree-nodes-after-step", stepped),
                ("full-scan-bodies", f),
            ],
        ));
    }
    judge(
        "move-characters-still",
        &samples,
        &[
            ("tree-nodes", "", "zero"),
            ("exact-tests", "", "zero"),
            ("tree-nodes-after-step", "bodies", "constant"),
            NO_FULL_SCAN,
        ],
    );
}

/// Moving a static body in place (#352) rechecks only the characters it reaches.
#[test]
fn moving_a_static_body_rechecks_its_neighbourhood_not_the_crowd() {
    let mut samples = Vec::new();
    let mut out: Vec<CharacterMoveResult> = Vec::new();
    for (log2, m) in placement_points() {
        let (mut w, ids) = crowd(log2, m, 1);
        let rest: Vec<_> = ids
            .iter()
            .map(|&body| CharacterMove {
                body,
                desired: V::ZERO,
                exclude: None,
                autostep: None,
            })
            .collect();
        w.move_characters(&rest, &mut out).unwrap();
        w.move_characters(&rest, &mut out).unwrap();
        let platform = w.body_id(0).unwrap();
        let p = w.body(platform).unwrap().position + V(0.0, 0.001, 0.0);
        let (n, e, f) = counted(|| {
            w.set_static_position(platform, p).unwrap();
            w.move_characters(&rest, &mut out).unwrap();
        });
        samples.push((
            vec![("bodies", 1u64 << log2), ("characters", m)],
            vec![
                ("tree-nodes", n),
                ("exact-tests", e),
                ("full-scan-bodies", f),
            ],
        ));
    }
    judge(
        "place-static",
        &samples,
        &[
            ("tree-nodes", "bodies", "constant"),
            ("exact-tests", "characters", "constant"),
            ("exact-tests", "bodies", "constant"),
            NO_FULL_SCAN,
        ],
    );
}

/// Moving a static body in place leaves the characters standing out of its reach their kept
/// support outcome (#633): the zero-motion batch after it makes no shape query for them.
/// Before, the move voided every kept outcome, so each standing character cast for support
/// again (MMORPG: one moving hoist, every standing creature of the zone, each tick it moved).
#[test]
fn moving_a_static_body_leaves_standing_characters_their_support() {
    let mut samples = Vec::new();
    let mut out: Vec<CharacterMoveResult> = Vec::new();
    for (log2, m) in placement_points() {
        let mut w = town(log2);
        let settings = w.character_settings();
        let ids: Vec<_> = (0..m as usize)
            .map(|c| {
                let p = cell(c % 8, c / 8) + V(0.0, BOX + 0.3 + settings.offset, 0.0);
                let mut body = Body::keyed(1_000_000 + c as u64, Shape::capsule(0.2, 0.1), p, 1.0);
                body.external = true;
                let id = w.add_body(body).unwrap();
                w.add_character(id, settings).unwrap();
                id
            })
            .collect();
        let rest: Vec<_> = ids
            .iter()
            .map(|&body| CharacterMove {
                body,
                desired: V::ZERO,
                exclude: None,
                autostep: None,
            })
            .collect();
        w.move_characters(&rest, &mut out).unwrap();
        assert!(out.iter().all(|r| r.grounded), "standing on the boxes");
        let first = out.clone();
        // The town's last box: the far corner, away from the crowd's rows.
        let platform = w.body_id((1u64 << log2) - 1).unwrap();
        let p = w.body(platform).unwrap().position + V(0.0, 0.001, 0.0);
        let (n, e, f) = counted(|| {
            w.set_static_position(platform, p).unwrap();
            w.move_characters(&rest, &mut out).unwrap();
        });
        assert_eq!(out, first);
        samples.push((
            vec![("bodies", 1u64 << log2), ("characters", m)],
            vec![
                ("tree-nodes", n),
                ("exact-tests", e),
                ("full-scan-bodies", f),
            ],
        ));
    }
    judge(
        "place-static-standing",
        &samples,
        &[
            ("tree-nodes", "bodies", "constant"),
            ("exact-tests", "", "zero"),
            NO_FULL_SCAN,
        ],
    );
}

/// A crowd of characters each pressed against a box of the town repeats its walk into it
/// (#635): a move with motion that left the character where it stood is answered from the last
/// one's outcome while its pose, request and surroundings are unchanged, so the batch makes no
/// cast, only one descent of the moving-body tree per character for the bodies beside it.
/// Before, every blocked character slid and tried its step again each batch (MMORPG: walkers
/// pressed against walls and one another, 84 % of a crowded zone's tick).
#[test]
fn blocked_characters_repeat_their_walk_without_a_cast() {
    let mut samples = Vec::new();
    let mut out: Vec<CharacterMoveResult> = Vec::new();
    for (log2, m) in placement_points() {
        let mut w = town(log2);
        let settings = w.character_settings();
        let walk: Vec<_> = (0..m as usize)
            .map(|c| {
                // West of its box, a hand from the face.
                let p = cell(c % 8, c / 8) - V(BOX + 0.15, 0.0, 0.0);
                let mut body = Body::keyed(1_000_000 + c as u64, Shape::capsule(0.2, 0.1), p, 1.0);
                body.external = true;
                let id = w.add_body(body).unwrap();
                w.add_character(id, settings).unwrap();
                CharacterMove {
                    body: id,
                    desired: V(0.02, 0.0, 0.0),
                    exclude: None,
                    autostep: Some(Autostep {
                        max_height: 0.15,
                        min_width: 0.1,
                    }),
                }
            })
            .collect();
        for _ in 0..8 {
            w.move_characters(&walk, &mut out).unwrap();
        }
        assert!(
            out.iter()
                .all(|r| r.translation == V::ZERO && r.contacts > 0),
            "pressed against the boxes"
        );
        let first = out.clone();
        let (n, e, f) = counted(|| w.move_characters(&walk, &mut out).unwrap());
        assert_eq!(out, first);
        samples.push((
            vec![("bodies", 1u64 << log2), ("characters", m)],
            vec![
                ("tree-nodes", n),
                ("exact-tests", e),
                ("tree-nodes-per-character", n / m),
                ("full-scan-bodies", f),
            ],
        ));
    }
    judge(
        "repeat-blocked-move",
        &samples,
        &[
            ("tree-nodes", "bodies", "constant"),
            ("exact-tests", "", "zero"),
            NO_FULL_SCAN,
        ],
    );
}

fn terrain(cells: usize) -> World {
    let mut w = World::new(Config {
        gravity: V::ZERO,
        ..Config::default()
    })
    .unwrap();
    let n = cells + 1;
    // Gentle hills plus one far spike, so the terrain's bounds reach above the query capsules.
    let mut heights: Vec<f32> = (0..n * n)
        .map(|k| 0.1 * ((k % n) as f32 * 0.3).sin() * ((k / n) as f32 * 0.2).cos())
        .collect();
    heights[n * n - 1] = 5.0;
    w.add_heightfield(
        HeightfieldDesc {
            origin: V::ZERO,
            cell_size: (1.0, 1.0),
            columns: n,
            rows: n,
            heights,
            removed_cells: None,
            material: Default::default(),
        },
        Some(1),
    )
    .unwrap();
    w
}

#[test]
fn terrain_support_checks_stay_within_the_probe_footprint() {
    let mut samples = Vec::new();
    for side in [32, 64, 128, 256] {
        let w = terrain(side);
        let cast = ShapeCast::new(
            QueryPose::new(Shape::capsule(0.3, 0.2), V(2.5, 1.0, 2.5)),
            -V::Y,
        );
        let mut hits = Vec::new();
        w.cast_shape(cast, QueryFilter::default(), &mut hits)
            .unwrap();
        let hit = hits.first().unwrap();
        let max_slope = w.character_settings().max_slope;
        work::reset();
        assert!(w.walkable_support(hit, max_slope));
        assert_eq!(
            w.support_of(hit, cast, max_slope).unwrap().feature,
            hit.feature
        );
        // The gentle slope exceeds a zero slope limit. Look for an alternative within reach.
        assert!(!w.walkable_support(hit, 0.0));
        assert!(w.support_of(hit, cast, 0.0).is_none());
        let triangles = work::get(Counter::TerrainTriangles);
        assert!(triangles > 0);
        samples.push((
            vec![("terrainCells", (side * side) as u64)],
            vec![("triangle-tests", triangles)],
        ));
    }
    judge(
        "terrain-support",
        &samples,
        &[("triangle-tests", "terrainCells", "constant")],
    );
}

#[test]
fn terrain_queries_follow_cells_crossed_not_terrain_size() {
    let mut ray = Vec::new();
    let mut sweep = Vec::new();
    let mut out: Vec<QueryHit> = Vec::new();
    for (side, crossed) in [32usize, 64, 128, 256]
        .iter()
        .map(|&s| (s, 8u64))
        .chain([2u64, 4, 16, 32].iter().map(|&c| (128, c)))
    {
        let w = terrain(side);
        work::reset();
        // Diagonal rays above the surface crossing about `crossed` cells along X (and fewer in Z).
        for q in 0..16 {
            let o = V(2.5 + q as f32 * 0.1, 3.0, 2.25);
            let hit = w
                .cast_ray_first(
                    RayCast::new(o, V(crossed as f32, -0.01, crossed as f32 * 0.5)),
                    QueryFilter::default(),
                )
                .unwrap();
            assert!(hit.is_none());
        }
        ray.push((
            vec![
                ("terrainCells", (side * side) as u64),
                ("cellsCrossed", crossed),
            ],
            vec![("cells-visited", work::get(Counter::TerrainCells) / 16)],
        ));
        work::reset();
        for q in 0..16 {
            let p = V(2.5 + q as f32 * 0.1, 1.0, 2.5);
            let st = w
                .cast_shape(
                    ShapeCast::new(
                        QueryPose::new(Shape::capsule(0.3, 0.2), p),
                        V(crossed as f32, 0.0, 0.0),
                    ),
                    QueryFilter::default(),
                    &mut out,
                )
                .unwrap();
            let _ = st;
        }
        sweep.push((
            vec![
                ("terrainCells", (side * side) as u64),
                ("cellsCovered", crossed),
            ],
            vec![
                ("cells-visited", work::get(Counter::TerrainCells) / 16),
                ("triangle-tests", work::get(Counter::TerrainTriangles) / 16),
            ],
        ));
    }
    judge(
        "terrain-ray",
        &ray,
        &[
            ("cells-visited", "terrainCells", "constant"),
            ("cells-visited", "cellsCrossed", "linear"),
        ],
    );
    judge(
        "terrain-capsule-sweep",
        &sweep,
        &[
            ("cells-visited", "terrainCells", "constant"),
            ("cells-visited", "cellsCovered", "linear"),
            ("triangle-tests", "terrainCells", "constant"),
        ],
    );
}

#[test]
fn a_warm_tick_allocates_nothing_at_any_size() {
    let mut samples = Vec::new();
    for &log2 in &SIZES {
        let (mut w, ids) = crowd(log2, 32, 1);
        w.add_body({
            let mut b = Body::new(Shape::Sphere(0.3), cell(2, 2) + V(1.0, 3.0, 1.0), 1.0);
            b.velocity = V(0.0, -1.0, 0.0);
            b
        })
        .unwrap();
        // A crate touching a box top keeps a persistent contact pair (cache, manifold, solver
        // rows); box 5 is a platform moved in place every tick (MMORPG #56, mill hoist).
        w.add_body(Body::new(
            Shape::Box(V(0.3, 0.3, 0.3)),
            cell(3, 3) + V(0.0, BOX + 0.3, 0.0),
            1.0,
        ))
        .unwrap();
        let platform = w.body_id(5).unwrap();
        let mut lift = 0.0f32;
        let moves: Vec<_> = ids
            .iter()
            .map(|&body| CharacterMove {
                body,
                desired: V(0.02, 0.0, 0.01),
                exclude: None,
                autostep: None,
            })
            .collect();
        let mut out: Vec<CharacterMoveResult> = Vec::new();
        let mut rays: Vec<RayHit> = Vec::new();
        let mut shapes: Vec<QueryHit> = Vec::new();
        let mut tick = |w: &mut World| {
            w.move_characters(&moves, &mut out).unwrap();
            for q in 0..8 {
                let cast = row_ray(q, 4);
                w.cast_ray_first(cast, QueryFilter::default()).unwrap();
                w.cast_ray(cast, QueryFilter::default(), &mut rays).unwrap();
                w.overlap_shape(
                    QueryPose::new(Shape::Sphere(1.0), cell(q, 2)),
                    QueryFilter::default(),
                    &mut shapes,
                )
                .unwrap();
            }
            lift += 0.001;
            w.set_static_position(platform, cell(5, 0) + V(0.0, lift, 0.0))
                .unwrap();
            let report = w.step(1.0 / 60.0).unwrap();
            assert!(report.contact_points > 0, "the crate lost its contact");
        };
        // Long enough for every retained buffer and the contact cache to reach steady state.
        for _ in 0..30 {
            tick(&mut w);
        }
        let allocs = allocations(|| tick(&mut w));
        samples.push((
            vec![("bodies", 1u64 << log2)],
            vec![("heap-allocations", allocs)],
        ));
    }
    judge(
        "warm-tick-allocations",
        &samples,
        &[("heap-allocations", "bodies", "constant")],
    );
    if evidence_dir().is_none() {
        assert!(samples.iter().all(|s| s.1[0].1 == 0), "{samples:?}");
    }
}

// ---- step ----

/// `statics` unit boxes on the 2 m grid in `cols` columns, under gravity, and `awake` debris
/// spheres resting on box tops in the first 32 × 16 m block (inside the smallest town).
fn debris_town(statics: usize, cols: usize, awake: u64) -> World {
    let mut w = World::new(Config::default()).unwrap();
    for k in 0..statics {
        let p = cell(k % cols, k / cols);
        w.add_body(Body::keyed(k as u64, Shape::Box(V(BOX, BOX, BOX)), p, 0.0))
            .unwrap();
    }
    for k in 0..awake {
        let r = 0.3;
        let p = cell((k % 16) as usize * 2, (k / 16) as usize * 2) + V(0.0, BOX + r, 0.0);
        w.add_body(Body::keyed(2_000_000 + k, Shape::Sphere(r), p, 1.0))
            .unwrap();
    }
    w
}

/// `sleepers` boxes resting two high on the box tops past the awake block, added to
/// `debris_town`, settled for a step and put to sleep by the game; their contact pairs stay in
/// the world but out of the step (#524). `settled` runs that first step, else they sleep at once
/// as a world rebuilt from canonical state would have them.
fn add_sleepers(w: &mut World, cols: usize, sleepers: u64, settled: bool) {
    let ids: Vec<_> = (0..sleepers)
        .map(|k| {
            let at = (k / 2) as usize;
            let top = 2.0 * BOX + 0.3 + 0.6 * (k % 2) as f32;
            let p = cell(at % cols, 16 + at / cols) + V(0.0, top - BOX, 0.0);
            let mut b = Body::keyed(4_000_000 + k, Shape::Box(V(0.3, 0.3, 0.3)), p, 1.0);
            b.rotation_locked = true;
            b.sleep_allowed = false;
            w.add_body(b).unwrap()
        })
        .collect();
    if settled {
        w.step(1.0 / 60.0).unwrap();
    }
    for id in ids {
        w.set_sleeping(id, true).unwrap();
    }
}

/// Work of one warm step: (pair tests, tree nodes, body visits, contact points).
fn step_work(w: &mut World) -> (u64, u64, u64, u64) {
    work::reset();
    let r = w.step(1.0 / 60.0).unwrap();
    (
        r.pair_tests,
        work::get(Counter::TreeNodes),
        work::get(Counter::BodyVisits),
        r.contact_points,
    )
}

/// Same-time CCD impacts are each real work, but must not cause every other projectile to
/// rescan the world after every bounce. Covers both single wall hits and two chronological
/// ricochets per body; sweep calls and candidate tests are linear in actual impacts and
/// independent of distant statics: moving targets are pruned by their swept bounds (#469).
#[test]
fn ccd_scheduling_scales_with_impacts_and_unrelated_statics() {
    let mut samples = Vec::new();
    for impacts_per_body in [1u64, 2] {
        let points = [1, 2, 4, 8, 16, 32]
            .into_iter()
            .map(|projectiles| (projectiles, 128))
            .chain([64, 256].into_iter().flat_map(|irrelevant| {
                [8, 32]
                    .into_iter()
                    .map(move |projectiles| (projectiles, irrelevant))
            }));
        for (projectiles, irrelevant) in points {
            let s = if impacts_per_body == 1 {
                ccd_fixture::run(projectiles, irrelevant, BodyStorage::Ordered)
            } else {
                ccd_fixture::run_ricochets(projectiles, irrelevant, BodyStorage::Ordered)
            };
            let (n, b) = (projectiles as u64, irrelevant as u64);
            assert_eq!(s.impacts, impacts_per_body * n);
            assert_eq!(s.fallbacks, 0);
            let (expected_position, expected_speed) = if impacts_per_body == 1 {
                (-0.15, -45.0)
            } else {
                (0.0, 24.0)
            };
            assert!(
                s.states.iter().all(|(position, velocity)| {
                    (f32::from_bits(position[0]) - expected_position).abs() < 0.01
                        && (f32::from_bits(velocity[0]) - expected_speed).abs() < 0.01
                }),
                "synchronized projectiles tunneled: {s:?} at {projectiles}/{irrelevant}"
            );
            // Reproducible work cap, not a wall-clock budget; distinct work ceilings for one
            // and two physically necessary impacts, independent of unrelated static bodies
            // and of the other, mutually distant projectiles.
            assert!(
                s.pairs <= (2 + 2 * impacts_per_body) * n,
                "linear work budget exceeded: {s:?} at {projectiles}/{irrelevant}"
            );
            samples.push((
                vec![
                    ("projectiles", n),
                    ("irrelevant", b),
                    ("impactsPerBody", impacts_per_body),
                ],
                vec![
                    ("pair-tests", s.pairs),
                    ("narrow-tests", s.narrows),
                    ("sweep-queries", s.sweeps),
                    ("tree-nodes", s.tree_nodes),
                    ("impacts", s.impacts),
                    ("budget-fallbacks", s.fallbacks),
                ],
            ));
        }
    }
    judge(
        "ccd-scheduled-step",
        &samples,
        &[
            ("pair-tests", "projectiles", "linear"),
            ("pair-tests", "irrelevant", "constant"),
            ("pair-tests", "impactsPerBody", "linear"),
            ("tree-nodes", "irrelevant", "linear"),
            ("tree-nodes", "impactsPerBody", "linear"),
            ("narrow-tests", "projectiles", "linear"),
            ("narrow-tests", "impactsPerBody", "linear"),
            ("narrow-tests", "irrelevant", "constant"),
            ("sweep-queries", "projectiles", "linear"),
            ("sweep-queries", "impactsPerBody", "linear"),
            ("sweep-queries", "irrelevant", "constant"),
            ("impacts", "projectiles", "linear"),
            ("impacts", "impactsPerBody", "linear"),
            ("impacts", "irrelevant", "constant"),
            ("budget-fallbacks", "", "zero"),
        ],
    );
}

/// Coupled contacts have a separate cubic conservative search bound; sparse lanes remain linear.
#[test]
fn dense_ccd_search_work_is_bounded() {
    let mut samples = Vec::new();
    for (storage_id, storage) in [(1, BodyStorage::Ordered), (2, BodyStorage::Indexed)] {
        for n in [8usize, 16, 32, 64, 128] {
            let mut w = dense_fixture::world(dense_fixture::Case::Converging, n, storage);
            work::reset();
            let r = w.step(dense_fixture::H).unwrap();
            let n = n as u64;
            assert!(r.swept_contacts > 0);
            assert!(r.swept_contacts <= 8 * n);
            assert!(r.geometry.ccd_budget_fallbacks <= n);
            // Initial n² search; <=8n closing events can each search n² targets.
            // <=n(n-1)/2 + 16n(n-1) false events each fully search <=2n targets
            // and partially/imminently search <=3n targets. Include ordinary n² broadphase.
            let false_events = n * (n - 1) / 2 + 16 * n * (n - 1);
            let cap = 2 * n * n + 8 * n * n * n + 5 * n * false_events;
            assert!(r.pair_tests <= cap);
            assert!(r.geometry.sweep_queries <= r.pair_tests);
            assert_eq!(work::get(Counter::FullScanBodies), 0);
            samples.push((
                vec![("spheres", n), ("storage", storage_id)],
                vec![
                    ("pair-tests", r.pair_tests),
                    ("sweep-queries", r.geometry.sweep_queries),
                    ("impacts", r.swept_contacts),
                    ("budget-fallbacks", r.geometry.ccd_budget_fallbacks),
                    ("full-scan-bodies", work::get(Counter::FullScanBodies)),
                ],
            ));
        }
    }
    judge(
        "ccd-dense-step",
        &samples,
        &[("full-scan-bodies", "", "zero")],
    );
}

/// A step's broadphase and per-body loops follow the awake bodies, not the static town (#412) nor
/// the sleeping rubble (#524): sleepers and their contact pairs add nothing per tick.
#[test]
fn a_step_follows_awake_bodies_not_the_static_town() {
    let mut samples = Vec::new();
    let points = SIZES
        .iter()
        .map(|&s| (s, 8u64, 1u64))
        .chain([1u64, 2, 4, 16, 32, 64, 128].iter().map(|&a| (12, a, 1)))
        .chain([128u64, 256, 512, 1024, 2048].iter().map(|&n| (12, 8, n)));
    for (log2, awake, sleepers) in points {
        let statics = 1usize << log2;
        let cols = 1usize << log2.div_ceil(2);
        // The first step makes every awake body's broad-phase box (one tree query each); warm
        // steps keep the boxes. Sleepers go to sleep before this first step, like a rebuilt world.
        let mut first = debris_town(statics, cols, awake);
        add_sleepers(&mut first, cols, sleepers, false);
        let (_, nodes, _, _) = step_work(&mut first);
        // The measured world settles its sleepers with real contacts first, so their pairs exist.
        let mut w = debris_town(statics, cols, awake);
        add_sleepers(&mut w, cols, sleepers, true);
        w.step(1.0 / 60.0).unwrap();
        w.step(1.0 / 60.0).unwrap();
        let (pairs, _, visits, contacts) = step_work(&mut w);
        let cached_pairs = work::get(Counter::StepCachedPairs);
        let resting = w
            .bodies()
            .filter(|b| b.mass > 0.0 && !b.is_sleeping())
            .all(|b| (b.position.1 - (2.0 * BOX + 0.3)).abs() < 0.01);
        assert!(resting, "debris left the box tops");
        if sleepers > 1 {
            let sleeper = w.body_id(4_000_000).unwrap();
            assert!(
                w.is_sleeping(sleeper) && w.has_support(sleeper),
                "a sleeper lost its rest"
            );
        }
        samples.push((
            vec![
                ("statics", statics as u64),
                ("awake", awake),
                ("sleepers", sleepers),
            ],
            vec![
                ("pair-tests", pairs),
                ("box-query-nodes", nodes),
                ("body-visits", visits),
                ("contact-points", contacts),
                ("cached-pair-walks", cached_pairs),
            ],
        ));
    }
    judge(
        "step",
        &samples,
        &[
            ("body-visits", "statics", "constant"),
            ("body-visits", "awake", "linear"),
            ("body-visits", "sleepers", "constant"),
            ("contact-points", "statics", "constant"),
            ("contact-points", "awake", "linear"),
            ("contact-points", "sleepers", "constant"),
            ("pair-tests", "sleepers", "constant"),
            ("cached-pair-walks", "statics", "constant"),
            ("cached-pair-walks", "awake", "linear"),
            ("cached-pair-walks", "sleepers", "constant"),
        ],
    );
}

/// MMORPG's zone scale (#412): 1,280 bodies, 139 characters and 128 awake debris. One warm
/// tick moves every character and steps; budgets hold the step's work and the tick's
/// allocations.
#[test]
fn a_zone_step_stays_within_its_budgets() {
    const BODIES: usize = 1280;
    const CHARACTERS: u64 = 139;
    const AWAKE: u64 = 128;
    let mut w = debris_town(BODIES - CHARACTERS as usize - AWAKE as usize, 32, AWAKE);
    let ids = add_crowd(&mut w, CHARACTERS, 1);
    let moves: Vec<_> = ids
        .iter()
        .map(|&body| CharacterMove {
            body,
            desired: V(0.02, 0.0, 0.01),
            exclude: None,
            autostep: None,
        })
        .collect();
    let mut out: Vec<CharacterMoveResult> = Vec::new();
    let mut tick = |w: &mut World| {
        w.move_characters(&moves, &mut out).unwrap();
        step_work(w)
    };
    for _ in 0..3 {
        tick(&mut w);
    }
    let mut measured = (0, 0, 0, 0);
    let allocs = allocations(|| measured = tick(&mut w));
    let (pairs, _, visits, _) = measured;
    let samples = [(
        vec![
            ("bodies", BODIES as u64),
            ("characters", CHARACTERS),
            ("awake", AWAKE),
        ],
        vec![
            ("pair-tests", pairs),
            ("body-visits", visits),
            ("heap-allocations", allocs),
        ],
    )];
    judge("step-zone", &samples, &[]);
    // The pair-test and body-visit budgets are judged by `coding-tooling performance work`.
    if evidence_dir().is_none() && std::env::var_os("WORK_PRINT").is_none() {
        assert_eq!(allocs, 0, "{samples:?}");
    }
}

/// `ropes` loads swinging on ropes from fixed anchors high above a static town of
/// `statics` boxes (#453): one row per joint per substep, and the town is never visited.
fn rope_town(statics: usize, ropes: u64) -> World {
    let mut w = debris_town(statics, 1 << (statics.trailing_zeros().div_ceil(2)), 0);
    for k in 0..ropes {
        let top = cell((k % 16) as usize * 2, (k / 16) as usize * 2) + V(0.0, 20.0, 0.0);
        let mut anchor = Body::keyed(3_000_000 + k, Shape::Sphere(0.05), top, 0.0);
        anchor.sensor = true;
        let anchor = w.add_body(anchor).unwrap();
        // Released 30° out: it is still swinging at the measured step.
        let load = top + V(-1.0, -(3.0f32.sqrt()), 0.0);
        let load = w
            .add_body(Body::keyed(4_000_000 + k, Shape::Sphere(0.2), load, 1.0))
            .unwrap();
        w.add_joint(DistanceJoint::rope(anchor, load, 2.0)).unwrap();
    }
    w
}

/// Joint rows are linear in the joints and independent of the static town (#453).
#[test]
fn joint_rows_follow_the_joints_not_the_town() {
    let mut samples = Vec::new();
    let points = [9u32, 10, 11, 12, 13]
        .iter()
        .map(|&s| (s, 8u64))
        .chain([1u64, 2, 4, 16, 32, 64].iter().map(|&r| (12, r)));
    for (log2, ropes) in points {
        let statics = 1usize << log2;
        let mut w = rope_town(statics, ropes);
        w.step(1.0 / 60.0).unwrap();
        w.step(1.0 / 60.0).unwrap();
        work::reset();
        let report = w.step(1.0 / 60.0).unwrap();
        let (visits, records) = (
            work::get(Counter::BodyVisits),
            work::get(Counter::JointRows),
        );
        let substeps = u64::from(Config::default().substeps);
        assert_eq!(report.joint_rows, ropes * substeps);
        let swinging = w
            .bodies()
            .filter(|b| b.mass > 0.0)
            .all(|b| !b.is_sleeping() && b.velocity.length() > 0.1);
        assert!(swinging, "every load still swings");
        samples.push((
            vec![("statics", statics as u64), ("joints", ropes)],
            vec![
                ("joint-rows", report.joint_rows),
                ("joint-record-visits", records),
                ("body-visits", visits),
                ("pair-tests", report.pair_tests),
            ],
        ));
    }
    judge(
        "step-joints",
        &samples,
        &[
            ("joint-rows", "statics", "constant"),
            ("joint-rows", "joints", "linear"),
            ("joint-record-visits", "statics", "constant"),
            ("joint-record-visits", "joints", "linear"),
            ("body-visits", "statics", "constant"),
            ("body-visits", "joints", "linear"),
            ("pair-tests", "statics", "constant"),
        ],
    );
}

/// `rotors` arms turned by velocity motors on hinges at fixed axles high above a static town of
/// `statics` boxes (#568): one revolute row per joint per substep, and the town is never visited.
fn rotor_town(statics: usize, rotors: u64) -> World {
    let mut w = debris_town(statics, 1 << (statics.trailing_zeros().div_ceil(2)), 0);
    for k in 0..rotors {
        let top = cell((k % 16) as usize * 2, (k / 16) as usize * 2) + V(0.0, 20.0, 0.0);
        let mut axle = Body::keyed(3_000_000 + k, Shape::Sphere(0.05), top, 0.0);
        axle.sensor = true;
        let axle = w.add_body(axle).unwrap();
        let arm = w
            .add_body(Body::keyed(
                4_000_000 + k,
                Shape::Box(V(0.5, 0.05, 0.05)),
                top + V(0.5, 0.0, 0.0),
                1.0,
            ))
            .unwrap();
        w.add_revolute_joint(
            RevoluteJoint::new(axle, arm, V::Z)
                .anchors(V::ZERO, V(-0.5, 0.0, 0.0))
                .motor(Motor::Velocity {
                    rate: 6.0,
                    max_torque: 50.0,
                }),
        )
        .unwrap();
    }
    w
}

/// Revolute rows are linear in the joints and independent of the static town (#568).
#[test]
fn revolute_rows_follow_the_joints_not_the_town() {
    let mut samples = Vec::new();
    let points = [9u32, 10, 11, 12, 13]
        .iter()
        .map(|&s| (s, 8u64))
        .chain([1u64, 2, 4, 16, 32, 64].iter().map(|&r| (12, r)));
    for (log2, rotors) in points {
        let statics = 1usize << log2;
        let mut w = rotor_town(statics, rotors);
        w.step(1.0 / 60.0).unwrap();
        w.step(1.0 / 60.0).unwrap();
        work::reset();
        let report = w.step(1.0 / 60.0).unwrap();
        let (visits, records) = (
            work::get(Counter::BodyVisits),
            work::get(Counter::JointRows),
        );
        let substeps = u64::from(Config::default().substeps);
        assert_eq!(report.joint_rows, rotors * substeps);
        let turning = w
            .bodies()
            .filter(|b| b.mass > 0.0)
            .all(|b| !b.is_sleeping() && b.angular_velocity.length() > 1.0);
        assert!(turning, "every arm still turns");
        samples.push((
            vec![("statics", statics as u64), ("joints", rotors)],
            vec![
                ("joint-rows", report.joint_rows),
                ("joint-record-visits", records),
                ("body-visits", visits),
                ("pair-tests", report.pair_tests),
            ],
        ));
    }
    judge(
        "step-revolute-joints",
        &samples,
        &[
            ("joint-rows", "statics", "constant"),
            ("joint-rows", "joints", "linear"),
            ("joint-record-visits", "statics", "constant"),
            ("joint-record-visits", "joints", "linear"),
            ("body-visits", "statics", "constant"),
            ("body-visits", "joints", "linear"),
            ("pair-tests", "statics", "constant"),
        ],
    );
}

#[test]
fn static_mesh_queries_prune_distant_triangles_and_reuse_preparation() {
    let mut samples = Vec::new();
    let mut rigid_samples = Vec::new();
    let mut hits = Vec::new();
    for count in [256usize, 512, 1024, 2048, 4096] {
        let mut w = World::new(Config {
            gravity: V::ZERO,
            ..Config::default()
        })
        .unwrap();
        let mut vertices = Vec::new();
        let mut triangles = Vec::new();
        for i in 0..count {
            let x = i as f32 * 4.0;
            let first = vertices.len() as u32;
            vertices.extend([V(x, 0.0, 0.0), V(x + 1.0, 0.0, 0.0), V(x, 0.0, 1.0)]);
            triangles.push([first, first + 1, first + 2]);
        }
        let id = w
            .add_triangle_mesh(
                physics_engine::approximate::TriangleMeshDesc {
                    position: V::ZERO,
                    vertices,
                    triangles,
                    material: Default::default(),
                },
                Some(1),
            )
            .unwrap();
        let prepared = w.triangle_mesh_stats(id).unwrap();
        work::reset();
        for _ in 0..16 {
            let hit = w
                .cast_ray_first(
                    RayCast::new(V(0.25, 2.0, 0.25), V(0.0, -4.0, 0.0)),
                    QueryFilter::default(),
                )
                .unwrap()
                .unwrap();
            assert_eq!(hit.fraction, 0.5);
            w.cast_shape(
                ShapeCast::new(
                    QueryPose::new(Shape::capsule(0.3, 0.2), V(0.25, 2.0, 0.25)),
                    V(0.0, -4.0, 0.0),
                ),
                QueryFilter::default(),
                &mut hits,
            )
            .unwrap();
            assert_eq!(hits.len(), 1);
            assert!((hits[0].fraction - 0.375).abs() < 1e-5);
        }
        samples.push((
            vec![("triangles", count as u64)],
            vec![
                ("mesh-nodes", work::get(Counter::MeshNodes) / 16),
                ("triangle-tests", work::get(Counter::MeshTriangles) / 16),
                ("preparations", work::get(Counter::MeshPreparations)),
                ("retained-bytes", prepared.retained_bytes as u64),
            ],
        ));
        let mut body = Body::new(Shape::Box(V(0.1, 0.1, 0.1)), V(0.25, 0.1, 0.25), 1.0);
        body.rotation_locked = true;
        body.sleep_allowed = false;
        w.add_body(body).unwrap();
        w.step(1.0 / 60.0).unwrap();
        work::reset();
        for _ in 0..16 {
            w.step(1.0 / 60.0).unwrap();
        }
        assert!(
            work::get(Counter::MeshTriangles) > 0,
            "rigid contact must exercise the mesh narrow phase"
        );
        rigid_samples.push((
            vec![("triangles", count as u64)],
            vec![
                ("mesh-nodes", work::get(Counter::MeshNodes) / 16),
                ("triangle-tests", work::get(Counter::MeshTriangles) / 16),
                ("preparations", work::get(Counter::MeshPreparations)),
                ("retained-bytes", prepared.retained_bytes as u64),
            ],
        ));
    }
    judge(
        "static-mesh-query",
        &samples,
        &[
            ("mesh-nodes", "triangles", "logarithmic"),
            ("triangle-tests", "triangles", "constant"),
            ("preparations", "triangles", "zero"),
            ("retained-bytes", "triangles", "linear"),
        ],
    );
    judge(
        "static-mesh-rigid-contact",
        &rigid_samples,
        &[
            ("mesh-nodes", "triangles", "logarithmic"),
            ("triangle-tests", "triangles", "constant"),
            ("preparations", "triangles", "zero"),
            ("retained-bytes", "triangles", "linear"),
        ],
    );
}

#[path = "support/greyhaven_rock.rs"]
mod greyhaven_rock;

#[test]
fn authored_rock_queries_prune_unrelated_hulls_and_never_reprepare() {
    use physics_engine::approximate::ConvexHullDesc;
    let mut samples = Vec::new();
    for rocks in [16u64, 32, 64, 128, 256] {
        let mut world = World::new(Config {
            gravity: V::ZERO,
            ..Config::default()
        })
        .unwrap();
        work::reset();
        let mut retained_bytes = 0;
        for i in 0..rocks {
            let id = world
                .add_convex_hull(
                    ConvexHullDesc {
                        vertices: greyhaven_rock::vertices()
                            .into_iter()
                            .map(|p| V(p[0], p[1], p[2]))
                            .collect(),
                        position: V((i % 16) as f32 * 6.0, 1.1, (i / 16) as f32 * 6.0),
                        material: Default::default(),
                    },
                    Some(i),
                )
                .unwrap();
            retained_bytes += world.convex_hull_stats(id).unwrap().retained_bytes as u64;
        }
        assert_eq!(work::get(Counter::HullPreparations), rocks * 32);
        let mut hits = Vec::with_capacity(1);
        let box_pose = QueryPose::new(Shape::Box(V(0.29, 0.29, 0.03)), V(0.0, 1.1, 0.0));
        world
            .overlap_shape(box_pose, QueryFilter::default(), &mut hits)
            .unwrap();
        let (mut box_axes, mut box_vertices, mut box_preparations) = (0, 0, 0);
        let (mut nodes, mut exact, mut triangles, mut full_scans, mut preparations) =
            (0, 0, 0, 0, 0);
        for _ in 0..QUERIES {
            work::reset();
            let stats = world
                .cast_shape(
                    ShapeCast::new(
                        QueryPose::new(Shape::capsule(0.3, 0.2), V(-2.3, 0.35, -0.4)),
                        V(4.6, 0.0, 0.0),
                    ),
                    QueryFilter::default(),
                    &mut hits,
                )
                .unwrap();
            assert_eq!(hits.len(), 1);
            assert_eq!(world.body(hits[0].body).unwrap().key, Some(0));
            nodes += work::get(Counter::TreeNodes);
            exact += stats.exact_candidates;
            triangles += stats.hull_segment_triangles_considered;
            full_scans += work::get(Counter::FullScanBodies);
            preparations += work::get(Counter::HullPreparations);
            let occupancy = world
                .overlap_shape(box_pose, QueryFilter::default(), &mut hits)
                .unwrap();
            assert_eq!(hits.len(), 1);
            box_axes += occupancy.axes_tested;
            box_vertices += occupancy.vertex_tests;
            box_preparations += occupancy.geometry_preparations;
        }
        assert!(
            triangles > 0,
            "fixture must exercise exact edge/corner kernel work"
        );
        samples.push((
            vec![("rocks", rocks)],
            vec![
                ("tree-nodes", nodes / QUERIES),
                ("exact-tests", exact / QUERIES),
                ("hull-triangles", triangles / QUERIES),
                ("box-axes", box_axes / QUERIES),
                ("box-vertices", box_vertices / QUERIES),
                ("box-preparations", box_preparations),
                ("retained-bytes", retained_bytes),
                ("prepared-vertices", rocks * 32),
                ("preparations", preparations),
                ("full-scan-bodies", full_scans),
            ],
        ));
    }
    judge(
        "authored-rock-query",
        &samples,
        &[
            ("tree-nodes", "rocks", "logarithmic"),
            ("exact-tests", "rocks", "constant"),
            ("hull-triangles", "rocks", "constant"),
            ("box-axes", "rocks", "constant"),
            ("box-vertices", "rocks", "constant"),
            ("box-preparations", "", "zero"),
            ("retained-bytes", "rocks", "linear"),
            ("prepared-vertices", "rocks", "linear"),
            ("preparations", "", "zero"),
            NO_FULL_SCAN,
        ],
    );
}

#[test]
fn rigid_rock_contact_narrow_phase_does_not_scan_distant_hulls() {
    use physics_engine::approximate::ConvexHullDesc;
    let mut samples = Vec::new();
    for rocks in [16u64, 32, 64, 128, 256] {
        let mut world = World::new(Config {
            gravity: V::ZERO,
            substeps: 2,
            ..Config::default()
        })
        .unwrap();
        for i in 0..rocks {
            world
                .add_convex_hull(
                    ConvexHullDesc {
                        vertices: greyhaven_rock::vertices()
                            .into_iter()
                            .map(|p| V(p[0], p[1], p[2]))
                            .collect(),
                        position: V((i % 16) as f32 * 6.0, 1.1, (i / 16) as f32 * 6.0),
                        material: Default::default(),
                    },
                    Some(i),
                )
                .unwrap();
        }
        let mut body = Body::new(Shape::Box(V(0.35, 0.35, 0.35)), V(-1.96, 0.35, -0.1), 205.8);
        body.velocity = V(5.91, 0.0, 0.0);
        body.rotation_locked = true;
        body.sleep_allowed = false;
        let id = world.add_body(body).unwrap();
        work::reset();
        let report = world.step(1.0 / 60.0).unwrap();
        assert!(report.geometry.sat_queries > 0);
        assert!(world.body(id).unwrap().position.0 < -1.0);
        let warm = world.step(1.0 / 60.0).unwrap();
        assert_eq!(warm.geometry.frame_preparations, 0);
        assert!(warm.geometry.frame_reuses > 0);
        assert_eq!(warm.geometry.primitive_vertex_tests, 0);
        samples.push((
            vec![("rocks", rocks)],
            vec![
                ("sat-axes", report.geometry.sat_axes_tested),
                ("vertex-tests", report.geometry.primitive_vertex_tests),
                ("warm-vertex-tests", warm.geometry.primitive_vertex_tests),
                ("preparations", work::get(Counter::HullPreparations)),
            ],
        ));
    }
    judge(
        "authored-rock-rigid-contact",
        &samples,
        &[
            ("sat-axes", "rocks", "constant"),
            ("vertex-tests", "rocks", "constant"),
            ("warm-vertex-tests", "", "zero"),
            ("preparations", "", "zero"),
        ],
    );
}

/// A rolling sphere on heightfield terrain that strikes one actual Greyhaven hull, amid a
/// terrain of `cells`² cells and `rocks` fixed hulls (#519).
fn boulder_world(cells: usize, rocks: u64) -> (World, BodyId) {
    use physics_engine::approximate::ConvexHullDesc;
    let mut w = World::new(Config {
        gravity: V(0.0, -9.0, 0.0),
        substeps: 2,
        velocity_iterations: 4,
        ..Config::default()
    })
    .unwrap();
    let n = cells + 1;
    let heights = (0..n * n)
        .map(|k| 0.05 * ((k % n) as f32 * 0.7).sin() * ((k / n) as f32 * 0.5).cos())
        .collect();
    w.add_heightfield(
        HeightfieldDesc {
            origin: V::ZERO,
            cell_size: (1.0, 1.0),
            columns: n,
            rows: n,
            heights,
            removed_cells: None,
            material: Default::default(),
        },
        Some(1),
    )
    .unwrap();
    for i in 0..rocks {
        w.add_convex_hull(
            ConvexHullDesc {
                vertices: greyhaven_rock::vertices()
                    .into_iter()
                    .map(|p| V(p[0], p[1], p[2]))
                    .collect(),
                position: V(
                    10.0 + (i % 16) as f32 * 6.0,
                    1.1,
                    10.0 + (i / 16) as f32 * 6.0,
                ),
                material: Default::default(),
            },
            Some(100 + i),
        )
        .unwrap();
    }
    let r = 0.5;
    let mut ball = Body::new(Shape::Sphere(r), V(7.0, 0.56, 10.0), 314.0);
    ball.velocity = V(3.0, 0.0, 0.0);
    ball.friction = 0.8;
    ball.restitution = 0.15;
    ball.sleep_allowed = false;
    let id = w.add_body(ball).unwrap();
    (w, id)
}

#[test]
fn swept_sphere_hits_the_first_hull_at_every_world_size() {
    let mut samples = Vec::new();
    for rocks in [16, 32, 64, 128, 256] {
        let (mut w, rolling) = boulder_world(32, rocks);
        w.remove_body(rolling).unwrap();
        let mut ball = Body::new(Shape::Sphere(0.2), V(6.0, 1.1, 10.0), 1.0);
        ball.velocity = V(600.0, 0.0, 0.0);
        ball.ccd = true;
        let id = w.add_body(ball).unwrap();
        work::reset();
        let report = w.step(1.0 / 60.0).unwrap();
        let p = w.body(id).unwrap().position;
        assert!(
            report.geometry.sweep_queries > 0 && p.0 < 10.0,
            "projectile at {p:?}"
        );
        let planes = work::get(Counter::HullPlanes);
        assert!(planes > 0);
        samples.push((
            vec![("rocks", rocks)],
            vec![
                ("hull-planes", planes),
                ("sweep-queries", report.geometry.sweep_queries),
            ],
        ));
    }
    judge(
        "sphere-hull-ccd",
        &samples,
        &[
            ("hull-planes", "rocks", "constant"),
            ("sweep-queries", "rocks", "constant"),
        ],
    );
}

#[test]
fn sphere_static_contacts_visit_only_the_nearby_terrain_and_hull() {
    let mut samples = Vec::new();
    for (cells, rocks) in [(32usize, 16u64), (64, 16), (128, 16), (256, 16)]
        .into_iter()
        .chain([32u64, 64, 128, 256].map(|r| (128usize, r)))
    {
        let (mut w, id) = boulder_world(cells, rocks);
        // Roll into the first rock, then measure a contacting step.
        for _ in 0..40 {
            w.step(1.0 / 60.0).unwrap();
        }
        work::reset();
        let report = w.step(1.0 / 60.0).unwrap();
        let ball = w.body(id).unwrap();
        assert!(
            ball.position.0 < 9.0,
            "the ball passed the rock: {:?}",
            ball.position
        );
        assert!(ball.position.1 > 0.3, "the ball sank: {:?}", ball.position);
        let planes = work::get(Counter::HullPlanes);
        assert!(planes > 0, "the ball does not touch the rock");
        samples.push((
            vec![("terrainCells", (cells * cells) as u64), ("rocks", rocks)],
            vec![
                ("terrain-cells", work::get(Counter::TerrainCells)),
                ("terrain-triangles", work::get(Counter::TerrainTriangles)),
                ("hull-planes", planes),
                ("narrow-tests", report.narrow_tests),
                ("preparations", work::get(Counter::HullPreparations)),
            ],
        ));
    }
    judge(
        "sphere-static-contact",
        &samples,
        &[
            ("terrain-cells", "terrainCells", "constant"),
            ("terrain-cells", "rocks", "constant"),
            ("terrain-triangles", "terrainCells", "constant"),
            ("terrain-triangles", "rocks", "constant"),
            ("hull-planes", "terrainCells", "constant"),
            ("hull-planes", "rocks", "constant"),
            ("narrow-tests", "terrainCells", "constant"),
            ("narrow-tests", "rocks", "constant"),
            ("preparations", "", "zero"),
        ],
    );
}

/// `blades` kinematic blades high above a static town, each spinning about its own centre with
/// a small sphere 0.23 m ahead in its path (#520).
fn turning_town(statics: usize, blades: u64) -> (World, Vec<BodyId>, Vec<BodyId>) {
    let mut w = debris_town(statics, 1 << (statics.trailing_zeros().div_ceil(2)), 0);
    let (mut ids, mut balls) = (Vec::new(), Vec::new());
    for k in 0..blades {
        // 6 m apart: a blade's broad-phase box (its radius of turning room) reaches no other.
        let centre = cell((k % 16) as usize * 3, (k / 16) as usize * 3) + V(0.0, 20.0, 0.0);
        let mut blade = Body::keyed(5_000_000 + k, Shape::Box(V(1.0, 0.25, 0.02)), centre, 1.0);
        blade.external = true;
        ids.push(w.add_body(blade).unwrap());
        let ball = Body::keyed(
            6_000_000 + k,
            Shape::Sphere(0.05),
            centre + V(0.9, 0.0, -0.3),
            1.0,
        );
        balls.push(w.add_body(ball).unwrap());
    }
    (w, ids, balls)
}

/// A step that turns kinematic blades through the spheres in their paths: the pose targets,
/// the turning sweeps and the step's per-body work follow the blades, not the town (#520).
#[test]
fn turning_kinematic_bodies_follow_the_blades_not_the_town() {
    let mut samples = Vec::new();
    let points = [9u32, 10, 11, 12, 13]
        .iter()
        .map(|&s| (s, 8u64))
        .chain([1u64, 2, 4, 16, 32, 64].iter().map(|&b| (12, b)));
    for (log2, blades) in points {
        let statics = 1usize << log2;
        let (mut w, ids, balls) = turning_town(statics, blades);
        w.step(1.0 / 60.0).unwrap();
        work::reset();
        // 60 rad/s: each blade passes its sphere within the step.
        let (s, c) = 0.5f32.sin_cos();
        for &id in &ids {
            let p = w.body(id).unwrap().position;
            w.set_next_kinematic_pose(id, p, Quaternion(0.0, s, 0.0, c))
                .unwrap();
        }
        let report = w.step(1.0 / 60.0).unwrap();
        for &ball in &balls {
            let b = w.body(ball).unwrap();
            assert!(b.velocity.2 < -10.0, "a sphere was not struck: {b:?}");
        }
        samples.push((
            vec![("statics", statics as u64), ("blades", blades)],
            vec![
                ("sweep-rounds", report.geometry.primitive_sweep_iterations),
                ("body-visits", work::get(Counter::BodyVisits)),
                ("pair-tests", report.pair_tests),
            ],
        ));
    }
    judge(
        "step-kinematic-pose",
        &samples,
        &[
            ("sweep-rounds", "statics", "constant"),
            ("sweep-rounds", "blades", "linear"),
            ("body-visits", "statics", "constant"),
            ("body-visits", "blades", "linear"),
            ("pair-tests", "statics", "constant"),
            ("pair-tests", "blades", "linear"),
        ],
    );
}

/// `plain` and then `elevated` awake boxes resting on one static slab, each its own contact
/// island; the elevated ones request three additional solver iterations (#521).
fn elevated_yard(plain: u64, elevated: u64) -> World {
    let mut w = World::new(Config {
        // Fixed passes: every island visits exactly its passes.
        convergence: None,
        ..Config::default()
    })
    .unwrap();
    w.add_body(Body::keyed(
        0,
        Shape::Box(V(300.0, 0.1, 300.0)),
        V(0.0, -0.1, 0.0),
        0.0,
    ))
    .unwrap();
    for k in 0..plain + elevated {
        let p = cell((k % 64) as usize * 2, (k / 64) as usize * 2) - V(0.0, BOX - 0.5, 0.0);
        let mut b = Body::keyed(1 + k, Shape::Box(V(0.5, 0.5, 0.5)), p, 1.0);
        b.sleep_allowed = false;
        b.additional_solver_iterations = if k >= plain { 3 } else { 0 };
        w.add_body(b).unwrap();
    }
    w
}

/// Extra passes follow the islands holding a requesting body, not the others (#521).
#[test]
fn additional_solver_iterations_follow_the_elevated_islands() {
    let mut samples = Vec::new();
    let points = [64u64, 128, 256, 512]
        .iter()
        .map(|&p| (p, 8u64))
        .chain([1u64, 2, 4, 16, 32].iter().map(|&e| (128, e)));
    for (plain, elevated) in points {
        let mut w = elevated_yard(plain, elevated);
        w.step(1.0 / 60.0).unwrap();
        let report = w.step(1.0 / 60.0).unwrap();
        let substeps = u64::from(Config::default().substeps);
        assert_eq!(report.islands.elevated_islands, elevated * substeps);
        assert_eq!(report.islands.extra_iterations, 3 * elevated * substeps);
        samples.push((
            vec![("plain", plain), ("elevated", elevated)],
            vec![
                ("elevated-islands", report.islands.elevated_islands),
                (
                    "extra-constraint-visits",
                    report.islands.extra_constraint_visits,
                ),
            ],
        ));
    }
    judge(
        "step-additional-iterations",
        &samples,
        &[
            ("elevated-islands", "plain", "constant"),
            ("elevated-islands", "elevated", "linear"),
            ("extra-constraint-visits", "plain", "constant"),
            ("extra-constraint-visits", "elevated", "linear"),
        ],
    );
}

/// Setup only pushes leaves (#528): the first step or query builds the wide tree once, and it
/// does not rebuild while the fixed set is unchanged.
#[test]
fn setup_builds_each_fixed_tree_once_on_first_use() {
    let mut samples = Vec::new();
    for &log2 in &SIZES {
        let n = 1u64 << log2;
        work::reset();
        let mut w = town(log2);
        let setup_builds = work::get(Counter::TreeBuilds);
        let setup_inserts = work::get(Counter::TreeInserts);
        let mut ball = Body::new(Shape::Sphere(0.2), cell(0, 0) + V(0.0, 5.0, 0.0), 1.0);
        ball.sleep_allowed = false;
        w.add_body(ball).unwrap();
        let mut first_use = || {
            w.step(1.0 / 60.0).unwrap();
            w.cast_ray_first(row_ray(1, 1), QueryFilter::default())
                .unwrap();
        };
        work::reset();
        first_use();
        let (builds, inserts) = (
            work::get(Counter::TreeBuilds),
            work::get(Counter::TreeInserts),
        );
        work::reset();
        first_use();
        samples.push((
            vec![("bodies", n)],
            vec![
                ("setup-tree-builds", setup_builds),
                ("setup-tree-inserts", setup_inserts),
                ("first-use-tree-builds", builds),
                ("first-use-tree-inserts", inserts),
                ("repeat-tree-builds", work::get(Counter::TreeBuilds)),
            ],
        ));
    }
    judge(
        "world-setup",
        &samples,
        &[
            ("setup-tree-builds", "", "zero"),
            ("setup-tree-inserts", "", "zero"),
            ("first-use-tree-builds", "bodies", "constant"),
            ("first-use-tree-inserts", "bodies", "linear"),
            ("repeat-tree-builds", "", "zero"),
        ],
    );
}

/// One preparation serves every world holding the same rock or cave chunk (#528).
#[test]
fn prepared_geometry_is_admitted_without_preparing_again() {
    use physics_engine::approximate::{PreparedConvexHull, PreparedTriangleMesh};
    let vertices = greyhaven_rock::vertices()
        .into_iter()
        .map(|p| V(p[0], p[1], p[2]))
        .collect::<Vec<_>>();
    let quad = [
        V::ZERO,
        V(4.0, 0.0, 0.0),
        V(4.0, 0.0, 4.0),
        V(0.0, 0.0, 4.0),
    ];
    let mut samples = Vec::new();
    for worlds in [1u64, 2, 4, 8, 16] {
        work::reset();
        let hull = PreparedConvexHull::new(&vertices).unwrap();
        let mesh = PreparedTriangleMesh::new(&quad, vec![[0, 1, 2], [0, 2, 3]]).unwrap();
        let prepare = work::get(Counter::HullPreparations) + work::get(Counter::MeshPreparations);
        work::reset();
        for _ in 0..worlds {
            let mut w = World::new(Config::default()).unwrap();
            w.add_prepared_convex_hull(&hull, V(0.0, 1.0, 0.0), Default::default(), Some(1))
                .unwrap();
            w.add_prepared_triangle_mesh(&mesh, V(8.0, 0.0, 0.0), Default::default(), Some(2))
                .unwrap();
        }
        samples.push((
            vec![("worlds", worlds)],
            vec![
                ("preparations", prepare),
                (
                    "admission-preparations",
                    work::get(Counter::HullPreparations) + work::get(Counter::MeshPreparations),
                ),
            ],
        ));
    }
    judge(
        "prepared-geometry-admission",
        &samples,
        &[
            ("preparations", "worlds", "constant"),
            ("admission-preparations", "", "zero"),
        ],
    );
}

/// `plain` free-falling spheres and `media` spheres in a medium, 4 m apart (#525).
fn water_town(plain: u64, media: u64) -> World {
    let mut w = World::new(Config::default()).unwrap();
    let water = Medium {
        surface_point: V(0.0, 300.0, 0.0),
        surface_normal: V(0.0, 1.0, 0.0),
        density: 1000.0,
        flow: V(1.0, 0.0, 0.0),
        linear_drag: 1.0,
        angular_drag: 1.0,
    };
    for k in 0..plain + media {
        let p = cell((k % 64) as usize * 4, (k / 64) as usize * 4) + V(0.0, 200.0, 0.0);
        let id = w
            .add_body(Body::keyed(k, Shape::Sphere(0.5), p, 1.0))
            .unwrap();
        if k >= plain {
            w.set_medium(id, Some(water)).unwrap();
        }
    }
    w
}

/// Buoyancy and drag visit each body with a medium once per substep and no other body (#525).
#[test]
fn medium_forces_follow_the_bodies_with_a_medium() {
    let mut samples = Vec::new();
    let points = [64u64, 128, 256, 512]
        .iter()
        .map(|&p| (p, 8u64))
        .chain([1u64, 2, 4, 16, 32].iter().map(|&m| (128, m)));
    for (plain, media) in points {
        let mut w = water_town(plain, media);
        w.step(1.0 / 60.0).unwrap();
        work::reset();
        w.step(1.0 / 60.0).unwrap();
        let visits = work::get(Counter::MediumForces);
        assert_eq!(visits, media * u64::from(Config::default().substeps));
        samples.push((
            vec![("plain", plain), ("media", media)],
            vec![("medium-forces", visits)],
        ));
    }
    judge(
        "step-medium",
        &samples,
        &[
            ("medium-forces", "plain", "constant"),
            ("medium-forces", "media", "linear"),
        ],
    );
}

/// `plain` boxes and `compounds` robots of `parts` boxes each standing on a floor plane, 4 m
/// apart (#567).
fn robot_yard(plain: u64, compounds: u64, parts: u64) -> World {
    let mut w = World::new(Config::default()).unwrap();
    w.add_body(Body::keyed(0, Shape::HalfSpace, V::ZERO, 0.0))
        .unwrap();
    let children: Vec<_> = (0..parts)
        .map(|k| {
            CompoundChild::new(
                Shape::Box(V(0.2, 0.1, 0.2)),
                V(0.0, 0.2 * k as f32, 0.0),
                1.0 + k as f32,
            )
        })
        .collect();
    let robot = PreparedCompound::new(&children).unwrap();
    for k in 0..plain + compounds {
        let p = cell((k % 64) as usize * 4, (k / 64) as usize * 4);
        let mut body = Body::keyed(k + 1, Shape::Box(V(0.2, 0.1, 0.2)), p, 1.0);
        body.position.1 = 0.1;
        body.sleep_allowed = false;
        if k < plain {
            w.add_body(body).unwrap();
        } else {
            let (position, orientation) = robot.body_pose(body.position, Quaternion::IDENTITY);
            body.position = position;
            body.orientation = orientation;
            w.add_compound(&robot, body).unwrap();
        }
    }
    w
}

/// A step poses each resting compound's children once against the floor and no other body's
/// (#567): work linear in compounds times parts, independent of primitive bodies.
#[test]
fn compound_children_follow_the_compounds() {
    let mut samples = Vec::new();
    let points = [64u64, 128, 256, 512]
        .iter()
        .map(|&p| (p, 8u64, 4u64))
        .chain([1u64, 2, 4, 16, 32].iter().map(|&c| (128, c, 4)))
        .chain([1u64, 2, 8, 16].iter().map(|&n| (128, 8, n)));
    for (plain, compounds, parts) in points {
        let mut w = robot_yard(plain, compounds, parts);
        w.step(1.0 / 60.0).unwrap();
        work::reset();
        w.step(1.0 / 60.0).unwrap();
        let posed = work::get(Counter::CompoundChildren);
        // Resting on the plane, a compound's manifolds serve the later substeps too.
        assert_eq!(posed, compounds * parts);
        samples.push((
            vec![("plain", plain), ("compounds", compounds), ("parts", parts)],
            vec![("compound-children", posed)],
        ));
    }
    judge(
        "step-compound",
        &samples,
        &[
            ("compound-children", "plain", "constant"),
            ("compound-children", "compounds", "linear"),
            ("compound-children", "parts", "linear"),
        ],
    );
}

#[test]
fn live_and_stale_handles_use_a_slot_lookup() {
    let mut handles = Vec::new();
    for storage in [BodyStorage::Ordered, BodyStorage::Indexed] {
        for log2 in [6, 8, 10, 12] {
            let mut w = town_with(log2, storage, 1);
            let stale = w.body_id(1).unwrap();
            w.remove_body(stale).unwrap();
            let live = w
                .add_body(Body::new(Shape::Sphere(0.5), V::Y * 3.0, 1.0))
                .unwrap();
            assert_eq!(live.slot(), stale.slot());
            let free = w.body_id(2).unwrap();
            w.remove_body(free).unwrap();
            work::reset();
            let found = w.body(live).unwrap().id;
            for missing in [stale, free, BodyId::from_bits(u32::MAX as u64)] {
                assert!(w.body(missing).is_none());
            }
            let probes = work::get(Counter::BodyLookupProbes);
            assert_eq!(found, live);
            assert_eq!(probes, 1);
            let dims = vec![
                ("bodies", 1 << log2),
                ("storage", 1 + u64::from(storage == BodyStorage::Indexed)),
            ];
            handles.push((dims, vec![("record-probes", probes)]));
        }
    }
    judge(
        "body-handle-lookup",
        &handles,
        &[("record-probes", "bodies", "constant")],
    );
}
#[test]
fn removing_a_halfspace_skips_sleeper_discovery_in_an_awake_world() {
    let mut planes = Vec::new();
    for storage in [BodyStorage::Ordered, BodyStorage::Indexed] {
        for log2 in [6, 8, 10, 12] {
            let mut w = World::new(Config {
                warm_start: false,
                body_storage: storage,
                ..Config::default()
            })
            .unwrap();
            for k in 0..1 << log2 {
                w.add_body(Body::new(Shape::Sphere(0.25), V(k as f32, 0.25, 0.0), 1.0))
                    .unwrap();
            }
            let floor = w
                .add_body(Body::new(Shape::HalfSpace, V::ZERO, 0.0))
                .unwrap();
            work::reset();
            assert_eq!(w.remove_body(floor).unwrap().shape, Shape::HalfSpace);
            planes.push((
                vec![
                    ("bodies", 1 << log2),
                    ("storage", 1 + u64::from(storage == BodyStorage::Indexed)),
                ],
                vec![("sleeper-candidates", work::get(Counter::SleeperCandidates))],
            ));
            assert!(w.body(floor).is_none());
        }
    }
    judge(
        "awake-halfspace-removal",
        &planes,
        &[("sleeper-candidates", "", "zero")],
    );
}

#[test]
fn finding_one_overlapping_partner_in_a_character_batch() {
    let mut samples = Vec::new();
    for count in [8, 16, 32, 64, 128, 256] {
        let mut w = World::new(Config::default()).unwrap();
        let settings = physics_engine::approximate::CharacterSettings {
            plane: Some(0.0),
            ..w.character_settings()
        };
        let mut moves = Vec::new();
        for k in 0..count {
            let x = if k == count - 1 {
                (k - 1) as f32 * 2.0 + 0.25
            } else {
                k as f32 * 2.0
            };
            let mut b = Body::keyed(k, Shape::capsule(0.3, 0.25), V::X * x, 1.0);
            b.external = true;
            let body = w.add_body(b).unwrap();
            w.add_character(body, settings).unwrap();
            moves.push(CharacterMove {
                body,
                desired: V::ZERO,
                exclude: None,
                autostep: None,
            });
        }
        moves.reverse();
        let mut out = Vec::new();
        work::reset();
        w.move_characters(&moves, &mut out).unwrap();
        let probes = work::get(Counter::BatchSearchProbes);
        assert!((1..=u64::from(count.ilog2()) + 1).contains(&probes));
        let half = (0.25 + settings.offset) * 0.5;
        assert!((out[0].depenetration.0 - half).abs() < 1e-4);
        assert!((out[1].depenetration.0 + half).abs() < 1e-4);
        assert!(out[2..].iter().all(|r| r.depenetration == V::ZERO));
        samples.push((vec![("characters", count)], vec![("batch-probes", probes)]));
    }
    judge("overlap-batch-partner", &samples, &[]);
}

#[test]
fn fixed_position_passes_check_only_overlapping_geometry_exactly() {
    use physics_engine::approximate::TriangleMeshDesc;
    let mut samples = Vec::new();
    for (fixed, movers) in [
        (16, 4),
        (32, 4),
        (64, 4),
        (128, 4),
        (32, 2),
        (32, 8),
        (32, 16),
    ] {
        let mut w = World::new(Config {
            gravity: V::ZERO,
            substeps: 1,
            fixed_position_iterations: 1,
            ..Config::default()
        })
        .unwrap();
        let floor = TriangleMeshDesc {
            position: V::ZERO,
            vertices: vec![
                V(-1.0, 0.0, -2.0),
                V(-1.0, 0.0, 2.0),
                V(33.0, 0.0, 2.0),
                V(33.0, 0.0, -2.0),
            ],
            triangles: vec![[0, 1, 2], [0, 2, 3]],
            material: Default::default(),
        };
        w.add_triangle_mesh(floor, None).unwrap();
        for k in 1..fixed {
            w.add_body(Body::new(
                Shape::Box(V(0.5, 0.5, 0.5)),
                V(k as f32 * 2.0, -20.0, 0.0),
                0.0,
            ))
            .unwrap();
        }
        let mut ids = Vec::new();
        for k in 0..movers {
            let shape = if k % 2 == 0 {
                Shape::Sphere(0.25)
            } else {
                Shape::Box(V(0.25, 0.25, 0.25))
            };
            let mut b = Body::new(shape, V(k as f32 * 2.0, 0.15, 0.0), 1.0);
            b.rotation_locked = true;
            ids.push(w.add_body(b).unwrap());
        }
        let r = w.step(1.0 / 60.0).unwrap().position;
        assert_eq!(r.corrections, movers);
        for id in ids {
            let bottom = w.body(id).unwrap().position.1 - 0.25;
            assert!((bottom + w.config().contact_slop).abs() < 1e-4, "{bottom}");
        }
        samples.push((
            vec![("fixed", fixed), ("movers", movers)],
            vec![
                ("bounds-tests", r.bounds_tests),
                ("contact-tests", r.contact_tests),
            ],
        ));
    }
    judge(
        "fixed-position-pass",
        &samples,
        &[
            ("bounds-tests", "fixed", "linear"),
            ("bounds-tests", "movers", "linear"),
            ("contact-tests", "fixed", "constant"),
            ("contact-tests", "movers", "linear"),
        ],
    );
}

#[test]
fn awake_body_inputs_use_the_existing_slot_after_out_of_order_inserts() {
    let mut samples = Vec::new();
    for storage in [BodyStorage::Ordered, BodyStorage::Indexed] {
        for log2 in [6, 8, 10, 12] {
            let mut w = town_with(log2, storage, 2);
            let p = V(0.0, 10.0, 0.0);
            let id = w
                .add_body(Body::keyed(1, Shape::Sphere(0.5), p, 2.0))
                .unwrap();
            work::reset();
            w.set_velocity(id, V::X).unwrap();
            w.apply_impulse(id, V::X * 2.0, p).unwrap();
            w.add_force(id, V::X * 4.0).unwrap();
            w.set_medium(
                id,
                Some(Medium {
                    surface_point: V::ZERO,
                    surface_normal: V::Y,
                    density: 1.0,
                    flow: V::ZERO,
                    linear_drag: 1.0,
                    angular_drag: 1.0,
                }),
            )
            .unwrap();
            samples.push((
                vec![
                    ("bodies", 1 << log2),
                    ("storage", 1 + u64::from(storage == BodyStorage::Indexed)),
                ],
                vec![
                    ("order-comparisons", work::get(Counter::OrderComparisons)),
                    ("storage-shifts", work::get(Counter::StorageShifts)),
                ],
            ));
            w.step(0.1).unwrap();
            assert!((w.body(id).unwrap().velocity.0 - 2.2).abs() < 1e-5);
        }
    }
    judge(
        "awake-body-inputs",
        &samples,
        &[
            ("order-comparisons", "", "zero"),
            ("storage-shifts", "", "zero"),
        ],
    );
}

#[test]
fn joint_commands_and_state_queries_by_id() {
    let mut samples = Vec::new();
    for count in [8, 16, 32, 64, 128, 256] {
        let mut w = rotor_town(64, count);
        let hinge = w.revolute_joints().last().unwrap().0;
        let mut rope = None;
        for k in (0..count).rev() {
            let a = w.body_id(3_000_000 + k).unwrap();
            let b = w.body_id(4_000_000 + k).unwrap();
            let id = w.add_joint(DistanceJoint::rope(a, b, 2.0)).unwrap();
            if rope.is_none() {
                rope = Some(id);
            }
        }
        let rope = rope.unwrap();
        work::reset();
        w.set_revolute_motor(hinge, Motor::Off).unwrap();
        w.set_revolute_limits(hinge, Some([-0.5, 0.5])).unwrap();
        assert_eq!(w.revolute_joint(hinge).unwrap().motor, Motor::Off);
        assert_eq!(w.revolute_state(hinge).unwrap().rate, 0.0);
        assert_eq!(w.joint(rope).unwrap().max_length, 2.0);
        assert_eq!(w.joint_impulse(rope), Some(0.0));
        let probes = work::get(Counter::JointLookupProbes);
        assert!((1..=6 * u64::from(count.ilog2() + 1)).contains(&probes));
        samples.push((vec![("joints", count)], vec![("record-probes", probes)]));
        // Removing the two endpoints discards both kinds for this pair only.
        w.remove_bodies(&[
            w.body_id(3_000_000 + count - 1).unwrap(),
            w.body_id(4_000_000 + count - 1).unwrap(),
        ])
        .unwrap();
        assert!(w.revolute_state(hinge).is_none());
        assert!(w.joint(rope).is_none());
        assert_eq!(w.revolute_joints().count() as u64, count - 1);
    }
    judge("joint-id-lookup", &samples, &[]);
}

#[test]
fn support_lookups_among_parked_contacts() {
    let mut samples = Vec::new();
    for pairs in [8, 16, 32, 64, 128, 256] {
        let (mut w, unsupported, _, _) = contact_cache_world(pairs, 0, BodyStorage::Ordered);
        for k in 0..pairs {
            w.set_sleeping(w.body_id(2 * k + 1).unwrap(), true).unwrap();
        }
        w.step(1.0 / 60.0).unwrap();
        let top = w.body_id(2 * pairs - 1).unwrap();
        let base = w.body_id(2 * pairs - 2).unwrap();
        work::reset();
        assert!(!w.has_support(unsupported));
        assert!(w.has_support(top));
        assert!(!w.has_support(base));
        let visits = work::get(Counter::CachedPairVisits);
        assert_eq!(visits, 2);
        samples.push((vec![("parked", pairs)], vec![("pair-visits", visits)]));
    }
    judge(
        "parked-support",
        &samples,
        &[("pair-visits", "parked", "constant")],
    );
}

#[test]
fn checkpoint_geometry_bodies_follow_the_saved_surfaces() {
    use physics_engine::approximate::{Checkpoint, CheckpointLimits, ConvexHullDesc};
    let mut samples = Vec::new();
    for (plain, surfaces) in [
        (16, 4),
        (32, 4),
        (64, 4),
        (128, 4),
        (32, 2),
        (32, 8),
        (32, 16),
    ] {
        let mut w = World::new(Config::default()).unwrap();
        for k in 0..plain {
            w.add_body(Body::keyed(k, Shape::Sphere(0.25), V::X * k as f32, 0.0))
                .unwrap();
        }
        let mut fields = Vec::new();
        let mut ids = Vec::new();
        for k in (0..surfaces).rev() {
            let origin = V(k as f32 * 4.0, 0.0, 10.0);
            let field = HeightfieldDesc {
                origin,
                columns: 2,
                rows: 2,
                cell_size: (1.0, 1.0),
                heights: vec![0.0; 4],
                removed_cells: None,
                material: Default::default(),
            };
            ids.push(
                w.add_heightfield(field.clone(), Some(plain + 2 * k))
                    .unwrap(),
            );
            fields.push(field);
            w.add_convex_hull(
                ConvexHullDesc {
                    position: origin + V::Y * 4.0,
                    vertices: vec![V::ZERO, V::X, V::Y, V::Z],
                    material: Default::default(),
                },
                Some(plain + 2 * k + 1),
            )
            .unwrap();
        }
        let context = CheckpointContext {
            build: [1; 32],
            content: [2; 32],
        };
        let bytes = w.checkpoint(context).unwrap().to_bytes();
        let saved = Checkpoint::from_bytes(&bytes, context, CheckpointLimits::default()).unwrap();
        work::reset();
        assert_eq!(saved.heightfield_bodies().collect::<Vec<_>>(), ids);
        let rebuilt = saved.restore(&fields).unwrap();
        let probes = work::get(Counter::CheckpointGeometryProbes);
        assert_eq!(probes, 3 * surfaces);
        assert_eq!(rebuilt.checkpoint(context).unwrap().to_bytes(), bytes);
        samples.push((
            vec![("plain", plain), ("surfaces", surfaces)],
            vec![("body-probes", probes)],
        ));
    }
    judge(
        "checkpoint-geometry-lookup",
        &samples,
        &[
            ("body-probes", "plain", "constant"),
            ("body-probes", "surfaces", "linear"),
        ],
    );
}

#[test]
fn failed_motion_restores_only_the_touched_bodies_before_retry() {
    let mut samples = Vec::new();
    for (log2, moving) in [5, 7, 9, 11]
        .map(|s| (s, 8))
        .into_iter()
        .chain([2, 4, 16, 32].map(|n| (7, n)))
    {
        let mut world = town_with(log2, Config::default().body_storage, 1);
        let mut ids = Vec::new();
        for n in 0..moving {
            let at = V(3.0 * n as f32, 20.0, 0.0);
            let id = world
                .add_body(Body::keyed(10_000 + n, Shape::Sphere(0.25), at, 1.0))
                .unwrap();
            world.apply_impulse(id, V::X, at).unwrap();
            ids.push(id);
        }
        // At this magnitude the f32 spacing is 65,536. Cross the engine's position
        // limit after the lower-key bodies have integrated their pending impulses.
        const SCALE: f32 = 16_777_216.0;
        let mut edge = Body::keyed(20_000, Shape::Sphere(0.1), V(1e12 - SCALE, 0.0, 0.0), 1.0);
        edge.velocity = V::X * (20.0 * SCALE);
        let edge = world.add_body(edge).unwrap();
        let before: Vec<_> = world.bodies().cloned().collect();
        work::reset();
        assert!(matches!(world.step(0.1), Err(Error::NonFiniteState(id)) if id == edge));
        let probes = work::get(Counter::BodyLookupProbes);
        let failed = world.last_failed_step_work().unwrap();
        let journaled = failed.transaction.journaled_bodies;
        assert!(failed.transaction.rolled_back);
        assert_eq!(journaled, moving + 1);
        assert!(probes >= journaled);
        assert_eq!(world.elapsed_seconds(), 0.0);
        assert!(world.bodies().eq(&before));
        world.set_velocity(edge, V::ZERO).unwrap();
        world.step(0.1).unwrap();
        assert!(world.last_failed_step_work().is_none());
        for id in ids {
            assert_eq!(world.body(id).unwrap().velocity, V::X);
        }
        samples.push((
            vec![("statics", 1 << log2), ("moving", moving)],
            vec![("journaled-bodies", journaled), ("body-probes", probes)],
        ));
    }
    judge(
        "failed-step-journal",
        &samples,
        &[
            ("journaled-bodies", "statics", "constant"),
            ("journaled-bodies", "moving", "linear"),
            ("body-probes", "statics", "constant"),
            ("body-probes", "moving", "linear"),
        ],
    );
}

#[test]
fn an_impulse_reaches_jointed_and_touching_sleepers_without_contact_history() {
    let mut samples = Vec::new();
    for (distant, joined) in [16, 64, 256, 1024]
        .map(|n| (n, 8))
        .into_iter()
        .chain([2, 4, 16, 32].map(|n| (64, n)))
    {
        let mut world = World::new(Config {
            warm_start: false,
            gravity: V::ZERO,
            ..Config::default()
        })
        .unwrap();
        let body = |position| Body::new(Shape::Sphere(0.25), position, 1.0);
        let mut chain = Vec::new();
        for n in 0..joined {
            let id = world.add_body(body(V::X * (4 * n) as f32)).unwrap();
            if let Some(&previous) = chain.last() {
                world
                    .add_joint(DistanceJoint::rope(previous, id, 5.0))
                    .unwrap();
            }
            chain.push(id);
        }
        let end = V::X * ((4 * (joined - 1)) as f32 + 0.5);
        let touching = world.add_body(body(end)).unwrap();
        let mut unrelated = Vec::new();
        for n in 0..distant {
            unrelated.push(world.add_body(body(V((2 * n) as f32, 20.0, 0.0))).unwrap());
        }
        for &id in chain.iter().chain(&unrelated).chain([&touching]) {
            world.set_sleeping(id, true).unwrap();
        }
        work::reset();
        world.apply_impulse(chain[0], V::X, V::ZERO).unwrap();
        let candidates = work::get(Counter::SleeperCandidates);
        assert!(candidates > joined);
        assert_eq!(work::get(Counter::WokenBodies), joined + 1);
        assert!(chain.iter().all(|&id| !world.is_sleeping(id)) && !world.is_sleeping(touching));
        assert!(unrelated.iter().all(|&id| world.is_sleeping(id)));
        samples.push((
            vec![("distant", distant), ("joined", joined)],
            vec![("sleeper-candidates", candidates)],
        ));
    }
    judge(
        "cold-joint-wake",
        &samples,
        &[
            ("sleeper-candidates", "distant", "constant"),
            ("sleeper-candidates", "joined", "linear"),
        ],
    );
}

/// Beside a `town`, puddles at rest far apart and droplets in free fall.
#[test]
fn a_liquid_step_follows_its_moving_droplets_not_the_town_nor_the_puddles() {
    use physics_engine::fluid::{DropletDesc, Liquid, LiquidConfig};
    let drop = |position| DropletDesc {
        position,
        velocity: V::ZERO,
        volume: 0.001,
        age: 0.0,
        tag: 0,
    };
    let mut samples = Vec::new();
    let points = SIZES
        .iter()
        .map(|&s| (s, 32u64, 64u64))
        .chain([8u64, 16, 64, 128, 256].iter().map(|&m| (12, m, 64)))
        .chain([128u64, 256, 512].iter().map(|&r| (12, 32, r)));
    for (log2, moving, resting) in points {
        let mut w = town(log2);
        let floor = Body::new(Shape::HalfSpace, V(0.0, -20.0, 0.0), 0.0);
        w.add_body(floor).unwrap();
        let config = LiquidConfig {
            puddles: 1024,
            ..LiquidConfig::default()
        };
        let mut liquid = Liquid::new(&w, config).unwrap();
        for r in 0..resting {
            let at = V(-10.0 - (r % 16) as f32, -19.9, (r / 16) as f32);
            liquid.add(drop(at)).unwrap();
        }
        for _ in 0..60 {
            liquid.step(&w, 1.0 / 60.0).unwrap();
        }
        assert_eq!(liquid.moving(), 0, "the puddles rest");
        assert_eq!(liquid.puddles().len() as u64, resting);
        for m in 0..moving {
            let at = V(-10.0 - (m % 16) as f32, 0.0, (m / 16) as f32);
            liquid.add(drop(at)).unwrap();
        }
        for _ in 0..2 {
            liquid.step(&w, 1.0 / 60.0).unwrap();
        }
        work::reset();
        let allocated = allocations(|| liquid.step(&w, 1.0 / 60.0).unwrap());
        assert_eq!(liquid.moving() as u64, moving);
        samples.push((
            vec![
                ("statics", 1 << log2),
                ("moving", moving),
                ("resting", resting),
            ],
            vec![
                ("rays", work::get(Counter::FluidRays)),
                ("allocations", allocated),
            ],
        ));
    }
    judge(
        "liquid-step",
        &samples,
        &[
            ("rays", "statics", "constant"),
            ("rays", "moving", "linear"),
            ("rays", "resting", "constant"),
            ("allocations", "", "zero"),
        ],
    );
}
