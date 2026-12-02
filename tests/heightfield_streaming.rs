#![allow(unsafe_code)] // The byte-counting global allocator below; the library forbids unsafe code.
//! Streaming heightfield chunks in and out (#614): removing a heightfield body releases its
//! prepared terrain, so a streamed world's heap returns to its baseline, and removing and
//! re-adding a chunk leaves queries, body order and steps exactly as before.
use physics_engine::{
    BodyId,
    approximate::{
        Body, Config, HeightfieldDesc, PreparedHeightfield, QueryFilter, RayCast, Shape,
        Vector as V, World,
    },
};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

/// Net bytes allocated by this thread: other tests' threads do not disturb a measurement.
struct Counted;

thread_local! {
    static LIVE: Cell<i64> = const { Cell::new(0) };
}

fn count(delta: i64) {
    let _ = LIVE.try_with(|live| live.set(live.get() + delta));
}

// SAFETY: forwards every call to `System` unchanged and only counts sizes.
unsafe impl GlobalAlloc for Counted {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        count(layout.size() as i64);
        // SAFETY: the caller's contract is `System`'s.
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        count(-(layout.size() as i64));
        // SAFETY: the caller's contract is `System`'s.
        unsafe { System.dealloc(ptr, layout) }
    }
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        count(layout.size() as i64);
        // SAFETY: the caller's contract is `System`'s.
        unsafe { System.alloc_zeroed(layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        count(new_size as i64 - layout.size() as i64);
        // SAFETY: the caller's contract is `System`'s.
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static ALLOCATOR: Counted = Counted;

fn live() -> i64 {
    LIVE.with(Cell::get)
}

const CELLS: usize = 32;
const CELL: f32 = 2.0;
const CHUNK: f32 = CELLS as f32 * CELL;

/// Chunk `k` of a strip along +X, keyed `k + 1`.
fn chunk(k: u64) -> HeightfieldDesc {
    let n = CELLS + 1;
    let origin = V(k as f32 * CHUNK, 0.0, 0.0);
    HeightfieldDesc {
        origin,
        cell_size: (CELL, CELL),
        columns: n,
        rows: n,
        heights: (0..n * n)
            .map(|i| {
                let (x, z) = (origin.0 + CELL * (i % n) as f32, CELL * (i / n) as f32);
                1.5 * (x * 0.2).sin() * (z * 0.15).cos()
            })
            .collect(),
        removed_cells: None,
        material: Default::default(),
    }
}

fn ground(w: &World, x: f32, z: f32) -> Option<(BodyId, [u32; 6])> {
    w.cast_ray_first(
        RayCast::new(V(x, 50.0, z), V(0.0, -100.0, 0.0)),
        QueryFilter::default(),
    )
    .unwrap()
    .map(|h| {
        (
            h.body,
            [
                h.point.0, h.point.1, h.point.2, h.normal.0, h.normal.1, h.normal.2,
            ]
            .map(f32::to_bits),
        )
    })
}

#[test]
fn streaming_heightfields_returns_the_heap_to_its_baseline() {
    // One chunk's preparation, as the world would retain it.
    let before = live();
    let one = PreparedHeightfield::new(&chunk(0)).unwrap();
    let chunk_bytes = live() - before;
    drop(one);
    assert!(chunk_bytes > 0);

    let mut w = World::new(Config::default()).unwrap();
    let ring = 3;
    for k in 0..ring {
        w.add_heightfield(chunk(k), Some(k + 1)).unwrap();
    }
    // Chunk k leaves as chunk k + ring enters, alternating single and bulk removal; each
    // admission prepares afresh and keeps no preparation outside the world.
    let mut next = 0;
    let mut stream = |w: &mut World, cycles: u64| {
        for _ in 0..cycles {
            w.add_heightfield(chunk(next + ring), Some(next + ring + 1))
                .unwrap();
            let leaving = w.body_id(next + 1).unwrap();
            if next % 2 == 0 {
                w.remove_body(leaving).unwrap();
            } else {
                w.remove_bodies(&[leaving]).unwrap();
            }
            let x = (next + ring) as f32 * CHUNK + 1.0;
            assert!(ground(w, x, 1.0).is_some());
            next += 1;
        }
    };
    // Warm up the world's own bookkeeping, then measure.
    stream(&mut w, 16);
    let baseline = live();
    let cycles = 240;
    stream(&mut w, cycles);
    let growth = live() - baseline;
    println!("one chunk {chunk_bytes} B; heap growth over {cycles} streamed chunks: {growth} B");
    // Only each admission's terrain id slot remains, never a chunk's preparation.
    assert!(
        growth < chunk_bytes,
        "streaming {cycles} chunks grew the heap by {growth} B (one chunk is {chunk_bytes} B)"
    );
    assert_eq!(w.bodies().count(), ring as usize);
}

/// Two chunks under falling spheres; the chunk under them leaves for `gap` ticks and comes back
/// with the same key, freshly prepared or from a held preparation. Returns every tick's state.
fn run(held: bool, gap: usize) -> Vec<u32> {
    let mut w = World::new(Config::default()).unwrap();
    let prepared = PreparedHeightfield::new(&chunk(0)).unwrap();
    let readd = |w: &mut World| {
        if held {
            w.add_prepared_heightfield(&prepared, Default::default(), Some(1))
        } else {
            w.add_heightfield(chunk(0), Some(1))
        }
        .unwrap()
    };
    readd(&mut w);
    w.add_heightfield(chunk(1), Some(2)).unwrap();
    for i in 0..6u64 {
        let p = V(20.0 + 9.0 * i as f32, 4.0 + i as f32, 30.0);
        w.add_body(Body::keyed(100 + i, Shape::Sphere(0.5), p, 1.0))
            .unwrap();
    }
    let probes = [(10.3, 7.1), (33.0, 40.5), (70.2, 12.9)];
    let queries = |w: &World| probes.map(|(x, z)| ground(w, x, z).map(|(_, hit)| hit));
    let order = |w: &World| w.bodies().map(|b| b.key).collect::<Vec<_>>();
    let mut trace = Vec::new();
    for tick in 0..120 {
        if tick == 30 {
            let (q, o) = (queries(&w), order(&w));
            let id = w.body_id(1).unwrap();
            w.remove_body(id).unwrap();
            for _ in 0..gap {
                w.step(1.0 / 60.0).unwrap();
            }
            // A removed chunk's terrain no longer answers queries.
            assert_eq!(ground(&w, 10.3, 7.1), None);
            let again = readd(&mut w);
            assert_ne!(again, id);
            assert_eq!(queries(&w), q);
            assert_eq!(order(&w), o);
        }
        w.step(1.0 / 60.0).unwrap();
        for b in w.bodies() {
            trace.extend(
                [
                    b.position.0,
                    b.position.1,
                    b.position.2,
                    b.velocity.0,
                    b.velocity.1,
                    b.velocity.2,
                ]
                .map(f32::to_bits),
            );
        }
    }
    trace
}

#[test]
fn removing_and_re_adding_a_heightfield_is_deterministic() {
    let fresh = run(false, 0);
    assert_eq!(fresh, run(false, 0));
    assert_eq!(fresh, run(true, 0));
    let gap = run(false, 3);
    assert_eq!(gap, run(true, 3));
    let hash = fresh
        .iter()
        .chain(&gap)
        .fold(0xcbf2_9ce4_8422_2325u64, |h, &v| {
            (h ^ u64::from(v)).wrapping_mul(0x100_0000_01b3)
        });
    println!("trace hash {hash:016x}");
}
