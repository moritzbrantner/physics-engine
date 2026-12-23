//! Times a character batch on 1 to 8 threads against the sequential one: the crossing armies of
//! `tests/character_parallel.rs`, each tick at its best of several runs. Optimized build only:
//! `cargo run --release --features parallel --example character_batch`.
#[path = "../tests/support/crowd.rs"]
mod crowd;

use crowd::{Crowd, TICKS};
use std::time::{Duration, Instant};

/// Mean time of a batch, each tick at its best of `RUNS`.
fn time(parallel: bool) -> Duration {
    const RUNS: usize = 15;
    let mut best = [Duration::MAX; TICKS as usize];
    for _ in 0..RUNS {
        let mut crowd = Crowd::new(1);
        for tick in 0..TICKS {
            crowd.tick(tick, 1, |world, moves, out| {
                let start = Instant::now();
                if parallel {
                    world.move_characters_parallel(moves, out).unwrap();
                } else {
                    world.move_characters(moves, out).unwrap();
                }
                let best = &mut best[tick as usize];
                *best = start.elapsed().min(*best);
            });
        }
    }
    best.iter().sum::<Duration>() / TICKS
}

fn main() {
    println!("{} characters", crowd::COUNT);
    println!("sequential           {:>8.1?}", time(false));
    for threads in [1, 2, 4, 8] {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap();
        let mean = pool.install(|| time(true));
        println!("parallel, {threads} threads  {mean:>8.1?}");
    }
}
