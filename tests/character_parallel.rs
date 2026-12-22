//! `World::move_characters_parallel`: the same bits for every thread count and order of the
//! moves, and nobody ends inside or beyond another or the scenery.
use physics_engine::{
    BodyId,
    approximate::{
        Body, CharacterMove, CharacterMoveResult, CharacterSettings, Config, QueryPose, Shape,
        Vector as V, World,
    },
};

#[path = "support/crowd.rs"]
mod crowd;
use crowd::{COUNT, Crowd, TICKS};

/// Pinned, so the runs with and without the `parallel` feature (CI does both) and on wasm32
/// (`scripts/cross-target-wasm.sh`) agree. A change that moves character motion on purpose
/// updates [`crowd::PINNED`].
#[test]
fn the_crowd_is_pinned_whatever_the_order_of_bodies_and_moves() {
    // Strides coprime to the crowd's size visit everyone once.
    for (added, given) in [(1, 1), (1, COUNT - 1), (77, 33), (COUNT - 1, 9)] {
        let hash = crowd::run(added, given);
        assert_eq!(hash, crowd::PINNED, "{hash:#018x} for {added}, {given}");
    }
}

#[cfg(feature = "parallel")]
#[test]
fn the_number_of_threads_never_changes_the_crowd() {
    for threads in [1, 2, 8, 16] {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap();
        let hash = pool.install(|| crowd::run(1, 1));
        assert_eq!(hash, crowd::PINNED, "{threads} threads");
    }
}

/// How deep `crowd`'s characters are inside the scenery at most.
fn embedded(crowd: &Crowd) -> f32 {
    let mut hits = Vec::new();
    let mut deepest = 0.0f32;
    for k in 0..COUNT {
        let pose = QueryPose::new(crowd::capsule(k), crowd.position(k));
        crowd
            .world
            .overlap_shape(pose, Default::default(), &mut hits)
            .unwrap();
        for hit in &hits {
            if crowd.world.body(hit.body).unwrap().mass == 0.0 {
                deepest = deepest.max(-hit.separation);
            }
        }
    }
    deepest
}

#[test]
fn a_dense_crowd_stays_apart_and_out_of_the_scenery() {
    let mut crowd = Crowd::new(1);
    let (mut pushed, mut stepped, mut touching) = (0, 0, 0);
    for tick in 0..TICKS {
        crowd.tick(tick, 1, |world, moves, out| {
            world.move_characters_parallel(moves, out).unwrap();
        });
        pushed += crowd.out.iter().filter(|r| r.pushed != V::ZERO).count();
        stepped += crowd.out.iter().filter(|r| r.translation.1 > 0.1).count();
        let overlap = crowd.overlap();
        touching += usize::from(overlap > -0.003);
        // Someone put down in the press overlaps others until the separation has made room, as
        // after a sequential batch; nobody else ever does.
        if tick < 44 || (tick % 45 >= 32 && tick % 45 != 44) {
            assert!(
                overlap <= 0.0,
                "tick {tick}: characters overlap by {overlap}"
            );
        }
        // A step's edge or a slope may hold a character that was separated or snapped onto it
        // by millimetres until its next move pushes it out, again as after a sequential batch.
        let embedded = embedded(&crowd);
        assert!(
            embedded < 0.01,
            "tick {tick}: {embedded} inside the scenery"
        );
    }
    assert!(pushed > 1000, "{pushed} pushes");
    assert!(stepped > 10, "{stepped} steps");
    assert!(touching > 200, "{touching} ticks with characters in touch");
}

/// Where nobody meets, a parallel batch is a sequential one.
#[test]
fn characters_that_meet_no_one_move_as_in_a_sequential_batch() {
    let (mut a, mut b) = (corridor(), corridor());
    let ids: Vec<_> = (0..40)
        .map(|k| {
            let at = V(k as f32 * 2.0 - 40.0, REST, 3.0);
            (person(&mut a, k, at), person(&mut b, k, at)).0
        })
        .collect();
    let (mut out, mut expected) = (Vec::new(), Vec::new());
    for tick in 0..120 {
        let moves: Vec<_> = ids
            .iter()
            .enumerate()
            .map(|(k, &id)| {
                go(
                    id,
                    V(0.03, -0.01, if (tick + k) % 60 < 30 { 0.1 } else { -0.1 }),
                )
            })
            .collect();
        a.move_characters_parallel(&moves, &mut out).unwrap();
        b.move_characters(&moves, &mut expected).unwrap();
        assert_eq!(out, expected, "tick {tick}");
    }
}

const REST: f32 = 0.5 + 0.3 + 0.0025;

fn go(body: BodyId, desired: V) -> CharacterMove {
    CharacterMove {
        body,
        desired,
        exclude: None,
        autostep: None,
    }
}

/// A floor with a corridor along x too narrow for two to pass.
fn corridor() -> World {
    let mut world = World::new(Config::default()).unwrap();
    for (key, half, at) in [
        (1, V(100.0, 0.5, 100.0), V(0.0, -0.5, 0.0)),
        (2, V(100.0, 2.0, 0.5), V(0.0, 2.0, 0.9)),
        (3, V(100.0, 2.0, 0.5), V(0.0, 2.0, -0.9)),
    ] {
        world
            .add_body(Body::keyed(key, Shape::Box(half), at, 0.0))
            .unwrap();
    }
    world
}

fn person(world: &mut World, k: u64, at: V) -> BodyId {
    let mut body = Body::keyed(100 + k, Shape::capsule(0.5, 0.3), at, 1.0);
    body.external = true;
    let id = world.add_body(body).unwrap();
    let settings = CharacterSettings {
        max_push: (!k.is_multiple_of(3)).then_some(0.05),
        ..world.character_settings()
    };
    world.add_character(id, settings).unwrap();
    id
}

/// Two columns walk at each other so fast that whole columns could trade places in one batch.
#[test]
fn characters_walking_at_each_other_never_trade_places() {
    for stride in [0.05, 0.9, 4.0] {
        for interleaved in [false, true] {
            let mut world = corridor();
            let n = 8u64;
            // Along the corridor from left to right, keyed in line or alternating.
            let line: Vec<_> = (0..2 * n)
                .map(|k| {
                    let key = if interleaved { (k * 7) % (2 * n) } else { k };
                    let x = k as f32 * 0.9 - 7.0 + if k < n { -1.0 } else { 1.0 };
                    person(&mut world, key, V(x, REST, 0.0))
                })
                .collect();
            let mut out: Vec<CharacterMoveResult> = Vec::new();
            for tick in 0..80 {
                // Half way through they turn and walk apart, then at each other again.
                let sign = if (30..40).contains(&tick) { -1.0 } else { 1.0 };
                let moves: Vec<_> = line
                    .iter()
                    .enumerate()
                    .map(|(k, &id)| {
                        let side = if (k as u64) < n { sign } else { -sign };
                        go(id, V(side * stride, -0.01, 0.0))
                    })
                    .collect();
                world.move_characters_parallel(&moves, &mut out).unwrap();
                for pair in line.windows(2) {
                    let [a, b] = [pair[0], pair[1]].map(|id| world.body(id).unwrap().position);
                    // The corridor leaves 10 cm of play to each side.
                    let (along, aside) = (b.0 - a.0, b.2 - a.2);
                    let gap = (along * along + aside * aside).sqrt() - 0.6;
                    assert!(
                        along > 0.0 && gap > 0.0,
                        "stride {stride}, tick {tick}: {a:?} and {b:?}"
                    );
                }
            }
        }
    }
}

/// Overlap a crowd starts with only shrinks, even with nobody asking to move away.
#[test]
fn a_crowd_packed_into_each_other_comes_apart_and_stays_so() {
    let mut world = World::new(Config::default()).unwrap();
    world
        .add_body(Body::keyed(1, Shape::HalfSpace, V::ZERO, 0.0))
        .unwrap();
    let ids: Vec<_> = (0..100)
        .map(|k| {
            let at = V((k % 10) as f32 * 0.45, REST, (k / 10) as f32 * 0.45);
            person(&mut world, k, at)
        })
        .collect();
    let centre = V(2.0, 0.0, 2.0);
    let mut out = Vec::new();
    let mut last = f32::INFINITY;
    for tick in 0..600 {
        let moves: Vec<_> = ids
            .iter()
            .map(|&id| {
                let p = world.body(id).unwrap().position;
                let to = V(centre.0 - p.0, 0.0, centre.2 - p.2);
                go(id, to * 0.02)
            })
            .collect();
        world.move_characters_parallel(&moves, &mut out).unwrap();
        let at: Vec<V> = ids
            .iter()
            .map(|&id| world.body(id).unwrap().position)
            .collect();
        let mut total = 0.0;
        for a in 0..at.len() {
            for b in a + 1..at.len() {
                let d = at[a] - at[b];
                total += (0.6 - (d.0 * d.0 + d.2 * d.2).sqrt()).max(0.0);
            }
        }
        if tick % 100 == 99 {
            assert!(total <= last, "tick {tick}: {total} after {last}");
            last = total;
        }
        if tick > 300 {
            assert_eq!(total, 0.0, "tick {tick}");
        }
    }
}
