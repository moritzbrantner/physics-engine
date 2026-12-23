//! No character ends a move inside static scenery (#650): after every move of a batch, sequential
//! or parallel, each one is clear of every step edge, corner and terrain crease around it.
use physics_engine::{
    BodyId,
    approximate::{
        Autostep, Body, CharacterMove, CharacterMoveResult, CharacterSettings, Config,
        HeightfieldDesc, Material, Quaternion, QueryFilter, QueryPose, Shape, Vector as V, World,
    },
};

const HALF: f32 = 0.58;
const RADIUS: f32 = 0.32;
/// Rounding of the poses and of the contact kernels, a fifth of the character's offset.
const ROUNDING: f32 = 5e-4;

struct Random(u64);
impl Random {
    /// A number in `low..high`.
    fn within(&mut self, low: f32, high: f32) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        low + (high - low) * ((self.0 >> 40) as f32 / (1u64 << 24) as f32)
    }
}

/// The deepest the capsule at `at` is inside static scenery, and the body it is in.
fn inside(world: &World, at: V) -> Option<(f32, V, Option<u64>)> {
    let mut hits = Vec::new();
    let pose = QueryPose::new(Shape::capsule(HALF, RADIUS), at);
    world
        .overlap_shape(pose, QueryFilter::default(), &mut hits)
        .unwrap();
    hits.iter()
        .filter_map(|hit| {
            let body = world.body(hit.body).unwrap();
            (body.mass == 0.0).then_some((-hit.separation, hit.normal, body.key))
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
}

fn block(world: &mut World, key: u64, half: V, at: V, about: V, angle: f32) {
    let mut body = Body::keyed(key, Shape::Box(half), at, 0.0);
    let (s, c) = (angle * 0.5).sin_cos();
    body.orientation = Quaternion(about.0 * s, about.1 * s, about.2 * s, c);
    world.add_body(body).unwrap();
}

fn floor(world: &mut World) {
    world
        .add_body(Body::keyed(1, Shape::HalfSpace, V::ZERO, 0.0))
        .unwrap();
}

/// Steps of every height a character can walk off, some too high to climb.
fn steps(world: &mut World, random: &mut Random) {
    floor(world);
    for key in 10..26 {
        let half = V(
            random.within(0.3, 1.2),
            random.within(0.05, 0.35),
            random.within(0.3, 1.2),
        );
        let at = V(random.within(-4.0, 4.0), half.1, random.within(-4.0, 4.0));
        block(world, key, half, at, V::Y, random.within(0.0, 3.0));
    }
}

/// Ramps from gentle to too steep, running into walls and into each other.
fn corners(world: &mut World, random: &mut Random) {
    floor(world);
    for key in 10..18 {
        let (x, z) = (random.within(-4.0, 4.0), random.within(-4.0, 4.0));
        let about = if key % 2 == 0 { V::X } else { V::Z };
        let half = V(1.6, 0.2, 1.6);
        block(
            world,
            key,
            half,
            V(x, 0.3, z),
            about,
            random.within(-1.2, 1.2),
        );
        let half = V(0.2, 2.0, 1.5);
        let at = V(x + random.within(-1.5, 1.5), 2.0, z);
        block(world, key + 20, half, at, V::Y, random.within(0.0, 3.0));
    }
}

/// Terrain with creases and faces on both sides of the slope limit.
fn creases(world: &mut World, random: &mut Random) {
    let n = 13usize;
    world
        .add_heightfield(
            HeightfieldDesc {
                origin: V(-6.0, 0.0, -6.0),
                cell_size: (1.0, 1.0),
                columns: n,
                rows: n,
                heights: (0..n * n).map(|_| random.within(0.0, 0.9)).collect(),
                removed_cells: None,
                material: Material::default(),
            },
            Some(1),
        )
        .unwrap();
}

type Run = fn(
    &mut World,
    &[CharacterMove],
    &mut Vec<CharacterMoveResult>,
) -> Result<(), physics_engine::approximate::Error>;

/// Walks a dozen characters about `scene` and checks each after every batch.
fn walk(what: &str, scene: fn(&mut World, &mut Random), crowded: bool) {
    let modes: [(&str, Run); 2] = [
        ("sequential", World::move_characters),
        ("parallel", World::move_characters_parallel),
    ];
    let (mut failures, mut moves_made) = (Vec::new(), 0);
    for (mode, run) in modes {
        for seed in 1..=60u64 {
            let mut random = Random(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
            let mut world = World::new(Config {
                gravity: V::ZERO,
                ..Config::default()
            })
            .unwrap();
            scene(&mut world, &mut random);
            let snap = [0.05, 0.2, 0.45][seed as usize % 3];
            let span = if crowded { 1.8 } else { 4.5 };
            let mut ids: Vec<BodyId> = Vec::new();
            while ids.len() < 12 {
                let at = V(
                    random.within(-span, span),
                    random.within(1.0, 4.5),
                    random.within(-span, span),
                );
                let apart = ids.iter().all(|&id| {
                    let d = world.body(id).unwrap().position - at;
                    (d.0 * d.0 + d.2 * d.2).sqrt() > 2.0 * RADIUS + 0.01
                });
                if !apart || inside(&world, at).is_some() {
                    continue;
                }
                let key = 1000 + ids.len() as u64;
                let mut body = Body::keyed(key, Shape::capsule(HALF, RADIUS), at, 1.0);
                body.external = true;
                let id = world.add_body(body).unwrap();
                let settings = CharacterSettings {
                    max_slope: 0.87,
                    snap_to_ground: Some(snap),
                    max_push: crowded.then_some(0.04),
                    ..world.character_settings()
                };
                world.add_character(id, settings).unwrap();
                ids.push(id);
            }
            let mut fall = [0.0f32; 12];
            let mut heading = [0.0f32; 12];
            let mut out = Vec::new();
            for tick in 0..150 {
                let mut moves = Vec::new();
                for (k, &body) in ids.iter().enumerate() {
                    if tick % 25 == 0 {
                        heading[k] = random.within(0.0, 6.3);
                    }
                    let p = world.body(body).unwrap().position;
                    if p.0.abs().max(p.2.abs()) > 5.0 {
                        heading[k] = (-p.2).atan2(-p.0);
                    }
                    let pace = 0.03 + 0.01 * (k % 6) as f32;
                    fall[k] -= 9.81 / 3600.0;
                    moves.push(CharacterMove {
                        body,
                        desired: V(heading[k].cos() * pace, fall[k], heading[k].sin() * pace),
                        exclude: None,
                        autostep: (k % 3 != 0).then_some(Autostep {
                            max_height: 0.45,
                            min_width: 0.2,
                        }),
                    });
                }
                let before: Vec<V> = ids
                    .iter()
                    .map(|&id| world.body(id).unwrap().position)
                    .collect();
                run(&mut world, &moves, &mut out).unwrap();
                for (k, result) in out.iter().enumerate() {
                    moves_made += 1;
                    if result.grounded {
                        fall[k] = 0.0;
                    }
                    let at = world.body(result.body).unwrap().position;
                    if let Some((depth, normal, key)) = inside(&world, at)
                        && depth > ROUNDING
                    {
                        failures.push((depth, format!(
                            "{mode}, seed {seed}, tick {tick}, {k}: {depth} inside {key:?} ({normal:?}), snap {snap}, from {:?} by {:?} to {at:?}: {result:?}",
                            before[k], moves[k].desired
                        )));
                    }
                }
            }
        }
    }
    failures.sort_by(|a, b| b.0.total_cmp(&a.0));
    assert!(
        failures.is_empty(),
        "{what}: {} of {moves_made} moves end inside the scenery\n{}",
        failures.len(),
        failures
            .iter()
            .take(6)
            .map(|f| &f.1[..])
            .collect::<Vec<_>>()
            .join("\n")
    );
}

#[test]
fn walking_over_steps_ends_clear() {
    walk("steps", steps, false);
}

#[test]
fn walking_into_slope_and_wall_corners_ends_clear() {
    walk("corners", corners, false);
}

#[test]
fn walking_over_terrain_creases_ends_clear() {
    walk("creases", creases, false);
}

#[test]
fn a_crowd_pushing_over_steps_ends_clear() {
    walk("steps, crowded", steps, true);
}

#[test]
fn a_crowd_pushing_over_terrain_creases_ends_clear() {
    walk("creases, crowded", creases, true);
}

#[test]
fn a_crowd_pushing_into_corners_ends_clear() {
    walk("corners, crowded", corners, true);
}
