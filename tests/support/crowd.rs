//! A crowd that `World::move_characters_parallel` must keep apart and move the same way whatever
//! the thread count, the order of the moves and the target: two armies crossing through each
//! other over hilly terrain, steps and a wall with a gate, pushing, with one of them put down in
//! the press now and then. Shared by `tests/character_parallel.rs` (native) and
//! `examples/cross_target_hash.rs` (wasm32); it uses no platform math.
#![allow(dead_code)]

use physics_engine::{
    BodyId,
    approximate::{
        Autostep, Body, CharacterMove, CharacterMoveResult, CharacterSettings, Config,
        HeightfieldDesc, Material, Shape, Vector as V, World,
    },
};

pub const TICKS: u32 = 360;
/// Every position of every tick, the same natively, with and without `parallel`, and on wasm32.
pub const PINNED: u64 = 0x5807_a773_9d6b_d8d3;

pub const COUNT: usize = 160;
pub const HALF: f32 = 0.58;
/// Each character's radius: every seventh is wide, as a rider is.
pub fn radius(k: usize) -> f32 {
    if k % 7 == 3 { 0.5 } else { 0.32 }
}

pub fn height(x: f32, z: f32) -> f32 {
    // Ramps along x and z, up to about 40 degrees, flat between.
    let tent = |t: f32, period: f32| {
        let t = (t / period - (t / period).floor()) * 2.0 - 1.0;
        (1.0 - t.abs() * 2.0).max(0.0)
    };
    1.2 * tent(x, 14.0) + 0.8 * tent(z + 3.0, 9.0)
}

pub struct Crowd {
    pub world: World,
    pub ids: Vec<BodyId>,
    /// The step before the gate, 0.3 m high where the ground is level.
    pub step: BodyId,
    pub out: Vec<CharacterMoveResult>,
    fall: Vec<f32>,
    moves: Vec<CharacterMove>,
}

impl Crowd {
    /// The crowd, its bodies added in the order `(k * stride) % COUNT`: they are keyed, so the
    /// order does not matter.
    pub fn new(stride: usize) -> Self {
        let mut world = World::new(Config {
            gravity: V::ZERO,
            ..Config::default()
        })
        .unwrap();
        let n = 65usize;
        world
            .add_heightfield(
                HeightfieldDesc {
                    origin: V(-32.0, 0.0, -32.0),
                    cell_size: (1.0, 1.0),
                    columns: n,
                    rows: n,
                    heights: (0..n * n)
                        .map(|i| height((i % n) as f32 - 32.0, (i / n) as f32 - 32.0))
                        .collect(),
                    removed_cells: None,
                    material: Material::default(),
                },
                Some(1),
            )
            .unwrap();
        // A wall across the field with a gate 3 m wide, and steps before it.
        let blocks = [
            (V(0.4, 4.0, 12.0), V(0.0, 2.0, -13.5)),
            (V(0.4, 4.0, 12.0), V(0.0, 2.0, 13.5)),
            (V(0.6, 0.2, 3.0), V(-2.2, 0.1, 0.0)),
            (V(0.4, 0.4, 3.0), V(-3.0, 0.1, 6.0)),
            (V(0.5, 3.0, 0.5), V(5.0, 2.0, 1.0)),
        ];
        let blocks: Vec<BodyId> = blocks
            .into_iter()
            .enumerate()
            .map(|(k, (half, at))| {
                world
                    .add_body(Body::keyed(10 + k as u64, Shape::Box(half), at, 0.0))
                    .unwrap()
            })
            .collect();
        let mut ids = vec![BodyId::NONE; COUNT];
        for k in (0..COUNT).map(|k| (k * stride) % COUNT) {
            let mut body = Body::keyed(1000 + k as u64, capsule(k), start(k), 1.0);
            body.external = true;
            ids[k] = world.add_body(body).unwrap();
            let settings = CharacterSettings {
                max_slope: 0.87,
                snap_to_ground: Some(0.05),
                // Most push and give way; a few stand their ground.
                max_push: (k % 5 != 4).then_some(0.04),
                ..world.character_settings()
            };
            world.add_character(ids[k], settings).unwrap();
        }
        Self {
            world,
            ids,
            step: blocks[2],
            out: Vec::new(),
            fall: vec![0.0; COUNT],
            moves: Vec::new(),
        }
    }

    pub fn position(&self, k: usize) -> V {
        self.world.body(self.ids[k]).unwrap().position
    }

    /// One tick at 60 Hz by `run`, given the moves in the order `(k * stride) % COUNT`.
    pub fn tick(
        &mut self,
        tick: u32,
        stride: usize,
        run: impl FnOnce(&mut World, &[CharacterMove], &mut Vec<CharacterMoveResult>),
    ) {
        if tick % 45 == 44 {
            // Put down in the middle of the press, on top of whoever stands there.
            let k = (tick as usize * 7) % COUNT;
            let at = self.position((k + 40) % COUNT) + V(0.2, 0.0, 0.1);
            self.world.set_kinematic_position(self.ids[k], at).unwrap();
        }
        self.moves.clear();
        for k in (0..COUNT).map(|k| (k * stride) % COUNT) {
            let at = self.position(k);
            // Through the gate to the other side, and back for the second half.
            let side = if k.is_multiple_of(2) == (tick < TICKS / 2) {
                1.0
            } else {
                -1.0
            };
            let through = if at.0 * side < -0.8 {
                V(0.0, 0.0, (k % 5) as f32 * 0.5 - 1.0)
            } else {
                V(14.0 * side, 0.0, (k % 11) as f32 - 5.0)
            };
            let to = V(through.0 - at.0, 0.0, through.2 - at.2);
            let far = (to.0 * to.0 + to.2 * to.2).sqrt();
            let pace = (0.05 + 0.004 * (k % 6) as f32).min(far);
            let walk = to * (pace / far.max(1e-3));
            self.fall[k] -= 9.81 / 60.0;
            self.moves.push(CharacterMove {
                body: self.ids[k],
                desired: V(walk.0, self.fall[k] / 60.0, walk.2),
                exclude: None,
                autostep: Some(Autostep {
                    max_height: 0.45,
                    min_width: 0.2,
                }),
            });
        }
        run(&mut self.world, &self.moves, &mut self.out);
        for (n, result) in self.out.iter().enumerate() {
            let k = (n * stride) % COUNT;
            assert_eq!(result.body, self.ids[k]);
            if result.grounded {
                self.fall[k] = 0.0;
            }
        }
    }

    /// How many characters stand on the step where it is at least 0.2 m above the ground: most
    /// of them stepped up onto it, the others were put down there or came up a ramp.
    pub fn on_the_step(&self) -> usize {
        (0..COUNT)
            .filter(|&k| {
                let at = self.position(k);
                self.out
                    .iter()
                    .any(|r| r.body == self.ids[k] && r.support == Some(self.step))
                    && at.1 - HALF - radius(k) - height(at.0, at.2) > 0.2
            })
            .count()
    }

    /// The deepest two characters overlap (negative: the least gap between them).
    pub fn overlap(&self) -> f32 {
        let at: Vec<V> = (0..COUNT).map(|k| self.position(k)).collect();
        let mut deepest = f32::NEG_INFINITY;
        for a in 0..COUNT {
            for b in a + 1..COUNT {
                let d = at[a] - at[b];
                let rise = (d.1.abs() - 2.0 * HALF).max(0.0);
                let gap = (d.0 * d.0 + rise * rise + d.2 * d.2).sqrt();
                deepest = deepest.max(radius(a) + radius(b) - gap);
            }
        }
        deepest
    }
}

pub fn capsule(k: usize) -> Shape {
    Shape::capsule(HALF, radius(k))
}

/// Two blocks of ten ranks, one on each side of the wall.
fn start(k: usize) -> V {
    let side = if k.is_multiple_of(2) { -1.0 } else { 1.0 };
    let (rank, file) = (k / 2 / 8, k / 2 % 8);
    let (x, z) = (
        side * (4.0 + 1.05 * rank as f32) - 0.3,
        file as f32 * 1.05 - 3.7,
    );
    V(x, 2.0 + HALF + 0.6, z)
}

/// FNV-1a over the bits of `values`.
pub fn hash(hash: &mut u64, values: impl IntoIterator<Item = V>) {
    for v in values {
        for x in [v.0, v.1, v.2] {
            for byte in x.to_bits().to_le_bytes() {
                *hash = (*hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
            }
        }
    }
}

/// Runs the crowd on `move_characters_parallel` and returns the hash of all its positions.
pub fn run(added: usize, given: usize) -> u64 {
    let mut crowd = Crowd::new(added);
    let mut state = 0xcbf2_9ce4_8422_2325;
    for tick in 0..TICKS {
        crowd.tick(tick, given, |world, moves, out| {
            world.move_characters_parallel(moves, out).unwrap();
        });
        hash(&mut state, (0..COUNT).map(|k| crowd.position(k)));
    }
    state
}
