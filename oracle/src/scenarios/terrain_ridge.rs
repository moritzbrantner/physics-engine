//! Worldgen's walk up a ridge (#629): a capsule walking north over plain heightfield terrain
//! (worldgen seed 1, chunk (-1, -2), 2 m cells, in the near field of worldgen's Rapier parity
//! probe) crosses a concave fold at z = -120, then walks exactly along a convex ridge on the
//! lattice line x = -82, whose faces fall away east and west.
//!
//! The ridge is an unstable balance: a capsule a hair west of its crest slides down the west
//! face, a hair east down the east face. Worldgen's probe compares the engine's heightfield
//! with a Rapier trimesh of the same triangles, which takes the fold about 2 mm differently
//! from Rapier's own heightfield. That puts its walker 2 mm east of the engine's at the ridge,
//! on the other side of the balance, and the two slide down opposite faces, 5.8 cm apart
//! 20 ticks later (the probe's tolerance is 5 cm). Against Rapier's heightfield the engine walks
//! the whole line within a few millimetres, and started from the same pose on either side of
//! the balance it takes the face Rapier takes. The split is the ridge amplifying the trimesh's
//! millimetres, not a heightfield or ridge defect.
//!
//! Lanes, each in its own world: the walk with Rapier on a heightfield, the same walk with
//! Rapier on a trimesh (worldgen's colliders), and, with Rapier on a heightfield, walks from the
//! engine's and the trimesh walker's poses at the ridge (tick 135 of the walk). Each walker
//! falls under worldgen's gravity while airborne and asks for its 3 cm ground stick while
//! grounded, at 4 m/s north. Metres.
use crate::kcc::{DT, OFFSET, SNAP, positions};
use crate::{Obs, Scenario, Trace};

/// Rows of 2 m cells from z = -126, columns from x = -88.
const HEIGHTS: [f32; 84] = [
    2.4278553, 1.9985219, 1.5691886, 1.1398554, 1.2812248, 1.7105582, 2.1398916, //
    3.018198, 3.6836567, 3.2180607, 2.7500458, 2.3207126, 1.8913792, 1.4620458, //
    2.9284172, 3.6994977, 3.5926118, 3.1353087, 2.9852152, 3.124773, 3.316846, //
    2.904375, 3.679412, 3.9651704, 3.2984095, 2.9423935, 3.0400245, 3.2687058, //
    2.9206152, 3.6686287, 4.4921885, 3.7543645, 3.3060648, 3.2496912, 3.3478482, //
    3.196958, 3.8814545, 4.669166, 4.4616985, 4.0065084, 3.8142555, 3.7634273, //
    4.0342574, 4.565773, 5.0257816, 5.33914, 5.1483545, 4.9225006, 4.7567053, //
    4.9202557, 5.38538, 5.5055103, 5.1881866, 4.8887157, 4.7577014, 4.6647105, //
    5.1907883, 5.6932716, 5.6904597, 5.1624103, 4.6440372, 4.3925085, 4.2658157, //
    5.238441, 5.7325883, 5.7084475, 5.2380824, 4.7381005, 4.373658, 4.1443295, //
    5.205293, 5.730301, 5.761875, 5.3370833, 4.8668933, 4.491767, 4.179326, //
    5.256477, 5.76842, 5.8588796, 5.5324836, 5.126468, 4.7931123, 4.4158907,
];
const COLUMNS: usize = 7;
const ROWS: usize = 12;
const ORIGIN: [f32; 3] = [-88., 0., -126.];
const CELL: f32 = 2.;
/// Worldgen's player capsule.
const HALF: f32 = 0.55;
const RADIUS: f32 = 0.35;
/// Worldgen's probe walker: gravity while airborne, terminal speed, ground stick, walk speed.
const GRAVITY: f32 = -24.;
const TERMINAL: f32 = -40.;
const STICK: f32 = 0.03;
const SPEED: f32 = 4.;
/// Worldgen's probe start.
const START: [f32; 3] = [-83.272415, 4.055266, -123.96014];
/// The lanes: start, whether the walker starts grounded, and whether Rapier's terrain is a
/// trimesh instead of a heightfield.
const LANES: [([f32; 3], bool, bool); 4] = [
    (START, false, false),
    (START, false, true),
    // Tick 135 of the walk: the engine's pose, west of the balance, and the trimesh walker's,
    // east of it.
    ([-82.00636, 5.3324475, -116.15697], true, false),
    ([-82.008224, 5.332156, -116.159], true, false),
];
const TICKS: u32 = 170;
/// The walk reaches the ridge's crest at tick 137.
const RIDGE_TICK: usize = 137;
/// The walks, every axis: on the heightfield all along (measured 2.4 mm), on the trimesh until
/// the ridge (measured 3.2 mm; 24.6 cm apart at the end).
const WALK: f32 = 0.005;
/// The side lanes against Rapier from the same pose, still near the balance as they leave it
/// (measured 2.0 cm).
const SIDE: f32 = 0.025;
/// When the side lanes have left the ridge.
const LEFT: usize = 40;

/// A walker's desired translation each tick, from whether its last move ended grounded.
#[derive(Clone, Copy)]
struct Walker {
    vertical_speed: f32,
    grounded: bool,
}

impl Walker {
    fn new(grounded: bool) -> Self {
        Self {
            vertical_speed: 0.,
            grounded,
        }
    }

    fn desired(&mut self) -> [f32; 3] {
        let dy = if self.grounded {
            self.vertical_speed = 0.;
            -STICK
        } else {
            self.vertical_speed = (self.vertical_speed + GRAVITY * DT).max(TERMINAL);
            self.vertical_speed * DT
        };
        [0., dy, SPEED * DT]
    }
}

pub fn scenario() -> Scenario {
    Scenario {
        name: "terrain-ridge",
        capabilities: "C4 C17",
        ticks: TICKS,
        #[cfg(feature = "engine")]
        engine: |storage| Box::new(engine::Sim::new(storage)),
        #[cfg(feature = "rapier")]
        rapier: || Box::new(rapier::Sim::new(true)),
        #[cfg(feature = "rapier")]
        rapier_raw: Some(|| Box::new(rapier::Sim::new(false))),
        #[cfg(feature = "rapier")]
        bare_gated: true,
        check,
    }
}

fn check(engine: &Trace, rapier: &Trace) -> Result<(), String> {
    let (e, r) = (
        positions(engine, TICKS, LANES.len())?,
        positions(rapier, TICKS, LANES.len())?,
    );
    for tick in 0..TICKS as usize {
        for lane in 0..LANES.len() {
            let (pe, pr) = (e.position(tick, lane), r.position(tick, lane));
            if !pe.iter().chain(&pr).all(|a| a.is_finite()) {
                return Err(format!("tick {tick} lane {lane}: {pe:?} vs Rapier {pr:?}"));
            }
            let d = [0, 1, 2].map(|a| (pe[a] - pr[a]).abs());
            let fail = match lane {
                0 => d.iter().any(|&d| d > WALK),
                1 => tick < RIDGE_TICK && d.iter().any(|&d| d > WALK),
                _ => d.iter().any(|&d| d > SIDE),
            };
            if fail {
                return Err(format!(
                    "tick {tick} lane {lane}: engine {pe:?} vs Rapier {pr:?}"
                ));
            }
        }
    }
    // The side lanes leave the ridge down opposite faces on both engines: 40 ticks on, each
    // is over 10 cm to its side of the crest (the terrain turns them back east later).
    let crest = LANES[2].0[0];
    for (lane, west) in [(2, true), (3, false)] {
        for (side, p) in [
            ("engine", e.position(LEFT, lane)),
            ("Rapier", r.position(LEFT, lane)),
        ] {
            let off = if west { crest - p[0] } else { p[0] - crest };
            if off < 0.1 {
                return Err(format!(
                    "lane {lane}: {side} at {p:?} at tick {LEFT}, expected {} of the ridge",
                    if west { "west" } else { "east" }
                ));
            }
        }
    }
    Ok(())
}

#[cfg(feature = "engine")]
mod engine {
    use super::*;
    use crate::kcc::engine::{Characters, capsules, v, world};
    use physics_engine::approximate::{BodyStorage, CharacterSettings, HeightfieldDesc, Shape};

    pub struct Sim {
        lanes: Vec<(Characters, Walker)>,
    }

    impl Sim {
        pub fn new(storage: BodyStorage) -> Self {
            let lanes = LANES
                .iter()
                .map(|&(start, grounded, _)| {
                    let mut world = world(storage, []);
                    world
                        .add_heightfield(
                            HeightfieldDesc {
                                origin: v(ORIGIN),
                                cell_size: (CELL, CELL),
                                columns: COLUMNS,
                                rows: ROWS,
                                heights: HEIGHTS.to_vec(),
                                removed_cells: None,
                                material: Default::default(),
                            },
                            Some(1),
                        )
                        .unwrap();
                    let settings = CharacterSettings {
                        offset: OFFSET,
                        snap_to_ground: Some(SNAP),
                        ..world.character_settings()
                    };
                    let characters = Characters::new(
                        world,
                        capsules(401, Shape::capsule(HALF, RADIUS), [start]),
                        settings,
                    );
                    (characters, Walker::new(grounded))
                })
                .collect();
            Self { lanes }
        }
    }

    impl crate::Sim for Sim {
        fn tick(&mut self, _tick: u32, trace: &mut Trace) {
            for (characters, walker) in &mut self.lanes {
                let d = walker.desired();
                characters.move_all(|_| v(d));
                walker.grounded = characters.results[0].grounded;
                trace
                    .0
                    .push(Obs::Position(characters.position(characters.ids[0])));
            }
        }
    }
}

#[cfg(feature = "rapier")]
mod rapier {
    use super::*;
    use crate::kcc::rapier::{Characters, mirror_controller, v};
    use rapier3d::prelude::*;

    pub struct Sim {
        lanes: Vec<(Characters, Walker)>,
    }

    /// The terrain as a heightfield, column-major: rows along z, columns along x.
    fn heightfield() -> ColliderBuilder {
        let data = (0..ROWS * COLUMNS)
            .map(|k| HEIGHTS[(k % ROWS) * COLUMNS + k / ROWS])
            .collect();
        let extent = [(COLUMNS - 1) as f32 * CELL, (ROWS - 1) as f32 * CELL];
        let field = HeightField::new(
            Array2::new(ROWS, COLUMNS, data),
            Vector::new(extent[0], 1., extent[1]),
        );
        ColliderBuilder::new(SharedShape::new(field)).translation(v([
            ORIGIN[0] + extent[0] / 2.,
            ORIGIN[1],
            ORIGIN[2] + extent[1] / 2.,
        ]))
    }

    /// The same triangles as a trimesh, as worldgen gives Rapier its chunks: each cell
    /// `(a, b; c, d)` (x along, z down) split along `b`–`c` into `(a, c, b)` and `(b, c, d)`.
    fn trimesh() -> ColliderBuilder {
        let vertices = (0..ROWS * COLUMNS)
            .map(|k| {
                let (row, column) = (k / COLUMNS, k % COLUMNS);
                Vector::new(
                    ORIGIN[0] + column as f32 * CELL,
                    HEIGHTS[k],
                    ORIGIN[2] + row as f32 * CELL,
                )
            })
            .collect();
        let columns = COLUMNS as u32;
        let triangles = (0..ROWS as u32 - 1)
            .flat_map(|row| (0..columns - 1).map(move |column| row * columns + column))
            .flat_map(|a| {
                let (b, c) = (a + 1, a + columns);
                [[a, c, b], [b, c, c + 1]]
            })
            .collect();
        ColliderBuilder::trimesh(vertices, triangles).expect("terrain trimesh")
    }

    impl Sim {
        pub fn new(rebuild: bool) -> Self {
            let lanes = LANES
                .iter()
                .map(|&(start, grounded, mesh)| {
                    let characters = Characters::new(
                        vec![if mesh { trimesh() } else { heightfield() }],
                        [start],
                        Capsule::new_y(HALF, RADIUS),
                        mirror_controller(OFFSET, Some(SNAP), None),
                        rebuild,
                    );
                    (characters, Walker::new(grounded))
                })
                .collect();
            Self { lanes }
        }
    }

    impl crate::Sim for Sim {
        fn tick(&mut self, _tick: u32, trace: &mut Trace) {
            for (characters, walker) in &mut self.lanes {
                let d = walker.desired();
                characters.move_all(|_| v(d));
                walker.grounded = characters.movements[0].grounded;
                trace.0.push(Obs::Position(characters.position(0)));
            }
        }
    }
}
