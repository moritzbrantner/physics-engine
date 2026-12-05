//! MMORPG's Delving Heights crease (mmorpg#1580): a capsule falling down a terrain whose two
//! faces at 45.14° and 45.09° meet in a crease with a contact normal at 44.6°, next to a
//! walkable face at 44.5°. The crease is no ground (#603's rule on terrain), so the fall slips
//! past it and lands on the walkable face's edge, where the support test finds the walkable
//! contact a straight-down cast's steep face hid. Units are MMORPG's centimetres.
use crate::{Obs, Scenario, Trace};

/// Rows of 400 cm cells from z = -133 200, columns from x = 69 600.
const HEIGHTS: [f32; 64] = [
    31060., 30739., 30409., 30099., 29742., 29382., 29032., 28688., //
    30805., 30490., 30196., 29858., 29506., 29152., 28808., 28430., //
    30567., 30286., 29969., 29636., 29288., 28938., 28561., 28229., //
    30340., 30065., 29754., 29427., 29082., 28703., 28366., 28038., //
    30134., 29844., 29543., 29222., 28883., 28510., 28178., 27856., //
    29890., 29612., 29322., 29010., 28654., 28318., 27993., 27675., //
    29626., 29365., 29088., 28767., 28448., 28122., 27806., 27496., //
    29349., 29106., 28847., 28544., 28240., 27928., 27623., 27320.,
];
/// Where MMORPG's dropped body starts its last fall down the steep faces.
const START: [f32; 3] = [71_010.46, 29_345.133, -131_993.75];
/// The crease it used to hang on, after the sixth fall.
const CREASE_Y: f32 = 29_337.115;
const TICKS: u32 = 60;

/// A fall a quarter unit per tick faster each tick, from 2.5 units per tick, until grounded.
fn fall(tick: u32) -> [f32; 3] {
    [0., -2.5 - 0.25 * tick as f32, 0.]
}

pub fn scenario() -> Scenario {
    Scenario {
        name: "terrain-crease",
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

/// Positions (units) and grounded flags of a trace.
fn track(trace: &Trace) -> Result<Vec<([f32; 3], bool)>, String> {
    trace
        .0
        .chunks(2)
        .map(|pair| match pair {
            [Obs::Position(p), Obs::Grounded(g)] => Ok((p.map(|a| a * 100.), *g)),
            _ => Err(format!("unexpected observations {pair:?}")),
        })
        .collect()
}

fn check(engine: &Trace, rapier: &Trace) -> Result<(), String> {
    let (engine, rapier) = (track(engine)?, track(rapier)?);
    let mut last = START;
    let mut landed = None;
    for (tick, &(p, grounded)) in engine.iter().enumerate() {
        let moved = (0..3).map(|a| (p[a] - last[a]).powi(2)).sum::<f32>().sqrt();
        if !grounded && moved < 1.0 {
            return Err(format!("tick {tick}: hangs airborne at {p:?}"));
        }
        if grounded && landed.is_none() {
            landed = Some(tick);
        }
        if landed.is_some_and(|at| tick > at + 2) && (!grounded || moved != 0.) {
            return Err(format!("tick {tick}: not at rest after landing: {p:?}"));
        }
        last = p;
    }
    let (end, _) = engine[engine.len() - 1];
    if landed.is_none_or(|at| at <= 5) || end[1] > CREASE_Y - 100. {
        return Err(format!(
            "lands on the crease, not past it: tick {landed:?}, {end:?}"
        ));
    }
    // Rapier's slide stops on the crease, whose contact normal is walkable, and stands there
    // (its grounded test takes any contact facing up): there only the engine's own invariants
    // apply. Its trace must still be finite.
    if rapier.iter().any(|(p, _)| !p.iter().all(|a| a.is_finite())) {
        return Err("Rapier's trace is not finite".into());
    }
    Ok(())
}

#[cfg(feature = "engine")]
mod engine {
    use super::*;
    use physics_engine::{
        BodyId,
        approximate::{
            Body, BodyStorage, CharacterMove, CharacterSettings, Config, HeightfieldDesc, Shape,
            Vector as V, World,
        },
    };
    pub struct Sim {
        world: World,
        id: BodyId,
        grounded: bool,
    }
    impl Sim {
        pub fn new(storage: BodyStorage) -> Self {
            let mut world = World::new(Config {
                gravity: V::ZERO,
                length_unit: 100.,
                body_storage: storage,
                ..Config::default()
            })
            .unwrap();
            world
                .add_heightfield(
                    HeightfieldDesc {
                        origin: V(69_600., 0., -133_200.),
                        cell_size: (400., 400.),
                        columns: 8,
                        rows: 8,
                        heights: HEIGHTS.to_vec(),
                        removed_cells: None,
                        material: Default::default(),
                    },
                    Some(1),
                )
                .unwrap();
            let mut body = Body::keyed(
                401,
                Shape::capsule(60., 30.),
                V(START[0], START[1], START[2]),
                1.,
            );
            body.external = true;
            let id = world.add_body(body).unwrap();
            world
                .add_character(
                    id,
                    CharacterSettings {
                        offset: 0.25,
                        ..world.character_settings()
                    },
                )
                .unwrap();
            Self {
                world,
                id,
                grounded: false,
            }
        }
    }
    impl crate::Sim for Sim {
        fn tick(&mut self, tick: u32, trace: &mut Trace) {
            let d = if self.grounded { [0.; 3] } else { fall(tick) };
            let mut out = Vec::new();
            self.world
                .move_characters(
                    &[CharacterMove {
                        body: self.id,
                        desired: V(d[0], d[1], d[2]),
                        exclude: None,
                        autostep: None,
                    }],
                    &mut out,
                )
                .unwrap();
            self.grounded = out[0].grounded;
            let p = self.world.body(self.id).unwrap().position;
            trace
                .0
                .push(Obs::Position([p.0 / 100., p.1 / 100., p.2 / 100.]));
            trace.0.push(Obs::Grounded(self.grounded));
        }
    }
}

#[cfg(feature = "rapier")]
mod rapier {
    use super::*;
    use crate::kcc::rapier::{Characters, mirror_controller, v};
    use rapier3d::prelude::*;
    pub struct Sim {
        characters: Characters,
        grounded: bool,
    }
    impl Sim {
        pub fn new(rebuild: bool) -> Self {
            let data = (0..64).map(|k| HEIGHTS[(k % 8) * 8 + k / 8]).collect();
            let field = HeightField::new(Array2::new(8, 8, data), Vector::new(2800., 1., 2800.));
            let terrain = ColliderBuilder::new(SharedShape::new(field))
                .translation(Vector::new(71_000., 0., -131_800.));
            Self {
                characters: Characters::new(
                    vec![terrain],
                    [START],
                    Capsule::new_y(60., 30.),
                    mirror_controller(0.25, Some(5.), None),
                    rebuild,
                ),
                grounded: false,
            }
        }
    }
    impl crate::Sim for Sim {
        fn tick(&mut self, tick: u32, trace: &mut Trace) {
            self.characters.start_tick();
            let d = if self.grounded { [0.; 3] } else { fall(tick) };
            let movement = self.characters.move_shape(0, v(d));
            self.grounded = movement.grounded;
            let p = self.characters.end(0, &movement);
            self.characters.commit(0, p);
            trace
                .0
                .push(Obs::Position([p.x / 100., p.y / 100., p.z / 100.]));
            trace.0.push(Obs::Grounded(self.grounded));
        }
    }
}
