//! C4/C5 (mmorpg#1580): characters running at too-steep wedge faces (50°–70°) on a halfspace
//! ground jump into them. The jump rides up each face while it rises; past the apex the fall's
//! share slides the character back down at once, though the run still pushes into the face.
//! Rapier's slide drops the whole motion up the face while the push outweighs the fall, so its
//! characters hang on the face for a while (on the 50° face for good); where they come down,
//! where they rest at the foot is compared.

use crate::kcc::{DT, GRAVITY, HALF, OFFSET, RADIUS, SNAP, positions};
use crate::{Obs, Scenario, Trace};

const TICKS: u32 = 180;
const REST: f32 = HALF + RADIUS + OFFSET;
const SPEED: f32 = 4.0;
const JUMP: f32 = 5.0;
/// The tick each character jumps, running into its face.
const JUMP_TICK: u32 = 10;
const LANES: usize = 5;
/// Every wedge's foot (its +X end); wedges rise toward -X.
const FOOT_X: f32 = 10.0;
const HEIGHT: f32 = 4.0;
/// Rest positions at the foot may differ by Rapier's normal nudge.
const RAPIER_TOLERANCE: f32 = 0.02;

fn angle(lane: usize) -> f32 {
    (50.0 + 5.0 * lane as f32).to_radians()
}

/// Centre and half extents of lane `lane`'s wedge.
fn ramp(lane: usize) -> ([f32; 3], [f32; 3]) {
    let hx = HEIGHT / angle(lane).tan() / 2.0;
    let z = -10.0 + 4.0 * lane as f32;
    ([FOOT_X - hx, HEIGHT / 2.0, z], [hx, HEIGHT / 2.0, 1.0])
}

fn start(lane: usize) -> [f32; 3] {
    [FOOT_X + 1.0, REST, ramp(lane).0[2]]
}

pub fn scenario() -> Scenario {
    Scenario {
        name: "steep-jump",
        capabilities: "C4 C5",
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

/// The run and the vertical speed each tick: a jump at `JUMP_TICK`, gravity while airborne.
fn desired(vy: &mut f32, tick: u32) -> [f32; 3] {
    if tick == JUMP_TICK {
        *vy = JUMP;
    }
    *vy -= GRAVITY * DT;
    [-SPEED * DT, *vy * DT, 0.0]
}

fn check(engine: &Trace, rapier: &Trace) -> Result<(), String> {
    let (engine, rapier) = (
        positions(engine, TICKS, LANES)?,
        positions(rapier, TICKS, LANES)?,
    );
    let last = TICKS as usize - 1;
    // The apex of a free jump; up the face it comes a little later, never much later.
    let apex = JUMP_TICK as usize + (JUMP / (GRAVITY * DT)) as usize + 2;
    for lane in 0..LANES {
        let z = start(lane)[2];
        let mut top = REST;
        for tick in 0..TICKS as usize {
            let p = engine.position(tick, lane);
            if p[2] != z || !p.iter().all(|a| a.is_finite()) {
                return Err(format!("lane {lane} left its line at tick {tick}: {p:?}"));
            }
            if p[1] < REST - OFFSET * 1e-2 {
                return Err(format!("lane {lane} sank to {} at tick {tick}", p[1]));
            }
            top = top.max(p[1]);
            // Past the apex, off the ground, every tick comes down: no hanging on the face.
            if tick > apex && p[1] > REST + 1e-3 {
                let before = engine.position(tick - 1, lane);
                if p[1] >= before[1] {
                    return Err(format!(
                        "lane {lane} hangs on the face at tick {tick}: {p:?} after {before:?}"
                    ));
                }
            }
        }
        if top < REST + 0.5 {
            return Err(format!("lane {lane} never jumped: top {top}"));
        }
        let (e, r) = (engine.position(last, lane), rapier.position(last, lane));
        if (e[1] - REST).abs() > 1e-3 {
            return Err(format!("lane {lane} did not come down to the foot: {e:?}"));
        }
        // On the 50° face Rapier never comes down (measured): the push outweighs the fall, and
        // its grounded test, taking the face's contact, then ends the fall. There only the
        // engine's own invariants apply.
        if r[1] > REST + 1e-3 {
            continue;
        }
        if (0..3).any(|a| (e[a] - r[a]).abs() > RAPIER_TOLERANCE) {
            return Err(format!(
                "lane {lane} rests apart at the steep foot: engine {e:?}, rapier {r:?}"
            ));
        }
    }
    Ok(())
}

#[cfg(feature = "engine")]
mod engine {
    use super::*;
    use crate::kcc::engine::{Characters, capsules, fixed, v, world};
    use physics_engine::approximate::{BodyStorage, CharacterSettings, Shape};

    pub struct Sim {
        characters: Characters,
        vy: Vec<f32>,
    }
    impl Sim {
        pub fn new(storage: BodyStorage) -> Self {
            let statics = std::iter::once(fixed(1, Shape::HalfSpace, [0.0; 3])).chain(
                (0..LANES).map(|lane| {
                    let (c, h) = ramp(lane);
                    fixed(2 + lane as u64, Shape::wedge(v(h)), c)
                }),
            );
            let settings = CharacterSettings {
                offset: OFFSET,
                snap_to_ground: Some(SNAP),
                ..CharacterSettings::default()
            };
            let bodies = capsules(1_000, Shape::capsule(HALF, RADIUS), (0..LANES).map(start));
            Self {
                characters: Characters::new(world(storage, statics), bodies, settings),
                vy: vec![0.0; LANES],
            }
        }
    }
    impl crate::Sim for Sim {
        fn tick(&mut self, tick: u32, trace: &mut Trace) {
            let vy = &mut self.vy;
            self.characters
                .move_all(|lane| v(desired(&mut vy[lane], tick)));
            for (lane, r) in self.characters.results.iter().enumerate() {
                if r.grounded && self.vy[lane] <= 0.0 {
                    self.vy[lane] = 0.0;
                }
                trace
                    .0
                    .push(Obs::Position(self.characters.position(r.body)));
            }
        }
    }
}

#[cfg(feature = "rapier")]
mod rapier {
    use super::*;
    use crate::kcc::rapier::{Characters, halfspace, mirror_controller, v};
    use rapier3d::prelude::*;

    /// The wedge as MMORPG builds it: the box's bottom rectangle and its top edge at -X.
    fn wedge(h: [f32; 3]) -> SharedShape {
        let mut points = Vec::with_capacity(6);
        for sx in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                points.push(Vector::new(sx * h[0], -h[1], sz * h[2]));
                if sx < 0.0 {
                    points.push(Vector::new(sx * h[0], h[1], sz * h[2]));
                }
            }
        }
        SharedShape::convex_hull(&points).expect("solid wedge")
    }

    pub struct Sim {
        characters: Characters,
        vy: Vec<f32>,
    }

    impl Sim {
        pub fn new(rebuild: bool) -> Self {
            let mut statics = vec![halfspace()];
            statics.extend((0..LANES).map(|lane| {
                let (c, h) = ramp(lane);
                ColliderBuilder::new(wedge(h)).translation(v(c))
            }));
            Self {
                characters: Characters::new(
                    statics,
                    (0..LANES).map(start),
                    Capsule::new_y(HALF, RADIUS),
                    mirror_controller(OFFSET, Some(SNAP), None),
                    rebuild,
                ),
                vy: vec![0.0; LANES],
            }
        }
    }
    impl crate::Sim for Sim {
        fn tick(&mut self, tick: u32, trace: &mut Trace) {
            let vy = &mut self.vy;
            self.characters
                .move_all(|lane| v(desired(&mut vy[lane], tick)));
            for (lane, movement) in self.characters.movements.iter().enumerate() {
                if movement.grounded && self.vy[lane] <= 0.0 {
                    self.vy[lane] = 0.0;
                }
                trace.0.push(Obs::Position(self.characters.position(lane)));
            }
        }
    }
}
