//! C4 (mmorpg#1660): a 1.2 m capsule (MMORPG's roll) runs along the ground in under a rock's
//! overhang and presses on into it, a little off head-on. Each lane is a convex hull whose
//! underside falls 30°–75° off level toward the ground, approached 1°–20° off head-on. The
//! character keeps sliding along the crease the ground and the underside meet in, as Rapier's
//! `move_shape` does under undersides at least as steep as its 45° slope limit; under shallower
//! ones Rapier's slide wears down between the two faces and only the engine slides. Neither
//! surface is ever entered.

use crate::kcc::{DT, OFFSET, positions};
use crate::{Obs, Scenario, Trace};

const TICKS: u32 = 90;
/// MMORPG's rolling capsule: 1.2 m tall.
const HALF: f32 = 0.3;
const RADIUS: f32 = 0.3;
/// Running pace, m/s.
const SPEED: f32 = 3.0;
/// The underside's angle off level, degrees.
const UNDERSIDE: [f32; 5] = [30.0, 40.0, 45.0, 60.0, 75.0];
/// The run's angle off head-on, degrees.
const HEADING: [f32; 3] = [1.0, 5.0, 20.0];
const LANES: usize = UNDERSIDE.len() * HEADING.len();
/// Height at which the underside meets the hull's back, under the capsule's top.
const FOOT: f32 = 0.6;
/// The hull's top and back, and its half length along the crease.
const TOP: f32 = 4.0;
const BACK: f32 = 4.0;
const LENGTH: f32 = 10.0;
/// Where each underside reaches `FOOT`, past the start.
const REACH: f32 = 2.0;
/// Rapier's slide rounds and nudges a little differently.
const RAPIER_TOLERANCE: f32 = 0.05;

fn underside(lane: usize) -> f32 {
    UNDERSIDE[lane / HEADING.len()].to_radians()
}

fn heading(lane: usize) -> f32 {
    HEADING[lane % HEADING.len()].to_radians()
}

fn origin(lane: usize) -> [f32; 3] {
    [-80.0 + 12.0 * lane as f32, 0.0, 0.0]
}

/// The hull's points: a prism along Z whose underside rises from `FOOT` at `REACH` toward the
/// start at `underside(lane)` until it reaches the hull's top.
fn hull(lane: usize) -> Vec<[f32; 3]> {
    let o = origin(lane);
    let front = REACH - (TOP - FOOT) / underside(lane).tan();
    let mut points = Vec::with_capacity(8);
    for z in [-LENGTH, LENGTH] {
        for (x, y) in [
            (front, TOP),
            (REACH, FOOT),
            (REACH + BACK, FOOT),
            (REACH + BACK, TOP),
        ] {
            points.push([o[0] + x, y, o[2] + z]);
        }
    }
    points
}

/// The underside's outward unit normal: down and back toward the start.
fn normal(lane: usize) -> [f32; 3] {
    let a = underside(lane);
    [-a.sin(), -a.cos(), 0.0]
}

fn start(lane: usize) -> [f32; 3] {
    let o = origin(lane);
    [o[0], HALF + RADIUS + OFFSET, o[2]]
}

fn desired(lane: usize) -> [f32; 3] {
    let (s, c) = heading(lane).sin_cos();
    [SPEED * DT * c, 0.0, SPEED * DT * s]
}

pub fn scenario() -> Scenario {
    Scenario {
        name: "overhang",
        capabilities: "C4",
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
    let (engine, rapier) = (
        positions(engine, TICKS, LANES)?,
        positions(rapier, TICKS, LANES)?,
    );
    let last = TICKS as usize - 1;
    for lane in 0..LANES {
        let (o, n) = (origin(lane), normal(lane));
        // The underside's plane passes through (REACH, FOOT).
        let gap = |p: [f32; 3]| {
            let top = [p[0] - o[0] - REACH, p[1] + HALF - FOOT, p[2] - o[2]];
            top[0] * n[0] + top[1] * n[1] + top[2] * n[2]
        };
        for tick in 0..TICKS as usize {
            let p = engine.position(tick, lane);
            if !p.iter().all(|a| a.is_finite()) {
                return Err(format!("lane {lane} not finite at tick {tick}: {p:?}"));
            }
            // The capsule's top keeps its radius to the underside, its foot to the ground.
            if gap(p) < RADIUS + OFFSET - 1e-3 || p[1] < HALF + RADIUS + OFFSET - 1e-3 {
                return Err(format!(
                    "lane {lane} entered the rock or the ground at tick {tick}: {p:?}"
                ));
            }
        }
        let (e, r) = (engine.position(last, lane), rapier.position(last, lane));
        // Pressed in under the overhang, touching it, and slid along the crease as far as the
        // run's sideways share carries it.
        let along = TICKS as f32 * desired(lane)[2];
        if gap(e) > RADIUS + OFFSET + 1e-2 || e[2] - o[2] < along * 0.99 {
            return Err(format!(
                "lane {lane} did not slide along under the overhang: engine {e:?}, \
                 sideways run {along}, rapier {r:?}"
            ));
        }
        // Rapier's slide wears down between the ground and an underside shallower than its
        // slope limit (measured: about a third of the run's sideways share at 30°–40°): there
        // only the engine's own invariants apply.
        if underside(lane) < core::f32::consts::FRAC_PI_4 - 1e-3 {
            continue;
        }
        let tolerance = RAPIER_TOLERANCE.max(along * 0.05);
        if (0..3).any(|a| (e[a] - r[a]).abs() > tolerance) {
            return Err(format!(
                "lane {lane} ends apart from Rapier: engine {e:?}, rapier {r:?}"
            ));
        }
    }
    Ok(())
}

#[cfg(feature = "engine")]
mod engine {
    use super::*;
    use crate::kcc::engine::{Characters, capsules, fixed, v, world};
    use physics_engine::approximate::{
        BodyStorage, CharacterSettings, ConvexHullDesc, Shape, Vector,
    };

    pub struct Sim {
        characters: Characters,
    }
    impl Sim {
        pub fn new(storage: BodyStorage) -> Self {
            let mut world = world(storage, [fixed(1, Shape::HalfSpace, [0.0; 3])]);
            for lane in 0..LANES {
                world
                    .add_convex_hull(
                        ConvexHullDesc {
                            position: Vector::ZERO,
                            vertices: hull(lane).into_iter().map(v).collect(),
                            material: Default::default(),
                        },
                        Some(2 + lane as u64),
                    )
                    .unwrap();
            }
            let settings = CharacterSettings {
                offset: OFFSET,
                ..CharacterSettings::default()
            };
            let bodies = capsules(1_000, Shape::capsule(HALF, RADIUS), (0..LANES).map(start));
            Self {
                characters: Characters::new(world, bodies, settings),
            }
        }
    }
    impl crate::Sim for Sim {
        fn tick(&mut self, _tick: u32, trace: &mut Trace) {
            self.characters.move_all(|lane| v(desired(lane)));
            for r in &self.characters.results {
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

    pub struct Sim {
        characters: Characters,
    }

    impl Sim {
        pub fn new(rebuild: bool) -> Self {
            let statics = std::iter::once(halfspace())
                .chain((0..LANES).map(|lane| {
                    let points: Vec<_> = hull(lane).into_iter().map(v).collect();
                    ColliderBuilder::new(SharedShape::convex_hull(&points).expect("solid hull"))
                }))
                .collect();
            Self {
                characters: Characters::new(
                    statics,
                    (0..LANES).map(start),
                    Capsule::new_y(HALF, RADIUS),
                    mirror_controller(OFFSET, None, None),
                    rebuild,
                ),
            }
        }
    }
    impl crate::Sim for Sim {
        fn tick(&mut self, _tick: u32, trace: &mut Trace) {
            self.characters.move_all(|lane| v(desired(lane)));
            for lane in 0..LANES {
                trace.0.push(Obs::Position(self.characters.position(lane)));
            }
        }
    }
}
