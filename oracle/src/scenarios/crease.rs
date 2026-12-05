//! C4 (mmorpg#1526): characters falling into creases of two faces too steep to stand on. Each
//! lane is a V of two rotated boxes, 50°–70° off level, whose crease line is level or falls at
//! 10° or 20°. A character dropped into a falling crease slides down it, as Rapier's
//! `move_shape` does; a level crease holds it. Neither face is ever entered.

use crate::kcc::{DT, HALF, OFFSET, RADIUS, positions};
use crate::{Obs, Scenario, Trace};

const TICKS: u32 = 120;
/// A steady fall, m/s: no support is ever walkable, so both sides keep it.
const FALL: f32 = 5.0;
const STEEP: [f32; 3] = [50.0, 60.0, 70.0];
const PITCH: [f32; 3] = [0.0, 10.0, 20.0];
const LANES: usize = STEEP.len() * PITCH.len();
/// Half extents of each face's box: across the face, through it and along the crease.
const BOX: [f32; 3] = [3.0, 2.0, 20.0];
/// How far each box runs past the crease line, under the other face.
const OVERLAP: f32 = 1.0;
/// Rest positions of the two engines may differ by Rapier's normal nudge and slide rounding.
const RAPIER_TOLERANCE: f32 = 0.05;

fn steep(lane: usize) -> f32 {
    STEEP[lane / PITCH.len()].to_radians()
}

fn pitch(lane: usize) -> f32 {
    PITCH[lane % PITCH.len()].to_radians()
}

/// A point of lane `lane`'s crease line.
fn apex(lane: usize) -> [f32; 3] {
    [-60.0 + 15.0 * lane as f32, 0.0, 0.0]
}

/// Rotates `v` about +X by `pitch`: +Z tips down for a positive pitch.
fn pitched(v: [f32; 3], pitch: f32) -> [f32; 3] {
    let (s, c) = (pitch.sin(), pitch.cos());
    [v[0], v[1] * c - v[2] * s, v[1] * s + v[2] * c]
}

/// The crease line's downhill direction.
fn line(lane: usize) -> [f32; 3] {
    pitched([0.0, 0.0, 1.0], pitch(lane))
}

/// Each face's outward normal; face 0 rises toward -X, face 1 toward +X.
fn normals(lane: usize) -> [[f32; 3]; 2] {
    let (s, c) = (steep(lane).sin(), steep(lane).cos());
    [
        pitched([s, c, 0.0], pitch(lane)),
        pitched([-s, c, 0.0], pitch(lane)),
    ]
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// The rotation `[x, y, z, w]` of face `face`'s box: local +X across the face, +Y its normal,
/// +Z down the crease line, so each box runs exactly along its crease.
fn rotation(lane: usize, face: usize) -> [f32; 4] {
    let (y, z) = (normals(lane)[face], line(lane));
    let x = cross(y, z);
    // The rotation matrix's columns are x, y, z.
    let (m00, m11, m22) = (x[0], y[1], z[2]);
    let trace = m00 + m11 + m22;
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [
            (y[2] - z[1]) / s,
            (z[0] - x[2]) / s,
            (x[1] - y[0]) / s,
            s / 4.0,
        ]
    } else if m00 > m11 && m00 > m22 {
        let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
        [
            s / 4.0,
            (y[0] + x[1]) / s,
            (z[0] + x[2]) / s,
            (y[2] - z[1]) / s,
        ]
    } else if m11 > m22 {
        let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
        [
            (y[0] + x[1]) / s,
            s / 4.0,
            (z[1] + y[2]) / s,
            (z[0] - x[2]) / s,
        ]
    } else {
        let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
        [
            (z[0] + x[2]) / s,
            (z[1] + y[2]) / s,
            s / 4.0,
            (x[1] - y[0]) / s,
        ]
    };
    let l = q.iter().map(|a| a * a).sum::<f32>().sqrt();
    q.map(|a| a / l)
}

/// Centre of face `face`'s box in lane `lane`: its top face lies in the face's plane, from the
/// crease line `OVERLAP` under the other face up to `2 * BOX[0] - OVERLAP` away from it.
fn centre(lane: usize, face: usize) -> [f32; 3] {
    let n = normals(lane)[face];
    // The in-face direction away from the crease, up the face.
    let up = {
        let a = cross(line(lane), n);
        if a[1] < 0.0 { a.map(|x| -x) } else { a }
    };
    let p = apex(lane);
    let across = BOX[0] - OVERLAP;
    std::array::from_fn(|i| p[i] - n[i] * BOX[1] + up[i] * across)
}

fn start(lane: usize) -> [f32; 3] {
    let p = apex(lane);
    [p[0], p[1] + 2.5, p[2]]
}

pub fn scenario() -> Scenario {
    Scenario {
        name: "crease",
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
        let apex = apex(lane);
        for tick in 0..TICKS as usize {
            let p = engine.position(tick, lane);
            if !p.iter().all(|a| a.is_finite()) {
                return Err(format!("lane {lane} not finite at tick {tick}: {p:?}"));
            }
            // The capsule's lower end keeps its radius to both faces.
            let foot = [p[0] - apex[0], p[1] - HALF - apex[1], p[2] - apex[2]];
            for n in normals(lane) {
                if dot(foot, n) < RADIUS + OFFSET - 1e-3 {
                    return Err(format!(
                        "lane {lane} entered a face at tick {tick}: {p:?}, normal {n:?}"
                    ));
                }
            }
        }
        let (e, r) = (engine.position(last, lane), rapier.position(last, lane));
        let along = |p: [f32; 3]| dot([p[0] - apex[0], p[1] - apex[1], p[2] - apex[2]], line(lane));
        if pitch(lane) == 0.0 {
            // Held at the bottom of a level crease, touching both faces.
            let rest = apex[1] + HALF + (RADIUS + OFFSET) / steep(lane).cos();
            if (e[0] - apex[0]).abs() > 1e-3 || (e[1] - rest).abs() > 1e-2 || e[2] != start(lane)[2]
            {
                return Err(format!(
                    "lane {lane} not held in its level crease at {rest}: engine {e:?}"
                ));
            }
        } else if along(e) < 1.0 {
            return Err(format!(
                "lane {lane} did not slide down its crease: engine {e:?}, rapier {r:?}"
            ));
        }
        // Rapier's slide also wears down to nothing between faces this steep (70° with a 10°
        // fall, measured): there only the engine's own invariants apply.
        if pitch(lane) > 0.0 && along(r) < 1.0 {
            continue;
        }
        let travel = (along(r) - along(start(lane))).abs();
        let tolerance = RAPIER_TOLERANCE.max(travel * 0.05);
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
    use physics_engine::approximate::{BodyStorage, CharacterSettings, Quaternion, Shape, Vector};

    fn face(lane: usize, face: usize) -> physics_engine::approximate::Body {
        let mut body = fixed(
            1 + (lane * 2 + face) as u64,
            Shape::Box(v(BOX)),
            centre(lane, face),
        );
        let [x, y, z, w] = rotation(lane, face);
        body.orientation = Quaternion(x, y, z, w);
        body
    }

    pub struct Sim {
        characters: Characters,
    }
    impl Sim {
        pub fn new(storage: BodyStorage) -> Self {
            let statics = (0..LANES).flat_map(|lane| [face(lane, 0), face(lane, 1)]);
            let settings = CharacterSettings {
                offset: OFFSET,
                ..CharacterSettings::default()
            };
            let bodies = capsules(1_000, Shape::capsule(HALF, RADIUS), (0..LANES).map(start));
            Self {
                characters: Characters::new(world(storage, statics), bodies, settings),
            }
        }
    }
    impl crate::Sim for Sim {
        fn tick(&mut self, _tick: u32, trace: &mut Trace) {
            self.characters.move_all(|_| Vector(0.0, -FALL * DT, 0.0));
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
    use crate::kcc::rapier::{Characters, mirror_controller, v};
    use rapier3d::prelude::*;

    pub struct Sim {
        characters: Characters,
    }

    impl Sim {
        pub fn new(rebuild: bool) -> Self {
            let statics = (0..LANES)
                .flat_map(|lane| {
                    [0, 1].map(|face| {
                        // The same rotation as a scaled axis.
                        let [x, y, z, w] = rotation(lane, face);
                        let sin = (x * x + y * y + z * z).sqrt();
                        let angle = 2.0 * sin.atan2(w);
                        ColliderBuilder::cuboid(BOX[0], BOX[1], BOX[2])
                            .translation(v(centre(lane, face)))
                            .rotation(v([x, y, z].map(|a| a / sin * angle)))
                    })
                })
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
            self.characters
                .move_all(|_| Vector::new(0.0, -FALL * DT, 0.0));
            for lane in 0..LANES {
                trace.0.push(Obs::Position(self.characters.position(lane)));
            }
        }
    }
}
