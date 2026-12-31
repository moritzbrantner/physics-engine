//! C4 (Crusader, #667): characters falling where nothing faces up, steering a little as a
//! soldier in the air does. Nothing there may hold them.
//!
//! Pockets: two upright walls (yawed boxes) meet at 15°, 45° or 90°, and a character touching
//! both falls from rest with no press, pressing at the apex or pressing straight at one face.
//! The engine's fall is whole on every tick and enters neither face. Rapier's `move_shape`
//! comes down too, within a few millimetres, except pressed at the apex of the 15° pocket,
//! where its slide wears down between the faces and it hangs (measured: 117 of 120 ticks, at
//! steady falls of 5 mm to 0.3 m a move as well); there only the engine's invariants apply.
//!
//! Heads: a character comes down beside a wall onto the head of another who stands 0.45 to
//! 0.75 m from it, steering at him or not. Rapier takes the head for ground: its character
//! stands there, grounded, and the game's fall ends. The engine grounds a character on static
//! bodies only (#309), so there the head must not hold it: it slides off beside the wall and
//! is on the floor, grounded, within a second. Compared: each side's fall ends grounded.

use crate::kcc::{DT, GRAVITY, HALF, Lanes, OFFSET, RADIUS, SNAP};
use crate::{Obs, Scenario, Trace};

const TICKS: u32 = 120;
const REST: f32 = HALF + RADIUS + OFFSET;
/// What a soldier in the air steers by in one tick from rest (3 m/s², Crusader), in metres.
const PRESS: f32 = 3.0 * DT * DT;
/// Rapier's slide nudges off each face it meets, so its level position drifts a little.
const RAPIER_TOLERANCE: f32 = 0.05;

/// The angle each pocket opens by, degrees.
const OPENING: [f32; 3] = [15.0, 45.0, 90.0];
/// Where a pocket's character presses: nowhere, at the apex, straight at the first face.
const AIMS: usize = 3;
const POCKETS: usize = OPENING.len() * AIMS;
/// Half extents of each wall's box: along its face, up and through it.
const WALL: [f32; 3] = [3.0, 12.0, 0.5];
/// How far each wall runs behind the apex, so that the two leave no gap there.
const BEHIND: f32 = 0.5;
/// Where a pocket's character starts: its 120 ticks of fall end over the floor.
const HIGH: f32 = 22.0;

/// How far from the wall the man below stands, metres.
const AWAY: [f32; 3] = [0.45, 0.6, 0.75];
/// Whether the character above steers at him.
const WISHES: usize = 2;
const HEADS: usize = AWAY.len() * WISHES;
/// How far along the wall the character above is from the man below: off the one plane in
/// which the two contacts balance.
const ALONG: f32 = 0.1;
/// Centre of the character above at its start: its feet a metre over the man's head.
const DROP: f32 = 2.0 * REST + 1.0 + HALF + RADIUS;
/// Half extents of the wall beside a head.
const HEAD_WALL: [f32; 3] = [0.5, 3.0, 2.0];
/// Ticks within which every fall onto a head ends (a free fall to the floor takes 44; measured
/// 47 to 50 on the engine, 26 to 28 on Rapier, which ends it on the head).
const LAND: usize = 60;

/// The floor under everything, a box with its top at height 0: centre and half extents. (On
/// Rapier's halfspace a character asked to stand still rises 0.4 m a move.)
const FLOOR: ([f32; 3], [f32; 3]) = ([12.0, -0.5, 80.0], [20.0, 0.5, 90.0]);

/// All characters: one per pocket, then per head the man below and the character above.
const CHARACTERS: usize = POCKETS + 2 * HEADS;

/// Half of pocket `lane`'s opening, radians.
fn half(lane: usize) -> f32 {
    OPENING[lane / AIMS].to_radians() * 0.5
}

/// Pocket `lane`'s apex on the floor; it opens toward +X.
fn apex(lane: usize) -> [f32; 3] {
    [0.0, 0.0, 20.0 * lane as f32]
}

/// The outward normals of pocket `lane`'s two faces.
fn normals(lane: usize) -> [[f32; 3]; 2] {
    let (s, c) = half(lane).sin_cos();
    [[s, 0.0, -c], [s, 0.0, c]]
}

/// The yaw about +Y that takes a box's local +Z onto face `face`'s normal.
fn yaw(lane: usize, face: usize) -> f32 {
    let n = normals(lane)[face];
    n[0].atan2(n[2])
}

/// Centre of the box behind face `face` of pocket `lane`.
fn centre(lane: usize, face: usize) -> [f32; 3] {
    let (s, c) = half(lane).sin_cos();
    let n = normals(lane)[face];
    // The face's level direction away from the apex.
    let d = [c, 0.0, if face == 0 { s } else { -s }];
    let (p, along) = (apex(lane), WALL[0] - BEHIND);
    [
        p[0] + d[0] * along - n[0] * WALL[2],
        WALL[1],
        p[2] + d[2] * along - n[2] * WALL[2],
    ]
}

/// The level motion pocket `lane`'s character asks for on every tick.
fn press(lane: usize) -> [f32; 2] {
    let n = normals(lane)[0];
    match lane % AIMS {
        0 => [0.0; 2],
        1 => [-PRESS, 0.0],
        _ => [-n[0] * PRESS, -n[2] * PRESS],
    }
}

/// Head `head`'s place: the wall's face is the plane x = this x, facing +X.
fn origin(head: usize) -> [f32; 3] {
    [20.0, 0.0, 6.0 * head as f32]
}

/// Centre of the wall beside head `head`.
fn head_wall(head: usize) -> [f32; 3] {
    let o = origin(head);
    [o[0] - HEAD_WALL[0], HEAD_WALL[1], o[2]]
}

/// Every character's start, in id order.
fn starts() -> Vec<[f32; 3]> {
    let pockets = (0..POCKETS).map(|lane| {
        // Touching both faces at the offset.
        let p = apex(lane);
        [p[0] + (RADIUS + OFFSET) / half(lane).sin(), HIGH, p[2]]
    });
    let heads = (0..HEADS).flat_map(|head| {
        let o = origin(head);
        [
            [o[0] + AWAY[head / WISHES], REST, o[2]],
            [o[0] + RADIUS + OFFSET, DROP, o[2] + ALONG],
        ]
    });
    pockets.chain(heads).collect()
}

/// Whether character `i` is a man who stands under another.
fn stands(i: usize) -> bool {
    i >= POCKETS && (i - POCKETS).is_multiple_of(2)
}

/// Character `i`'s desired motion for a tick: gravity from its vertical speed `vy`, and its
/// press or wish.
fn desired(i: usize, vy: &mut f32) -> [f32; 3] {
    if stands(i) {
        return [0.0; 3];
    }
    *vy -= GRAVITY * DT;
    if i < POCKETS {
        let [x, z] = press(i);
        return [x, *vy * DT, z];
    }
    let steers = ((i - POCKETS) / 2).is_multiple_of(WISHES);
    [if steers { PRESS } else { 0.0 }, *vy * DT, 0.0]
}

/// The consumers' rule: a grounded character stops falling.
fn settle(grounded: bool, vy: &mut f32) {
    if grounded && *vy <= 0.0 {
        *vy = 0.0;
    }
}

pub fn scenario() -> Scenario {
    Scenario {
        name: "pocket",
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
        Lanes::new(engine, TICKS, CHARACTERS, 2, 0)?,
        Lanes::new(rapier, TICKS, CHARACTERS, 2, 0)?,
    );
    let starts = starts();
    let last = TICKS as usize - 1;
    for (lane, &start) in starts.iter().enumerate().take(POCKETS) {
        let apex = apex(lane);
        let (mut vy, mut before) = (0.0, start);
        for tick in 0..TICKS as usize {
            let p = engine.position(tick, lane);
            if !p.iter().all(|a| a.is_finite()) || engine.grounded(tick, lane, 1) {
                return Err(format!("pocket {lane} at tick {tick}: {p:?}"));
            }
            for n in normals(lane) {
                if (p[0] - apex[0]) * n[0] + (p[2] - apex[2]) * n[2] < RADIUS + OFFSET - 1e-3 {
                    return Err(format!(
                        "pocket {lane} entered a face at tick {tick}: {p:?}, normal {n:?}"
                    ));
                }
            }
            // Wedged between the faces, it has nowhere to go but down, and goes down whole.
            let fall = -desired(lane, &mut vy)[1];
            if (before[1] - p[1] - fall).abs() > 1e-4
                || (p[0] - start[0]).abs() > 1e-3
                || (p[2] - start[2]).abs() > 1e-3
            {
                return Err(format!(
                    "pocket {lane} held at tick {tick}: {p:?} after {before:?}, asked to fall {fall}"
                ));
            }
            before = p;
        }
        let (e, r) = (engine.position(last, lane), rapier.position(last, lane));
        // Pressed at the apex Rapier may hang (it does in the 15° pocket).
        if lane % AIMS == 1 && r[1] > e[1] + 1.0 {
            continue;
        }
        if (0..3).any(|a| (e[a] - r[a]).abs() > RAPIER_TOLERANCE) {
            return Err(format!(
                "pocket {lane} ends apart from Rapier: engine {e:?}, rapier {r:?}"
            ));
        }
    }
    for head in 0..HEADS {
        let (man, i) = (POCKETS + 2 * head, POCKETS + 2 * head + 1);
        let wall = origin(head)[0];
        let mut before = starts[i];
        for tick in 0..TICKS as usize {
            let (m, p) = (engine.position(tick, man), engine.position(tick, i));
            if !p.iter().all(|a| a.is_finite()) {
                return Err(format!("head {head} not finite at tick {tick}: {p:?}"));
            }
            if (0..3).any(|a| (m[a] - starts[man][a]).abs() > 1e-4) {
                return Err(format!(
                    "head {head}: the man below moved at tick {tick}: {m:?}"
                ));
            }
            // The gap between the two upright capsules.
            let level = (p[0] - m[0]).hypot(p[2] - m[2]);
            let over = ((p[1] - m[1]).abs() - 2.0 * HALF).max(0.0);
            if p[0] - wall < RADIUS + OFFSET - 1e-3
                || level.hypot(over) < 2.0 * RADIUS + OFFSET - 1e-3
            {
                return Err(format!(
                    "head {head} entered the wall or the man at tick {tick}: {p:?}"
                ));
            }
            if p[1] > before[1] + 1e-4 || p[1] < REST - 1e-3 {
                return Err(format!(
                    "head {head} rose or sank at tick {tick}: {p:?} after {before:?}"
                ));
            }
            before = p;
        }
        let floor =
            |tick: usize| engine.grounded(tick, i, 1) && engine.position(tick, i)[1] < REST + 1e-3;
        if !(LAND..=last).all(floor) {
            return Err(format!(
                "head {head}: not on the floor from tick {LAND} on: at tick {LAND} {:?}, at the end {:?}",
                engine.position(LAND, i),
                engine.position(last, i)
            ));
        }
        // Rapier's fall ends as well: on the head, which is ground to it.
        if !(0..LAND).any(|tick| rapier.grounded(tick, i, 1)) {
            return Err(format!(
                "head {head}: Rapier is not grounded within {LAND} ticks: {:?}",
                rapier.position(LAND, i)
            ));
        }
    }
    Ok(())
}

#[cfg(feature = "engine")]
mod engine {
    use super::*;
    use crate::kcc::engine::{Characters, capsules, fixed, v, world};
    use physics_engine::approximate::{BodyStorage, CharacterSettings, Quaternion, Shape};

    pub struct Sim {
        characters: Characters,
        vy: Vec<f32>,
    }
    impl Sim {
        pub fn new(storage: BodyStorage) -> Self {
            let faces = (0..POCKETS).flat_map(|lane| {
                [0, 1].map(|face| {
                    let mut body = fixed(
                        2 + (lane * 2 + face) as u64,
                        Shape::Box(v(WALL)),
                        centre(lane, face),
                    );
                    let (s, c) = (yaw(lane, face) * 0.5).sin_cos();
                    body.orientation = Quaternion(0.0, s, 0.0, c);
                    body
                })
            });
            let walls = (0..HEADS)
                .map(|head| fixed(100 + head as u64, Shape::Box(v(HEAD_WALL)), head_wall(head)));
            let statics = std::iter::once(fixed(1, Shape::Box(v(FLOOR.1)), FLOOR.0))
                .chain(faces)
                .chain(walls);
            let settings = CharacterSettings {
                offset: OFFSET,
                snap_to_ground: Some(SNAP),
                ..CharacterSettings::default()
            };
            let bodies = capsules(1_000, Shape::capsule(HALF, RADIUS), starts());
            Self {
                characters: Characters::new(world(storage, statics), bodies, settings),
                vy: vec![0.0; CHARACTERS],
            }
        }
    }
    impl crate::Sim for Sim {
        fn tick(&mut self, _tick: u32, trace: &mut Trace) {
            let vy = &mut self.vy;
            self.characters.move_all(|i| v(desired(i, &mut vy[i])));
            for (i, r) in self.characters.results.iter().enumerate() {
                settle(r.grounded, &mut self.vy[i]);
                trace
                    .0
                    .push(Obs::Position(self.characters.position(r.body)));
                trace.0.push(Obs::Grounded(r.grounded));
            }
        }
    }
}

#[cfg(feature = "rapier")]
mod rapier {
    use super::*;
    use crate::kcc::rapier::{Characters, cuboid, mirror_controller, v};
    use rapier3d::prelude::*;

    pub struct Sim {
        characters: Characters,
        vy: Vec<f32>,
    }

    impl Sim {
        pub fn new(rebuild: bool) -> Self {
            let faces = (0..POCKETS).flat_map(|lane| {
                [0, 1].map(|face| {
                    ColliderBuilder::cuboid(WALL[0], WALL[1], WALL[2])
                        .translation(v(centre(lane, face)))
                        .rotation(v([0.0, yaw(lane, face), 0.0]))
                })
            });
            let walls = (0..HEADS).map(|head| cuboid((head_wall(head), HEAD_WALL)));
            let statics = std::iter::once(cuboid(FLOOR))
                .chain(faces)
                .chain(walls)
                .collect();
            Self {
                characters: Characters::new(
                    statics,
                    starts(),
                    Capsule::new_y(HALF, RADIUS),
                    mirror_controller(OFFSET, Some(SNAP), None),
                    rebuild,
                ),
                vy: vec![0.0; CHARACTERS],
            }
        }
    }
    impl crate::Sim for Sim {
        fn tick(&mut self, _tick: u32, trace: &mut Trace) {
            let vy = &mut self.vy;
            self.characters.move_all(|i| v(desired(i, &mut vy[i])));
            for (i, movement) in self.characters.movements.iter().enumerate() {
                settle(movement.grounded, &mut self.vy[i]);
                trace.0.push(Obs::Position(self.characters.position(i)));
                trace.0.push(Obs::Grounded(movement.grounded));
            }
        }
    }
}
