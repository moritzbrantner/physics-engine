//! Nothing but a surface that faces up holds a falling character, and where one holds him and he
//! is not grounded he slides off it. Three states held one in the air with
//! `grounded == false`, found in Crusader's battles ("soldiers stuck in weird spots, endlessly
//! falling"): Crusader moves its soldiers with gravity zero and owns the fall itself, so a
//! soldier who is held and not grounded keeps asking for a fall that never happens.
//!
//! A. An acute pocket: two upright faces whose normals are more than 90° apart (yawed boxes:
//!    tents, stalls, crates), or one such face and another character. Pressed into it a little,
//!    the slide spent its passes going to and fro between the two and the fall was never cast.
//! B. A box's top edge: the slide (capsule inflated by `offset`) calls the edge walkable a little
//!    farther out than the bare capsule of the grounded test does. In between he is held, not
//!    grounded. This one is open, its tests ignored (a man set on the edge, and a walker who
//!    creeps down into that band beside a head): a consumer must be able to repeat a move's
//!    `grounded` with its own support cast, so the grounded test cannot change before the engine
//!    offers its test as a query.
//! C. Heads: another character's rounded top was walkable ground for the slide, but only static
//!    bodies ground a character (#309).
//!
//! Each test names the hold it pins; the controls around them passed before. Not covered here,
//! because it is no defect: a level crease between two too-steep static faces holds a falling
//! character (`tests/character_crease.rs`).
//!
//! What a repair of these must not do is pinned in the last sections: hold him between a head
//! and a wall, a ledge or a second head, where he came down while heads were ground (the rests
//! that remain there are the controls: three exactly balanced, and two cups, of two heads and a
//! wall and of a wall corner and one head, which are stable while the men below stand; in the
//! corner also while a man who gives way is not steered at), take back a step-up, or keep a
//! crowd from stepping past its neighbours onto ground that rises.
use physics_engine::{
    BodyId,
    approximate::{
        Autostep, Body, CharacterMove, CharacterMoveResult, CharacterSettings, Config,
        HeightfieldDesc, Quaternion, QueryFilter, QueryPose, Shape, Vector as V, World,
    },
};

// Crusader's soldier and its tick (crusader-sim `physics.rs`, `march.rs`).
const OFFSET: f32 = 0.0025;
const RADIUS: f32 = 0.32;
/// A rider's capsule, as tall as a man's.
const RIDER: f32 = 0.62;
const TALL: f32 = 1.8;
const DT: f32 = 1.0 / 60.0;
const GRAVITY: f32 = 18.0;
const JUMP: f32 = 4.8;
const SPEED: f32 = 4.0;
/// What a man in the air steers by in one tick from rest: 3 m/s² for a tick, moved for a tick.
/// Crusader takes his level speed from what the capsule actually did, so a man who is held
/// presses with exactly this, 0.83 mm, on every tick.
const PRESS: f32 = 3.0 * DT * DT;
/// The falls per move tried, in metres: from Crusader's first tick of a fall to its cap of
/// 30 m/s.
const FALLS: [f32; 7] = [0.005, 0.02, 0.04, 0.045, 0.1, 0.3, 0.5];
/// How far over the ground the feet of a faller in a pocket start: out of reach of the snap
/// (0.45 m) and of the grounded test.
const OVER: f32 = 0.5;

fn settings() -> CharacterSettings {
    CharacterSettings {
        max_slope: 50f32.to_radians(),
        snap_to_ground: Some(0.45),
        max_push: Some(0.04),
        ..CharacterSettings::default()
    }
}

/// Flat static ground with its top at height 0.
fn ground() -> World {
    let mut w = World::new(Config {
        gravity: V::ZERO,
        ..Config::default()
    })
    .unwrap();
    w.add_body(Body::keyed(
        1,
        Shape::Box(V(200.0, 0.5, 200.0)),
        V(0.0, -0.5, 0.0),
        0.0,
    ))
    .unwrap();
    w
}

/// The rotation about +Y taking local +Z onto the level direction `n`.
fn yawed(n: V) -> Quaternion {
    let half = libm::atan2f(n.0, n.2) * 0.5;
    let q = Quaternion(0.0, libm::sinf(half), 0.0, libm::cosf(half)).normalized();
    assert!((q.rotate(V::Z) - n).length() < 1e-6);
    q
}

/// A static box 6 m long and 4 m high standing on the ground, yawed so that one upright face
/// has the outward normal `n`; `at` is under that face's middle.
fn wall(w: &mut World, key: u64, n: V, at: V) -> BodyId {
    let mut body = Body::keyed(
        key,
        Shape::Box(V(3.0, 2.0, 0.5)),
        V(at.0, 2.0, at.2) - n * 0.5,
        0.0,
    );
    body.orientation = yawed(n);
    w.add_body(body).unwrap()
}

fn soldier(w: &mut World, key: u64, radius: f32, feet: V) -> BodyId {
    let mut body = Body::keyed(
        key,
        Shape::capsule(TALL * 0.5 - radius, radius),
        feet + V::Y * (TALL * 0.5),
        1.0,
    );
    body.external = true;
    let id = w.add_body(body).unwrap();
    w.add_character(id, settings()).unwrap();
    id
}

fn feet(w: &World, id: BodyId) -> V {
    w.body(id).unwrap().position - V::Y * (TALL * 0.5)
}

/// Asserts that soldier `id` (a man on foot, off the ground) stands at the offset to each of
/// `bodies`, to a micrometre.
fn touches(w: &World, id: BodyId, bodies: &[BodyId]) {
    const PROBE: f32 = 1e-3;
    let pose = QueryPose::new(
        Shape::capsule(TALL * 0.5 - RADIUS, RADIUS + OFFSET + PROBE),
        w.body(id).unwrap().position,
    );
    let filter = QueryFilter {
        exclude: Some(id),
        ..QueryFilter::default()
    };
    let mut hits = Vec::new();
    w.overlap_shape(pose, filter, &mut hits).unwrap();
    for body in bodies {
        let gap = hits
            .iter()
            .find(|h| h.body == *body)
            .map(|h| h.separation + OFFSET + PROBE);
        assert!(
            gap.is_some_and(|gap| (gap - OFFSET).abs() <= 1e-6),
            "the gap to {body:?} is {gap:?}, not the offset"
        );
    }
}

/// One of Crusader's soldiers: the game owns his velocity. Off the ground it falls by its
/// gravity up to 30 m/s whether or not the capsule moved; his level speed is what the capsule
/// actually did on the last tick, steered toward his wish by 3 m/s² in the air.
#[derive(Clone, Copy)]
struct Man {
    id: BodyId,
    vel: V,
    grounded: bool,
    /// The level direction he steers for (zero: none).
    wish: V,
    /// What he steers for from the first tick on which something holds him in the air.
    wish_when_held: Option<V>,
    /// Asks for this displacement on every tick instead, as Crusader does once the fall speed
    /// has reached its cap and he is held.
    repeat: Option<V>,
}

impl Man {
    /// In the air and at rest.
    fn new(id: BodyId, wish: V) -> Self {
        Self {
            id,
            vel: V::ZERO,
            grounded: false,
            wish,
            wish_when_held: None,
            repeat: None,
        }
    }

    /// Standing on the ground at `at` with nothing in mind.
    fn standing(w: &mut World, key: u64, radius: f32, at: V) -> Self {
        Self {
            grounded: true,
            ..Self::new(soldier(w, key, radius, V(at.0, OFFSET, at.2)), V::ZERO)
        }
    }

    /// Falling by `fall` on every move while pressing by a tick's steering toward `press`.
    fn falling(id: BodyId, press: V, fall: f32) -> Self {
        Self {
            repeat: Some(press * PRESS - V::Y * fall),
            ..Self::new(id, V::ZERO)
        }
    }

    /// `intend` and `fall` of march.rs.
    fn intend(&mut self) -> CharacterMove {
        let mut step = CharacterMove {
            body: self.id,
            desired: V::ZERO,
            exclude: None,
            autostep: None,
        };
        if let Some(desired) = self.repeat {
            step.desired = desired;
            return step;
        }
        let accel = if self.grounded { 22.0 } else { 3.0 };
        let level = V(self.vel.0, 0.0, self.vel.2);
        let delta = self.wish * SPEED - level;
        let length = delta.length();
        if length > 0.0 {
            let level = level + delta * ((accel * DT).min(length) / length);
            self.vel = V(level.0, self.vel.1, level.2);
        }
        if self.grounded && self.vel.1 <= 0.0 {
            // On the ground he presses lightly into it, and only then steps up.
            self.vel.1 = 0.0;
            step.desired = V(self.vel.0 * DT, -0.004, self.vel.2 * DT);
            step.autostep = Some(Autostep {
                max_height: 0.45,
                min_width: 0.2,
            });
        } else {
            self.vel.1 = (self.vel.1 - GRAVITY * DT).max(-30.0);
            step.desired = self.vel * DT;
        }
        step
    }

    /// `settle` of march.rs.
    fn settle(&mut self, r: &CharacterMoveResult) {
        self.grounded = r.grounded;
        if self.grounded && self.vel.1 < 0.0 {
            self.vel.1 = 0.0;
        }
        let actual = (r.translation + r.depenetration + r.pushed) * (1.0 / DT);
        self.vel = V(actual.0, self.vel.1, actual.2);
        if !r.grounded
            && r.translation.length() <= 1e-6
            && let Some(wish) = self.wish_when_held
        {
            self.wish = wish;
        }
    }

    fn jump(&mut self) {
        assert!(self.grounded, "he jumps off the ground");
        self.vel.1 = JUMP;
        self.grounded = false;
    }
}

/// What the first of the men did over a run of ticks.
#[derive(Debug, Default)]
struct Fall {
    /// The tick on which he was first grounded; the run ends there.
    landed: Option<usize>,
    /// The longest row of ticks on which he was not grounded, asked for a descent and made
    /// less than a hundredth of it.
    held: usize,
    row: usize,
    /// His `translation.y` on each tick.
    drops: Vec<f32>,
    /// Where his feet were in the end.
    feet: V,
}

impl Fall {
    /// What a fall of `fall` per move does when nothing holds it: every move before the ground
    /// descends by all of it, and it ends grounded. Otherwise, what it did instead.
    fn whole(&self, fall: f32) -> Result<(), String> {
        let before = &self.drops[..self.landed.unwrap_or(self.drops.len())];
        let short = before.iter().position(|drop| *drop > -fall * 0.999);
        if self.landed.is_some() && short.is_none() {
            return Ok(());
        }
        Err(format!(
            "{} after {} moves with the feet {:.4} m up; {}",
            if self.landed.is_some() {
                "grounded"
            } else {
                "not grounded"
            },
            self.drops.len(),
            self.feet.1,
            short.map_or("every move descended whole".to_owned(), |n| format!(
                "move {n} descended {:.3} mm",
                (0.0 - before[n]) * 1000.0
            )),
        ))
    }

    /// The highest he rose above where the run began.
    fn top(&self) -> f32 {
        let mut height = 0.0;
        self.drops.iter().fold(0.0f32, |top, drop| {
            height += drop;
            top.max(height)
        })
    }

    /// Whether he was on the ground within `ticks`. Otherwise, what he did instead.
    fn lands_within(&self, ticks: usize, man: &Man) -> Result<(), String> {
        if self.landed.is_some_and(|tick| tick < ticks) {
            return Ok(());
        }
        Err(format!(
            "{} after {} ticks with the feet {:.4} m up at ({:.3}, {:.3}), fall speed {:.1} m/s, \
             held for {} ticks in a row",
            self.landed
                .map_or("not grounded".to_owned(), |tick| format!(
                    "grounded on tick {tick}"
                )),
            self.drops.len(),
            self.feet.1,
            self.feet.0,
            self.feet.2,
            man.vel.1,
            self.held,
        ))
    }
}

/// Runs Crusader's tick for `men` until the first of them is grounded, at most `ticks` times.
fn march(w: &mut World, men: &mut [Man], ticks: usize) -> Fall {
    let mut fall = Fall::default();
    let (mut moves, mut out) = (Vec::new(), Vec::new());
    for tick in 0..ticks {
        moves.clear();
        moves.extend(men.iter_mut().map(Man::intend));
        w.move_characters(&moves, &mut out).unwrap();
        for (man, result) in men.iter_mut().zip(&out) {
            man.settle(result);
        }
        let (asked, did) = (moves[0].desired.1, out[0].translation.1);
        fall.drops.push(did);
        if out[0].grounded {
            fall.landed = Some(tick);
            break;
        }
        fall.row = if asked < 0.0 && did > asked * 0.01 {
            fall.row + 1
        } else {
            0
        };
        fall.held = fall.held.max(fall.row);
    }
    fall.feet = feet(w, men[0].id);
    fall
}

/// The moves a fall of `fall` per move from `OVER` takes to the ground, and a few more.
fn moves_down(fall: f32) -> usize {
    libm::ceilf(OVER / fall) as usize + 3
}

/// Where a faller presses, between two upright surfaces whose outward normals are given.
#[derive(Clone, Copy, Debug)]
enum Aim {
    /// No press: he only falls.
    Nowhere,
    /// Into the pocket, along the bisector: at the apex.
    Apex,
    /// Straight at one of the two surfaces, which leads away from the other.
    At(usize),
    /// At the first surface, turned toward the apex by a few degrees: just far enough that
    /// the crease rule's gate (`remaining.dot(last) < -remaining.length() * CREASE_SIN`) passes
    /// for falls of up to 42.5 mm a move and no more.
    Gate,
}

impl Aim {
    fn press(self, normals: [V; 2]) -> V {
        match self {
            Self::Nowhere => V::ZERO,
            Self::Apex => -(normals[0] + normals[1]).unit(),
            Self::At(face) => -normals[face],
            Self::Gate => {
                // Sliding along the first surface toward the apex runs into the second; that
                // slide's share back into the first is what the gate compares with the fall.
                let cos = -normals[0].dot(normals[1]);
                let sin = libm::sqrtf(1.0 - cos * cos);
                let inward = -(normals[1] - normals[0] * normals[0].dot(normals[1])).unit();
                let share = 0.0425 * 1e-3 / (PRESS * cos * sin);
                -normals[0] * libm::sqrtf(1.0 - share * share) + inward * share
            }
        }
    }
}

/// Two walls whose upright faces meet over the origin and open toward +X, and where a man's
/// feet are when he touches both faces at the offset, `OVER` the ground.
struct Pocket {
    world: World,
    faces: [BodyId; 2],
    normals: [V; 2],
    feet: V,
}

/// A pocket opening by `opening` degrees: its faces' normals are `180 - opening` degrees apart.
fn pocket(opening: f32) -> Pocket {
    let half = opening.to_radians() * 0.5;
    let (s, c) = (libm::sinf(half), libm::cosf(half));
    let normals = [V(s, 0.0, -c), V(s, 0.0, c)];
    let mut world = ground();
    // Each face reaches half a metre behind the apex, so the two walls leave no gap there.
    let faces = [
        wall(&mut world, 2, normals[0], V(c, 0.0, s) * 2.5),
        wall(&mut world, 3, normals[1], V(c, 0.0, -s) * 2.5),
    ];
    Pocket {
        world,
        faces,
        normals,
        feet: V((RADIUS + OFFSET) / s, OVER, 0.0),
    }
}

/// Falls of each of `falls` per move in pockets of each of `openings` degrees under each of
/// `aims`, repeated tick after tick: those that did not go down whole, described.
fn held_in_pockets(openings: &[f32], aims: &[Aim], falls: &[f32]) -> Vec<String> {
    let mut held = Vec::new();
    for &opening in openings {
        let pocket = pocket(opening);
        for &aim in aims {
            for &fall in falls {
                let mut w = pocket.world.clone();
                let c = soldier(&mut w, 10, RADIUS, pocket.feet);
                touches(&w, c, &pocket.faces);
                let mut men = [Man::falling(c, aim.press(pocket.normals), fall)];
                if let Err(why) = march(&mut w, &mut men, moves_down(fall)).whole(fall) {
                    held.push(format!(
                        "opening {opening}°, press {aim:?}, {} mm a move: {why}",
                        fall * 1000.0
                    ));
                }
            }
        }
    }
    held
}

/// Crusader's growing fall from rest in pockets of each of `openings` degrees under each of
/// `aims`: those that were not on the ground within 20 ticks (a free fall takes 13), described.
fn hung_in_pockets(openings: &[f32], aims: &[Aim]) -> Vec<String> {
    let mut hung = Vec::new();
    for &opening in openings {
        let pocket = pocket(opening);
        for &aim in aims {
            let mut w = pocket.world.clone();
            let c = soldier(&mut w, 10, RADIUS, pocket.feet);
            touches(&w, c, &pocket.faces);
            let mut men = [Man::new(c, aim.press(pocket.normals))];
            if let Err(why) = march(&mut w, &mut men, 300).lands_within(20, &men[0]) {
                hung.push(format!("opening {opening}°, press {aim:?}: {why}"));
            }
        }
    }
    hung
}

fn none(held: &[String]) {
    assert!(held.is_empty(), "{} held:\n{}", held.len(), held.join("\n"));
}

const ACUTE: [f32; 4] = [15.0, 30.0, 45.0, 60.0];
const FACES: [Aim; 2] = [Aim::At(0), Aim::At(1)];

// ---- A1, A2: a pocket of two static upright faces ----

/// Control: with no press he touches both faces and approaches neither, so he falls.
#[test]
fn a_fall_without_a_press_goes_down_any_pocket() {
    none(&held_in_pockets(
        &[15.0, 30.0, 45.0, 60.0, 90.0, 120.0],
        &[Aim::Nowhere],
        &FALLS,
    ));
    none(&hung_in_pockets(
        &[15.0, 30.0, 45.0, 60.0, 90.0, 120.0],
        &[Aim::Nowhere],
    ));
}

/// Control: in a square corner and in an obtuse one (opening 120°, the normals 60° apart) the
/// slide along one face does not run back into the other, whatever the press and the fall.
#[test]
fn a_fall_pressed_into_a_square_or_an_obtuse_corner_goes_down() {
    let aims = [Aim::Apex, Aim::At(0), Aim::At(1)];
    none(&held_in_pockets(&[90.0, 120.0], &aims, &FALLS));
    none(&hung_in_pockets(&[90.0, 120.0], &aims));
}

/// Control: pressed at the apex, the slide along the second face runs back into the first. The
/// crease rule once took that for a crease only where it was more than a thousandth of the
/// motion: while the fall per move was under about a thousand times the press's share into the
/// face, up to 0.2 m a move in the narrowest of these pockets. Crusader's fall from rest, which
/// reaches 65 mm a move before the ground, was one of those.
#[test]
fn a_slow_fall_pressed_at_the_apex_of_an_acute_pocket_goes_down() {
    none(&held_in_pockets(&ACUTE, &[Aim::Apex], &FALLS[..5]));
    none(&hung_in_pockets(&ACUTE, &[Aim::Apex]));
}

/// Faster ones made no way: 0.5 m a move, 0.3 m at 15°.
#[test]
fn a_fast_fall_pressed_at_the_apex_of_an_acute_pocket_goes_down() {
    none(&held_in_pockets(&ACUTE, &[Aim::Apex], &FALLS));
}

/// The press at one face leads away from the other, but the slide's next cast leans off the
/// face by 25 µm, toward the other, and so on to and fro until the passes were used up: no fall
/// at all made more than 1 % of its way.
#[test]
fn a_fall_pressed_at_one_face_of_an_acute_pocket_goes_down() {
    none(&held_in_pockets(&ACUTE, &FACES, &FALLS));
}

/// The old rule in numbers: with the press turned 6° to 12° from one face toward the apex the
/// fall went down whole at 42 mm a move and not at all from 43 mm on (Crusader's trace at Arsuf:
/// 40 mm passed, 45 mm was held).
#[test]
fn the_fall_a_pocket_lets_through_does_not_depend_on_its_speed() {
    let falls = [0.005, 0.02, 0.04, 0.042, 0.043, 0.045, 0.1, 0.5];
    none(&held_in_pockets(&[15.0, 30.0, 45.0], &[Aim::Gate], &falls));
}

/// Crusader's fall from rest, pressed at one face, hung 0.5 m up (15°, 45°) or crept down for
/// seconds (30°, 60°).
#[test]
fn crusaders_fall_pressed_at_one_face_of_an_acute_pocket_lands() {
    none(&hung_in_pockets(&ACUTE, &FACES));
}

/// A man walks into the pocket holding a direction, jumps and goes on holding it, as a person
/// does at an obstacle. `turn` is how far his direction is turned from the apex toward the
/// first face's normal (1: straight at that face).
fn jump_in_a_pocket(opening: f32, turn: f32) -> Result<f32, String> {
    let pocket = pocket(opening);
    let mut w = pocket.world;
    let angle = (90.0 - opening * 0.5).to_radians() * turn;
    let wish = V(-libm::cosf(angle), 0.0, libm::sinf(angle));
    let start = V(pocket.feet.0 + 0.5, OFFSET, 0.0);
    let mut men = [Man {
        grounded: true,
        ..Man::new(soldier(&mut w, 10, RADIUS, start), wish)
    }];
    // `march` ends on the first grounded tick: a second on the ground, tick by tick.
    for _ in 0..60 {
        march(&mut w, &mut men, 1);
    }
    men[0].jump();
    // A free jump is back on the ground after 31 ticks.
    let fall = march(&mut w, &mut men, 400);
    fall.lands_within(60, &men[0])
        .map(|()| fall.top())
        .map_err(|why| format!("opening {opening}°, turned {turn}: {why}"))
}

/// Control: straight at the apex the jump comes down, as the fall from rest does.
#[test]
fn a_jump_pressed_at_the_apex_of_an_acute_pocket_comes_down() {
    for opening in [30.0, 45.0] {
        jump_in_a_pocket(opening, 0.0).unwrap();
    }
}

/// Pressing 7° off one face, the jump hung with the feet 0.38 m up for good.
#[test]
fn a_jump_pressed_at_one_face_of_an_acute_pocket_comes_down() {
    let hung: Vec<_> = [30.0, 45.0]
        .into_iter()
        .filter_map(|opening| jump_in_a_pocket(opening, 0.9).err())
        .collect();
    none(&hung);
}

/// The crease two upright faces meet in is as free upward as downward: the same to and fro
/// stopped the rise of that jump in a pocket of 15° at 0.22 m. A free jump tops at 0.60 m.
/// Only the crease rule lets a rise through (what used-up passes leave is cast for a descent
/// alone), so this is the one test here that the rule's wider gate alone decides.
#[test]
fn a_jump_pressed_at_one_face_of_an_acute_pocket_rises_whole() {
    for opening in [15.0, 30.0, 45.0] {
        let top = jump_in_a_pocket(opening, 0.9).unwrap();
        assert!(top > 0.59, "opening {opening}°: the jump tops at {top} m");
    }
}

// ---- A3: a pocket with another character as one side ----

/// A wall along X facing +Z, a faller touching it `OVER` the ground and a man of `radius`
/// standing where the faller touches him too, the two contact normals `apart` degrees apart.
/// `backed`: a second wall stands at the offset behind the man, so he cannot give way to a
/// push. Returns the world, the faller's body, the man and the two normals (wall, man).
fn wall_and_man(radius: f32, apart: f32, backed: bool) -> (World, BodyId, Man, [V; 2]) {
    let apart = apart.to_radians();
    let normals = [V::Z, V(libm::sinf(apart), 0.0, libm::cosf(apart))];
    let start = V(0.0, OVER, RADIUS + OFFSET);
    let stands = start - normals[1] * (RADIUS + radius + OFFSET);
    let mut w = ground();
    let face = wall(&mut w, 2, V::Z, V::ZERO);
    if backed {
        wall(&mut w, 3, -V::Z, V(0.0, 0.0, stands.2 + radius + OFFSET));
    }
    let faller = soldier(&mut w, 10, RADIUS, start);
    let man = Man::standing(&mut w, 11, radius, stands);
    touches(&w, faller, &[face, man.id]);
    (w, faller, man, normals)
}

/// Fixed falls and Crusader's fall from rest between a wall and a man, for both sizes of man,
/// each of `aparts` and each of `aims`: those that were held, described.
fn held_by_a_wall_and_a_man(aparts: &[f32], aims: &[Aim], backed: bool) -> Vec<String> {
    let mut held = Vec::new();
    for radius in [RADIUS, RIDER] {
        for &apart in aparts {
            for &aim in aims {
                let scene = format!("man of {radius} m, normals {apart}° apart, press {aim:?}");
                for fall in [0.005, 0.04, 0.1, 0.5] {
                    let (mut w, faller, man, normals) = wall_and_man(radius, apart, backed);
                    let mut men = [Man::falling(faller, aim.press(normals), fall), man];
                    if let Err(why) = march(&mut w, &mut men, moves_down(fall)).whole(fall) {
                        held.push(format!("{scene}, {} mm a move: {why}", fall * 1000.0));
                    }
                }
                let (mut w, faller, man, normals) = wall_and_man(radius, apart, backed);
                let mut men = [Man::new(faller, aim.press(normals)), man];
                if let Err(why) = march(&mut w, &mut men, 300).lands_within(20, &men[0]) {
                    held.push(format!("{scene}, Crusader's fall: {why}"));
                }
            }
        }
    }
    held
}

/// Control: a man who can give way is pushed aside by the press's share into him (at most
/// `max_push` a move), and the faller follows the push down.
#[test]
fn a_fall_pressed_between_a_wall_and_a_man_who_gives_way_goes_down() {
    let aims = [Aim::Nowhere, Aim::Apex, Aim::At(1)];
    none(&held_by_a_wall_and_a_man(
        &[135.0, 150.0, 165.0],
        &aims,
        false,
    ));
}

/// Pressed at the wall alone nothing pushes the man, and a character is no face for the crease
/// rule: the slide goes to and fro between wall and man, and once held every fall there. What
/// the used-up passes leave of a descent is now cast straight down.
#[test]
fn a_fall_pressed_at_a_wall_beside_a_man_goes_down() {
    none(&held_by_a_wall_and_a_man(
        &[135.0, 150.0, 165.0],
        &[Aim::At(0)],
        false,
    ));
}

/// So too beside a man who cannot give way, wherever the press goes: at the gap, the wall or
/// the man. 76 of these 90 falls were held.
#[test]
fn a_fall_pressed_between_a_wall_and_a_man_who_cannot_give_way_goes_down() {
    let aims = [Aim::Apex, Aim::At(0), Aim::At(1)];
    none(&held_by_a_wall_and_a_man(
        &[135.0, 150.0, 165.0],
        &aims,
        true,
    ));
}

/// Two men standing `apart` on the Z axis and a faller touching both from the +X side, `OVER`
/// the ground. `backed`: each man has a wall at the offset behind him, so neither can give way.
/// Returns the world, the faller's body, the men and the two contact normals.
fn two_men(apart: f32, backed: bool) -> (World, BodyId, [Man; 2], [V; 2]) {
    let reach = 2.0 * RADIUS + OFFSET;
    let x = libm::sqrtf(reach * reach - apart * apart * 0.25);
    let mut w = ground();
    if backed {
        let behind = apart * 0.5 + RADIUS + OFFSET;
        wall(&mut w, 2, -V::Z, V(0.0, 0.0, behind));
        wall(&mut w, 3, V::Z, V(0.0, 0.0, -behind));
    }
    let faller = soldier(&mut w, 10, RADIUS, V(x, OVER, 0.0));
    let men = [
        Man::standing(&mut w, 11, RADIUS, V(0.0, 0.0, apart * 0.5)),
        Man::standing(&mut w, 12, RADIUS, V(0.0, 0.0, -apart * 0.5)),
    ];
    touches(&w, faller, &[men[0].id, men[1].id]);
    let normals = [
        V(x, 0.0, -apart * 0.5).unit(),
        V(x, 0.0, apart * 0.5).unit(),
    ];
    (w, faller, men, normals)
}

/// As `held_by_a_wall_and_a_man`, between two men on foot each of `aparts` metres apart.
fn held_by_two_men(aparts: &[f32], aims: &[Aim], backed: bool) -> Vec<String> {
    let mut held = Vec::new();
    for &apart in aparts {
        for &aim in aims {
            let scene = format!("men {apart} m apart, press {aim:?}");
            for fall in [0.005, 0.04, 0.1, 0.5] {
                let (mut w, faller, [a, b], normals) = two_men(apart, backed);
                let mut men = [Man::falling(faller, aim.press(normals), fall), a, b];
                if let Err(why) = march(&mut w, &mut men, moves_down(fall)).whole(fall) {
                    held.push(format!("{scene}, {} mm a move: {why}", fall * 1000.0));
                }
            }
            let (mut w, faller, [a, b], normals) = two_men(apart, backed);
            let mut men = [Man::new(faller, aim.press(normals)), a, b];
            if let Err(why) = march(&mut w, &mut men, 300).lands_within(20, &men[0]) {
                held.push(format!("{scene}, Crusader's fall: {why}"));
            }
        }
    }
    held
}

/// Control: two men who can give way are pushed apart, whether the pocket they make is obtuse
/// (0.82 m apart, Crusader's room between friends) or acute (1.2 m: normals 138° apart).
#[test]
fn a_fall_pressed_between_two_men_who_give_way_goes_down() {
    none(&held_by_two_men(
        &[0.82, 1.0, 1.2],
        &[Aim::Nowhere, Aim::Apex],
        false,
    ));
}

/// Two men who cannot give way: a fall pressed between them hung (1.2 m apart) or crept (1.0,
/// 1.1 m).
#[test]
fn a_fall_pressed_between_two_men_who_cannot_give_way_goes_down() {
    none(&held_by_two_men(
        &[1.0, 1.1, 1.2],
        &[Aim::Apex, Aim::At(0)],
        true,
    ));
}

/// Three walls round a nook, their faces 120° apart, a man touching all three: every crease of
/// two of them leads the slide's next cast into the third, so no rule for two faces lets the
/// fall through. Pressed at one wall, or at the crease of two, he hung there.
#[test]
fn a_fall_pressed_at_a_wall_of_a_nook_of_three_goes_down() {
    let reach = RADIUS + OFFSET;
    let normals = [0.0f32, 120.0, 240.0].map(|turn| {
        let turn = turn.to_radians();
        V(libm::cosf(turn), 0.0, libm::sinf(turn))
    });
    let mut nook = ground();
    let walls: Vec<_> = (2..)
        .zip(normals)
        .map(|(key, n)| wall(&mut nook, key, n, n * -reach))
        .collect();
    let mut held = Vec::new();
    for (name, press) in [
        ("at a wall", -normals[0]),
        ("at a crease", normals[2]),
        ("nowhere", V::ZERO),
    ] {
        for fall in [0.005, 0.04, 0.1, 0.5] {
            let mut w = nook.clone();
            let c = soldier(&mut w, 10, RADIUS, V(0.0, OVER, 0.0));
            touches(&w, c, &walls);
            let mut men = [Man::falling(c, press, fall)];
            if let Err(why) = march(&mut w, &mut men, moves_down(fall)).whole(fall) {
                held.push(format!("press {name}, {} mm a move: {why}", fall * 1000.0));
            }
        }
    }
    none(&held);
}

/// What used-up passes leave is cast for passes used up between surfaces, which takes two. With
/// one pass a move a character has no slide at all: the move ends at the first surface it
/// meets, so a fall pressed at a wall stays there, as it always did.
#[test]
fn with_one_pass_a_move_ends_at_the_first_surface() {
    let mut w = ground();
    let face = wall(&mut w, 2, V::Z, V::ZERO);
    let faller = soldier(&mut w, 10, RADIUS, V(0.0, OVER, RADIUS + OFFSET));
    let one_pass = CharacterSettings {
        max_slides: 1,
        ..settings()
    };
    w.add_character(faller, one_pass).unwrap();
    touches(&w, faller, &[face]);
    let mut men = [Man::falling(faller, -V::Z, 0.1)];
    let fall = march(&mut w, &mut men, 5);
    assert!(
        fall.landed.is_none() && fall.drops.iter().all(|drop| *drop == 0.0),
        "{fall:?}"
    );
}

// ---- B1: a box's top edge ----

/// A man resting on the top edge of a box 1 m high (the ground is out of the snap's reach),
/// his axis `beyond` metres outside the edge, asking for a fall on each of 120 ticks:
/// 0.5 m a move, or Crusader's fall from rest when `growing`. Returns the ticks he was
/// grounded on, the ticks he was held on (not grounded and less than a hundredth of the
/// descent made) and where his feet ended.
fn on_a_box_edge(beyond: f32, growing: bool) -> (usize, usize, V) {
    let mut w = ground();
    let top = w
        .add_body(Body::keyed(
            2,
            Shape::Box(V(1.0, 0.5, 1.0)),
            V(0.0, 0.5, 0.0),
            0.0,
        ))
        .unwrap();
    // The rounded foot's centre is at the offset from the edge.
    let reach = RADIUS + OFFSET;
    let rise = libm::sqrtf(reach * reach - beyond * beyond);
    let c = soldier(
        &mut w,
        10,
        RADIUS,
        V(1.0 + beyond, 1.0 + rise - RADIUS, 0.0),
    );
    touches(&w, c, &[top]);
    let mut man = if growing {
        Man::new(c, V::ZERO)
    } else {
        Man::falling(c, V::ZERO, 0.5)
    };
    let (mut grounded, mut held) = (0, 0);
    let mut out = Vec::new();
    for _ in 0..120 {
        let step = man.intend();
        w.move_characters(&[step], &mut out).unwrap();
        man.settle(&out[0]);
        grounded += usize::from(out[0].grounded);
        held += usize::from(!out[0].grounded && out[0].translation.1 > step.desired.1 * 0.01);
    }
    (grounded, held, feet(&w, c))
}

/// Control: 0.2440 m beyond the edge both the slide and the grounded test call it walkable
/// (up to 0.2451 m): he stands on it.
#[test]
fn a_man_well_on_a_box_edge_is_grounded() {
    for growing in [false, true] {
        let (grounded, held, feet) = on_a_box_edge(0.2440, growing);
        assert_eq!((grounded, held), (120, 0), "growing {growing}");
        assert!(feet.1 > 0.88 && (feet.0 - 1.2440).abs() < 1e-5, "{feet:?}");
    }
}

/// Control: 0.2480 m beyond the edge both call it too steep (from 0.2470 m): he slides off
/// and lands on the ground beside the box.
#[test]
fn a_man_too_far_out_on_a_box_edge_slides_off() {
    for growing in [false, true] {
        let (grounded, held, feet) = on_a_box_edge(0.2480, growing);
        assert!(grounded > 100 && held == 0, "growing {growing}: {grounded}");
        assert!((feet.1 - OFFSET).abs() < 1e-4 && feet.0 > 1.32, "{feet:?}");
    }
}

/// One edge gets one answer: wherever the slide holds him he is grounded, and where he is not
/// grounded he slides off. From 0.2455 to 0.2470 m beyond the edge the slide holds him and he
/// is not grounded.
#[test]
#[ignore = "open: the slide calls a box's top edge walkable 1.9 mm farther out than the grounded \
            test does. A move's `grounded` must stay what a consumer's own bare support cast \
            judged by `World::support_of` finds (MMORPG answers from such a replica after a \
            restore), so the grounded test cannot ask the edge as the slide does until the \
            engine offers that same test as a query"]
fn a_man_on_a_box_edge_is_grounded_or_slides_off() {
    let mut held_at = Vec::new();
    let sweep = (0..15).map(|k| 0.2425 + 0.0005 * k as f32);
    for beyond in sweep.chain([0.2440, 0.2460, 0.2480]) {
        for growing in [false, true] {
            let (grounded, held, feet) = on_a_box_edge(beyond, growing);
            if held > 0 {
                held_at.push(format!(
                    "{beyond:.4} m beyond the edge, growing {growing}: held on {held} of 120 \
                     ticks, grounded on {grounded}, feet {:.4} m up",
                    feet.1
                ));
            }
        }
    }
    none(&held_at);
}

/// A terrace 1.55 m high whose edge is the plane x = 0, a second one beyond a trench 1.545 m
/// wide, and a man who walks +X off the first at `speed` m/s. With `aside`, a rider who gives
/// way stands in the trench against the far terrace, that far aside of the walker's way, his
/// head 0.25 m over the terraces. Returns the tick on which the walker was on the ground of the
/// trench within fifteen seconds; otherwise where he ended, described.
fn walk_into_a_trench(aside: Option<f32>, speed: f32) -> Result<usize, String> {
    const HIGH: f32 = 1.55;
    const WIDE: f32 = 1.545;
    let mut w = ground();
    for (key, x) in [(2, -2.0), (3, WIDE + 2.0)] {
        w.add_body(Body::keyed(
            key,
            Shape::Box(V(2.0, HIGH * 0.5, 4.0)),
            V(x, HIGH * 0.5, 0.0),
            0.0,
        ))
        .unwrap();
    }
    let walker = soldier(&mut w, 10, RADIUS, V(-1.0, HIGH + OFFSET, 0.0));
    let mut men = vec![Man {
        grounded: true,
        ..Man::new(walker, V::X * (speed / SPEED))
    }];
    if let Some(aside) = aside {
        let at = V(WIDE - RIDER - OFFSET, 0.0, aside);
        men.push(Man::standing(&mut w, 11, RIDER, at));
    }
    let mut last = None;
    for tick in 0..900 {
        march(&mut w, &mut men, 1);
        let at = feet(&w, walker);
        if men[0].grounded && at.1 < 0.1 {
            return Ok(tick);
        }
        last = Some(at);
    }
    let at = last.unwrap();
    Err(format!(
        "{} with the feet {:.4} m beyond the edge, {:.4} m up and {:.4} m aside",
        if men[0].grounded {
            "grounded"
        } else {
            "not grounded"
        },
        at.0,
        at.1,
        at.2
    ))
}

/// Control: into an empty trench, or with the rider 0.6 m aside of his way, he walks off the
/// edge and is on the ground below. (While heads were ground the rider 0.6 m aside held him at
/// 0.4 m/s, not grounded, 0.32 m beyond the edge and 0.29 m under it.)
#[test]
fn a_walker_into_a_trench_lands() {
    for aside in [None, Some(0.6)] {
        for speed in [0.4, 1.0, 4.0] {
            walk_into_a_trench(aside, speed)
                .unwrap_or_else(|why| panic!("rider {aside:?} aside, {speed} m/s: {why}"));
        }
    }
}

/// With the rider's top nearer his way the walker does not fall off the edge: a head is no
/// ground, so he comes down slowly round the edge along the line it and the head meet in, and
/// that leads him through the band above, where the slide rests him and he is not grounded. In 5 of these 6 walks he stops 0.2454 to 0.2469 m beyond the edge, 0.11 m
/// under it, for good (at 4 m/s with the rider 0.2 m aside he lands). While heads were ground he
/// walked on over the rider's head and was on the ground beyond it in all 6.
#[test]
#[ignore = "open: the same band at a box's top edge as above. A walker who creeps down between \
            the edge and another character's head beside it passes through the band slowly, \
            and the slide rests him there, not grounded"]
fn a_walker_who_creeps_down_between_a_ledge_and_a_head_lands() {
    let mut held = Vec::new();
    for aside in [0.05, 0.2] {
        for speed in [0.4, 1.0, 4.0] {
            if let Err(why) = walk_into_a_trench(Some(aside), speed) {
                held.push(format!("rider {aside} m aside, {speed} m/s: {why}"));
            }
        }
    }
    none(&held);
}

// ---- C1: heads ----

/// A faller dropped with his feet 2.6 m up and `off` metres along X from the origin onto men
/// of `radius` standing at `stand`, in Crusader's loop for ten seconds. He has no intent until
/// something holds him, then steers for `wish`.
fn drop_on(radius: f32, stand: &[V], off: f32, wish: V) -> (Fall, Man) {
    let mut w = ground();
    let faller = soldier(&mut w, 10, RADIUS, V(off, 2.6, 0.0));
    let mut men = vec![Man {
        wish_when_held: Some(wish),
        ..Man::new(faller, V::ZERO)
    }];
    for (key, at) in (11..).zip(stand) {
        men.push(Man::standing(&mut w, key, radius, *at));
    }
    let fall = march(&mut w, &mut men, 600);
    (fall, men[0])
}

const OUT: V = V(1.0, 0.0, 0.0);
const IN: V = V(-1.0, 0.0, 0.0);
const ACROSS: V = V(0.0, 0.0, 1.0);

/// Control: off the middle of a head, a man who steers away from it or along its contour
/// leaves it at once and lands (the non-slip rule lets intent that leads downhill pass).
#[test]
fn a_faller_on_a_head_who_steers_off_it_lands() {
    for radius in [RADIUS, RIDER] {
        for off in [0.15, 0.3, 0.45] {
            for wish in [OUT, ACROSS] {
                let (fall, man) = drop_on(radius, &[V::ZERO], off, wish);
                fall.lands_within(120, &man)
                    .unwrap_or_else(|why| panic!("{radius} m, {off} m off, {wish:?}: {why}"));
            }
        }
    }
}

/// A head is no ground (#309), so nobody comes to rest on one: he slides off it as off any face
/// too steep to stand on. With no intent, or steering back over it, he once stayed there for
/// good, not grounded.
#[test]
fn a_faller_on_a_head_slides_off_and_lands() {
    let mut held = Vec::new();
    for radius in [RADIUS, RIDER] {
        for off in [0.15, 0.3, 0.45] {
            for (name, wish) in [("no intent", V::ZERO), ("steering back over it", IN)] {
                let (fall, man) = drop_on(radius, &[V::ZERO], off, wish);
                if let Err(why) = fall.lands_within(120, &man) {
                    held.push(format!(
                        "head of {radius} m, {off} m off its axis, {name}: {why}"
                    ));
                }
            }
        }
    }
    none(&held);
}

/// Control: exactly over the middle of a head nothing leans, and he is balanced there until he
/// steers; a capsule's top has no face to run off along, as a mesh point has (#603).
#[test]
fn a_faller_balanced_on_a_head_leaves_it_when_he_steers() {
    for radius in [RADIUS, RIDER] {
        let (fall, man) = drop_on(radius, &[V::ZERO], 0.0, IN);
        fall.lands_within(180, &man)
            .unwrap_or_else(|why| panic!("{radius} m: {why}"));
    }
}

/// What still holds of that balance beside a wall: the man below stands against it, at the
/// offset, and the faller comes down exactly over him. Steering away from the wall he leaves the
/// head, and along it with the wall on his left; along it with the wall on his right he stays,
/// as he does steering into the wall. A character that meets another head-on sidesteps to its
/// right, which is into the wall here. So it was while heads were ground.
#[test]
fn a_faller_balanced_on_a_head_against_a_wall_leaves_it_only_steering_off_the_wall() {
    for gives_way in [false, true] {
        for (wish, leaves) in [(OUT, true), (-ACROSS, true), (ACROSS, false), (IN, false)] {
            let mut w = ground();
            wall(&mut w, 2, V::X, V::ZERO);
            let faller = soldier(&mut w, 10, RADIUS, V(RADIUS + OFFSET, 2.6, 0.0));
            let below = Man::standing(&mut w, 11, RADIUS, V(RADIUS + OFFSET, 0.0, 0.0));
            if !gives_way {
                root(&mut w, &below);
            }
            let mut men = [
                Man {
                    wish_when_held: Some(wish),
                    ..Man::new(faller, V::ZERO)
                },
                below,
            ];
            let fall = march(&mut w, &mut men, 600);
            if leaves {
                fall.lands_within(180, &men[0])
                    .unwrap_or_else(|why| panic!("gives way {gives_way}, {wish:?}: {why}"));
            } else {
                assert!(
                    fall.landed.is_none() && fall.feet.1 > 1.8,
                    "gives way {gives_way}, {wish:?}: {fall:?}"
                );
            }
        }
    }
}

/// Nor does a press toward the middle of a head keep him on it when the man below cannot give
/// way to it (a block stands at the offset behind him): the fall's share slides him down.
#[test]
fn a_faller_on_the_head_of_a_man_who_cannot_give_way_lands() {
    let mut held = Vec::new();
    for radius in [RADIUS, RIDER] {
        for off in [0.15, 0.3, 0.45] {
            let mut w = ground();
            w.add_body(Body::keyed(
                2,
                Shape::Box(V(0.5, 0.5, 2.0)),
                V(-(radius + OFFSET) - 0.5, 0.5, 0.0),
                0.0,
            ))
            .unwrap();
            let faller = soldier(&mut w, 10, RADIUS, V(off, 2.6, 0.0));
            let mut men = [
                Man {
                    wish_when_held: Some(IN),
                    ..Man::new(faller, V::ZERO)
                },
                Man::standing(&mut w, 11, radius, V::ZERO),
            ];
            if let Err(why) = march(&mut w, &mut men, 600).lands_within(120, &men[0]) {
                held.push(format!("head of {radius} m, {off} m off its axis: {why}"));
            }
        }
    }
    none(&held);
}

/// A man walks for three seconds toward the edge of a ledge 1.5 m up, where another of
/// `radius` stands below, `aside` of his way, with his head 0.3 m above the ledge. Returns the
/// most the walker rose in one move, how far above the ledge his feet got, and where and
/// whether grounded he ended.
fn walk_at_a_head(radius: f32, gives_way: bool, aside: f32) -> (f32, f32, V, bool) {
    walk_at_a_head_beyond((radius, gives_way), (1.5, 0.0, aside), None)
}

/// The same at a ledge `high`, the man below standing `beyond` farther from it than touching
/// it; the walker steers for `when_held` from the first tick on which something holds him in
/// the air.
fn walk_at_a_head_beyond(
    (radius, gives_way): (f32, bool),
    (high, beyond, aside): (f32, f32, f32),
    when_held: Option<V>,
) -> (f32, f32, V, bool) {
    let mut w = ground();
    w.add_body(Body::keyed(
        2,
        Shape::Box(V(2.0, high * 0.5, 2.0)),
        V(-2.0, high * 0.5, 0.0),
        0.0,
    ))
    .unwrap();
    let below = Man::standing(&mut w, 11, radius, V(radius + OFFSET + beyond, 0.0, aside));
    if !gives_way {
        root(&mut w, &below);
    }
    let walker = soldier(&mut w, 10, RADIUS, V(-1.0, high + OFFSET, 0.0));
    let mut men = [
        Man {
            grounded: true,
            wish_when_held: when_held,
            ..Man::new(walker, V::X)
        },
        below,
    ];
    let (mut rose, mut top) = (0.0f32, 0.0f32);
    for _ in 0..180 {
        let fall = march(&mut w, &mut men, 1);
        rose = rose.max(fall.drops[0]);
        top = top.max(fall.feet.1 - high);
    }
    (rose, top, feet(&w, walker), men[0].grounded)
}

/// Nor is a head a step: where the man below does not give way, the walker once stepped up
/// onto that head and stayed there, not grounded. He goes round a man, and round a rider's
/// wider top when it is not exactly in his way; he never rises.
#[test]
fn a_walker_does_not_step_onto_a_head() {
    for (radius, aside) in [(RADIUS, 0.0), (RADIUS, 0.05), (RIDER, 0.05), (RIDER, 0.2)] {
        let (rose, top, ends, grounded) = walk_at_a_head(radius, false, aside);
        assert!(
            rose < 0.02 && top < 0.02 && grounded && ends.1 < 0.01 && ends.0 > 4.0,
            "{radius} m, {aside} m aside: rose {rose} m in a move, feet up to {top} m over the \
             ledge, ends at {ends:?}"
        );
    }
}

/// What still holds: exactly head-on at a rider's wider top nothing leads the walker to either
/// side of it and he may not rise over it, so he stands at the edge of the ledge, grounded,
/// until he steers aside.
#[test]
fn a_walker_exactly_head_on_at_a_wider_head_stays_on_the_ledge() {
    let (rose, top, ends, grounded) = walk_at_a_head(RIDER, false, 0.0);
    assert!(
        rose < 0.02 && top < 0.02 && grounded && ends.0 < 0.0,
        "rose {rose} m in a move, feet up to {top} m over the ledge, ends at {ends:?}"
    );
}

/// Nor where the rider stands 0.3 m farther from the ledge, his head 0.05 or 0.15 m over it:
/// then the walker leaves the ledge and comes to rest between its edge and the head, 0.25 to
/// 0.29 m beyond the edge and not grounded. The line edge and head meet in is level there, as
/// the one a wall and a head meet in (below), and steering aside along it he comes down. (While
/// heads were ground he was held there too, not grounded, on the head or beside it, steering
/// aside or not.)
#[test]
fn a_walker_exactly_head_on_at_a_head_beyond_the_ledge_rests_there_until_he_steers_aside() {
    for high in [1.75, 1.65] {
        let (_, top, ends, grounded) =
            walk_at_a_head_beyond((RIDER, false), (high, 0.3, 0.0), None);
        assert!(
            !grounded && top < 0.02 && ends.0 > 0.24 && ends.0 < 0.3 && ends.1 > high - 0.2,
            "ledge {high} m: feet up to {top} m over it, ends at {ends:?}, grounded {grounded}"
        );
        let (_, top, ends, grounded) =
            walk_at_a_head_beyond((RIDER, false), (high, 0.3, 0.0), Some(ACROSS));
        assert!(
            grounded && top < 0.02 && ends.1 < 0.01,
            "ledge {high} m, steering aside: feet up to {top} m over it, ends at {ends:?}, \
             grounded {grounded}"
        );
    }
}

/// A man who gives way, as every soldier of Crusader's does, is pushed off by the walker, who
/// follows the push along the head's rounded top: up to 31 mm in a move and 34 mm over the
/// ledge in all, as before (the slide after a push keeps its share up the head). He never
/// stands on the head, and goes on over the edge.
#[test]
fn a_walker_pushes_a_head_that_gives_way_and_rises_little() {
    for radius in [RADIUS, RIDER] {
        for aside in [0.0, 0.05, 0.2] {
            let (rose, top, ends, grounded) = walk_at_a_head(radius, true, aside);
            assert!(
                rose < 0.035 && top < 0.04 && grounded && ends.1 < 0.01 && ends.0 > 4.0,
                "{radius} m, {aside} m aside: rose {rose} m in a move, feet up to {top} m over \
                 the ledge, ends at {ends:?}"
            );
        }
    }
}

/// A walker at a fence 0.3 m high and 4 cm thick on the edge of a terrace, behind which a man
/// may stand on the ground below with his head 0.55 m over the terrace. Returns the most the
/// walker rose in one move in three seconds.
fn walk_at_a_fence(man_behind: bool) -> f32 {
    const HIGH: f32 = 1.25;
    let mut w = ground();
    w.add_body(Body::keyed(
        2,
        Shape::Box(V(2.0, HIGH * 0.5, 2.0)),
        V(-2.0 + 0.04, HIGH * 0.5, 0.0),
        0.0,
    ))
    .unwrap();
    w.add_body(Body::keyed(
        3,
        Shape::Box(V(0.02, 0.15, 2.0)),
        V(0.02, HIGH + 0.15, 0.0),
        0.0,
    ))
    .unwrap();
    let walker = soldier(&mut w, 10, RADIUS, V(-1.0, HIGH + OFFSET, 0.0));
    let mut men = vec![Man {
        grounded: true,
        ..Man::new(walker, V::X)
    }];
    if man_behind {
        let below = Man::standing(&mut w, 11, RADIUS, V(0.04 + RADIUS + OFFSET, 0.0, 0.0));
        root(&mut w, &below);
        men.push(below);
    }
    (0..180).fold(0.0f32, |rose, _| {
        rose.max(march(&mut w, &mut men, 1).drops[0])
    })
}

/// Nor where the walker runs into something static and the place to step onto is a head: the
/// fence is in his way, the head behind it is what a step would land on, and the step-up's
/// landing test refuses it as it refuses the head the walker above runs into. (Without that
/// test three tests here fail: this one and the two above of a walker at a head, the one who
/// does not step onto it and the one who pushes it and rises little.) Control: with nobody
/// behind the fence he tries its top, 54 mm up.
#[test]
fn a_walker_at_a_fence_does_not_step_onto_the_head_behind_it() {
    let rose = walk_at_a_fence(true);
    assert!(rose < 0.02, "rose {rose} m in a move");
    let rose = walk_at_a_fence(false);
    assert!(rose > 0.04, "rose {rose} m in a move");
}

/// Two men 0.82 m apart (Crusader's room between friends) make a saddle: a faller who comes
/// down in its middle touches both heads and is physically held between them, so he may stay,
/// not grounded. What must hold either way: he does not sink between the two, and steering out
/// of the saddle he leaves it and lands.
#[test]
fn a_faller_between_two_heads_stays_above_them_or_lands() {
    let saddle = [V(0.0, 0.0, 0.41), V(0.0, 0.0, -0.41)];
    for off in [0.0, 0.15, 0.3, 0.45] {
        let (fall, _) = drop_on(RADIUS, &saddle, off, V::ZERO);
        assert!(
            fall.landed.is_some() || fall.feet.1 > 1.6,
            "{off} m off: {fall:?}"
        );
        for wish in [OUT, IN] {
            let (fall, man) = drop_on(RADIUS, &saddle, off, wish);
            fall.lands_within(120, &man)
                .unwrap_or_else(|why| panic!("{off} m off, {wish:?}: {why}"));
        }
    }
}

// ---- C2: a head beside a wall, a ledge or another head ----
//
// A head is a face too steep to stand on, so a faller slides off it: into the wall or the other
// head beside it, which leads him back. No crease rule joins a character to anything, so each
// pass meets the other surface at once. What the used-up passes leave is cast along the line the
// two meet in, which falls away beside the head unless he is exactly where it is level.

/// Makes `man` one who does not give way to a push.
fn root(w: &mut World, man: &Man) {
    let stands = CharacterSettings {
        max_push: None,
        ..settings()
    };
    w.add_character(man.id, stands).unwrap();
}

/// A wall whose upright face is the plane x = 0 and faces +X, a man of `radius` standing with
/// his axis `from` it, and a faller dropped with his feet 2.6 m up at the offset to the wall,
/// `along` it from the man, in Crusader's loop for ten seconds. He steers for `wish` from the
/// start, or `when_held` only once something holds him.
fn drop_beside_a_wall(
    (radius, gives_way): (f32, bool),
    from: f32,
    along: f32,
    (wish, when_held): (V, bool),
) -> (Fall, Man) {
    let mut w = ground();
    wall(&mut w, 2, V::X, V::ZERO);
    let faller = soldier(&mut w, 10, RADIUS, V(RADIUS + OFFSET, 2.6, along));
    let below = Man::standing(&mut w, 11, radius, V(from, 0.0, 0.0));
    if !gives_way {
        root(&mut w, &below);
    }
    let faller = if when_held {
        Man {
            wish_when_held: Some(wish),
            ..Man::new(faller, V::ZERO)
        }
    } else {
        Man::new(faller, wish)
    };
    let mut men = [faller, below];
    let fall = march(&mut w, &mut men, 600);
    (fall, men[0])
}

/// Men on foot and riders, how far their axes stand from the wall or the ledge, and how far
/// along it from them the faller comes down.
const BESIDE: [(f32, [f32; 3]); 2] = [(RADIUS, [0.5, 0.6, 0.9]), (RIDER, [0.75, 0.9, 1.1])];
const ALONG: [f32; 3] = [0.05, 0.1, 0.2];

/// Falls beside a wall onto each man of `BESIDE`, who gives way or not, under each of
/// `steers`: those not on the ground within `ticks`, described.
fn held_beside_a_wall(steers: &[(&str, V, bool)], ticks: usize) -> Vec<String> {
    let mut held = Vec::new();
    for gives_way in [false, true] {
        for (radius, froms) in BESIDE {
            for from in froms {
                for along in ALONG {
                    for &(name, wish, when_held) in steers {
                        let (fall, man) =
                            drop_beside_a_wall((radius, gives_way), from, along, (wish, when_held));
                        if let Err(why) = fall.lands_within(ticks, &man) {
                            held.push(format!(
                                "man of {radius} m {from} m from the wall, gives way \
                                 {gives_way}, faller {along} m along it, {name}: {why}"
                            ));
                        }
                    }
                }
            }
        }
    }
    held
}

/// Steering at the man below from the start, a faller came down past his head within 105
/// ticks while a head was ground to slide on. As a face too steep it sent him into the wall,
/// where a cast straight down met the head's top: 15 of these 36 never landed and 9 more took
/// 200 to 599 ticks. Now none takes more than 36.
#[test]
fn a_faller_between_a_wall_and_a_head_who_steers_at_the_man_lands() {
    none(&held_beside_a_wall(
        &[("steering at him", V::X, false)],
        120,
    ));
}

/// With no wish at all, or steering at the man only once he is held, a faller between a wall
/// and a head stayed there for good while the head was ground (non-slip), and as a steep face
/// too. The line wall and head meet in leads down beside the head.
#[test]
fn a_faller_between_a_wall_and_a_head_slides_down_beside_it() {
    let steers = [
        ("no wish", V::ZERO, false),
        ("steering at him once held", V::X, true),
    ];
    none(&held_beside_a_wall(&steers, 60));
}

/// Control, and what still holds: exactly in the plane through the man's axis square to the
/// wall, that line is level and nothing leans out of the plane. He is wedged between wall and
/// head as in a level crease, until he steers along the wall.
#[test]
fn a_faller_wedged_square_between_a_wall_and_a_head_rests_until_he_steers_along_the_wall() {
    for (radius, froms) in BESIDE {
        for from in froms {
            let (fall, _) = drop_beside_a_wall((radius, false), from, 0.0, (V::ZERO, false));
            assert!(
                fall.landed.is_none() && fall.feet.1 > 1.3,
                "{radius} m, {from} m from the wall: {fall:?}"
            );
            for wish in [ACROSS, -ACROSS] {
                let (fall, man) = drop_beside_a_wall((radius, false), from, 0.0, (wish, true));
                fall.lands_within(120, &man).unwrap_or_else(|why| {
                    panic!("{radius} m, {from} m from the wall, {wish:?}: {why}")
                });
            }
        }
    }
}

/// A ledge 3 m high whose face is the plane x = 0, a man of `radius` standing `from` it at its
/// foot, and a walker who walks off it at `speed` m/s, `along` the face from the man. Returns
/// the tick, counted from his first step, on which the walker was on the ground below.
fn walk_off_a_ledge(
    (radius, gives_way): (f32, bool),
    from: f32,
    along: f32,
    speed: f32,
) -> Result<usize, String> {
    const HIGH: f32 = 3.0;
    let mut w = ground();
    w.add_body(Body::keyed(
        2,
        Shape::Box(V(2.0, HIGH * 0.5, 4.0)),
        V(-2.0, HIGH * 0.5, 0.0),
        0.0,
    ))
    .unwrap();
    let below = Man::standing(&mut w, 11, radius, V(from, 0.0, 0.0));
    if !gives_way {
        root(&mut w, &below);
    }
    let walker = soldier(&mut w, 10, RADIUS, V(-0.5, HIGH + OFFSET, along));
    let mut men = [
        Man {
            grounded: true,
            ..Man::new(walker, V::X * (speed / SPEED))
        },
        below,
    ];
    // `march` ends on the first grounded tick: to the edge tick by tick.
    let mut walked = 0;
    while men[0].grounded && walked < 300 {
        march(&mut w, &mut men, 1);
        walked += 1;
    }
    let fall = march(&mut w, &mut men, 600);
    match fall.landed {
        // Grounded within the ground prediction of 5 cm: the fall's last move may end above it.
        Some(tick) if fall.feet.1 < 0.1 => Ok(walked + tick),
        _ => Err(format!(
            "{} with the feet {:.4} m up at ({:.3}, {:.3}), held for {} ticks in a row",
            if men[0].grounded {
                "grounded"
            } else {
                "not grounded"
            },
            fall.feet.1,
            fall.feet.0,
            fall.feet.2,
            fall.held
        )),
    }
}

/// So too a man who walks off a ledge slowly, onto the head of another at its foot: the ledge's
/// face is the wall. All of these landed while a head was ground; as a steep face it kept 22
/// of the 72 from the ground.
#[test]
fn a_walker_off_a_ledge_onto_a_man_at_its_foot_lands() {
    let mut held = Vec::new();
    for gives_way in [false, true] {
        for (radius, _) in BESIDE {
            for from in [radius + OFFSET, 0.8, 1.0] {
                for along in ALONG {
                    for speed in [0.4, 1.0] {
                        let man = (radius, gives_way);
                        if let Err(why) = walk_off_a_ledge(man, from, along, speed) {
                            held.push(format!(
                                "man of {radius} m {from} m from the ledge, gives way \
                                 {gives_way}, walker {along} m along it at {speed} m/s: {why}"
                            ));
                        }
                    }
                }
            }
        }
    }
    none(&held);
}

/// Two men who do not give way standing `apart` on the Z axis, and a faller dropped with his
/// feet 2.6 m up `off` their line, in Crusader's loop for ten seconds.
fn drop_between(apart: f32, off: f32, (wish, when_held): (V, bool)) -> (Fall, Man) {
    let mut w = ground();
    let faller = soldier(&mut w, 10, RADIUS, V(off, 2.6, 0.0));
    let faller = if when_held {
        Man {
            wish_when_held: Some(wish),
            ..Man::new(faller, V::ZERO)
        }
    } else {
        Man::new(faller, wish)
    };
    let mut men = vec![faller];
    for (key, z) in [(11, apart * 0.5), (12, -apart * 0.5)] {
        let man = Man::standing(&mut w, key, RADIUS, V(0.0, 0.0, z));
        root(&mut w, &man);
        men.push(man);
    }
    let fall = march(&mut w, &mut men, 600);
    (fall, men[0])
}

/// From Crusader's room between friends to where a man just falls through.
const APART: [f32; 5] = [0.82, 0.95, 1.05, 1.15, 1.25];

/// Falls between two men each of `APART`, each of `ALONG` off their line, under each of
/// `steers`: those not on the ground within `ticks`, described.
fn held_between_two_men(steers: &[(&str, V, bool)], ticks: usize) -> Vec<String> {
    let mut held = Vec::new();
    for apart in APART {
        for off in ALONG {
            for &(name, wish, when_held) in steers {
                let (fall, man) = drop_between(apart, off, (wish, when_held));
                if let Err(why) = fall.lands_within(ticks, &man) {
                    held.push(format!(
                        "men {apart} m apart, {off} m off their line, {name}: {why}"
                    ));
                }
            }
        }
    }
    held
}

/// Between two men who stand, steering at one of them from the start: he landed within 84
/// ticks while heads were ground, and as steep faces they held 7 of these 15.
#[test]
fn a_faller_between_two_heads_who_steers_at_one_lands() {
    none(&held_between_two_men(
        &[("steering at one", ACROSS, false)],
        90,
    ));
}

/// With no wish, or steering only once held, he stayed between them for good while heads were
/// ground. The line two heads meet in leads down beside both.
#[test]
fn a_faller_between_two_heads_off_their_line_slides_down() {
    let steers = [
        ("no wish", V::ZERO, false),
        ("steering at one once held", ACROSS, true),
        ("steering away once held", OUT, true),
    ];
    none(&held_between_two_men(&steers, 60));
}

/// Control, and what still holds: exactly on the line between the two that line is level. He
/// rests on both heads until he steers off it.
#[test]
fn a_faller_exactly_between_two_heads_rests_until_he_steers_off_their_line() {
    for apart in APART {
        let (fall, _) = drop_between(apart, 0.0, (V::ZERO, false));
        assert!(
            fall.landed.is_none() && fall.feet.1 > 1.3,
            "{apart} m apart: {fall:?}"
        );
        for wish in [OUT, IN] {
            let (fall, man) = drop_between(apart, 0.0, (wish, true));
            fall.lands_within(120, &man)
                .unwrap_or_else(|why| panic!("{apart} m apart, {wish:?}: {why}"));
        }
    }
}

// ---- C3: a cup of three surfaces ----

/// A wall whose upright face is the plane x = 0, a rank of two men standing 0.82 m apart
/// (Crusader's room between friends) with their axes 0.5 m from it, and a faller dropped with
/// his feet 2.6 m up at the offset to the wall, `along` it from the middle between the two, in
/// Crusader's loop for ten seconds. He steers for `wish` once something holds him.
fn drop_into_a_cup(gives_way: bool, along: f32, wish: V) -> (Fall, Man) {
    let mut w = ground();
    wall(&mut w, 2, V::X, V::ZERO);
    let faller = soldier(&mut w, 10, RADIUS, V(RADIUS + OFFSET, 2.6, along));
    let mut men = vec![Man {
        wish_when_held: Some(wish),
        ..Man::new(faller, V::ZERO)
    }];
    for (key, z) in [(11, 0.41), (12, -0.41)] {
        let man = Man::standing(&mut w, key, RADIUS, V(0.5, 0.0, z));
        if !gives_way {
            root(&mut w, &man);
        }
        men.push(man);
    }
    let fall = march(&mut w, &mut men, 600);
    (fall, men[0])
}

/// What still holds, and is no balance: the two heads and the wall make a cup, three surfaces
/// none of which he can stand on, with no line of two that leads down out of it. While the men
/// stand (they do not give way to a push) a faller who comes down within 0.4 m of its middle
/// settles into it, 1.62 m up and not grounded, and no steering takes him out again: each way
/// out leads up over a head, which is no ground to walk on. (While heads were ground he stayed
/// where he came down too, unless he steered at the men from within 0.3 m of the middle: then he
/// walked over their heads and was on the ground beyond them after 73 to 90 ticks.) A cup of three or four heads in a block of
/// men holds him the same way.
///
/// Men who give way, as every soldier of Crusader's does, are pushed apart by a faller who
/// comes down off the middle, and he lands. Of 102 such falls (17 places up to 0.4 m off the
/// middle, six ways to steer) 95 were on the ground within 53 ticks and 7
/// stayed up: 3 exactly in the middle, where he pushes neither man, and 4 where the men had
/// given way a little and held him lower. While heads were ground 79 of them stayed up.
#[test]
fn a_faller_in_a_cup_of_two_heads_and_a_wall_stays_until_the_men_give_way() {
    let middle = V(RADIUS + OFFSET, 1.6242, 0.0);
    for along in [0.0, 0.1, -0.2, 0.4] {
        for wish in [V::ZERO, OUT, ACROSS, -ACROSS] {
            let (fall, _) = drop_into_a_cup(false, along, wish);
            assert!(
                fall.landed.is_none() && (fall.feet - middle).length() < 1e-3,
                "men who stand, {along} m along the wall, {wish:?}: {fall:?}"
            );
        }
    }
    for along in [0.05, 0.1, 0.2] {
        for wish in [V::ZERO, OUT, ACROSS, -ACROSS] {
            let (fall, man) = drop_into_a_cup(true, along, wish);
            fall.lands_within(60, &man).unwrap_or_else(|why| {
                panic!("men who give way, {along} m along the wall, {wish:?}: {why}")
            });
        }
    }
}

/// Two walls whose upright faces are the planes x = 0 and z = 0 (the first alone unless
/// `corner`), one man of `radius` standing on the corner's diagonal with his axis `apart` from
/// the faller's, and a faller dropped with his feet 2.6 m up at the offset to both faces, in
/// Crusader's loop for fifteen seconds. He steers for `wish` from the start, or `when_held`
/// only once something holds him. Returns also how far along the ground the man below was
/// moved.
fn drop_into_a_corner(
    (radius, gives_way): (f32, bool),
    apart: f32,
    (wish, when_held): (V, bool),
    corner: bool,
) -> (Fall, Man, f32) {
    let mut w = ground();
    wall(&mut w, 2, V::X, V(0.0, 0.0, 2.0));
    if corner {
        wall(&mut w, 3, V::Z, V(2.0, 0.0, 0.0));
    }
    let stands = V(RADIUS + OFFSET, 0.0, RADIUS + OFFSET) + V(1.0, 0.0, 1.0).unit() * apart;
    let faller = soldier(&mut w, 10, RADIUS, V(RADIUS + OFFSET, 2.6, RADIUS + OFFSET));
    let below = Man::standing(&mut w, 11, radius, stands);
    if !gives_way {
        root(&mut w, &below);
    }
    let faller = if when_held {
        Man {
            wish_when_held: Some(wish),
            ..Man::new(faller, V::ZERO)
        }
    } else {
        Man::new(faller, wish)
    };
    let mut men = [faller, below];
    let fall = march(&mut w, &mut men, 900);
    let moved = feet(&w, below.id) - stands;
    (fall, men[0], V(moved.0, 0.0, moved.2).length())
}

/// What still holds too, and is the cup Crusader's battles show (a man who jumps at the corner
/// of a tower and a wall while a rider presses in under him): a wall corner and ONE head. The
/// two walls let him go straight down only, and there is the head. Control: beside one wall
/// alone the same fall slides down beside the head and is on the ground within 33 ticks.
///
/// While the man below stands (he does not give way to a push), no steering takes the faller
/// out. And here a man who gives way does not free him by himself, as the men of a rank do:
/// only the level share of a move toward another character pushes it, and the descent down the
/// corner has none. So with no wish, or steering into the corner, he stays for good and the man
/// below is not moved at all. Steering at the man or along a wall he pushes him away by what a
/// held man steers with, 0.83 mm a tick, and comes down when the man is clear of him: after 254
/// ticks beside a man on foot 0.45 m away and 432 beside a rider 0.6 m away steering at him,
/// after 349 and 603 steering along a wall (51 to 890 over the distances scanned, 0.2 to 0.8 m).
/// While heads were ground he stayed up under each of these steerings too, for the twenty
/// seconds measured.
#[test]
fn a_faller_in_a_wall_corner_on_one_head_stays_until_he_steers_at_a_man_who_gives_way() {
    let diagonal = V(1.0, 0.0, 1.0).unit();
    let corner = RADIUS + OFFSET;
    let stays = |fall: &Fall| {
        fall.landed.is_none()
            && fall.feet.1 > 1.5
            && (V(fall.feet.0, 0.0, fall.feet.2) - V(corner, 0.0, corner)).length() < 1e-3
    };
    for (radius, apart) in [(RADIUS, 0.45), (RIDER, 0.6)] {
        for gives_way in [false, true] {
            let (fall, man, _) =
                drop_into_a_corner((radius, gives_way), apart, (V::ZERO, false), false);
            fall.lands_within(40, &man).unwrap_or_else(|why| {
                panic!("one wall, man of {radius} m, gives way {gives_way}: {why}")
            });
        }
        for steer in [
            (V::ZERO, false),
            (-diagonal, false),
            (diagonal, false),
            (diagonal, true),
            (ACROSS, true),
            (OUT, true),
        ] {
            let (fall, _, moved) = drop_into_a_corner((radius, false), apart, steer, true);
            assert!(
                stays(&fall) && moved < 1e-6,
                "a man of {radius} m who stands, {steer:?}: {fall:?}"
            );
        }
        for steer in [(V::ZERO, false), (-diagonal, false)] {
            let (fall, _, moved) = drop_into_a_corner((radius, true), apart, steer, true);
            assert!(
                stays(&fall) && moved < 1e-6,
                "a man of {radius} m who gives way, {steer:?}: moved him {moved} m, {fall:?}"
            );
        }
        for steer in [(diagonal, true), (ACROSS, true), (OUT, true)] {
            let (fall, man, moved) = drop_into_a_corner((radius, true), apart, steer, true);
            fall.lands_within(660, &man).unwrap_or_else(|why| {
                panic!("a man of {radius} m who gives way, {steer:?}: {why}")
            });
            assert!(moved > 0.15, "{radius} m, {steer:?}: moved him {moved} m");
        }
    }
}

// ---- A step-up on a move's last pass ----

const STEP_UP: Autostep = Autostep {
    max_height: 0.45,
    min_width: 0.2,
};

/// The first move of a walker who stands grounded at `at` and walks for `wish` at full speed,
/// and the tick after it on which he stands on something 0.3 m high, within ten.
fn step_from(w: &mut World, walker: BodyId, wish: V) -> (CharacterMoveResult, Option<usize>) {
    let mut men = [Man {
        grounded: true,
        vel: wish * SPEED,
        ..Man::new(walker, wish)
    }];
    let mut out = Vec::new();
    let step = men[0].intend();
    assert_eq!(step.autostep, Some(STEP_UP));
    w.move_characters(&[step], &mut out).unwrap();
    men[0].settle(&out[0]);
    let on_the_step = (0..10).find(|_| {
        march(w, &mut men, 1);
        men[0].grounded && (feet(w, walker).1 - (0.3 + OFFSET)).abs() < 1e-4
    });
    (out[0], on_the_step)
}

/// A step-up lifts the character and leaves the lift as a descent for the next pass, which
/// sets him down on the step. When the step-up is a move's last pass nothing sets him down: he
/// keeps the lift and walks on over the step (how a man in a press, his passes used up on his
/// neighbours, gets onto a step at all). The cast of what used-up passes leave of a descent
/// once took the lift for one and put him back down on the step's rounded edge, where he hung or
/// slid back: a move that stepped up casts nothing more.
///
/// Crusader's four passes: a man walks along a wall into the corner it makes with a buttress
/// turned 20° out of it, where a step 0.3 m high begins 5 mm ahead. Ground, wall, buttress and
/// riser each use up a pass. He kept 0.272 m of lift and stood on the step 3 ticks later; put
/// back down he kept 0.152 m and was back on the ground.
#[test]
fn a_step_up_on_the_last_pass_of_a_move_keeps_its_lift() {
    let reach = RADIUS + OFFSET;
    let turn = 20f32.to_radians();
    let buttress = V(-libm::sinf(turn), 0.0, libm::cosf(turn));
    let mut w = ground();
    wall(&mut w, 3, V::Z, V(0.0, 0.0, -reach));
    wall(&mut w, 4, buttress, buttress * -reach);
    w.add_body(Body::keyed(
        2,
        Shape::Box(V(1.0, 0.15, 3.0)),
        V(reach + 0.005 + 1.0, 0.15, 0.0),
        0.0,
    ))
    .unwrap();
    let walker = soldier(&mut w, 10, RADIUS, V(0.0, OFFSET, 0.0));
    let (moved, on_the_step) = step_from(&mut w, walker, V(1.0, 0.0, -0.3).unit());
    assert!(
        moved.contacts == 4 && moved.translation.1 > 0.26,
        "the move of the step-up: {moved:?}"
    );
    assert!(on_the_step.is_some(), "feet at {:?}", feet(&w, walker));
}

/// The same with two passes a move and nothing but a riser in the way: the ground uses up the
/// first pass, the riser the second. He kept 0.277 m of lift and stood on the step 3 ticks
/// later; put back down he kept 0.174 m and hung on the edge for 38 ticks.
#[test]
fn a_step_up_on_the_last_of_two_passes_keeps_its_lift() {
    let mut w = ground();
    w.add_body(Body::keyed(
        2,
        Shape::Box(V(1.0, 0.15, 2.0)),
        V(1.0, 0.15, 0.0),
        0.0,
    ))
    .unwrap();
    let walker = soldier(&mut w, 10, RADIUS, V(-(RADIUS + OFFSET), OFFSET, 0.0));
    let two_passes = CharacterSettings {
        max_slides: 2,
        ..settings()
    };
    w.add_character(walker, two_passes).unwrap();
    let (moved, on_the_step) = step_from(&mut w, walker, V::X);
    assert!(
        moved.contacts == 2 && moved.translation.1 > 0.26,
        "the move of the step-up: {moved:?}"
    );
    assert!(on_the_step.is_some(), "feet at {:?}", feet(&w, walker));
}

/// Nor does the lift depend on how hard the walker presses down. With two passes a move and a
/// press of 50 mm instead of Crusader's 4 mm, the cast took back 50 mm of every step-up's lift,
/// by as much as the move asked to descend: the walker came to rest on the step's rounded edge,
/// 0.19 m up, for good. He walks on over the step as he always did.
#[test]
fn a_walker_who_presses_down_hard_walks_on_over_a_riser() {
    let mut w = ground();
    let step = w
        .add_body(Body::keyed(
            2,
            Shape::Box(V(5.0, 0.15, 2.0)),
            V(5.0, 0.15, 0.0),
            0.0,
        ))
        .unwrap();
    let walker = soldier(&mut w, 10, RADIUS, V(-0.5, OFFSET, 0.0));
    let two_passes = CharacterSettings {
        max_slides: 2,
        ..settings()
    };
    w.add_character(walker, two_passes).unwrap();
    let mut out = Vec::new();
    for _ in 0..120 {
        let walk = CharacterMove {
            body: walker,
            desired: V(3.2 * DT, -0.05, 0.0),
            exclude: None,
            autostep: Some(STEP_UP),
        };
        w.move_characters(&[walk], &mut out).unwrap();
    }
    let ends = feet(&w, walker);
    assert!(
        out[0].grounded
            && out[0].support == Some(step)
            && (ends.1 - (0.3 + OFFSET)).abs() < 1e-4
            && ends.0 > 5.0,
        "ends at {ends:?}: {:?}",
        out[0]
    );
}

/// The first move of a man who stands at a riser 0.3 m high and starts to walk at it, pressing
/// down by `press`, with another who does not give way touching him from behind, 0.2 m aside.
fn start_at_a_riser_with_a_man_behind(press: f32) -> CharacterMoveResult {
    let reach = RADIUS + OFFSET;
    let mut w = ground();
    w.add_body(Body::keyed(
        2,
        Shape::Box(V(5.0, 0.15, 2.0)),
        V(5.0, 0.15, 0.0),
        0.0,
    ))
    .unwrap();
    let walker = soldier(&mut w, 10, RADIUS, V(-reach, OFFSET, 0.0));
    let between = RADIUS + reach;
    let back = libm::sqrtf(between * between - 0.2 * 0.2);
    let behind = Man::standing(&mut w, 11, RADIUS, V(-reach - back, 0.0, 0.2));
    root(&mut w, &behind);
    touches(&w, walker, &[behind.id]);
    let walk = CharacterMove {
        body: walker,
        // What Crusader's man walks in his first tick from rest.
        desired: V(22.0 * DT * DT, -press, 0.0),
        exclude: None,
        autostep: Some(STEP_UP),
    };
    let mut out = Vec::new();
    w.move_characters(&[walk], &mut out).unwrap();
    out[0]
}

/// A step-up on an earlier pass keeps what the passes after it leave of its lift. The ground
/// uses up the first pass and the riser the second, which steps up; the third sets him down on
/// the step's rounded edge and the fourth slides him back down it into the man behind. That
/// uses up the passes with a descent left over, and the cast of what used-up passes leave once
/// took it: down along the line the edge and the man meet in, by as much as the move asked to
/// descend, so that a man in a press sank a little farther back with every step-up he tried
/// (4 mm a move under Crusader's press). What he keeps is what the passes leave, however hard he
/// presses down.
#[test]
fn a_step_up_on_an_earlier_pass_keeps_what_the_passes_leave_of_its_lift() {
    let moved = start_at_a_riser_with_a_man_behind(0.004);
    assert!(
        moved.contacts == 4 && moved.translation.1 > 0.0 && moved.translation.1 < 0.05,
        "the move of the step-up: {moved:?}"
    );
    for press in [0.001, 0.02, 0.05] {
        let pressed = start_at_a_riser_with_a_man_behind(press);
        assert!(
            (pressed.translation - moved.translation).length() < 1e-6,
            "pressing down by {press} m: {pressed:?}, by 0.004 m: {moved:?}"
        );
    }
}

/// Six ranks of six men, `room` apart with every other rank `stagger` aside, walk at 3.2 m/s
/// against a step `high`, moved as Crusader moves them, for fifteen seconds. Returns how many
/// of them ever stood grounded on the step.
fn climbers(high: f32, room: f32, stagger: f32) -> usize {
    let mut w = ground();
    let step = w
        .add_body(Body::keyed(
            2,
            Shape::Box(V(10.0, high * 0.5, 20.0)),
            V(10.0, high * 0.5, 0.0),
            0.0,
        ))
        .unwrap();
    let mut men = Vec::new();
    for rank in 0..6 {
        for file in 0..6 {
            let at = V(
                -1.0 - room * rank as f32,
                0.0,
                room * (file as f32 - 2.5) + stagger * (rank % 2) as f32,
            );
            let mut man = Man::standing(&mut w, 100 + rank * 6 + file, RADIUS, at);
            man.wish = V::X * 0.8;
            men.push(man);
        }
    }
    let mut climbed = vec![false; men.len()];
    let (mut moves, mut out) = (Vec::new(), Vec::new());
    for _ in 0..900 {
        moves.clear();
        moves.extend(men.iter_mut().map(Man::intend));
        w.move_characters_parallel(&moves, &mut out).unwrap();
        for ((man, result), climbed) in men.iter_mut().zip(&out).zip(&mut climbed) {
            man.settle(result);
            *climbed |= result.grounded && result.support == Some(step);
        }
    }
    climbed.iter().filter(|climbed| **climbed).count()
}

/// A crowd gets onto a low step by such step-ups: one man alone, his passes not used up, is set
/// down on the step's rounded edge and slides back (an older gap). Of 288 men in eight crowds
/// 116 got onto steps of 0.3 and 0.4 m before any of this (61 and 55); 49 while the lift was
/// taken back; 107 now (38 and 69). The count moves with any change to a crowd's motion, so the
/// bound is far from all of these.
#[test]
fn a_crowd_gets_onto_a_low_step() {
    let mut climbed = 0;
    for high in [0.3, 0.4] {
        for (room, stagger) in [(0.82, 0.0), (0.82, 0.41), (0.7, 0.0), (1.0, 0.3)] {
            climbed += climbers(high, room, stagger);
        }
    }
    assert!(climbed > 75, "{climbed} of 288 men got onto the step");
}

// ---- A crowd over rolling ground ----

/// One of the two calls that move a batch of characters.
type Batch = fn(&mut World, &[CharacterMove], &mut Vec<CharacterMoveResult>);

/// `side` ranks of `side` men, `room` apart, walk +X at `speed` m/s for 400 ticks over rolling
/// ground, moved as Crusader moves them: a heightfield of 0.5 m cells, at column `c` and row `r`
/// `amplitude * sin(0.9 c) * cos(0.7 r)` high (0.6 m: its steepest facets 46 degrees). `batch`
/// is the call that moves them: `World::move_characters`, or `move_characters_parallel`, which
/// is Crusader's and moves a crowd a little differently. Returns the mean way they made along
/// X, in metres.
fn way_over_rolling_ground(
    amplitude: f32,
    side: usize,
    room: f32,
    speed: f32,
    batch: Batch,
) -> f32 {
    const CELL: f32 = 0.5;
    const COLUMNS: usize = 141;
    const ROWS: usize = 61;
    let origin = V(-10.0, 0.0, -15.0);
    let height = |c: f32, r: f32| amplitude * libm::sinf(0.9 * c) * libm::cosf(0.7 * r);
    let mut w = World::new(Config {
        gravity: V::ZERO,
        ..Config::default()
    })
    .unwrap();
    w.add_heightfield(
        HeightfieldDesc {
            origin,
            cell_size: (CELL, CELL),
            columns: COLUMNS,
            rows: ROWS,
            heights: (0..COLUMNS * ROWS)
                .map(|k| height((k % COLUMNS) as f32, (k / COLUMNS) as f32))
                .collect(),
            removed_cells: None,
            material: Default::default(),
        },
        Some(1),
    )
    .unwrap();
    let mut men = Vec::new();
    for rank in 0..side {
        for file in 0..side {
            let (x, z) = (
                -room * rank as f32,
                room * (file as f32 - 0.5 * (side - 1) as f32),
            );
            // Clear of the ground, wherever it leans: he falls the rest.
            let over = height((x - origin.0) / CELL, (z - origin.2) / CELL) + amplitude + 0.2;
            let key = (100 + rank * side + file) as u64;
            let id = soldier(&mut w, key, RADIUS, V(x, over, z));
            men.push((Man::new(id, V::X * (speed / SPEED)), x));
        }
    }
    let (mut moves, mut out) = (Vec::new(), Vec::new());
    for _ in 0..400 {
        moves.clear();
        moves.extend(men.iter_mut().map(|(man, _)| man.intend()));
        batch(&mut w, &moves, &mut out);
        for ((man, _), result) in men.iter_mut().zip(&out) {
            man.settle(result);
        }
    }
    let way: f32 = men
        .iter()
        .map(|(man, from)| {
            let at = feet(&w, man.id);
            assert!(
                at.1 > -amplitude - 0.1,
                "he fell through the ground: {at:?}"
            );
            at.0 - from
        })
        .sum();
    way / men.len() as f32
}

/// A crowd makes its way over rolling ground by step-ups too: where a walker runs into a
/// neighbour he only grazes, the step-up test looks past that neighbour, and where static
/// ground rises there he is lifted onto it. The slide once refused every step-up at another
/// character, though only one that would land on a head is to be refused (the step-up's own
/// landing test does that). Mean way in 400 ticks at 5.6 m/s, ranks 0.7 and 0.82 m apart, before
/// any of this / with that refusal / now: moved by `move_characters` 14.18 and 14.18 m / 5.93
/// and 9.29 m / 14.18 and 14.63 m; moved by `move_characters_parallel`, as Crusader moves them,
/// 12.08 and 15.37 m / 5.44 and 9.65 m / 14.76 and 15.37 m. One man alone walks the same way
/// with either rule.
#[test]
fn a_crowd_makes_its_way_over_rolling_ground() {
    let batches: [(&str, Batch); 2] = [
        ("move_characters", |w, moves, out| {
            w.move_characters(moves, out).unwrap();
        }),
        ("move_characters_parallel", |w, moves, out| {
            w.move_characters_parallel(moves, out).unwrap();
        }),
    ];
    for (name, batch) in batches {
        for room in [0.7, 0.82] {
            let way = way_over_rolling_ground(0.6, 6, room, 5.6, batch);
            assert!(
                way > 11.5,
                "{name}, {room} m apart: {way} m of way on average"
            );
        }
    }
}
