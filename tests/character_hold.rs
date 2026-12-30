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
//!    grounded. This one is open, its test ignored: a consumer must be able to repeat a move's
//!    `grounded` with its own support cast, so the grounded test cannot change before the engine
//!    offers its test as a query.
//! C. Heads: another character's rounded top was walkable ground for the slide, but only static
//!    bodies ground a character (#309).
//!
//! Each test names the hold it pins; the controls around them passed before. Not covered here,
//! because it is no defect: a level crease between two too-steep static faces holds a falling
//! character (`tests/character_crease.rs`).
use physics_engine::{
    BodyId,
    approximate::{
        Autostep, Body, CharacterMove, CharacterMoveResult, CharacterSettings, Config, Quaternion,
        QueryFilter, QueryPose, Shape, Vector as V, World,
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

/// Nor is a head a step: a man walking toward the edge of a ledge 1.5 m up, where another who
/// does not give way stands below with his head 0.3 m above the ledge, once stepped up onto
/// that head. He goes round a man, or stops at a rider's wider top; he never rises.
#[test]
fn a_walker_does_not_step_onto_a_head() {
    for radius in [RADIUS, RIDER] {
        let mut w = ground();
        w.add_body(Body::keyed(
            2,
            Shape::Box(V(2.0, 0.75, 2.0)),
            V(-2.0, 0.75, 0.0),
            0.0,
        ))
        .unwrap();
        let below = Man::standing(&mut w, 11, radius, V(radius + OFFSET, 0.0, 0.0));
        let stands = CharacterSettings {
            max_push: None,
            ..settings()
        };
        w.add_character(below.id, stands).unwrap();
        let walker = soldier(&mut w, 10, RADIUS, V(-1.0, 1.5 + OFFSET, 0.0));
        let mut men = [
            Man {
                grounded: true,
                ..Man::new(walker, V::X)
            },
            below,
        ];
        let (mut rose, mut top) = (0.0f32, 0.0f32);
        for _ in 0..180 {
            let fall = march(&mut w, &mut men, 1);
            rose = rose.max(fall.drops[0]);
            top = top.max(fall.feet.1);
        }
        assert!(
            men[0].grounded && rose < 0.02 && top < 1.5 + 0.02,
            "{radius} m: rose {rose} m in a move, feet up to {top} m, ends at {:?}",
            feet(&w, walker)
        );
    }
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
