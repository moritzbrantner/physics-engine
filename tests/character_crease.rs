//! A character in a crease of two faces too steep to stand on slides down the crease line
//! (mmorpg#1526): each face blocks the slide down the other, so the slide follows the line the
//! two faces meet in instead of bouncing between them with no motion left.
use physics_engine::{
    BodyId,
    approximate::{
        Body, CharacterMove, CharacterMoveResult, CharacterSettings, Config, Quaternion, Shape,
        Vector as V, World,
    },
};

const HALF: f32 = 0.5;
const RADIUS: f32 = 0.3;

/// The rotation taking local +Y onto `n`.
fn facing(n: V) -> Quaternion {
    let n = n.unit();
    let axis = V::Y.cross(n);
    let s = axis.length();
    if s <= 1e-6 {
        return Quaternion::IDENTITY;
    }
    let angle = libm::atan2f(s, V::Y.dot(n));
    let axis = axis * (1.0 / s);
    let (sin, cos) = (libm::sinf(angle * 0.5), libm::cosf(angle * 0.5));
    Quaternion(axis.0 * sin, axis.1 * sin, axis.2 * sin, cos).normalized()
}

/// Rotates `v` about +X by `pitch` (radians): +Z tips down for a positive pitch.
fn pitched(v: V, pitch: f32) -> V {
    let (s, c) = (libm::sinf(pitch), libm::cosf(pitch));
    V(v.0, v.1 * c - v.2 * s, v.1 * s + v.2 * c)
}

/// The two faces of a V crease, each `steep` radians off level, meeting along a line through
/// the origin that falls toward +Z at `pitch` radians.
fn normals(steep: f32, pitch: f32) -> [V; 2] {
    let (s, c) = (libm::sinf(steep), libm::cosf(steep));
    [pitched(V(s, c, 0.0), pitch), pitched(V(-s, c, 0.0), pitch)]
}

enum Faces {
    /// Solid halfspaces below each face.
    HalfSpaces,
    /// Thick boxes whose tops are the faces.
    Boxes,
}

fn crease(faces: Faces, steep: f32, pitch: f32) -> World {
    let mut w = World::new(Config {
        gravity: V::ZERO,
        ..Config::default()
    })
    .unwrap();
    for (key, n) in (1..).zip(normals(steep, pitch)) {
        let orientation = facing(n);
        let mut body = match faces {
            Faces::HalfSpaces => Body::keyed(key, Shape::HalfSpace, V::ZERO, 0.0),
            // The box's top face passes through the origin.
            Faces::Boxes => Body::keyed(key, Shape::Box(V(20.0, 2.0, 40.0)), n * -2.0, 0.0),
        };
        body.orientation = orientation;
        w.add_body(body).unwrap();
    }
    w
}

fn character(w: &mut World, position: V) -> BodyId {
    let mut body = Body::keyed(10, Shape::capsule(HALF, RADIUS), position, 1.0);
    body.external = true;
    let id = w.add_body(body).unwrap();
    w.add_character(id, CharacterSettings::default()).unwrap();
    id
}

fn step(w: &mut World, id: BodyId, desired: V) -> CharacterMoveResult {
    let mut out = Vec::new();
    w.move_characters(
        &[CharacterMove {
            body: id,
            desired,
            exclude: None,
            autostep: None,
        }],
        &mut out,
    )
    .unwrap();
    out[0]
}

/// Drops a capsule into the crease and returns its translation over each of `ticks` falling
/// moves after it has settled into the crease.
fn fall(faces: Faces, steep: f32, pitch: f32, ticks: usize) -> (World, BodyId, Vec<V>) {
    let mut w = crease(faces, steep, pitch);
    let c = character(&mut w, V(0.0, 3.0, 0.0));
    // Fall at a steady 5 m/s at 60 Hz until wedged.
    let desired = V(0.0, -5.0 / 60.0, 0.0);
    for _ in 0..60 {
        step(&mut w, c, desired);
    }
    let moves = (0..ticks)
        .map(|_| step(&mut w, c, desired).translation)
        .collect();
    (w, c, moves)
}

fn slides_down_the_crease(faces: Faces) {
    let (steep, pitch) = (60f32.to_radians(), 20f32.to_radians());
    let line = pitched(V::Z, pitch);
    assert!(line.1 < 0.0);
    let (w, c, moves) = fall(faces, steep, pitch, 30);
    for (tick, moved) in moves.iter().enumerate() {
        let along = moved.dot(line);
        assert!(
            along > 1e-3,
            "tick {tick}: the crease line is free, so the fall slides down it: {moved:?}"
        );
        assert!(
            (*moved - line * along).length() <= along * 0.05,
            "tick {tick}: the slide follows the crease line: {moved:?}"
        );
    }
    // The character stays clear of both faces, in the crease.
    let p = w.body(c).unwrap().position;
    for n in normals(steep, pitch) {
        assert!(p.dot(n) >= RADIUS, "{p:?} clear of {n:?}");
    }
}

#[test]
fn a_fall_slides_down_a_crease_of_steep_halfspaces() {
    slides_down_the_crease(Faces::HalfSpaces);
}

#[test]
fn a_fall_slides_down_a_crease_of_steep_boxes() {
    slides_down_the_crease(Faces::Boxes);
}

/// A level crease holds the character still: there is no way down it to slide.
#[test]
fn a_level_crease_holds_a_falling_character() {
    let (_, _, moves) = fall(Faces::HalfSpaces, 60f32.to_radians(), 0.0, 10);
    for moved in moves {
        assert!(moved.length() <= 1e-4, "{moved:?}");
    }
}

/// The same fall from the same pose moves identically: the crease slide is deterministic.
#[test]
fn the_crease_slide_is_deterministic() {
    let (a, ca, first) = fall(Faces::Boxes, 60f32.to_radians(), 20f32.to_radians(), 20);
    let (b, cb, second) = fall(Faces::Boxes, 60f32.to_radians(), 20f32.to_radians(), 20);
    assert_eq!(
        first
            .iter()
            .map(|v| [v.0, v.1, v.2].map(f32::to_bits))
            .collect::<Vec<_>>(),
        second
            .iter()
            .map(|v| [v.0, v.1, v.2].map(f32::to_bits))
            .collect::<Vec<_>>()
    );
    assert_eq!(a.body(ca).unwrap().position, b.body(cb).unwrap().position);
}

/// Running along the ground in under an overhang and pressing on into it a little off head-on
/// (mmorpg#1660): the ground blocks the slide down the underside and the underside the slide
/// along the ground, so the character slides along the crease they meet in by the run's
/// sideways share, as Rapier's slide does, instead of stopping.
#[test]
fn a_run_pressed_under_an_overhang_slides_along_it() {
    let mut w = World::new(Config {
        gravity: V::ZERO,
        ..Config::default()
    })
    .unwrap();
    w.add_body(Body::keyed(1, Shape::HalfSpace, V::ZERO, 0.0))
        .unwrap();
    // A 60° underside reaching down to 0.6 m at x = 2.
    let a = 60f32.to_radians();
    let n = V(-libm::sinf(a), -libm::cosf(a), 0.0);
    let mut rock = Body::keyed(2, Shape::HalfSpace, V(2.0, 0.6, 0.0), 0.0);
    rock.orientation = facing(n);
    w.add_body(rock).unwrap();
    let c = character(&mut w, V(0.0, HALF + RADIUS + 0.0025, 0.0));
    let heading = 1f32.to_radians();
    let desired = V(libm::cosf(heading), 0.0, libm::sinf(heading)) * 0.05;
    let mut pressed = 0;
    for tick in 0..60 {
        let moved = step(&mut w, c, desired).translation;
        if moved.0 < desired.0 * 0.5 {
            pressed += 1;
            assert!(
                (moved.2 - desired.2).abs() <= desired.2 * 0.01 && moved.0.abs() <= 1e-4,
                "tick {tick}: pressed under the overhang, the run slides along it: {moved:?}"
            );
        }
    }
    assert!(pressed > 10, "the run reaches the overhang");
    let p = w.body(c).unwrap().position;
    let top = p + V(0.0, HALF, 0.0) - V(2.0, 0.6, 0.0);
    assert!(top.dot(n) >= RADIUS, "{p:?} clear of the underside");
    assert!(p.1 >= HALF + RADIUS, "{p:?} clear of the ground");
}
