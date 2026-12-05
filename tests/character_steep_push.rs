//! A character falling while it pushes into a face too steep to stand on slides down by the
//! fall's share of its motion (mmorpg#1580): the slide takes out only the push's share up the
//! face, so a run into a cliff after a jump's apex never pins the character on the face until
//! its fall speed outweighs the run.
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
    let angle = libm::atan2f(s, V::Y.dot(n));
    let axis = axis * (1.0 / s);
    let (sin, cos) = (libm::sinf(angle * 0.5), libm::cosf(angle * 0.5));
    Quaternion(axis.0 * sin, axis.1 * sin, axis.2 * sin, cos).normalized()
}

/// The outward normal of a face `steep` radians off level that rises toward -X.
fn normal(steep: f32) -> V {
    V(libm::sinf(steep), libm::cosf(steep), 0.0)
}

/// A solid half-space below a face through the origin, and a character resting against it,
/// pushed there by a level run toward -X.
fn against_face(steep: f32) -> (World, BodyId) {
    let mut w = World::new(Config {
        gravity: V::ZERO,
        ..Config::default()
    })
    .unwrap();
    let mut face = Body::keyed(1, Shape::HalfSpace, V::ZERO, 0.0);
    face.orientation = facing(normal(steep));
    w.add_body(face).unwrap();
    let mut body = Body::keyed(10, Shape::capsule(HALF, RADIUS), V(1.5, 1.0, 0.0), 1.0);
    body.external = true;
    let id = w.add_body(body).unwrap();
    w.add_character(id, CharacterSettings::default()).unwrap();
    for _ in 0..40 {
        step(&mut w, id, V(-0.1, 0.0, 0.0));
    }
    (w, id)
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

/// The run's push up a 60° face outweighs the fall's share down it; the character still slides
/// down by the fall's share and never rises.
#[test]
fn a_fall_pushing_into_a_steep_face_slides_down_it() {
    let steep = 60f32.to_radians();
    let (mut w, c) = against_face(steep);
    let n = normal(steep);
    let downhill = V(libm::cosf(steep), -libm::sinf(steep), 0.0);
    for fall in [0.005, 0.02, 0.05] {
        let desired = V(-0.1, -fall, 0.0);
        let moved = step(&mut w, c, desired).translation;
        // The fall's share along the face: its motion projected onto the face.
        let share = fall * libm::sinf(steep);
        assert!(
            (moved.dot(downhill) - share).abs() <= share * 0.01,
            "fall {fall}: slides {share} down the face, moved {moved:?}"
        );
        assert!(moved.dot(n).abs() <= 1e-5, "fall {fall}: stays on the face");
        assert!(moved.1 < 0.0, "fall {fall}: never rises: {moved:?}");
    }
}

/// A fall whose share down the face outweighs the push keeps its whole slide, as before.
#[test]
fn a_fall_outweighing_the_push_slides_as_its_whole_projection() {
    let steep = 60f32.to_radians();
    let (mut w, c) = against_face(steep);
    let n = normal(steep);
    let desired = V(-0.01, -0.2, 0.0);
    let moved = step(&mut w, c, desired).translation;
    let projected = desired - n * desired.dot(n);
    assert!(
        (moved - projected).length() <= 1e-4,
        "{moved:?} vs {projected:?}"
    );
}

/// Without a fall the push alone gets no way up the face: the character stays put.
#[test]
fn a_level_push_into_a_steep_face_stays_put() {
    let (mut w, c) = against_face(60f32.to_radians());
    let moved = step(&mut w, c, V(-0.1, 0.0, 0.0)).translation;
    assert!(moved.length() <= 1e-5, "{moved:?}");
}

/// A rising intent (a jump) still slides up the face.
#[test]
fn a_jump_into_a_steep_face_still_rises_along_it() {
    let (mut w, c) = against_face(60f32.to_radians());
    let moved = step(&mut w, c, V(-0.1, 0.05, 0.0)).translation;
    assert!(moved.1 > 0.05, "{moved:?}");
}
