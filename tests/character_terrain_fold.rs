//! A crease of a terrain between two faces just too steep to stand on is no ground, though its
//! contact normal faces up within the slope limit (mmorpg#1580, as #603 for meshes): a falling
//! character slips on down past it. Its slide used to stop there by the non-slip rule while the
//! straight-down grounded test met one of the steep faces and found no support, so the body hung
//! airborne with nothing left to move it once a consumer's own probe (which met the crease)
//! stopped its fall. The terrain is MMORPG's Delving Heights mountainside where the stuck-drop
//! sweep found it, in its units (centimetres): two faces of 45.14° and 45.09° meeting in a
//! crease whose contact normal rises at 44.6°.
use physics_engine::{
    BodyId,
    approximate::{
        Body, CharacterMove, CharacterMoveResult, CharacterSettings, Config, HeightfieldDesc,
        Material, QueryFilter, QueryPose, Shape, ShapeCast, Vector as V, World,
    },
};

/// Rows of 400 cm cells from z = -133 200, columns from x = 69 600 (Greyhaven's grid rows 38–45,
/// columns 651–658).
const HEIGHTS: [[f32; 8]; 8] = [
    [
        31060., 30739., 30409., 30099., 29742., 29382., 29032., 28688.,
    ],
    [
        30805., 30490., 30196., 29858., 29506., 29152., 28808., 28430.,
    ],
    [
        30567., 30286., 29969., 29636., 29288., 28938., 28561., 28229.,
    ],
    [
        30340., 30065., 29754., 29427., 29082., 28703., 28366., 28038.,
    ],
    [
        30134., 29844., 29543., 29222., 28883., 28510., 28178., 27856.,
    ],
    [
        29890., 29612., 29322., 29010., 28654., 28318., 27993., 27675.,
    ],
    [
        29626., 29365., 29088., 28767., 28448., 28122., 27806., 27496.,
    ],
    [
        29349., 29106., 28847., 28544., 28240., 27928., 27623., 27320.,
    ],
];
const UNIT: f32 = 100.0;
const HALF: f32 = 60.0;
const RADIUS: f32 = 30.0;
const OFFSET: f32 = 0.25;

fn world() -> (World, BodyId, CharacterSettings) {
    let mut w = World::new(Config {
        gravity: V::ZERO,
        length_unit: UNIT,
        ..Config::default()
    })
    .unwrap();
    w.add_heightfield(
        HeightfieldDesc {
            origin: V(69_600.0, 0.0, -133_200.0),
            cell_size: (400.0, 400.0),
            columns: 8,
            rows: 8,
            heights: HEIGHTS.iter().flatten().copied().collect(),
            removed_cells: None,
            material: Material::default(),
        },
        Some(1),
    )
    .unwrap();
    let settings = CharacterSettings {
        offset: OFFSET,
        ..w.character_settings()
    };
    // Where the sweep's drop at (71 000, -132 000) starts its last fall down the steep face.
    let mut body = Body::keyed(
        10,
        Shape::capsule(HALF, RADIUS),
        V(71_010.46, 29_345.133, -131_993.75),
        1.0,
    );
    body.external = true;
    let id = w.add_body(body).unwrap();
    w.add_character(id, settings).unwrap();
    (w, id, settings)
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

/// The fall a consumer drives while the body is airborne: a quarter unit per tick faster each
/// tick, from the sweep's 2.5 units per tick.
fn fall(tick: usize) -> V {
    V(0.0, -2.5 - 0.25 * tick as f32, 0.0)
}

/// Straight-down capsule casts from `at` by `reach`, with `radius` (a consumer's own probes):
/// the first hit's support through [`World::support_of`], and whether the first hit is walkable.
fn probe(w: &World, c: BodyId, at: V, radius: f32, reach: f32) -> (Option<V>, bool) {
    let cast = ShapeCast::new(
        QueryPose::new(Shape::capsule(HALF, radius), at),
        V(0.0, -reach, 0.0),
    );
    let mut hits = Vec::new();
    w.cast_shape(
        cast,
        QueryFilter {
            exclude: Some(c),
            ..QueryFilter::default()
        },
        &mut hits,
    )
    .unwrap();
    let max_slope = w.character_settings().max_slope;
    let first = hits[0];
    (
        w.support_of(&first, cast, max_slope).map(|hit| hit.normal),
        w.walkable_support(&first, max_slope),
    )
}

/// Where the sweep's body used to hang: resting on the crease of the two steep faces.
const CREASE: V = V(71_017.29, 29_337.115, -131_989.64);

#[test]
fn a_fall_slips_past_a_steep_crease_and_stands_on_walkable_ground() {
    let (mut w, c, s) = world();
    let min_up = libm::cosf(s.max_slope);
    let mut moves = Vec::new();
    for tick in 0..60 {
        let moved = step(&mut w, c, fall(tick));
        assert!(
            moved.grounded || moved.translation.length() > 1.0,
            "tick {tick}: an airborne body keeps falling: {moved:?}"
        );
        assert_eq!(moved.depenetration, V::ZERO, "tick {tick}: never sinks in");
        moves.push(moved);
    }
    // The move that used to stop on the crease slides on down the steep faces.
    assert!(!moves[5].grounded && moves[5].translation.length() > 2.0);
    // It comes to rest standing, below the crease.
    let rest = moves.iter().position(|m| m.grounded).expect("lands");
    assert!(rest > 5, "not on the crease: tick {rest}");
    for (tick, moved) in moves.iter().enumerate().skip(rest + 3) {
        assert!(
            moved.grounded && moved.translation == V::ZERO,
            "{tick}: {moved:?}"
        );
    }
    let at = w.body(c).unwrap().position;
    assert!(at.1 < CREASE.1 - 100.0, "{at:?}");
    // On the edge of the walkable face beside the steep ones: a cast straight down meets a
    // steep face first, and the support is the walkable contact.
    let (support, first_walkable) = probe(&w, c, at, RADIUS, 10.0);
    assert!(!first_walkable, "a steep face is met first at {at:?}");
    let normal = support.expect("the walkable contact is support");
    assert!(normal.1 >= min_up, "{normal:?}");
    let still = step(&mut w, c, V::ZERO);
    assert!(still.grounded && still.translation == V::ZERO, "{still:?}");
}

/// The crease of two steep faces is no ground for a consumer's own probe either: the probe
/// MMORPG casts to stop gravity (the capsule widened by the offset, reaching 5 cm past it)
/// meets the crease, whose contact normal faces up within the slope limit, and finds no
/// support there.
#[test]
fn a_consumer_probe_finds_no_support_on_the_steep_crease() {
    let (w, c, s) = world();
    let (support, walkable) = probe(&w, c, CREASE, RADIUS + s.offset, s.offset + 0.05 * UNIT);
    assert_eq!((support, walkable), (None, false));
}
