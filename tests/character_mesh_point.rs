//! A character on a mesh point or ridge with no walkable face, such as a palisade stake's tip,
//! is not grounded and slips off it; walkable mesh ground keeps its support (#603).

use physics_engine::BodyId;
use physics_engine::approximate::{
    Autostep, Body, CharacterMove, Config, QueryFilter, QueryPose, Shape, ShapeCast,
    TriangleMeshDesc, Vector as V, World,
};

const RADIUS: f32 = 0.3;
const HALF_SEGMENT: f32 = 0.6;
const DT: f32 = 1.0 / 60.0;
const GRAVITY: f32 = 9.81;

/// A stake: a square post `2 * half` wide and `height` tall with a pyramid tip `tip` high.
fn stake(vertices: &mut Vec<V>, triangles: &mut Vec<[u32; 3]>, x: f32, z: f32) {
    let (half, height, tip) = (0.1, 2.0, 0.3);
    let base = vertices.len() as u32;
    let corners = [(-half, -half), (half, -half), (half, half), (-half, half)];
    for y in [0.0, height] {
        vertices.extend(corners.iter().map(|&(cx, cz)| V(x + cx, y, z + cz)));
    }
    vertices.push(V(x, height + tip, z));
    for i in 0..4 {
        let j = (i + 1) % 4;
        triangles.push([base + i, base + j, base + 4 + j]);
        triangles.push([base + i, base + 4 + j, base + 4 + i]);
        triangles.push([base + 4 + i, base + 4 + j, base + 8]);
    }
}

fn mesh(world: &mut World, vertices: Vec<V>, triangles: Vec<[u32; 3]>) -> BodyId {
    world
        .add_triangle_mesh(
            TriangleMeshDesc {
                position: V::ZERO,
                vertices,
                triangles,
                material: Default::default(),
            },
            None,
        )
        .unwrap()
}

/// A flat square mesh floor at `y`, `2 * half` wide, split into four quads so the middle is a
/// vertex shared by eight triangles.
fn floor(world: &mut World, y: f32, half: f32) -> BodyId {
    let mut vertices = Vec::new();
    for i in 0..3 {
        for k in 0..3 {
            vertices.push(V((i as f32 - 1.0) * half, y, (k as f32 - 1.0) * half));
        }
    }
    let mut triangles = Vec::new();
    for i in 0..2 {
        for k in 0..2 {
            let a = i * 3 + k;
            triangles.push([a, a + 3, a + 4]);
            triangles.push([a, a + 4, a + 1]);
        }
    }
    mesh(world, vertices, triangles)
}

fn world() -> World {
    World::new(Config {
        gravity: V::ZERO,
        ..Config::default()
    })
    .unwrap()
}

/// A character whose lowest point starts at `at`.
fn character(world: &mut World, at: V) -> BodyId {
    let mut body = Body::new(
        Shape::capsule(HALF_SEGMENT, RADIUS),
        at + V(0.0, HALF_SEGMENT + RADIUS, 0.0),
        1.0,
    );
    body.external = true;
    let id = world.add_body(body).unwrap();
    let settings = world.character_settings();
    world.add_character(id, settings).unwrap();
    id
}

fn bottom(world: &World, id: BodyId) -> V {
    world.body(id).unwrap().position - V(0.0, HALF_SEGMENT + RADIUS, 0.0)
}

/// Falls under gravity for `ticks`, as a game moves its character: horizontal intent
/// `walk` per tick, vertical speed kept while not grounded. Returns whether it was grounded
/// after each move.
fn fall(
    world: &mut World,
    id: BodyId,
    ticks: usize,
    walk: V,
    autostep: Option<Autostep>,
) -> Vec<bool> {
    let mut speed = 0.0;
    let mut results = Vec::new();
    let mut grounded = Vec::new();
    for _ in 0..ticks {
        speed -= GRAVITY * DT;
        world
            .move_characters(
                &[CharacterMove {
                    body: id,
                    desired: walk + V(0.0, speed * DT, 0.0),
                    exclude: None,
                    autostep,
                }],
                &mut results,
            )
            .unwrap();
        if results[0].grounded {
            speed = 0.0;
        }
        grounded.push(results[0].grounded);
    }
    grounded
}

/// Drops a character from `above` the palisade's tips and checks it never stands on them and
/// ends on the ground beside them.
fn drops_off(stakes: &[(f32, f32)], above: V) {
    let mut w = world();
    let ground = floor(&mut w, 0.0, 20.0);
    let (mut vertices, mut triangles) = (Vec::new(), Vec::new());
    for &(x, z) in stakes {
        stake(&mut vertices, &mut triangles, x, z);
    }
    mesh(&mut w, vertices, triangles);
    let id = character(&mut w, above);
    let mut results = Vec::new();
    let mut speed = 0.0;
    for tick in 0..240 {
        speed -= GRAVITY * DT;
        w.move_characters(
            &[CharacterMove {
                body: id,
                desired: V(0.0, speed * DT, 0.0),
                exclude: None,
                autostep: None,
            }],
            &mut results,
        )
        .unwrap();
        let at = bottom(&w, id);
        if results[0].grounded {
            speed = 0.0;
            assert!(
                at.1 < 0.06 && results[0].support == Some(ground),
                "{above:?}: grounded at {at:?} on the stakes at tick {tick}: {:?}",
                results[0]
            );
        }
    }
    let at = bottom(&w, id);
    assert!(
        results[0].grounded && at.1.abs() < 0.06,
        "{above:?}: ends at {at:?}, {:?}",
        results[0]
    );
}

#[test]
fn a_character_dropped_onto_a_stake_tip_slips_off() {
    drops_off(&[(0.0, 0.0)], V(0.0, 2.5, 0.0));
    drops_off(&[(0.0, 0.0)], V(0.03, 2.5, -0.02));
}

#[test]
fn a_character_dropped_onto_a_palisade_slips_off() {
    let row: Vec<_> = (-4..=4).map(|i| (i as f32 * 0.22, 0.0)).collect();
    // Exactly over a tip, exactly between two tips, and off the row's line.
    for above in [V(0.0, 2.5, 0.0), V(0.11, 2.5, 0.0), V(0.05, 2.5, 0.04)] {
        drops_off(&row, above);
    }
}

#[test]
fn a_stake_tip_is_no_walkable_support_for_a_cast() {
    let mut w = world();
    let (mut vertices, mut triangles) = (Vec::new(), Vec::new());
    stake(&mut vertices, &mut triangles, 0.0, 0.0);
    mesh(&mut w, vertices, triangles);
    let ground = floor(&mut w, -5.0, 2.0);
    let mut hits = Vec::new();
    let cast = |x: f32| {
        ShapeCast::new(
            QueryPose::new(Shape::capsule(HALF_SEGMENT, RADIUS), V(x, 4.0, 0.0)),
            V(0.0, -10.0, 0.0),
        )
    };
    w.cast_shape(cast(0.0), QueryFilter::default(), &mut hits)
        .unwrap();
    let tip = hits[0];
    assert!(tip.normal.1 > 0.999, "{tip:?}");
    assert!(!w.walkable_support(&tip, core::f32::consts::FRAC_PI_4));
    w.cast_shape(cast(1.5), QueryFilter::default(), &mut hits)
        .unwrap();
    assert_eq!(hits[0].body, ground);
    assert!(w.walkable_support(&hits[0], core::f32::consts::FRAC_PI_4));
}

#[test]
fn walkable_mesh_ground_still_supports() {
    // Flat ground, landing on the vertex eight triangles share.
    let mut w = world();
    let ground = floor(&mut w, 0.0, 2.0);
    let id = character(&mut w, V(0.0, 0.5, 0.0));
    let grounded = fall(&mut w, id, 60, V::ZERO, None);
    assert!(grounded[59] && bottom(&w, id).1.abs() < 0.01);
    let mut results = Vec::new();
    let still = CharacterMove {
        body: id,
        desired: V::ZERO,
        exclude: None,
        autostep: None,
    };
    w.move_characters(&[still], &mut results).unwrap();
    assert_eq!(results[0].support, Some(ground));

    // A ramp just within the 45 degree limit, and the crest of two such slopes.
    let rise = libm::tanf(44f32.to_radians());
    for crest in [false, true] {
        let mut w = world();
        let left = if crest { 0.0 } else { 4.0 * rise };
        mesh(
            &mut w,
            vec![
                V(-2.0, left, -2.0),
                V(0.0, 2.0 * rise, -2.0),
                V(0.0, 2.0 * rise, 2.0),
                V(-2.0, left, 2.0),
                V(2.0, 0.0, -2.0),
                V(2.0, 0.0, 2.0),
            ],
            vec![[0, 1, 2], [0, 2, 3], [1, 4, 5], [1, 5, 2]],
        );
        let id = character(&mut w, V(0.0, 2.0 * rise + 0.3, 0.0));
        let grounded = fall(&mut w, id, 60, V::ZERO, None);
        assert!(grounded[59], "crest {crest}: {:?}", bottom(&w, id));
    }

    // A ledge's edge: the character's centre beyond it, its rounded bottom on the edge.
    let mut w = world();
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    for &(x, z) in &[(-1.0, -1.0), (0.0, -1.0), (0.0, 1.0), (-1.0, 1.0)] {
        vertices.push(V(x, 0.0, z));
        vertices.push(V(x, 1.0, z));
    }
    // Top face, and the side face at x = 0 under the edge.
    triangles.extend([[1, 3, 5], [1, 5, 7], [2, 4, 5], [2, 5, 3]]);
    mesh(&mut w, vertices, triangles);
    let id = character(&mut w, V(0.08, 1.05, 0.0));
    let grounded = fall(&mut w, id, 30, V::ZERO, None);
    assert!(grounded[29], "ledge edge: {:?}", bottom(&w, id));

    // A 0.2 m step of a mesh, stepped onto from the floor.
    let mut w = world();
    floor(&mut w, 0.0, 4.0);
    let mut vertices = Vec::new();
    for &(x, z) in &[(0.5, -1.0), (3.5, -1.0), (3.5, 1.0), (0.5, 1.0)] {
        vertices.push(V(x, 0.0, z));
        vertices.push(V(x, 0.2, z));
    }
    mesh(
        &mut w,
        vertices,
        vec![[1, 3, 5], [1, 5, 7], [0, 6, 7], [0, 7, 1]],
    );
    let id = character(&mut w, V(0.0, 0.01, 0.0));
    let step = Some(Autostep {
        max_height: 0.25,
        min_width: 0.15,
    });
    let grounded = fall(&mut w, id, 40, V(0.05, 0.0, 0.0), step);
    let at = bottom(&w, id);
    assert!(
        grounded[39] && (at.1 - 0.2).abs() < 0.01 && at.0 > 0.6,
        "step: {at:?}"
    );
}
