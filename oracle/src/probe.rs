//! Single-move probe: one character move from the same pose on Rapier's
//! `KinematicCharacterController::move_shape` and on physics-engine's `move_characters`, over
//! the same static geometry. Use it to settle a behaviour question, or to check a reported
//! engine gap against Rapier before filing it; a whole-scenario trace mixes many moves.
//!
//! Grounded is each engine's own: Rapier's `movement.grounded` (any upward-facing contact
//! within its ground prediction) and the engine's `grounded` (walkable static support within
//! the prediction, the consumers' pattern).

/// Static geometry, in metres.
#[derive(Clone, Debug, Default)]
pub struct Geometry {
    /// An infinite floor at y = 0.
    pub floor: bool,
    pub meshes: Vec<TriangleMesh>,
    pub hulls: Vec<ConvexHull>,
    pub terrain_cells: Vec<TerrainCell>,
    /// Boxes: centre and half extents.
    pub boxes: Vec<([f32; 3], [f32; 3])>,
    /// Wedges: centre and half extents of their box, rising toward -X (the engine's
    /// `Shape::Wedge`; on Rapier the convex hull MMORPG builds).
    pub wedges: Vec<([f32; 3], [f32; 3])>,
}

/// One heightfield cell; heights are row-major (Z rows, X columns).
#[derive(Clone, Debug)]
pub struct TerrainCell {
    pub origin: [f32; 3],
    pub cell_size: [f32; 2],
    pub heights: [f32; 4],
}

/// Immutable authored mesh used by the same-pose single-move probe.
#[derive(Clone, Debug)]
pub struct TriangleMesh {
    pub position: [f32; 3],
    pub vertices: Vec<[f32; 3]>,
    pub triangles: Vec<[u32; 3]>,
}

/// Immutable authored static hull used by the same-pose single-move probe.
#[derive(Clone, Debug)]
pub struct ConvexHull {
    pub position: [f32; 3],
    pub vertices: Vec<[f32; 3]>,
}

/// The character and its controller settings.
#[derive(Clone, Copy, Debug)]
pub struct Controller {
    pub half_segment: f32,
    pub radius: f32,
    pub offset: f32,
    /// Steepest walkable slope (radians); also Rapier's slide angle.
    pub max_slope: f32,
    /// Snap distance beyond `offset` (Rapier: `offset + snap`).
    pub snap: Option<f32>,
    /// Autostep `(max_height, min_width)`.
    pub autostep: Option<(f32, f32)>,
    /// The engine leaves an embedded start in place (`Embedded::Stay`), as Rapier always does.
    pub stay: bool,
}

impl Default for Controller {
    fn default() -> Self {
        Self {
            half_segment: 0.5,
            radius: 0.3,
            offset: 0.0025,
            max_slope: core::f32::consts::FRAC_PI_4,
            snap: Some(0.05),
            autostep: None,
            stay: false,
        }
    }
}

/// What one move did on one engine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Outcome {
    pub translation: [f32; 3],
    /// Rapier's `grounded`; the engine's `ground_contact`.
    pub grounded: bool,
}

/// Retained Rapier driver shared by the same-pose and reconstruction probes.
#[cfg(feature = "rapier")]
pub(crate) fn rapier_characters(
    geometry: &Geometry,
    c: Controller,
    at: [f32; 3],
) -> crate::kcc::rapier::Characters {
    use crate::kcc::rapier::{Characters, cuboid, halfspace, mirror_controller, v};
    use rapier3d::control::KinematicCharacterController;
    use rapier3d::prelude::*;
    let mut statics = Vec::new();
    if geometry.floor {
        statics.push(halfspace());
    }
    statics.extend(geometry.boxes.iter().copied().map(cuboid));
    for &(centre, h) in &geometry.wedges {
        let mut points = Vec::with_capacity(6);
        for sx in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                points.push(Vector::new(sx * h[0], -h[1], sz * h[2]));
                if sx < 0.0 {
                    points.push(Vector::new(sx * h[0], h[1], sz * h[2]));
                }
            }
        }
        let hull = SharedShape::convex_hull(&points).expect("solid wedge");
        statics.push(ColliderBuilder::new(hull).translation(v(centre)));
    }
    for mesh in &geometry.meshes {
        statics.push(
            ColliderBuilder::new(
                SharedShape::trimesh(
                    mesh.vertices.iter().copied().map(v).collect(),
                    mesh.triangles.clone(),
                )
                .expect("valid probe mesh"),
            )
            .translation(v(mesh.position)),
        );
    }
    for hull in &geometry.hulls {
        let points: Vec<_> = hull.vertices.iter().copied().map(v).collect();
        statics.push(
            ColliderBuilder::new(SharedShape::convex_hull(&points).expect("valid probe hull"))
                .translation(v(hull.position)),
        );
    }
    for cell in &geometry.terrain_cells {
        let [h00, h10, h01, h11] = cell.heights;
        let [dx, dz] = cell.cell_size;
        let field = HeightField::new(
            Array2::new(2, 2, vec![h00, h01, h10, h11]),
            Vector::new(dx, 1.0, dz),
        );
        statics.push(
            ColliderBuilder::new(SharedShape::new(field)).translation(v([
                cell.origin[0] + dx / 2.0,
                cell.origin[1],
                cell.origin[2] + dz / 2.0,
            ])),
        );
    }
    let controller = KinematicCharacterController {
        max_slope_climb_angle: c.max_slope,
        min_slope_slide_angle: c.max_slope,
        ..mirror_controller(c.offset, c.snap, c.autostep)
    };
    let shape = Capsule::new_y(c.half_segment, c.radius);
    Characters::new(statics, [at], shape, controller, false)
}

/// Rapier's move from `at` by `desired`.
#[cfg(feature = "rapier")]
pub fn rapier(geometry: &Geometry, c: Controller, at: [f32; 3], desired: [f32; 3]) -> Outcome {
    let characters = rapier_characters(geometry, c, at);
    let movement = characters.move_shape(0, crate::kcc::rapier::v(desired));
    let t = movement.translation;
    Outcome {
        translation: [t.x, t.y, t.z],
        grounded: movement.grounded,
    }
}

/// Retained Engine driver shared by the same-pose and reconstruction probes.
#[cfg(feature = "engine")]
pub(crate) fn engine_characters(
    geometry: &Geometry,
    c: Controller,
    at: [f32; 3],
    storage: physics_engine::approximate::BodyStorage,
) -> crate::kcc::engine::Characters {
    use crate::kcc::engine::{Characters, capsules, fixed, v, world};
    use physics_engine::approximate::{CharacterSettings, Embedded, Shape};
    let statics = geometry
        .floor
        .then_some((Shape::HalfSpace, [0.0; 3]))
        .into_iter()
        .chain(geometry.boxes.iter().map(|&(c, h)| (Shape::Box(v(h)), c)))
        .chain(
            geometry
                .wedges
                .iter()
                .map(|&(c, h)| (Shape::wedge(v(h)), c)),
        )
        .enumerate()
        .map(|(i, (shape, at))| fixed(1 + i as u64, shape, at))
        .collect::<Vec<_>>();
    let first_mesh_key = 1 + statics.len() as u64;
    let first_hull_key = first_mesh_key + geometry.meshes.len() as u64;
    let first_terrain_key = first_hull_key + geometry.hulls.len() as u64;
    let key = first_terrain_key + geometry.terrain_cells.len() as u64;
    let settings = CharacterSettings {
        offset: c.offset,
        max_slope: c.max_slope,
        snap_to_ground: c.snap,
        embedded: if c.stay {
            Embedded::Stay
        } else {
            Embedded::PushOut
        },
        ..CharacterSettings::default()
    };
    let shape = Shape::capsule(c.half_segment, c.radius);
    let mut probe_world = world(storage, statics);
    for (i, mesh) in geometry.meshes.iter().enumerate() {
        probe_world
            .add_triangle_mesh(
                physics_engine::approximate::TriangleMeshDesc {
                    position: v(mesh.position),
                    vertices: mesh.vertices.iter().copied().map(v).collect(),
                    triangles: mesh.triangles.clone(),
                    material: Default::default(),
                },
                Some(first_mesh_key + i as u64),
            )
            .unwrap();
    }
    for (i, hull) in geometry.hulls.iter().enumerate() {
        probe_world
            .add_convex_hull(
                physics_engine::approximate::ConvexHullDesc {
                    position: v(hull.position),
                    vertices: hull.vertices.iter().copied().map(v).collect(),
                    material: Default::default(),
                },
                Some(first_hull_key + i as u64),
            )
            .unwrap();
    }
    for (i, cell) in geometry.terrain_cells.iter().enumerate() {
        probe_world
            .add_heightfield(
                physics_engine::approximate::HeightfieldDesc {
                    origin: v(cell.origin),
                    cell_size: (cell.cell_size[0], cell.cell_size[1]),
                    columns: 2,
                    rows: 2,
                    heights: cell.heights.to_vec(),
                    removed_cells: None,
                    material: Default::default(),
                },
                Some(first_terrain_key + i as u64),
            )
            .unwrap();
    }
    Characters::new(probe_world, capsules(key, shape, [at]), settings)
}

/// Physics Engine's move from `at` by `desired`.
#[cfg(feature = "engine")]
pub fn engine(geometry: &Geometry, c: Controller, at: [f32; 3], desired: [f32; 3]) -> Outcome {
    use physics_engine::approximate::{Autostep, BodyStorage, CharacterMove};
    let mut characters = engine_characters(geometry, c, at, BodyStorage::Ordered);
    characters.move_each(|_, body| CharacterMove {
        body,
        desired: crate::kcc::engine::v(desired),
        exclude: None,
        autostep: c.autostep.map(|(max_height, min_width)| Autostep {
            max_height,
            min_width,
        }),
    });
    let r = &characters.results[0];
    let t = r.translation + r.depenetration;
    Outcome {
        translation: [t.0, t.1, t.2],
        grounded: r.ground_contact,
    }
}

#[cfg(all(test, feature = "engine", feature = "rapier"))]
mod tests {
    use super::*;

    fn close(a: Outcome, b: Outcome, tolerance: f32) -> bool {
        (0..3).all(|i| (a.translation[i] - b.translation[i]).abs() <= tolerance)
    }

    #[test]
    fn a_free_move_and_a_move_into_a_wall_agree() {
        let geometry = Geometry {
            floor: true,
            boxes: vec![([2.0, 1.0, 0.0], [0.25, 1.0, 2.0])],
            ..Geometry::default()
        };
        let c = Controller::default();
        let at = [0.0, 0.8025, 0.0];
        for desired in [[0.1, 0.0, 0.0], [2.0, -0.01, 0.3]] {
            let (r, e) = (
                rapier(&geometry, c, at, desired),
                engine(&geometry, c, at, desired),
            );
            assert!(close(r, e, 2e-3), "{desired:?}: rapier {r:?}, engine {e:?}");
            assert!(r.grounded && e.grounded);
        }
    }

    #[test]
    fn a_walk_uphill_beside_a_wall_agrees() {
        // physics-engine#653: up a 20° ramp, pressing into the wall beside it. The crease of
        // ramp and wall rises, and the character walks on up it.
        let geometry = Geometry {
            wedges: vec![([0.0, 1.0, 0.0], [2.747, 1.0, 5.0])],
            boxes: vec![([0.0, 2.0, 2.0], [5.0, 4.0, 1.0])],
            ..Geometry::default()
        };
        let c = Controller::default();
        let (at, desired) = ([1.0, 1.459, 0.69], [-0.08, 0.0, 0.05]);
        let (r, e) = (
            rapier(&geometry, c, at, desired),
            engine(&geometry, c, at, desired),
        );
        // Rapier's slide loses a little of the pace between the two faces, the engine's none.
        assert!(close(r, e, 1e-2), "rapier {r:?}, engine {e:?}");
        assert!(e.translation[0] < -0.06, "{e:?}");
    }

    #[test]
    fn a_step_edge_move_agrees() {
        // The ARPG stairs case (physics-engine#356/#357): a 0.205 m step edge, mid-climb.
        let geometry = Geometry {
            floor: true,
            boxes: vec![([9.8, 0.1025, 0.0], [0.2, 0.1025, 0.8])],
            ..Geometry::default()
        };
        let c = Controller {
            autostep: Some((0.25, 0.15)),
            ..Controller::default()
        };
        let (at, desired) = ([10.28551, 0.8126206, 0.0], [-0.033333335, -0.002725, 0.0]);
        let (r, e) = (
            rapier(&geometry, c, at, desired),
            engine(&geometry, c, at, desired),
        );
        assert!(close(r, e, 2e-3), "rapier {r:?}, engine {e:?}");
    }

    #[test]
    fn a_shallow_landing_ends_at_the_offset() {
        // physics-engine#349: walking at 2 m/s while falling the last 1.3 mm onto the floor
        // (gap 3.8 mm, approach cosine 0.08) stops `offset` above it, as Rapier does.
        let geometry = Geometry {
            floor: true,
            ..Geometry::default()
        };
        let c = Controller::default();
        let (at, desired) = ([0.0, 0.8038, 0.0], [0.0333, -0.00267, 0.0]);
        let (r, e) = (
            rapier(&geometry, c, at, desired),
            engine(&geometry, c, at, desired),
        );
        assert!(close(r, e, 1e-5), "rapier {r:?}, engine {e:?}");
    }
}

#[cfg(all(test, feature = "engine", feature = "rapier"))]
#[test]
fn actual_greyhaven_rock_grounding_and_seam_moves_match_same_pose_rapier() {
    let geometry = Geometry {
        hulls: vec![
            ConvexHull {
                position: [0.0, 1.1, 0.0],
                vertices: crate::greyhaven_fixture::vertices(),
            },
            ConvexHull {
                position: [2.4, 1.1, 0.0],
                vertices: crate::greyhaven_fixture::vertices(),
            },
        ],
        ..Geometry::default()
    };
    let controller = Controller {
        half_segment: 0.6,
        radius: 0.3,
        ..Controller::default()
    };
    for at in [[0.0, 3.4, 0.0], [0.5, 3.4, 0.0], [1.2, 3.4, 0.0]] {
        for desired in [[0.0, -0.8, 0.0], [0.15, -0.8, 0.05]] {
            let reference = rapier(&geometry, controller, at, desired);
            let actual = engine(&geometry, controller, at, desired);
            for axis in 0..3 {
                assert!(
                    (actual.translation[axis] - reference.translation[axis]).abs() < 0.015,
                    "at={at:?} desired={desired:?}: engine={actual:?}, Rapier={reference:?}"
                );
            }
            assert_eq!(
                actual.grounded, reference.grounded,
                "at={at:?} desired={desired:?}: {actual:?}/{reference:?}"
            );
        }
    }
}
