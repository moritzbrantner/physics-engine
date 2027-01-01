//! Prepared hulls, meshes and heightfields (#528): admission through a shared preparation is
//! exactly `add_convex_hull` / `add_triangle_mesh` / `add_heightfield`.
use physics_engine::approximate::{
    Body, Config, ConvexHullDesc, HeightfieldDesc, HeightfieldPreparation, Material,
    PreparedConvexHull, PreparedHeightfield, PreparedTriangleMesh, QueryFilter, RayCast, Shape,
    TriangleMeshDesc, Vector as V, World,
};

fn hull_vertices() -> Vec<V> {
    vec![
        V(1.0, 0.0, 0.0),
        V(-1.0, 0.0, 0.0),
        V(0.0, 1.0, 0.0),
        V(0.0, -1.0, 0.0),
        V(0.0, 0.0, 1.0),
        V(0.0, 0.0, -1.0),
    ]
}

const QUAD: [V; 4] = [
    V(-4.0, 0.0, -4.0),
    V(4.0, 0.0, -4.0),
    V(4.0, 0.0, 4.0),
    V(-4.0, 0.0, 4.0),
];
const TRIANGLES: [[u32; 3]; 2] = [[0, 1, 2], [0, 2, 3]];

fn with_dynamic(mut w: World) -> World {
    let mut ball = Body::keyed(3, Shape::Sphere(0.25), V(0.0, 1.6, 0.05), 1.0);
    ball.sleep_allowed = false;
    w.add_body(ball).unwrap();
    w
}

fn from_descriptions() -> World {
    let mut w = World::new(Config::default()).unwrap();
    w.add_convex_hull(
        ConvexHullDesc {
            vertices: hull_vertices(),
            position: V(0.0, 0.0, 0.0),
            material: Material::default(),
        },
        Some(1),
    )
    .unwrap();
    w.add_triangle_mesh(
        TriangleMeshDesc {
            position: V(0.0, -2.0, 0.0),
            vertices: QUAD.to_vec(),
            triangles: TRIANGLES.to_vec(),
            material: Material::default(),
        },
        Some(2),
    )
    .unwrap();
    with_dynamic(w)
}

fn from_prepared(hull: &PreparedConvexHull, mesh: &PreparedTriangleMesh) -> World {
    let mut w = World::new(Config::default()).unwrap();
    w.add_prepared_convex_hull(hull, V(0.0, 0.0, 0.0), Material::default(), Some(1))
        .unwrap();
    w.add_prepared_triangle_mesh(mesh, V(0.0, -2.0, 0.0), Material::default(), Some(2))
        .unwrap();
    with_dynamic(w)
}

#[test]
fn prepared_admission_gives_bit_identical_steps_and_queries_in_every_world() {
    let hull = PreparedConvexHull::new(&hull_vertices()).unwrap();
    let mesh = PreparedTriangleMesh::new(&QUAD, TRIANGLES.to_vec()).unwrap();
    let mut worlds = [
        from_descriptions(),
        from_prepared(&hull, &mesh),
        from_prepared(&hull, &mesh),
    ];
    for _ in 0..120 {
        let states = worlds.each_mut().map(|w| {
            w.step(1.0 / 60.0).unwrap();
            let body = w.bodies().find(|b| b.key == Some(3)).unwrap().clone();
            let ray = RayCast::new(V(0.2, 3.0, 0.1), V(0.0, -6.0, 0.0));
            let hit = w.cast_ray_first(ray, QueryFilter::default()).unwrap();
            (
                body.position,
                body.velocity,
                body.orientation,
                hit.map(|h| (h.fraction.to_bits(), h.normal)),
            )
        });
        assert_eq!(states[0], states[1]);
        assert_eq!(states[1], states[2]);
    }
}

#[test]
fn prepared_admission_validates_and_rolls_back_like_the_descriptions() {
    assert!(PreparedConvexHull::new(&[V::ZERO]).is_err());
    assert!(PreparedTriangleMesh::new(&[], TRIANGLES.to_vec()).is_err());
    let hull = PreparedConvexHull::new(&hull_vertices()).unwrap();
    let mesh = PreparedTriangleMesh::new(&QUAD, TRIANGLES.to_vec()).unwrap();
    let mut w = World::new(Config::default()).unwrap();
    let material = Material::default();
    assert!(
        w.add_prepared_convex_hull(&hull, V(f32::NAN, 0.0, 0.0), material, None)
            .is_err()
    );
    assert!(
        w.add_prepared_triangle_mesh(&mesh, V(1e13, 0.0, 0.0), material, None)
            .is_err()
    );
    w.add_prepared_convex_hull(&hull, V::ZERO, material, Some(7))
        .unwrap();
    assert!(
        w.add_prepared_triangle_mesh(&mesh, V::ZERO, material, Some(7))
            .is_err()
    );
    assert_eq!(
        w.add_prepared_convex_hull(&hull, V::X, material, Some(7)),
        Err(physics_engine::approximate::Error::DuplicateKey(7))
    );
    assert_eq!(w.body_count(), 1);
    // The handle stays usable after the rejected admission.
    w.add_prepared_triangle_mesh(&mesh, V::ZERO, material, Some(8))
        .unwrap();
    assert_eq!(w.body_count(), 2);
}

fn terrain() -> HeightfieldDesc {
    let n = 9;
    let heights = (0..n * n)
        .map(|i| 0.4 * ((i % n) as f32 * 0.7).sin() * ((i / n) as f32 * 0.5).cos())
        .collect();
    let mut removed_cells = vec![false; (n - 1) * (n - 1)];
    removed_cells[0] = true;
    HeightfieldDesc {
        origin: V(-8.0, -1.0, -8.0),
        cell_size: (2.0, 2.0),
        columns: n,
        rows: n,
        heights,
        removed_cells: Some(removed_cells),
        material: Material::default(),
    }
}

fn terrain_world(config: Config, ground: impl FnOnce(&mut World)) -> World {
    let mut w = World::new(config).unwrap();
    ground(&mut w);
    let mut ball = Body::keyed(3, Shape::Sphere(0.25), V(0.3, 1.0, 0.1), 1.0);
    ball.sleep_allowed = false;
    w.add_body(ball).unwrap();
    w
}

#[test]
fn prepared_heightfield_admission_matches_add_heightfield_in_differently_configured_worlds() {
    let prepared = PreparedHeightfield::new(&terrain()).unwrap();
    let lane = Config {
        substeps: 2,
        velocity_iterations: 1,
        ..Config::default()
    };
    for config in [Config::default(), lane] {
        let mut worlds = [
            terrain_world(config, |w| {
                w.add_heightfield(terrain(), Some(1)).unwrap();
            }),
            terrain_world(config, |w| {
                w.add_prepared_heightfield(&prepared, Material::default(), Some(1))
                    .unwrap();
            }),
        ];
        for _ in 0..120 {
            let states = worlds.each_mut().map(|w| {
                w.step(1.0 / 60.0).unwrap();
                let ball = w.bodies().find(|b| b.key == Some(3)).unwrap().clone();
                let ground = w.bodies().find(|b| b.key == Some(1)).unwrap().clone();
                let ray = RayCast::new(V(2.2, 3.0, -1.1), V(0.0, -6.0, 0.0));
                let hit = w.cast_ray_first(ray, QueryFilter::default()).unwrap();
                (
                    ball.position,
                    ball.velocity,
                    ball.orientation,
                    ground.position,
                    ground.shape,
                    hit.map(|h| (h.fraction.to_bits(), h.normal)),
                )
            });
            assert_eq!(states[0], states[1]);
        }
    }
}

#[test]
fn a_heightfield_prepared_in_parts_is_the_one_prepared_at_once() {
    let desc = terrain();
    let whole = format!("{:?}", PreparedHeightfield::new(&desc).unwrap());
    let cells = (desc.columns - 1) * (desc.rows - 1);
    for step in [1, 7, cells] {
        let mut preparation = HeightfieldPreparation::new(&desc).unwrap();
        let mut calls = 1;
        while !preparation.advance(step).unwrap() {
            calls += 1;
        }
        assert_eq!(calls, cells.div_ceil(step));
        assert_eq!(format!("{:?}", preparation.finish().unwrap()), whole);
    }
    let mut bad = terrain();
    bad.heights.pop();
    assert!(HeightfieldPreparation::new(&bad).is_err());
}

#[test]
fn prepared_heightfield_validates_and_rolls_back_like_the_description() {
    let mut bad = terrain();
    bad.heights.pop();
    assert!(PreparedHeightfield::new(&bad).is_err());
    let prepared = PreparedHeightfield::new(&terrain()).unwrap();
    let mut w = World::new(Config::default()).unwrap();
    w.add_prepared_heightfield(&prepared, Material::default(), Some(7))
        .unwrap();
    assert!(
        w.add_prepared_heightfield(&prepared, Material::default(), Some(7))
            .is_err()
    );
    assert_eq!(w.body_count(), 1);
    w.add_prepared_heightfield(&prepared, Material::default(), Some(8))
        .unwrap();
    assert_eq!(w.body_count(), 2);
}

#[test]
fn mesh_memory_distinguishes_shared_and_independent_geometry_and_released_slots() {
    let mut worlds = [
        World::new(Config::default()).unwrap(),
        World::new(Config::default()).unwrap(),
    ];
    let shared = PreparedTriangleMesh::new(&QUAD, TRIANGLES.to_vec()).unwrap();
    let a = worlds[0]
        .add_prepared_triangle_mesh(&shared, V::ZERO, Material::default(), Some(1))
        .unwrap();
    let b = worlds[1]
        .add_prepared_triangle_mesh(&shared, V::ZERO, Material::default(), Some(2))
        .unwrap();
    let separate = worlds[1]
        .add_triangle_mesh(
            TriangleMeshDesc {
                position: V::Y,
                vertices: QUAD.to_vec(),
                triangles: TRIANGLES.to_vec(),
                material: Material::default(),
            },
            Some(3),
        )
        .unwrap();

    let bytes = worlds[0].triangle_mesh_stats(a).unwrap().retained_bytes;
    assert!(bytes > 0);
    let sample = World::triangle_mesh_memory(&worlds);
    assert_eq!(sample.references, 3);
    assert_eq!(sample.unique_preparations, 2);
    assert_eq!(sample.unique_geometry_bytes, 2 * bytes);
    assert_eq!(sample.referenced_geometry_bytes, 3 * bytes);
    assert!(sample.owned_slot_bytes > 0);

    let clone = worlds[0].clone();
    assert_eq!(
        World::triangle_mesh_memory([&worlds[0], &clone]).unique_geometry_bytes,
        bytes
    );

    worlds[0].remove_body(a).unwrap();
    worlds[1].remove_body(b).unwrap();
    worlds[1].remove_body(separate).unwrap();
    let released = World::triangle_mesh_memory(&worlds);
    assert_eq!(released.references, 0);
    assert_eq!(released.unique_preparations, 0);
    assert_eq!(released.unique_geometry_bytes, 0);
    assert_eq!(released.referenced_geometry_bytes, 0);
    assert_eq!(released.owned_slot_bytes, sample.owned_slot_bytes);
}

#[test]
#[cfg(feature = "work-counters")]
fn triangle_mesh_preparation_counts_unique_work_not_admissions_or_queries() {
    use physics_engine::work::{self, Counter};

    work::reset();
    let prepared = PreparedTriangleMesh::new(&QUAD, TRIANGLES.to_vec()).unwrap();
    let mut worlds = [
        World::new(Config::default()).unwrap(),
        World::new(Config::default()).unwrap(),
    ];
    for world in &mut worlds {
        world
            .add_prepared_triangle_mesh(&prepared, V::ZERO, Material::default(), Some(1))
            .unwrap();
        let hit = world
            .cast_ray_first(
                RayCast::new(V::Y, V(0.0, -2.0, 0.0)),
                QueryFilter::default(),
            )
            .unwrap();
        assert!(hit.is_some());
    }
    assert_eq!(work::get(Counter::MeshPreparations), TRIANGLES.len() as u64);
    assert!(work::get(Counter::MeshTriangles) > 0);
}
