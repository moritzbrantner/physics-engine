use super::*;

fn next(seed: &mut u64) -> u64 {
    *seed = seed
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    *seed
}
fn coordinate(seed: &mut u64) -> Real {
    (next(seed) >> 32) as Real / u32::MAX as Real * 40.0 - 20.0
}
fn shape(index: u64) -> Shape {
    match index % 4 {
        0 => Shape::Sphere(0.6),
        1 => Shape::Box(V(0.5, 1.0, 0.3)),
        2 => Shape::capsule(0.7, 0.3),
        _ => Shape::wedge(V(1.0, 0.7, 0.5)),
    }
}
#[test]
fn conservative_bounds_match_exhaustive_current_geometry_for_seeded_rotated_shapes() {
    let mut seed = 0x194_2026_0930;
    let mut pruned = Vec::new();
    let mut exhaustive = Vec::new();
    for _ in 0..20 {
        let mut world = World::new(super::super::Config {
            gravity: V::ZERO,
            ..Default::default()
        })
        .unwrap();
        for id in 0..32 {
            let mut body = Body::fixture(
                id,
                shape(id),
                V(
                    coordinate(&mut seed),
                    coordinate(&mut seed),
                    coordinate(&mut seed),
                ),
                0.0,
            );
            let angle = coordinate(&mut seed) * 0.1;
            body.orientation =
                Quaternion(0.0, libm::sinf(angle / 2.0), 0.0, libm::cosf(angle / 2.0));
            body.sensor = id % 5 == 0;
            world.add_body(body).unwrap();
        }
        for index in 0..16 {
            let pose = QueryPose {
                shape: shape(index),
                position: V(
                    coordinate(&mut seed),
                    coordinate(&mut seed),
                    coordinate(&mut seed),
                ),
                orientation: Quaternion(0.0, 0.0, 0.6, 0.8),
            };
            let filter = QueryFilter {
                include_sensors: true,
                exclude: Some(world.body_id(index).unwrap()),
                ..Default::default()
            };
            for cast in [
                None,
                Some(ShapeCast::new(
                    pose,
                    V(
                        coordinate(&mut seed),
                        coordinate(&mut seed),
                        coordinate(&mut seed),
                    ),
                )),
            ] {
                let fast = world.shape_query(
                    pose,
                    cast,
                    (filter, Asker::Public),
                    &mut pruned,
                    Among::Tree,
                );
                let reference = world.shape_query(
                    pose,
                    cast,
                    (filter, Asker::Public),
                    &mut exhaustive,
                    Among::Every(&[]),
                );
                assert_eq!(
                    fast.as_ref().err().map(|error| error.reason),
                    reference.as_ref().err().map(|error| error.reason)
                );
                assert_eq!(pruned, exhaustive, "query {index}, cast {cast:?}");
                assert!(
                    fast.is_ok(),
                    "bounded seeded control unexpectedly failed: {fast:?}"
                );
                assert!(fast.unwrap().exact_candidates <= reference.unwrap().exact_candidates);
            }
        }
    }
}

#[test]
fn warmed_query_outputs_reuse_capacity_and_prune_unrelated_geometry() {
    let mut world = World::new(super::super::Config {
        gravity: V::ZERO,
        ..Default::default()
    })
    .unwrap();
    for id in 0..512 {
        world
            .add_body(Body::fixture(
                id,
                Shape::Sphere(0.5),
                V(id as Real * 10.0, 0.0, 0.0),
                0.0,
            ))
            .unwrap();
    }
    let pose = QueryPose::new(Shape::Sphere(0.5), V::ZERO);
    let mut hits = Vec::new();
    world
        .overlap_shape(pose, QueryFilter::default(), &mut hits)
        .unwrap();
    let capacity = hits.capacity();
    for _ in 0..128 {
        let stats = world
            .overlap_shape(pose, QueryFilter::default(), &mut hits)
            .unwrap();
        assert!(stats.bodies_visited <= 2, "tree visits only nearby bodies");
        assert!(stats.bound_tests <= 2);
        assert_eq!(stats.exact_candidates, 1);
        assert_eq!(stats.current_queries, 1);
        assert_eq!(stats.output_capacity_growths, 0);
        assert_eq!(hits.capacity(), capacity);
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].body, world.body_id(0).unwrap());
    }
}

#[test]
#[ignore = "explicit paired query work/timing evidence; semantic reference controls run normally"]
fn paired_query_workload_evidence() {
    use std::time::Instant;
    for case in ["sparse-overlap", "sparse-cast", "miss"] {
        let mut world = World::new(super::super::Config {
            gravity: V::ZERO,
            ..Default::default()
        })
        .unwrap();
        for id in 0..512 {
            world
                .add_body(Body::fixture(
                    id,
                    shape(id),
                    V(id as Real * 10.0, 0.0, 0.0),
                    0.0,
                ))
                .unwrap();
        }
        for index in 0..4 {
            let pose = QueryPose::new(
                shape(index),
                match case {
                    "sparse-cast" => V(-5.0, 0.0, 0.0),
                    "miss" => V(0.0, 100.0, 0.0),
                    _ => V::ZERO,
                },
            );
            let cast = (case == "sparse-cast").then(|| ShapeCast::new(pose, V(10.0, 0.0, 0.0)));
            let mut hits = Vec::new();
            let mut reference = Vec::new();
            world
                .shape_query(
                    pose,
                    cast,
                    (QueryFilter::default(), Asker::Public),
                    &mut hits,
                    Among::Tree,
                )
                .unwrap();
            world
                .shape_query(
                    pose,
                    cast,
                    (QueryFilter::default(), Asker::Public),
                    &mut reference,
                    Among::Every(&[]),
                )
                .unwrap();
            assert_eq!(hits, reference);
            for trial in 0..3 {
                for prune in [false, true] {
                    let out = if prune { &mut hits } else { &mut reference };
                    let start = Instant::now();
                    let mut last = QueryStats::default();
                    for _ in 0..256 {
                        last = world
                            .shape_query(
                                pose,
                                cast,
                                (QueryFilter::default(), Asker::Public),
                                out,
                                if prune {
                                    Among::Tree
                                } else {
                                    Among::Every(&[])
                                },
                            )
                            .unwrap();
                        assert_eq!(last.output_capacity_growths, 0);
                    }
                    let elapsed = start.elapsed().as_secs_f64() * 1000.0;
                    println!(
                        "QUERY_EVIDENCE {{\"case\":\"{case}\",\"shape\":{index},\"trial\":{trial},\"pruned\":{prune},\"queries\":256,\"ms\":{elapsed},\"visited\":{},\"exact\":{},\"primitive_queries\":{},\"iterations\":{},\"axes\":{},\"output_bytes\":{}}}",
                        last.bodies_visited,
                        last.exact_candidates,
                        last.primitive_queries,
                        last.sweep_iterations,
                        last.axes_tested,
                        last.output_capacity_bytes
                    );
                }
                assert_eq!(hits, reference);
            }
        }
    }
}

/// Queries touching a body only to rounding, near and far from the origin beside a body farther
/// still: each leaf's own room and the query's own padding together never drop a hit (#646).
#[test]
fn grazing_queries_match_exhaustive_ones_far_from_the_origin() {
    let mut seed = 0x646;
    let (mut pruned, mut exhaustive) = (Vec::new(), Vec::new());
    let mut hits = 0;
    for centre in [0.0, 700.0, 2e4, 6e5, 1e7] {
        let mut world = World::new(super::super::Config {
            gravity: V::ZERO,
            ..Default::default()
        })
        .unwrap();
        for id in 0..48 {
            let at = V(
                centre + coordinate(&mut seed),
                coordinate(&mut seed),
                coordinate(&mut seed) - centre,
            );
            let mut body = Body::fixture(id, shape(id), at, f32::from(id % 3 == 0 && id % 4 != 3));
            let angle = coordinate(&mut seed) * 0.1;
            body.orientation =
                Quaternion(0.0, libm::sinf(angle / 2.0), 0.0, libm::cosf(angle / 2.0));
            world.add_body(body).unwrap();
        }
        world
            .add_body(Body::fixture(
                99,
                Shape::Sphere(1.0),
                V(0.0, -1e8, 0.0),
                1.0,
            ))
            .unwrap();
        for index in 0..480 {
            let target = world.body(world.body_id(index % 48).unwrap()).unwrap();
            // A sphere resting against the target along one axis, off by a few ulps either way,
            // and one sweeping past it in that same place.
            let (axis, extent) = match (target.shape, index / 48 % 3) {
                (Shape::Sphere(r), axis) => (axis, r),
                (Shape::Capsule { radius, .. }, axis @ (0 | 2)) => (axis, radius),
                (
                    Shape::Capsule {
                        half_segment,
                        radius,
                    },
                    _,
                ) => (1, half_segment + radius),
                (Shape::Box(half) | Shape::Wedge(half), _) => (1, half.1),
                _ => unreachable!(),
            };
            let unit = [V(1.0, 0.0, 0.0), V(0.0, 1.0, 0.0), V(0.0, 0.0, 1.0)];
            let (radius, ulps) = (0.4, (next(&mut seed) >> 40) % 9);
            let nudge = (ulps as Real - 4.0) * 0.5 * Real::EPSILON * (1.0 + centre);
            let at = target.position + unit[axis as usize] * (extent + radius + nudge);
            let pose = QueryPose::new(Shape::Sphere(radius), at);
            let tangent = unit[(axis as usize + 1) % 3] * 4.0;
            let from = QueryPose::new(Shape::Sphere(radius), at - tangent);
            for (pose, cast) in [
                (pose, None),
                (from, Some(ShapeCast::new(from, tangent * 2.0))),
            ] {
                let ask = (QueryFilter::default(), Asker::Public);
                world
                    .shape_query(pose, cast, ask, &mut pruned, Among::Tree)
                    .unwrap();
                world
                    .shape_query(pose, cast, ask, &mut exhaustive, Among::Every(&[]))
                    .unwrap();
                assert_eq!(pruned, exhaustive, "{centre}: query {index}, cast {cast:?}");
                hits += pruned.len();
            }
            // A ray skimming the target's surface at that place.
            let skim = at - unit[axis as usize] * radius - tangent;
            let ray = RayCast::new(skim, tangent * 2.0);
            let (mut near, mut all) = (Vec::new(), Vec::new());
            world
                .cast_ray(ray, QueryFilter::default(), &mut near)
                .unwrap();
            world
                .ray_query(ray, QueryFilter::default(), &mut all, false)
                .unwrap();
            assert_eq!(near, all, "{centre}: ray {index}");
            hits += near.len();
        }
    }
    assert!(hits > 500, "{hits} hits");
}

/// A move skips a body on the strength of a contact already found: the gap a motion keeps
/// along the starting contact's normal ([`motion_stays_clear`]), and the plane the body was
/// behind for an earlier pose of the same capsule ([`Plane::clears`]). Neither may skip one the
/// geometry kernels hit, near or far from the origin, for motions along the surface included.
#[test]
fn a_known_contact_never_hides_a_hit() {
    let mut seed = 0x657_2026_1223;
    let mut unit = |scale: Real| {
        let mut one = || (next(&mut seed) >> 32) as Real / u32::MAX as Real * 2.0 - 1.0;
        V(one(), one(), one()) * scale
    };
    let (mut cleared, mut swept_misses, mut hits) = (0, 0, 0);
    let (mut behind_plane, mut apart) = (0, 0);
    for round in 0..60_000_u64 {
        let origin = V(1.0, 0.1, -1.0) * [0.0, 100.0, 16_000.0][round as usize % 3];
        let turned = |shape, position, by: V| {
            let mut body = Body::fixture(1, shape, position, 0.0);
            let length = libm::sqrtf(1.0 + by.dot(by));
            body.orientation =
                Quaternion(by.0 / length, by.1 / length, by.2 / length, 1.0 / length);
            body
        };
        let target = turned(shape(round / 4), origin, unit(1.0));
        let start = origin + unit(2.0);
        let mut query = turned(shape(round), start, unit(1.0));
        let mut stats = QueryStats::default();
        let initial = current(&query, &target, &mut stats).unwrap();
        // Half the motions run along the surface, leaning in or out of it by little.
        let mut displacement = unit(1.5);
        if round % 2 == 0 {
            let n = initial.normal;
            let lean = unit(1.0).0 * [1e-7, 1e-5, 1e-3][(round / 2) as usize % 3];
            displacement -= n * (displacement.dot(n) - lean);
            query.position += n * (initial.separation * 0.999);
        }
        let start = query.position;
        let initial = current(&query, &target, &mut stats).unwrap();
        // A quarter of them end within rounding of where they would touch.
        if round % 4 == 1 {
            let n = initial.normal;
            let touch = initial.separation * (1.0 + unit(1.0).0 * 1e-6);
            displacement = n * touch;
        }
        let sweep = |query: &Body, displacement| {
            let mut work = PrimitiveWork3::default();
            primitive::snapshot_sweep(query, &target, displacement, 128, &mut work).unwrap()
        };
        if initial.separation > 0.0 {
            let hit = sweep(&query, displacement);
            let clear = motion_stays_clear(&initial, displacement, &query, &target);
            assert!(!(clear && hit.is_some()), "round {round}: {hit:?}");
            cleared += u32::from(clear);
            swept_misses += u32::from(hit.is_none());
            hits += u32::from(hit.is_some());
        }

        let cast = ShapeCast::new(
            QueryPose {
                shape: query.shape,
                position: start,
                orientation: query.orientation,
            },
            displacement,
        );
        let mut plane = None;
        let _ = primitive_hit(
            &mut query,
            start,
            &target,
            Some(cast),
            displacement,
            &mut stats,
            &mut plane,
        );
        let Some(plane) = plane else { continue };
        // Another query of the move: a little farther on, slightly inflated, another way.
        query.position = start + unit(0.3);
        if let Shape::Capsule { radius, .. } = &mut query.shape {
            *radius += 0.01;
        }
        let displacement = unit(0.5);
        let capsule = super::super::terrain::capsule_of(&query).unwrap();
        let contact = current(&query, &target, &mut stats).unwrap();
        let missed = contact.separation > 0.0 && sweep(&query, displacement).is_none();
        let clears = plane.clears(capsule, displacement);
        assert!(missed || !clears, "round {round}: {contact:?}");
        behind_plane += u32::from(clears);
        apart += u32::from(missed);
    }
    assert!(hits > 3_000, "{hits} hits");
    // Most misses need no sweep, and many no exact test at all.
    assert!(
        cleared * 10 > swept_misses * 7,
        "{cleared} of {swept_misses}"
    );
    assert!(behind_plane * 2 > apart, "{behind_plane} of {apart}");
}
