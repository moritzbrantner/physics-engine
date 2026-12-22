//! A small CCD sphere crossing many times its radius in one substep must still hit a thin box,
//! on its face and on its rounded edge. In f32 the sweep's rounding exceeded its own surface
//! tolerance over such a travel, rejected the impact and let the sphere through.
use physics_engine::approximate::{Body, Config, Shape, Vector as V, World};

#[test]
fn a_fast_small_ccd_sphere_hits_a_thin_box_on_its_face_and_edge() {
    const HALF: V = V(0.1, 2.0, 2.0);
    for substeps in [1_u8, 4] {
        for radius in [0.05_f32, 0.2] {
            for speed in [100.0_f32, 300.0, 1000.0, 3000.0, 10000.0] {
                // The face, then an offset where the sphere meets the box's edge.
                for y in [0.3, HALF.1 + 0.5 * radius] {
                    let missed = (0..100)
                        .filter(|&k| {
                            let mut world = World::new(Config {
                                gravity: V::ZERO,
                                substeps,
                                ..Config::default()
                            })
                            .unwrap();
                            world
                                .add_body(Body::new(Shape::Box(HALF), V::ZERO, 0.0))
                                .unwrap();
                            let travel = speed / 60.0 / f32::from(substeps);
                            let gap = 0.1 + travel * (0.05 + 0.9 * k as f32 / 100.0);
                            let at = V(-HALF.0 - radius - gap, y, 0.1);
                            let mut ball = Body::new(Shape::Sphere(radius), at, 1.0);
                            ball.velocity = V(speed, 0.0, 0.0);
                            ball.ccd = true;
                            let ball = world.add_body(ball).unwrap();
                            for _ in 0..2 {
                                world.step(1.0 / 60.0).unwrap();
                            }
                            world.body(ball).unwrap().velocity.0 > 0.999 * speed
                        })
                        .count();
                    assert_eq!(
                        missed, 0,
                        "substeps {substeps}, radius {radius}, speed {speed}, y {y}: \
                         spheres of 100 that passed through"
                    );
                }
            }
        }
    }
}
