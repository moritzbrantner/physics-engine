//! Liquids and gases (`physics_engine::fluid`) do what fluids do. Rapier has no fluids, so these
//! scenes are judged against conservation, statics and the closed forms named in each test.

use physics_engine::BodyId;
use physics_engine::approximate::{
    Body, Config, HeightfieldDesc, Material, Quaternion, Shape, Vector as V, World,
};
use physics_engine::fluid::{
    DropletDesc, Gas, GasConfig, Liquid, LiquidConfig, Nozzle, ParcelDesc,
};

const DT: f64 = 1.0 / 60.0;

fn world() -> World {
    let mut world = World::new(Config::default()).unwrap();
    world
        .add_body(Body::new(Shape::HalfSpace, V::ZERO, 0.0))
        .unwrap();
    world
}

fn wall(world: &mut World, half: V, at: V) -> BodyId {
    world
        .add_body(Body::new(Shape::Box(half), at, 0.0))
        .unwrap()
}

fn run(liquid: &mut Liquid, world: &World, seconds: f64) {
    for _ in 0..(seconds / DT) as u32 {
        liquid.step(world, DT).unwrap();
    }
}

/// A quarter of a litre at `at`, let go.
fn drop(at: V) -> DropletDesc {
    DropletDesc {
        position: at,
        velocity: V::ZERO,
        volume: 0.000_25,
        age: 0.0,
        tag: 0,
    }
}

fn close(a: f32, b: f32) -> bool {
    (a - b).abs() <= 1e-3 * b
}

#[test]
fn water_poured_on_one_spot_spreads_as_a_round_film_and_comes_to_rest() {
    let world = world();
    let mut water = Liquid::new(&world, LiquidConfig::default()).unwrap();
    for _ in 0..256 {
        water.add(drop(V(0.0, 1.0, 0.0))).unwrap();
        water.step(&world, DT).unwrap();
    }
    run(&mut water, &world, 4.0);
    assert!(water.droplets().is_empty());
    assert_eq!(water.moving(), 0);
    assert!(close(water.volume(), 0.064), "nothing is lost");
    // 64 litres 8 mm deep are 8 m²: a disc 1.6 m in radius.
    let far = |axis: fn(V) -> f32| {
        let rims = water.puddles().iter().map(|p| axis(p.point) + p.radius);
        rims.fold(0.0_f32, f32::max)
    };
    let rims = [far(|p| p.0), far(|p| -p.0), far(|p| p.2), far(|p| -p.2)];
    println!("{} puddles, rims at {rims:?}", water.puddles().len());
    assert!(rims.iter().all(|r| (1.0..2.8).contains(r)), "{rims:?}");
    for p in water.puddles() {
        assert!((0.007..0.02).contains(&p.depth), "{p:?}");
        assert!(p.point.1.abs() < 1e-4 && p.normal == V::Y);
    }
    // In one piece: from any puddle to every other over puddles that touch.
    let puddles = water.puddles();
    let mut reached = vec![0];
    let mut next = 0;
    while let Some(&from) = reached.get(next) {
        next += 1;
        for (i, p) in puddles.iter().enumerate() {
            let gap = (p.point - puddles[from].point).length();
            if !reached.contains(&i) && gap <= p.radius + puddles[from].radius {
                reached.push(i);
            }
        }
    }
    assert_eq!(reached.len(), puddles.len(), "{puddles:?}");
}

#[test]
fn water_in_a_basin_stays_in_and_stands_deeper() {
    let mut world = world();
    for (half, at) in [
        (V(0.05, 0.5, 0.65), V(-0.6, 0.5, 0.0)),
        (V(0.05, 0.5, 0.65), V(0.6, 0.5, 0.0)),
        (V(0.65, 0.5, 0.05), V(0.0, 0.5, -0.6)),
        (V(0.65, 0.5, 0.05), V(0.0, 0.5, 0.6)),
    ] {
        wall(&mut world, half, at);
    }
    let mut water = Liquid::new(&world, LiquidConfig::default()).unwrap();
    for _ in 0..200 {
        water.add(drop(V(0.1, 0.8, 0.0))).unwrap();
        water.step(&world, DT).unwrap();
    }
    run(&mut water, &world, 2.0);
    assert!(close(water.volume(), 0.05));
    for p in water.puddles() {
        assert!(p.point.0.abs() < 0.55 && p.point.2.abs() < 0.55, "{p:?}");
        assert!(p.point.1.abs() < 1e-4, "{p:?}");
    }
    let deepest = water.puddles().iter().map(|p| p.depth).fold(0.0, f32::max);
    assert!(deepest > 0.012, "50 litres on 1.2 m²: {deepest}");
}

#[test]
fn a_puddle_slides_down_a_slope_at_the_speed_its_viscosity_allows() {
    // Water is held by its drag (Chézy), a thick liquid by its viscosity (Nusselt).
    let water = |pull: f32| (pull * 0.008 / 0.013).sqrt();
    let thick = |pull: f32| pull * 0.008 * 0.008 / (3.0 * 1e-3);
    let films = [10.0_f32, 25.0].map(|degrees| {
        let pull = 9.81 * degrees.to_radians().sin();
        [(degrees, 1e-6, water(pull)), (degrees, 1e-3, thick(pull))]
    });
    for (degrees, viscosity, film) in films.into_iter().flatten() {
        let (s2, c2) = (0.5 * degrees.to_radians()).sin_cos();
        let mut world = World::new(Config::default()).unwrap();
        let mut slab = Body::new(Shape::Box(V(40.0, 0.5, 10.0)), V::ZERO, 0.0);
        // Turned about z: downhill is −x.
        slab.orientation = Quaternion(0.0, 0.0, s2, c2);
        world.add_body(slab).unwrap();
        let config = LiquidConfig {
            viscosity,
            ..LiquidConfig::default()
        };
        let mut water = Liquid::new(&world, config).unwrap();
        water.add(drop(V(5.0, 5.0, 0.0))).unwrap();
        run(&mut water, &world, 1.5);
        let from = water.puddles()[0].point;
        run(&mut water, &world, 1.0);
        let p = water.puddles()[0];
        println!(
            "{viscosity} m²/s, {degrees}°: {:?}, a film {film}",
            p.velocity
        );
        assert!(p.velocity.0 < 0.0 && p.velocity.1 < 0.0);
        assert!(((p.velocity.length()) / film - 1.0).abs() < 0.02);
        assert!(((p.point - from).length() / film - 1.0).abs() < 0.02);
    }
}

#[test]
fn a_jet_flies_its_parabola_and_runs_down_the_wall_to_a_pool() {
    let mut world = world();
    wall(&mut world, V(0.1, 2.0, 3.0), V(3.1, 2.0, 0.0));
    let mut water = Liquid::new(&world, LiquidConfig::default()).unwrap();
    let nozzle = Nozzle {
        position: V(0.0, 1.0, 0.0),
        velocity: V(9.0, 2.0, 0.0),
        radius: 0.02,
        spread: 0.01,
        rate: 180.0,
        volume: 0.000_125,
        tag: 7,
    };
    let mut hits = Vec::new();
    for _ in 0..60 {
        water.pour(&nozzle, DT).unwrap();
        water.step(&world, DT).unwrap();
        hits.extend(water.impacts().iter().copied());
    }
    assert!(hits.len() > 110, "{}", hits.len());
    assert!(hits.iter().all(|hit| hit.tag == 7 && hit.normal.0 < -0.9));
    assert!(hits.iter().all(|hit| close(hit.mass, 0.125)));
    // 3 m at 9 m/s: a third of a second, y = 1 + 2/3 − 9.81/18.
    let mean = hits.iter().map(|hit| hit.point.1).sum::<f32>() / hits.len() as f32;
    let exact = 1.0 + 2.0 / 3.0 - 9.81 / 18.0;
    println!("strikes at {mean}, the parabola at {exact}");
    assert!((mean - exact).abs() < 0.02, "{mean} {exact}");
    assert!(water.puddles().iter().any(|p| p.velocity.1 < -1.0));
    run(&mut water, &world, 3.0);
    assert_eq!(water.moving(), 0);
    assert!(close(water.volume(), 180.0 * 0.000_125));
    for p in water.puddles() {
        assert!(p.normal == V::Y && p.point.0 < 3.0, "{p:?}");
    }
}

#[test]
fn a_pool_pours_off_a_ledge_drips_off_a_ceiling_and_falls_when_its_floor_goes() {
    let mut world = world();
    let table = wall(&mut world, V(0.5, 0.05, 0.5), V(0.0, 1.0, 0.0));
    let mut water = Liquid::new(&world, LiquidConfig::default()).unwrap();
    for _ in 0..256 {
        water.add(drop(V(0.1, 1.5, 0.0))).unwrap();
        water.step(&world, DT).unwrap();
    }
    run(&mut water, &world, 2.0);
    let above = |w: &Liquid| {
        let on = w.puddles().iter().filter(|p| p.point.1 > 1.0);
        on.map(|p| p.volume).sum::<f32>()
    };
    let on_table = above(&water);
    println!("{on_table} m³ stay on the table");
    // 8 mm on 1 m², and what of its puddles hangs over.
    assert!((0.003..0.025).contains(&on_table), "{on_table}");
    assert!(close(water.volume(), 0.064));
    // From below it only drips.
    let up = DropletDesc {
        velocity: V(0.0, 6.0, 0.0),
        ..drop(V(0.0, 0.5, 0.0))
    };
    water.add(up).unwrap();
    for _ in 0..60 {
        water.step(&world, DT).unwrap();
        assert!(water.puddles().iter().all(|p| p.normal == V::Y));
    }
    world.remove_body(table).unwrap();
    run(&mut water, &world, 1.5);
    assert_eq!(above(&water), 0.0, "nothing hangs in the air");
    assert_eq!(water.moving(), 0);
}

#[test]
fn a_puddle_rides_what_it_lies_on() {
    let mut world = world();
    let mut lift = Body::new(Shape::Box(V(1.0, 0.1, 1.0)), V(0.0, 1.0, 0.0), 1.0);
    lift.external = true;
    let lift = world.add_body(lift).unwrap();
    let mut water = Liquid::new(&world, LiquidConfig::default()).unwrap();
    water.add(drop(V(0.0, 1.3, 0.0))).unwrap();
    run(&mut water, &world, 1.0);
    for tick in 1..=60 {
        let at = V(tick as f32 * 0.02, 1.0 + tick as f32 * 0.01, 0.0);
        world.set_kinematic_position(lift, at).unwrap();
        world.step(DT).unwrap();
        water.step(&world, DT).unwrap();
    }
    let p = water.puddles()[0];
    println!("{p:?}");
    assert_eq!(p.body, lift);
    assert!((p.point - V(1.2, 1.7, 0.0)).length() < 0.05, "{p:?}");
}

#[test]
fn puddles_slide_down_terrain_and_gather_in_its_hollow() {
    let mut world = World::new(Config::default()).unwrap();
    let n = 21;
    let heights: Vec<f32> = (0..n * n)
        .map(|i| {
            let (r, c) = ((i / n) as f32 - 10.0, (i % n) as f32 - 10.0);
            0.02 * (r * r + c * c)
        })
        .collect();
    world
        .add_heightfield(
            HeightfieldDesc {
                origin: V(-5.0, 0.0, -5.0),
                cell_size: (0.5, 0.5),
                columns: n,
                rows: n,
                heights,
                removed_cells: None,
                material: Material::default(),
            },
            None,
        )
        .unwrap();
    let mut water = Liquid::new(&world, LiquidConfig::default()).unwrap();
    for k in 0..100 {
        let at = V(3.0 + 0.05 * (k % 10) as f32, 2.0, 0.05 * (k / 10) as f32);
        water.add(drop(at)).unwrap();
    }
    run(&mut water, &world, 15.0);
    assert!(close(water.volume(), 0.025));
    for p in water.puddles() {
        let from_middle = p.point.0.hypot(p.point.2);
        assert!(from_middle < 1.3, "it ran down: {p:?}");
    }
}

#[test]
fn liquid_goes_after_its_time_keeps_its_mark_and_may_leave_no_puddle() {
    let world = world();
    let config = LiquidConfig {
        lasts: 2.0,
        ..LiquidConfig::default()
    };
    let mut water = Liquid::new(&world, config).unwrap();
    for tag in [1, 2, 2] {
        let d = drop(V(0.0, 0.5, 0.0));
        water.add(DropletDesc { tag, ..d }).unwrap();
    }
    run(&mut water, &world, 1.0);
    let tags: Vec<_> = water.puddles().iter().map(|p| p.tag).collect();
    assert_eq!(tags, [1, 2], "one of each, side by side");
    let mut burnt = water.clone();
    burnt.retain_puddles(|p| p.tag != 2);
    assert_eq!(burnt.puddles().len(), 1);
    run(&mut burnt, &world, 0.1);
    assert_eq!(burnt.puddles()[0].tag, 1, "what was taken away stays away");
    run(&mut water, &world, 0.9);
    assert_eq!(water.puddles().len(), 2);
    run(&mut water, &world, 0.2);
    assert!(water.is_empty());

    let puddles = 0;
    let mut spray = Liquid::new(&world, LiquidConfig { puddles, ..config }).unwrap();
    spray.add(drop(V(0.0, 0.5, 0.0))).unwrap();
    run(&mut spray, &world, 0.2);
    assert_eq!(spray.droplets().len(), 1);
    run(&mut spray, &world, 0.3);
    assert!(spray.is_empty());
}

/// A warm puff of `load` kilograms.
fn puff(gas: &mut Gas, at: V, radius: f32, temperature: f32, load: f32) {
    gas.add(ParcelDesc {
        position: at,
        velocity: V::ZERO,
        radius,
        temperature,
        load,
        tag: 0,
    })
    .unwrap();
}

#[test]
fn a_thermal_rises_and_widens_as_the_closed_form_has_it() {
    // Morton, Taylor & Turner: a thermal keeps its buoyancy, so far up z ~ t^½ and its radius
    // grows by the entrainment for each metre of rise.
    let world = World::new(Config::default()).unwrap();
    let still = GasConfig {
        turbulence: 0.0,
        cooling: 0.0,
        dryness: 0.0,
        decay: 0.0,
        // Dense enough to stay in sight all the way.
        dimming: 9e5,
        ..GasConfig::default()
    };
    let mut gas = Gas::new(&world, still).unwrap();
    puff(&mut gas, V::ZERO, 0.1, 373.0, 1e-5);
    let mut at = Vec::new();
    for tick in 1..=480 {
        gas.step(&world, DT).unwrap();
        if tick % 120 == 0 {
            let p = gas.parcels()[0];
            at.push((p.position.1, p.radius));
        }
    }
    println!("{at:?}");
    // Measured, as in theirs, from the point it would have started from without a size; the radius
    // is that height times the entrainment.
    let ratio = at[3].1 / at[0].1;
    assert!(
        (1.9..2.1).contains(&ratio),
        "four times as long, twice as high: {ratio}"
    );
    let slope = (at[3].1 - at[0].1) / (at[3].0 - at[0].0);
    assert!((slope - still.entrainment).abs() < 0.01, "{slope}");
}

#[test]
fn steam_spreads_under_a_ceiling_and_leaves_by_the_hole_in_it() {
    let mut world = world();
    // A ceiling at 2.5 m with a gap between x = 1 and x = 2.
    wall(&mut world, V(2.0, 0.1, 3.0), V(-1.0, 2.6, 0.0));
    wall(&mut world, V(1.0, 0.1, 3.0), V(3.0, 2.6, 0.0));
    for (half, at) in [
        (V(0.1, 1.3, 3.0), V(-3.1, 1.3, 0.0)),
        (V(0.1, 1.3, 3.0), V(4.1, 1.3, 0.0)),
        (V(3.7, 1.3, 0.1), V(0.5, 1.3, -1.6)),
        (V(3.7, 1.3, 0.1), V(0.5, 1.3, 1.6)),
    ] {
        wall(&mut world, half, at);
    }
    let mut gas = Gas::new(
        &world,
        GasConfig {
            dryness: 0.0,
            ..GasConfig::default()
        },
    )
    .unwrap();
    let (mut under, mut out) = (0.0_f32, 0);
    let mut wet = 0.0;
    for tick in 0..900 {
        if tick < 600 && tick % 6 == 0 {
            puff(&mut gas, V(-1.0, 0.3, 0.0), 0.12, 373.0, 0.004);
        }
        gas.step(&world, DT).unwrap();
        wet += gas.condensate().iter().map(|c| c.mass).sum::<f32>();
        for p in gas.parcels() {
            let V(x, y, z) = p.position;
            if y < 2.4 && x.abs() < 3.0 {
                assert!(
                    z.abs() < 1.5 && x > -3.0,
                    "through a wall: {:?}",
                    p.position
                );
            }
            assert!(
                !(2.5..2.7).contains(&y) || (1.0..2.0).contains(&x),
                "in the ceiling: {:?}",
                p.position
            );
            if (1.8..2.5).contains(&y) {
                under = under.max((x + 1.0).abs());
            }
        }
        out = out.max(gas.parcels().iter().filter(|p| p.position.1 > 2.7).count());
    }
    println!("{under} m along the ceiling, {out} parcels outside, {wet} kg condensed");
    assert!(under > 1.8, "{under}");
    assert!(out >= 3, "{out}");
    assert!(wet > 0.0);
}

#[test]
fn steam_vanishes_in_dry_air_and_smoke_does_not() {
    let world = world();
    let seconds = |config: GasConfig| {
        let mut gas = Gas::new(&world, config).unwrap();
        puff(&mut gas, V(0.0, 0.3, 0.0), 0.15, 373.0, 0.005);
        (0..1800)
            .take_while(|_| {
                gas.step(&world, DT).unwrap();
                !gas.parcels().is_empty()
            })
            .count() as f64
            * DT
    };
    let room = seconds(GasConfig::default());
    let desert = seconds(GasConfig {
        dryness: 0.015,
        ..GasConfig::default()
    });
    let smoke = seconds(GasConfig {
        dryness: 0.0,
        dimming: 8000.0,
        ..GasConfig::default()
    });
    println!("a room {room} s, dry air {desert} s, smoke {smoke} s");
    assert!(desert < room && room < 0.6 * smoke);
    assert!((0.5..20.0).contains(&room));
}

#[test]
fn a_clone_continues_bit_for_bit_and_units_do_not_matter() {
    let start = |unit: f32| {
        let mut world = World::new(Config {
            length_unit: unit,
            ..Config::default()
        })
        .unwrap();
        world
            .add_body(Body::new(Shape::HalfSpace, V::ZERO, 0.0))
            .unwrap();
        wall(&mut world, V(0.1, 1.0, 1.0) * unit, V(1.0, 1.0, 0.0) * unit);
        let liquid = Liquid::new(&world, LiquidConfig::default()).unwrap();
        let gas = Gas::new(&world, GasConfig::default()).unwrap();
        (world, liquid, gas)
    };
    let step = |world: &World, liquid: &mut Liquid, gas: &mut Gas, unit: f32| {
        let nozzle = Nozzle {
            position: V(0.0, 1.0, 0.0) * unit,
            velocity: V(4.0, 1.0, 0.0) * unit,
            radius: 0.03 * unit,
            spread: 0.05,
            rate: 100.0,
            volume: 0.000_25,
            tag: 0,
        };
        liquid.pour(&nozzle, DT).unwrap();
        liquid.step(world, DT).unwrap();
        gas.add(ParcelDesc {
            position: V(0.0, 0.2, 0.0) * unit,
            velocity: V::Y * unit,
            radius: 0.1 * unit,
            temperature: 370.0,
            load: 0.002,
            tag: 0,
        })
        .unwrap();
        gas.step(world, DT).unwrap();
    };
    let (world, mut liquid, mut gas) = start(1.0);
    for _ in 0..90 {
        step(&world, &mut liquid, &mut gas, 1.0);
    }
    let (mut liquid2, mut gas2) = (liquid.clone(), gas.clone());
    for _ in 0..60 {
        step(&world, &mut liquid, &mut gas, 1.0);
        step(&world, &mut liquid2, &mut gas2, 1.0);
    }
    assert_eq!(liquid.droplets(), liquid2.droplets());
    assert_eq!(liquid.puddles(), liquid2.puddles());
    assert_eq!(gas.parcels(), gas2.parcels());

    // The same scene in centimetres: the same picture.
    let (world, mut cm, mut cm_gas) = start(100.0);
    for _ in 0..150 {
        step(&world, &mut cm, &mut cm_gas, 100.0);
    }
    let mean = |l: &Liquid| {
        let sum = |sum: V, p: &physics_engine::fluid::Puddle| sum + p.point * p.volume;
        l.puddles().iter().fold(V::ZERO, sum) / l.volume()
    };
    let (a, b) = (mean(&liquid), mean(&cm) / 100.0);
    println!("metres {a:?}, centimetres {b:?}");
    assert!((a - b).length() < 0.05, "{a:?} {b:?}");
    assert!((liquid.volume() / cm.volume() - 1.0).abs() < 0.01);
}

#[test]
fn bad_input_is_refused_and_leaves_the_fluid_as_it_was() {
    let world = world();
    let with = |config: LiquidConfig| Liquid::new(&world, config);
    let config = LiquidConfig::default();
    assert!(
        with(LiquidConfig {
            film: 0.0,
            ..config
        })
        .is_err()
    );
    assert!(
        with(LiquidConfig {
            viscosity: -1.0,
            ..config
        })
        .is_err()
    );
    assert!(
        with(LiquidConfig {
            lasts: f32::NAN,
            ..config
        })
        .is_err()
    );
    let mut liquid = with(LiquidConfig {
        droplets: 3,
        ..config
    })
    .unwrap();
    assert!(liquid.add(drop(V(f32::NAN, 0.0, 0.0))).is_err());
    assert!(
        liquid
            .add(DropletDesc {
                volume: 0.0,
                ..drop(V::Y)
            })
            .is_err()
    );
    for _ in 0..5 {
        liquid.add(drop(V::Y)).unwrap();
    }
    assert_eq!(
        liquid.droplets().iter().map(|d| d.id).collect::<Vec<_>>(),
        [2, 3, 4]
    );
    let before = liquid.droplets().to_vec();
    assert!(liquid.step(&world, f64::NAN).is_err());
    assert_eq!(liquid.droplets(), before);
    assert!(
        Gas::new(
            &world,
            GasConfig {
                entrainment: 2.0,
                ..GasConfig::default()
            }
        )
        .is_err()
    );
}
