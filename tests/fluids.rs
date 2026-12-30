//! Liquids and gases (`physics_engine::fluid`) do what fluids do. Rapier has no fluids, so these
//! scenes are judged against conservation, statics and the closed forms named in each test.

use physics_engine::BodyId;
use physics_engine::approximate::{
    Body, Config, HeightfieldDesc, Material, Quaternion, Shape, Vector as V, World,
};
use physics_engine::fluid::{
    DropletDesc, Gas, GasConfig, Liquid, LiquidConfig, Nozzle, ParcelDesc, Substance,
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

/// `n³` full droplets as a block standing on y = 0 about (x, z).
fn block(liquid: &mut Liquid, n: i32, x: f32, z: f32) {
    let s = liquid.spacing();
    for j in 0..n {
        for i in 0..n {
            for k in 0..n {
                let at = V(
                    x + (i as f32 - 0.5 * n as f32) * s,
                    (j as f32 + 0.5) * s,
                    z + (k as f32 - 0.5 * n as f32) * s,
                );
                liquid.add(DropletDesc::new(at, V::ZERO)).unwrap();
            }
        }
    }
}

fn run(liquid: &mut Liquid, world: &World, seconds: f64) {
    for _ in 0..(seconds / DT) as u32 {
        liquid.step(world, DT).unwrap();
    }
}

/// Half the widths that hold 90 % of the droplets, along x and z.
fn reach(liquid: &Liquid) -> (f32, f32) {
    let width = |axis: fn(&V) -> f32| {
        let mut at: Vec<f32> = liquid
            .droplets()
            .iter()
            .map(|d| axis(&d.position))
            .collect();
        at.sort_by(f32::total_cmp);
        0.5 * (at[at.len() * 95 / 100] - at[at.len() * 5 / 100])
    };
    (width(|p| p.0), width(|p| p.2))
}

#[test]
fn a_block_of_water_collapses_into_a_round_film_and_comes_to_rest() {
    let world = world();
    let mut water = Liquid::new(&world, LiquidConfig::default(), &[Substance::default()]).unwrap();
    block(&mut water, 8, 0.0, 0.0);
    let volume = water.volume();
    let (start, _) = reach(&water);
    run(&mut water, &world, 1.0);
    let (early, _) = reach(&water);
    run(&mut water, &world, 9.0);
    let (x, z) = reach(&water);
    println!(
        "reach {start} → {early} → {x} × {z}, moving {}",
        water.moving()
    );
    assert!(
        early > 1.8 * start && x >= early,
        "it spreads: {start} {early} {x}"
    );
    assert!((x / z - 1.0).abs() < 0.2, "evenly: {x} {z}");
    assert_eq!(water.volume(), volume, "nothing is lost");
    // 64 litres, a film 8 mm deep: a disc 1.6 m in radius. Friction stops it somewhat short.
    let mut depths: Vec<f32> = water.droplets().iter().map(|d| d.depth).collect();
    depths.sort_by(f32::total_cmp);
    let median = depths[depths.len() / 2];
    println!("median depth {median}");
    assert!((0.004..0.03).contains(&median), "{median}");
    assert!(
        water.moving() * 20 < water.droplets().len(),
        "at rest: {}",
        water.moving()
    );
    for d in water.droplets() {
        assert!(
            (d.position.1 - water.radius()).abs() < 0.3 * water.radius(),
            "{:?}",
            d.position
        );
    }
}

#[test]
fn water_in_a_basin_stays_in_stands_level_and_is_not_squeezed() {
    let mut world = world();
    for (half, at) in [
        (V(0.05, 0.5, 0.35), V(-0.3, 0.5, 0.0)),
        (V(0.05, 0.5, 0.35), V(0.3, 0.5, 0.0)),
        (V(0.35, 0.5, 0.05), V(0.0, 0.5, -0.3)),
        (V(0.35, 0.5, 0.05), V(0.0, 0.5, 0.3)),
    ] {
        wall(&mut world, half, at);
    }
    let mut water = Liquid::new(&world, LiquidConfig::default(), &[Substance::default()]).unwrap();
    block(&mut water, 9, 0.0, 0.0);
    // Dropped in off-centre: a second block above one side.
    let s = water.spacing();
    for d in 0..200 {
        let at = V(
            -0.2 + (d % 5) as f32 * s,
            0.6 + (d / 25) as f32 * s,
            -0.2 + (d / 5 % 5) as f32 * s,
        );
        water.add(DropletDesc::new(at, V::ZERO)).unwrap();
    }
    run(&mut water, &world, 6.0);
    let mut top = [[0.0_f32; 2]; 2];
    for d in water.droplets() {
        let p = d.position;
        assert!(
            p.0.abs() < 0.25 && p.2.abs() < 0.25 && p.1 > 0.0,
            "it leaked: {p:?}"
        );
        let quarter = &mut top[usize::from(p.0 > 0.0)][usize::from(p.2 > 0.0)];
        *quarter = quarter.max(p.1);
    }
    let heights = [top[0][0], top[0][1], top[1][0], top[1][1]];
    let (low, high) = heights
        .iter()
        .fold((9.0_f32, 0.0_f32), |(l, h), &y| (l.min(y), h.max(y)));
    // 929 droplets of 1/8 litre over 0.25 m²: 0.46 m deep.
    let ideal = water.volume() / 0.25;
    println!("surface {low}..{high}, ideal {ideal}");
    assert!(high - low < 1.5 * s, "level: {heights:?}");
    assert!(
        (0.75..1.3).contains(&(high / ideal)),
        "neither squeezed nor swollen: {high} {ideal}"
    );
}

#[test]
fn a_film_runs_down_a_slope_at_the_speed_its_friction_allows() {
    for degrees in [10.0_f32, 25.0] {
        let (sin, cos) = degrees.to_radians().sin_cos();
        let (s2, c2) = (0.5 * degrees.to_radians()).sin_cos();
        let mut world = World::new(Config::default()).unwrap();
        let mut slab = Body::new(Shape::Box(V(40.0, 0.5, 10.0)), V::ZERO, 0.0);
        // Turned about z: downhill is −x.
        slab.orientation = Quaternion(0.0, 0.0, s2, c2);
        world.add_body(slab).unwrap();
        let mut water =
            Liquid::new(&world, LiquidConfig::default(), &[Substance::default()]).unwrap();
        for k in 0..30 {
            let along = 10.0 + 0.1 * (k % 6) as f32;
            let at = V(
                along * cos - 0.53 * sin,
                along * sin + 0.53 * cos,
                0.1 * (k / 6) as f32,
            );
            water.add(DropletDesc::new(at, V::ZERO)).unwrap();
        }
        run(&mut water, &world, 3.0);
        let n = water.droplets().len() as f32;
        let mean = water
            .droplets()
            .iter()
            .map(|d| d.velocity.length())
            .sum::<f32>()
            / n;
        let film = 9.81 * sin / Substance::default().friction;
        println!("{degrees}°: {mean} m/s, a film {film}");
        assert!(
            water
                .droplets()
                .iter()
                .all(|d| d.support.is_some() && d.velocity.1 < 0.0)
        );
        assert!((0.8..1.8).contains(&(mean / film)), "{mean} {film}");
    }
}

#[test]
fn a_jet_flies_its_parabola_wets_the_wall_and_runs_down_to_a_pool() {
    let mut world = world();
    wall(&mut world, V(0.1, 2.0, 3.0), V(3.1, 2.0, 0.0));
    let mut water = Liquid::new(&world, LiquidConfig::default(), &[Substance::default()]).unwrap();
    let nozzle = Nozzle {
        position: V(0.0, 1.0, 0.0),
        velocity: V(9.0, 2.0, 0.0),
        radius: 0.02,
        spread: 0.01,
        rate: 180.0,
        substance: 0,
        temperature: None,
        tag: 7,
    };
    let mut hits = Vec::new();
    for _ in 0..60 {
        water.pour(&nozzle, DT).unwrap();
        water.step(&world, DT).unwrap();
        hits.extend(
            water
                .impacts()
                .iter()
                .copied()
                .filter(|hit| hit.normal.0 < -0.9 && hit.velocity.0 > 8.0),
        );
    }
    assert_eq!(water.droplets().len(), 180);
    assert!(hits.len() > 80, "{}", hits.len());
    assert!(hits.iter().all(|hit| hit.tag == 7 && hit.mass > 0.12));
    // 3 m at 9 m/s: a third of a second, y = 1 + 2/3 − 9.81/18.
    let mean = hits.iter().map(|hit| hit.point.1).sum::<f32>() / hits.len() as f32;
    let exact = 1.0 + 2.0 / 3.0 - 9.81 / 18.0;
    println!("strikes at {mean}, the parabola at {exact}");
    assert!((mean - exact).abs() < 0.06, "{mean} {exact}");
    run(&mut water, &world, 5.0);
    let down = water
        .droplets()
        .iter()
        .filter(|d| d.position.1 < 0.06)
        .count();
    println!("{down} of 180 on the floor, moving {}", water.moving());
    assert!(down > 170, "it runs down the wall: {down}");
    assert!(
        water.droplets().iter().all(|d| d.position.0 < 3.0),
        "never through the wall"
    );
}

#[test]
fn a_pool_pours_off_a_ledge_and_falls_when_its_floor_goes() {
    let mut world = world();
    let table = wall(&mut world, V(0.5, 0.05, 0.5), V(0.0, 1.0, 0.0));
    let mut water = Liquid::new(&world, LiquidConfig::default(), &[Substance::default()]).unwrap();
    let s = water.spacing();
    for k in 0..512 {
        let at = V(
            (k % 8) as f32 * s - 0.2,
            1.08 + (k / 64) as f32 * s,
            (k / 8 % 8) as f32 * s - 0.2,
        );
        water.add(DropletDesc::new(at, V::ZERO)).unwrap();
    }
    run(&mut water, &world, 8.0);
    let on_table = water
        .droplets()
        .iter()
        .filter(|d| d.position.1 > 1.0)
        .count();
    let on_floor = water
        .droplets()
        .iter()
        .filter(|d| d.position.1 < 0.1)
        .count();
    println!(
        "{on_table} stay on the table, {on_floor} ran off it, moving {}",
        water.moving()
    );
    // A film 8 mm deep over 1 m² is 64 droplets; friction leaves some more.
    assert!((30..260).contains(&on_table), "{on_table}");
    assert!(on_floor > 200, "{on_floor}");
    world.remove_body(table).unwrap();
    run(&mut water, &world, 1.5);
    assert!(
        water.droplets().iter().all(|d| d.position.1 < 0.3),
        "nothing hangs in the air"
    );
}

#[test]
fn resting_water_costs_nothing_until_a_body_or_a_shock_moves_it() {
    let mut world = world();
    let mut water = Liquid::new(&world, LiquidConfig::default(), &[Substance::default()]).unwrap();
    block(&mut water, 5, 0.0, 0.0);
    run(&mut water, &world, 8.0);
    assert_eq!(water.moving(), 0);
    let before = water.droplets().to_vec();
    run(&mut water, &world, 1.0);
    assert_eq!(water.droplets(), before);
    // A character steps in: what it stands on is pushed out from under it.
    let mut feet = Body::new(Shape::capsule(0.6, 0.3), V(0.0, 0.9, 0.0), 1.0);
    feet.external = true;
    let feet = world.add_body(feet).unwrap();
    run(&mut water, &world, 0.5);
    let inside = |w: &Liquid| {
        w.droplets()
            .iter()
            .filter(|d| (d.position - V(0.0, 0.3, 0.0)).length() < 0.3)
            .count()
    };
    assert_eq!(inside(&water), 0);
    world.remove_body(feet).unwrap();
    run(&mut water, &world, 4.0);
    water.blast(V(0.0, 0.0, 0.0), 1.0, 5.0);
    run(&mut water, &world, 0.2);
    assert!(
        water.droplets().iter().any(|d| d.position.1 > 0.2),
        "it splashes up"
    );
}

#[test]
fn droplets_stay_out_of_terrain_and_gather_in_its_hollow() {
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
    let mut water = Liquid::new(&world, LiquidConfig::default(), &[Substance::default()]).unwrap();
    for k in 0..100 {
        let at = V(3.0 + 0.05 * (k % 10) as f32, 2.0, 0.05 * (k / 10) as f32);
        water.add(DropletDesc::new(at, V::ZERO)).unwrap();
    }
    run(&mut water, &world, 10.0);
    for d in water.droplets() {
        let p = d.position;
        let from_middle = (p.0 * p.0 + p.2 * p.2).sqrt();
        assert!(from_middle < 1.2, "it ran down: {p:?}");
        assert!(p.1 > 0.0, "above the ground: {p:?}");
    }
}

#[test]
fn honey_spreads_slower_than_water() {
    let world = world();
    let after = |substance: Substance| {
        let mut l = Liquid::new(&world, LiquidConfig::default(), &[substance]).unwrap();
        block(&mut l, 7, 0.0, 0.0);
        run(&mut l, &world, 0.8);
        reach(&l).0
    };
    let water = after(Substance::default());
    let honey = after(Substance {
        viscosity: 200.0,
        friction: 40.0,
        splash: 0.0,
        ..Substance::default()
    });
    println!("water {water}, honey {honey}");
    assert!(honey < 0.75 * water);
}

#[test]
fn heated_water_boils_away_into_steam_of_the_same_mass() {
    let world = world();
    let mut water = Liquid::new(&world, LiquidConfig::default(), &[Substance::default()]).unwrap();
    let mut steam = Gas::new(&world, GasConfig::default()).unwrap();
    for k in 0..20 {
        let at = V(0.05 * (k % 5) as f32, 0.025, 0.05 * (k / 5) as f32);
        water.add(DropletDesc::new(at, V::ZERO)).unwrap();
    }
    let mass = 1000.0 * water.volume();
    let mut given = 0.0;
    for _ in 0..180 {
        water.heat(V::ZERO, 3.0, 400.0);
        water.step(&world, DT).unwrap();
        given += water.vapour().iter().map(|v| v.mass).sum::<f32>();
        steam.add_vapour(water.vapour()).unwrap();
        steam.step(&world, DT).unwrap();
    }
    let left = 1000.0 * water.volume();
    println!(
        "{mass} kg: {left} left, {given} boiled, {} parcels",
        steam.parcels().len()
    );
    // 80 K up to boiling, then 540 K for all of it: 3 s at 400 K/s boil all of it.
    assert!(water.droplets().is_empty());
    assert!((given / mass - 1.0).abs() < 0.05);
    assert!(
        steam.parcels().iter().any(|p| p.position.1 > 1.0),
        "it rises"
    );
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
    let scene = |unit: f32| {
        let mut world = World::new(Config {
            length_unit: unit,
            ..Config::default()
        })
        .unwrap();
        world
            .add_body(Body::new(Shape::HalfSpace, V::ZERO, 0.0))
            .unwrap();
        wall(&mut world, V(0.1, 1.0, 1.0) * unit, V(1.0, 1.0, 0.0) * unit);
        world
    };
    let pour = |liquid: &mut Liquid, gas: &mut Gas, unit: f32| {
        let nozzle = Nozzle {
            position: V(0.0, 1.0, 0.0) * unit,
            velocity: V(4.0, 1.0, 0.0) * unit,
            radius: 0.03 * unit,
            spread: 0.05,
            rate: 100.0,
            substance: 0,
            temperature: Some(370.0),
            tag: 0,
        };
        liquid.pour(&nozzle, DT).unwrap();
        liquid.heat(V(1.0, 0.0, 0.0) * unit, 0.5 * unit, 500.0);
        gas.add_vapour(liquid.vapour()).unwrap();
    };
    let start = |unit: f32| {
        let world = scene(unit);
        let liquid = Liquid::new(&world, LiquidConfig::default(), &[Substance::default()]).unwrap();
        let gas = Gas::new(&world, GasConfig::default()).unwrap();
        (world, liquid, gas)
    };
    let (world, mut liquid, mut gas) = start(1.0);
    for _ in 0..90 {
        pour(&mut liquid, &mut gas, 1.0);
        liquid.step(&world, DT).unwrap();
        gas.step(&world, DT).unwrap();
    }
    let (mut liquid2, mut gas2) = (liquid.clone(), gas.clone());
    for _ in 0..60 {
        for (l, g) in [(&mut liquid, &mut gas), (&mut liquid2, &mut gas2)] {
            pour(l, g, 1.0);
            l.step(&world, DT).unwrap();
            g.step(&world, DT).unwrap();
        }
    }
    assert_eq!(liquid.droplets(), liquid2.droplets());
    assert_eq!(gas.parcels(), gas2.parcels());

    // The same scene in centimetres: the same picture, to what rounding makes of a splash.
    let (world, mut cm, mut cm_gas) = start(100.0);
    for _ in 0..150 {
        pour(&mut cm, &mut cm_gas, 100.0);
        cm.step(&world, DT).unwrap();
        cm_gas.step(&world, DT).unwrap();
    }
    let mean = |l: &Liquid| {
        let sum = l.droplets().iter().fold(V::ZERO, |sum, d| sum + d.position);
        sum / l.droplets().len() as f32
    };
    let (a, b) = (mean(&liquid), mean(&cm) / 100.0);
    println!("metres {a:?}, centimetres {b:?}");
    assert!((a - b).length() < 0.05, "{a:?} {b:?}");
}

#[test]
fn bad_input_is_refused_and_leaves_the_fluid_as_it_was() {
    let world = world();
    let water = [Substance::default()];
    assert!(
        Liquid::new(
            &world,
            LiquidConfig {
                spacing: 0.0,
                ..LiquidConfig::default()
            },
            &water
        )
        .is_err()
    );
    assert!(Liquid::new(&world, LiquidConfig::default(), &[]).is_err());
    let mut liquid = Liquid::new(
        &world,
        LiquidConfig {
            capacity: 3,
            ..LiquidConfig::default()
        },
        &water,
    )
    .unwrap();
    assert!(
        liquid
            .add(DropletDesc::new(V(f32::NAN, 0.0, 0.0), V::ZERO))
            .is_err()
    );
    assert!(
        liquid
            .add(DropletDesc {
                substance: 1,
                ..DropletDesc::new(V::Y, V::ZERO)
            })
            .is_err()
    );
    for _ in 0..5 {
        liquid.add(DropletDesc::new(V::Y, V::ZERO)).unwrap();
    }
    assert_eq!(
        liquid.droplets().iter().map(|d| d.id).collect::<Vec<_>>(),
        [2, 3, 4]
    );
    let before = liquid.droplets().to_vec();
    assert!(liquid.step(&world, f64::NAN).is_err());
    assert_eq!(liquid.droplets(), before);
    // Three on one spot part.
    run(&mut liquid, &world, 0.5);
    let d = liquid.droplets();
    assert!((d[0].position - d[1].position).length() > 0.02);
    assert!((d[1].position - d[2].position).length() > 0.02);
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
