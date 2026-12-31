//! Rapier oracle (technical decisions D4). Every parity scenario runs the same workload on Rapier
//! and on physics-engine, records comparable observations, and checks behaviour invariants. The
//! native binary also times both sides and fails when physics-engine is slower than Rapier.

#[path = "../../tests/support/greyhaven_rock.rs"]
mod greyhaven_fixture;
pub mod kcc;
pub mod probe;
#[cfg(feature = "resources")]
pub mod resource_workloads;
pub mod scenarios;
#[cfg(target_arch = "wasm32")]
mod wasm;

/// One comparable observation. Positions and lengths are metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Obs {
    /// First hit of a segment: fraction of the segment in `0..=1` and outward surface normal.
    Ray(Option<(f32, [f32; 3])>),
    /// Whether a query shape penetrates static geometry deeper than the scenario tolerance.
    Penetrates(bool),
    /// A body position after a tick.
    Position([f32; 3]),
    /// A body's linear velocity after a tick, in metres per second.
    Velocity([f32; 3]),
    /// A body rotation (unit quaternion `[x, y, z, w]`) after a tick.
    Rotation([f32; 4]),
    /// Whether a character stands on static support after a tick.
    Grounded(bool),
    /// Translation applied to leave penetration (zero where an engine does not report it).
    Depenetration([f32; 3]),
    /// Signed separation and outward target normal of the deepest contact, if touching.
    Contact(Option<(f32, [f32; 3])>),
    /// Whether a segment is blocked by static geometry (line of sight).
    Blocked(bool),
    /// The gap a downward support cast found to walkable static ground, if any.
    Support(Option<f32>),
    /// A joint's force along its rope after a tick, in newtons (the last substep's impulse over
    /// the substep length; zero while slack).
    Tension(f32),
    /// First hit of a filtered ray or shape cast: the target's scenario label and the fraction
    /// of the displacement in `0..=1`.
    Hit(Option<(u32, f32)>),
    /// The scenario labels (one bit each, labels below 64) a filtered overlap query reports.
    Overlaps(u64),
    /// A rigid body's principal moments of inertia about its centre of mass, ascending, in
    /// kg·m².
    Inertia([f32; 3]),
    /// A revolute joint after a tick: angle (radians), rate (radians per second) and motor
    /// torque about its axis (N·m).
    Joint([f32; 3]),
    /// The normal impulse one contact slot took over a tick (N·s; zero if none), with its
    /// impulse-weighted unit normal and world point (zero vectors if none).
    Impulse {
        impulse: f32,
        normal: [f32; 3],
        point: [f32; 3],
    },
    /// A contact transition reported by a tick: the pair as scenario labels.
    ContactEvent {
        tick: u32,
        started: bool,
        pair: [u32; 2],
    },
}

/// Observations in the order a scenario recorded them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Trace(pub Vec<Obs>);

/// One side's live simulation for a scenario.
pub trait Sim {
    fn tick(&mut self, tick: u32, trace: &mut Trace);

    /// For an out-of-tick resource sample in the native diagnostic.
    #[cfg(feature = "resources")]
    fn engine_world(&self) -> Option<&physics_engine::approximate::World> {
        None
    }
}

/// Which engine runs a side.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Side {
    Engine,
    Rapier,
    RapierRaw,
    /// physics-engine with `BodyStorage::Indexed` (`Engine` uses the default `Ordered`).
    EngineIndexed,
}

/// A parity scenario: the same workload on both engines.
pub struct Scenario {
    pub name: &'static str,
    /// Capability ids from docs/consumer-capabilities.md.
    pub capabilities: &'static str,
    pub ticks: u32,
    /// physics-engine with the given body storage.
    #[cfg(feature = "engine")]
    pub engine: fn(physics_engine::approximate::BodyStorage) -> Box<dyn Sim>,
    /// Rapier with the consumer's actual call pattern: the perf gate's baseline.
    #[cfg(feature = "rapier")]
    pub rapier: fn() -> Box<dyn Sim>,
    /// Rapier without the consumer's workarounds: its raw cost.
    #[cfg(feature = "rapier")]
    pub rapier_raw: Option<fn() -> Box<dyn Sim>>,
    /// Whether the perf gate also applies to `rapier_raw`. False for adapter lanes that re-add
    /// every response body each tick, where bare persistent Rapier is a different workload: the
    /// figure is printed only (owner decision, #523, #553).
    #[cfg(feature = "rapier")]
    pub bare_gated: bool,
    /// Behaviour invariants over both traces (engine, rapier).
    pub check: fn(&Trace, &Trace) -> Result<(), String>,
}

impl Scenario {
    /// Builds a side, untimed.
    pub fn build(&self, side: Side) -> Box<dyn Sim> {
        match side {
            #[cfg(feature = "engine")]
            Side::Engine => (self.engine)(physics_engine::approximate::BodyStorage::Ordered),
            #[cfg(feature = "engine")]
            Side::EngineIndexed => (self.engine)(physics_engine::approximate::BodyStorage::Indexed),
            #[cfg(feature = "rapier")]
            Side::Rapier => (self.rapier)(),
            #[cfg(feature = "rapier")]
            Side::RapierRaw => self.rapier_raw.expect("scenario has a raw Rapier variant")(),
            #[allow(unreachable_patterns)]
            _ => panic!("{side:?} is not built into this oracle"),
        }
    }

    /// Runs every tick of a built side.
    pub fn run(&self, sim: &mut dyn Sim, trace: &mut Trace) {
        trace.0.clear();
        for tick in 0..self.ticks {
            sim.tick(tick, trace);
        }
    }

    /// Runs both sides once and checks the invariants.
    #[cfg(all(feature = "engine", feature = "rapier"))]
    pub fn verify(&self) -> Result<(), String> {
        let (mut engine, mut rapier) = (Trace::default(), Trace::default());
        self.run(&mut *self.build(Side::Engine), &mut engine);
        self.run(&mut *self.build(Side::Rapier), &mut rapier);
        finite(&engine)?;
        // Both storage modes must give identical results.
        let mut indexed = Trace::default();
        self.run(&mut *self.build(Side::EngineIndexed), &mut indexed);
        if indexed != engine {
            return Err("BodyStorage::Indexed differs from Ordered".into());
        }
        (self.check)(&engine, &rapier)
    }
}

/// Every observation is finite.
pub fn finite(trace: &Trace) -> Result<(), String> {
    for (i, obs) in trace.0.iter().enumerate() {
        let ok = match obs {
            Obs::Support(Some(t)) | Obs::Hit(Some((_, t))) => t.is_finite(),
            Obs::Ray(Some((t, n))) | Obs::Contact(Some((t, n))) => {
                t.is_finite() && n.iter().all(|v| v.is_finite())
            }
            Obs::Position(p)
            | Obs::Velocity(p)
            | Obs::Depenetration(p)
            | Obs::Inertia(p)
            | Obs::Joint(p) => p.iter().all(|v| v.is_finite()),
            Obs::Rotation(q) => q.iter().all(|v| v.is_finite()),
            Obs::Tension(t) => t.is_finite(),
            Obs::Impulse {
                impulse,
                normal,
                point,
            } => impulse.is_finite() && normal.iter().chain(point).all(|v| v.is_finite()),
            _ => true,
        };
        if !ok {
            return Err(format!("observation {i} is not finite: {obs:?}"));
        }
    }
    Ok(())
}

/// Deterministic xorshift generator shared by both sides of a scenario.
#[derive(Clone, Copy, Debug)]
pub struct Rng(pub u64);
impl Rng {
    pub fn next_u64(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    /// Uniform in `lo..hi`.
    pub fn range(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * ((self.next_u64() >> 40) as f32 / (1u64 << 24) as f32)
    }
}

/// All scenarios in the harness. Every parity PR adds its scenario here.
pub fn all() -> Vec<Scenario> {
    vec![
        scenarios::static_queries::scenario(),
        scenarios::ray_sight::scenario(),
        scenarios::character_move::scenario(),
        scenarios::character_rebuild::scenario(),
        scenarios::brook_edge::scenario(),
        scenarios::arpg_planar::scenario(),
        scenarios::crowd::scenario(),
        scenarios::crowd_fight::scenario(),
        scenarios::crowd_fight::parallel(),
        scenarios::push::scenario(),
        scenarios::slopes::scenario(),
        scenarios::crease::scenario(),
        scenarios::pocket::scenario(),
        scenarios::overhang::scenario(),
        scenarios::steep_jump::scenario(),
        scenarios::greyhaven_rocks::scenario(),
        scenarios::rigid_rocks::scenario(),
        scenarios::rigid_mesh::scenario(),
        scenarios::rigid_rocks::shared_scenario(),
        scenarios::rigid_mesh::shared_scenario(),
        scenarios::boulder_slope::scenario(),
        scenarios::stairs::scenario(),
        scenarios::stairs_pace::scenario(),
        scenarios::platforms::scenario(),
        scenarios::props::scenario(),
        scenarios::materials::scenario(),
        scenarios::debris::scenario(),
        scenarios::debris_lane::scenario(),
        scenarios::mixed_iterations::scenario(),
        scenarios::debris_town::scenario(),
        scenarios::debris_town::scenario_tumble(),
        scenarios::capsule_normals::scenario(),
        scenarios::redbrand_cave::scenario(),
        scenarios::terrain::scenario(),
        scenarios::terrain_seam::scenario(),
        scenarios::terrain_crease::scenario(),
        scenarios::terrain_ridge::scenario(),
        scenarios::terrain::scenario_holes(),
        scenarios::mmorpg_tick::scenario(),
        scenarios::arpg_tick::scenario(),
        scenarios::embedded_starts::scenario(),
        scenarios::basin::scenario(),
        scenarios::bounce::scenario(),
        scenarios::float::scenario(),
        scenarios::float::scenario_marsh(),
        scenarios::contact_events::scenario(),
        scenarios::ccd_projectiles::ricochet(),
        scenarios::ccd_projectiles::glancing(),
        scenarios::ccd_projectiles::moving(),
        scenarios::ccd_synchronized::scenario(),
        scenarios::ccd_parallel::scenario(),
        scenarios::ccd_margin_start::scenario(),
        scenarios::platonic_proxy::scenario(),
        scenarios::rope_joints::scenario(),
        scenarios::collision_filters::scenario(),
        scenarios::rotating_kinematic::scenario(),
        scenarios::rubble_wake::scenario(),
        scenarios::grapple::scenario(),
        scenarios::shooter_window::scenario(),
        scenarios::compound_robots::scenario(),
        scenarios::revolute_robots::scenario(),
        scenarios::collision_damage::scenario(),
    ]
}
