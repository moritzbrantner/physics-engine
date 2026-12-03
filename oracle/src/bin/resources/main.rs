//! Diagnostic native workload report. Runs the existing oracle drivers without the time gate.

mod heap;

use physics_engine::{
    approximate::World,
    work::{self, Counter},
};
use physics_oracle::{
    Scenario, Side, Sim, Trace, finite,
    resource_workloads::{redbrand_worlds, scenarios},
};
use serde_json::{Value, json};
use std::{process::ExitCode, time::Instant};

const REPEATS: usize = 7;

#[derive(Clone, Copy)]
enum Lane {
    Side(Side),
    SharedMeshes,
}

impl Lane {
    fn name(self) -> &'static str {
        match self {
            Self::Side(Side::Engine) => "engine",
            Self::Side(Side::Rapier) => "rapier_adapter",
            Self::Side(Side::RapierRaw) => "rapier_bare",
            Self::Side(Side::EngineIndexed) => "engine_indexed",
            Self::SharedMeshes => "engine_shared_meshes",
        }
    }

    fn counters(self) -> Value {
        if !cfg!(feature = "work-counters")
            || matches!(self, Self::Side(Side::Rapier | Side::RapierRaw))
        {
            return Value::Null;
        }
        Counter::ALL
            .into_iter()
            .zip(work::read())
            .map(|(key, value)| (format!("{key:?}"), Value::from(value)))
            .collect::<serde_json::Map<_, _>>()
            .into()
    }

    fn build(self, scenario: &Scenario, count: usize) -> Vec<Box<dyn Sim>> {
        match self {
            Self::Side(Side::Engine) if scenario.name == "redbrand-cave" => {
                redbrand_worlds(count, false)
            }
            Self::Side(side) => (0..count).map(|_| scenario.build(side)).collect(),
            Self::SharedMeshes => redbrand_worlds(count, true),
        }
    }
}

fn tick_range(worlds: &mut [Box<dyn Sim>], traces: &mut [Trace], range: std::ops::Range<u32>) {
    for tick in range {
        for (world, trace) in worlds.iter_mut().zip(traces.iter_mut()) {
            world.tick(tick, trace);
        }
    }
}

fn buffers(count: usize, length: usize) -> Vec<Trace> {
    (0..count)
        .map(|_| Trace(Vec::with_capacity(length)))
        .collect()
}

fn capacities(worlds: &[Box<dyn Sim>]) -> Value {
    let worlds: Vec<_> = worlds.iter().filter_map(|s| s.engine_world()).collect();
    if worlds.is_empty() {
        return Value::Null;
    }
    let mesh = World::triangle_mesh_memory(worlds.iter().copied());
    let sum = |bytes: fn(&World) -> u64| worlds.iter().map(|world| bytes(world)).sum::<u64>();
    json!({
        "triangle_mesh": {
            "references": mesh.references,
            "unique_preparations": mesh.unique_preparations,
            "unique_geometry_bytes": mesh.unique_geometry_bytes,
            "referenced_geometry_bytes": mesh.referenced_geometry_bytes,
            "owned_slot_bytes": mesh.owned_slot_bytes,
        },
        "bodies": sum(|w| w.body_count() as u64),
        "sleeping_bodies": sum(|w| w.bodies().filter(|body| body.is_sleeping()).count() as u64),
        "character_scratch_bytes": sum(|w| w.character_scratch_bytes() as u64),
        "last_step_bookkeeping_bytes": sum(|w| w.last_report.bookkeeping.scratch_retained_bytes),
        "last_step_position_bytes": sum(|w| w.last_report.position.scratch_retained_bytes),
        "last_step_geometry_cache_bytes": sum(|w| w.last_report.geometry.retained_bytes),
        "last_step_island_scratch_bytes": sum(|w| w.last_report.islands.scratch_retained_bytes),
        "last_step_transaction_vector_bytes": sum(|w| w.last_step_transaction().vector_capacity_bytes),
    })
}

fn attribution(
    scenario: &Scenario,
    lane: Lane,
    count: usize,
    expected: &Trace,
) -> Result<Value, String> {
    let mut traces = buffers(count, expected.0.len());
    work::reset();
    let (mut worlds, setup) = heap::sample(|| lane.build(scenario, count));
    let setup_work = lane.counters();

    work::reset();
    let (_, first_tick) = heap::sample(|| tick_range(&mut worlds, &mut traces, 0..1));
    let first_work = lane.counters();

    work::reset();
    let tail = scenario.ticks.saturating_sub(30).max(1);
    let (_, middle_ticks) = heap::sample(|| tick_range(&mut worlds, &mut traces, 1..tail));
    let middle_work = lane.counters();

    work::reset();
    let (_, final_ticks) =
        heap::sample(|| tick_range(&mut worlds, &mut traces, tail..scenario.ticks));
    let final_work = lane.counters();

    for trace in &traces {
        if trace != expected {
            return Err(format!(
                "{} {} multi-world trace changed",
                scenario.name,
                lane.name()
            ));
        }
    }
    Ok(json!({
        "construction": { "heap": setup.json(), "work": setup_work },
        "first_tick": { "heap": first_tick.json(), "work": first_work },
        "middle_ticks": { "ticks": tail - 1, "heap": middle_ticks.json(), "work": middle_work },
        "final_ticks": {
            "ticks": scenario.ticks - tail,
            "heap": final_ticks.json(),
            "work": final_work,
        },
        "retained": capacities(&worlds),
    }))
}

struct Timings {
    setup: [u128; REPEATS],
    ticks: [u128; REPEATS],
}

impl Timings {
    fn new() -> Self {
        Self {
            setup: [0; REPEATS],
            ticks: [0; REPEATS],
        }
    }

    fn json(mut self) -> Value {
        self.setup.sort_unstable();
        self.ticks.sort_unstable();
        json!({
            "construction_median_ns": self.setup[REPEATS / 2],
            "all_ticks_median_ns": self.ticks[REPEATS / 2],
        })
    }
}

fn report(scenario: &Scenario, count: usize, timing_only: bool) -> Result<(), String> {
    let mut lanes = vec![Lane::Side(Side::Engine), Lane::Side(Side::Rapier)];
    if scenario.rapier_raw.is_some() {
        lanes.push(Lane::Side(Side::RapierRaw));
    }
    if scenario.name == "redbrand-cave" {
        lanes.push(Lane::SharedMeshes);
    }

    let mut traces: Vec<_> = lanes.iter().map(|_| Trace::default()).collect();
    for (&lane, trace) in lanes.iter().zip(&mut traces) {
        let mut world = lane.build(scenario, 1).pop().expect("one world");
        scenario.run(&mut *world, trace);
        finite(trace)?;
    }
    (scenario.check)(&traces[0], &traces[1])?;
    if scenario.name == "redbrand-cave" && traces.first() != traces.last() {
        return Err("shared Redbrand geometry changed the trace".into());
    }
    let mut timings: Vec<_> = lanes.iter().map(|_| Timings::new()).collect();
    // Rotate the lane order, and use identical durations and trace capacity on every sample.
    for sample in 0..REPEATS {
        for n in 0..lanes.len() {
            let i = (sample + n) % lanes.len();
            let mut observed = buffers(count, traces[i].0.len());
            work::reset();
            let now = Instant::now();
            let mut worlds = lanes[i].build(scenario, count);
            timings[i].setup[sample] = now.elapsed().as_nanos();
            let now = Instant::now();
            tick_range(&mut worlds, &mut observed, 0..scenario.ticks);
            timings[i].ticks[sample] = now.elapsed().as_nanos();
            std::hint::black_box(&observed);
        }
    }
    for ((lane, expected), timing) in lanes.into_iter().zip(&traces).zip(timings) {
        let evidence = if timing_only {
            Value::Null
        } else {
            attribution(scenario, lane, count, expected)?
        };
        println!(
            "{}",
            json!({
                "scenario": scenario.name,
                "lane": lane.name(),
                "worlds": count,
                "ticks_per_world": scenario.ticks,
                "work_counters": cfg!(feature = "work-counters"),
                "timing_samples": REPEATS,
                "timing": timing.json(),
                "attribution": evidence,
            })
        );
    }
    Ok(())
}

fn run() -> Result<(), String> {
    let mut only = None;
    let mut timing_only = false;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--only" => only = Some(args.next().ok_or("--only requires a scenario name")?),
            "--timing-only" => timing_only = true,
            _ => return Err(format!("unknown argument {arg}")),
        }
    }
    let scenarios = scenarios();
    if let Some(name) = only.as_deref()
        && !scenarios.iter().any(|s| s.name == name)
    {
        return Err(format!("unknown resource workload {name}"));
    }
    for scenario in scenarios {
        if only.as_deref().is_none_or(|name| name == scenario.name) {
            report(&scenario, 1, timing_only)?;
            if scenario.name == "redbrand-cave" {
                report(&scenario, 4, timing_only)?;
            }
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    if let Err(error) = run() {
        eprintln!("{error}");
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}
