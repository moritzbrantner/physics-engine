//! Engine-side capacity workload selection. The authoritative scenario invariants stay in the
//! regular Rapier oracle. This runner measures the same calls without adding a timing gate.

use crate::scenarios::{crowd, redbrand_cave};
use crate::{Scenario, Sim, all};

pub fn scenarios() -> Vec<Scenario> {
    let names = [
        "crowd",
        "mmorpg-tick",
        "rubble-wake",
        "redbrand-cave",
        "ccd-ricochet",
    ];
    let mut scenarios: Vec<_> = all()
        .into_iter()
        .filter(|s| names.contains(&s.name))
        .collect();
    scenarios.insert(0, crowd::dispersed_scenario());
    scenarios
}

pub fn redbrand_worlds(count: usize, shared: bool) -> Vec<Box<dyn Sim>> {
    redbrand_cave::resource_worlds(count, shared)
}
