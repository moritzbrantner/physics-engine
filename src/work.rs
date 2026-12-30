//! Deterministic work counters for complexity contracts and opt-in workload diagnostics.
//! Compiled only with the `work-counters` feature; every call site is a no-op otherwise.

macro_rules! counters {
    ($( $(#[$meta:meta])* $counter:ident, )+) => {
        /// Counted operations.
        #[derive(Clone, Copy, Debug)]
        #[repr(usize)]
        pub enum Counter {
            $( $(#[$meta])* $counter, )+
        }

        impl Counter {
            /// All counter keys, in the order returned by [`read`].
            pub const ALL: [Self; COUNTERS] = [$(Self::$counter),+];
        }
    };
}

counters! {
    /// Query-tree nodes visited (ray and box traversals).
    TreeNodes,
    /// Bodies tested exactly by a query after tree pruning.
    ExactTests,
    /// Body records moved in storage by inserts, removals and compaction.
    StorageShifts,
    /// Leaves inserted into the query tree, including rebuilds.
    TreeInserts,
    /// Heightfield cells visited.
    TerrainCells,
    /// Heightfield triangles tested.
    TerrainTriangles,
    /// Body-order comparisons (storage searches, the `Indexed` order index, sorts).
    OrderComparisons,
    /// Bodies visited by `World::step`'s per-body loops (preparation, forces, integration,
    /// support, sleep and query-tree refits), including full rebuilds after layout changes.
    BodyVisits,
    /// Per-leaf bound tests of a ray: leaves the query tree hands to the ray test, or targets
    /// whose padded bounds a full scan tests.
    BoundTests,
    /// Bodies a query or character operation visits through the O(n) stale-tree fallback scan
    /// (or characters it marks for an overlap re-check) instead of the query tree: 0 while the
    /// public mutators keep the tree current (#414).
    FullScanBodies,
    /// Cached contact pairs visited by support lookup, static movement or explicit body removal.
    /// Removal visits each pair once to find neighbors and again to discard incident contacts.
    CachedPairVisits,
    /// Joint records visited: one per joint per substep for its row and wake test, and by
    /// `remove_body` while the world has joints (#453).
    JointRows,
    /// CCD events inserted into the shared-clock priority queue, including replacements.
    CcdHeapPushes,
    /// Superseded CCD queue entries discarded when popped.
    CcdHeapStalePops,
    /// Mesh-local acceleration nodes visited.
    MeshNodes,
    /// Mesh triangles tested after pruning.
    MeshTriangles,
    /// Immutable mesh triangles prepared at admission (never during a query).
    MeshPreparations,
    /// Authored hull input vertices prepared at admission/restore, never during queries.
    HullPreparations,
    /// Retained heightfield triangles prepared from authored terrain, never during queries.
    HeightfieldPreparations,
    /// Convex hull face planes tested by rigid sphere contacts and sweeps (#519).
    HullPlanes,
    /// Bodies given buoyancy and drag by their medium, one per body per substep (#525).
    MediumForces,
    /// Full query-tree builds: the lazy first build of the wide tree and every amortized
    /// rebuild of the moving tree.
    TreeBuilds,
    /// Contact-cache entries the step's per-substep walks visit (warm-start lookup and writeback).
    /// Sleeping pairs are parked out of the walks, so this follows the awake pairs (#524).
    StepCachedPairs,
    /// Leaves the wide fixed-body tree's builds take, its first build and every rebuild after
    /// it was dropped.
    WideTreeLeaves,
    /// Compound children posed as bodies of their own for the narrow phase, CCD and queries
    /// (#567).
    CompoundChildren,
    /// Calls to move_characters, including empty or failed batches.
    CharacterBatches,
    /// Moves submitted to character batches.
    CharacterMoves,
    /// Shape casts issued by character motion, including support casts.
    CharacterCasts,
    /// Overlap queries issued by character motion.
    CharacterOverlaps,
    /// Candidate pairs admitted to the remaining-time CCD bound test.
    CcdPairs,
    /// Body pairs sent to remaining-time CCD narrow phase.
    CcdNarrowTests,
    /// Candidate pair tests from successful rigid steps, including CCD.
    StepPairs,
    /// Narrow-phase pair tests from successful rigid steps, including CCD.
    StepNarrowTests,
    /// Solver constraint visits from successful rigid steps.
    StepConstraintVisits,
    /// Awake-to-sleep transition attempts, including game-owned sleep. A failed step can roll back.
    SleptBodies,
    /// Sleep-to-awake transition attempts, including wakes outside rigid steps.
    WokenBodies,
    /// Body records inspected to resolve generational handles.
    BodyLookupProbes,
    /// Bodies examined while discovering sleeping neighbors of changed geometry.
    SleeperCandidates,
    /// Sorted batch entries examined to find the partner of an overlapping character.
    BatchSearchProbes,
    /// Joint records inspected by commands and state queries using a JointId.
    JointLookupProbes,
    /// Checkpoint body records visited to resolve saved terrain and hull slots during enumeration or restore.
    CheckpointGeometryProbes,
    /// Rays a [`fluid`](crate::fluid) casts against the world, one or two per moving particle
    /// per substep.
    FluidRays,
    /// Neighbours within reach a fluid's moving particles find, per substep.
    FluidNeighbours,
}
const COUNTERS: usize = Counter::FluidNeighbours as usize + 1;

#[cfg(feature = "work-counters")]
std::thread_local! {
    static WORK: [std::cell::Cell<u64>; COUNTERS] = const { [const { std::cell::Cell::new(0) }; COUNTERS] };
}

#[inline(always)]
pub(crate) fn add(counter: Counter, amount: u64) {
    #[cfg(feature = "work-counters")]
    WORK.with(|w| {
        let v = &w[counter as usize];
        v.set(v.get().wrapping_add(amount));
    });
    #[cfg(not(feature = "work-counters"))]
    let _ = (counter, amount);
}

/// Counter values since the last [`reset`] on this thread (zero without `work-counters`).
pub fn read() -> [u64; COUNTERS] {
    #[cfg(feature = "work-counters")]
    return WORK.with(|w| std::array::from_fn(|i| w[i].get()));
    #[cfg(not(feature = "work-counters"))]
    [0; COUNTERS]
}

/// Value of one counter since the last [`reset`].
pub fn get(counter: Counter) -> u64 {
    #[cfg(feature = "work-counters")]
    return WORK.with(|w| w[counter as usize].get());
    #[cfg(not(feature = "work-counters"))]
    {
        let _ = counter;
        0
    }
}

pub fn reset() {
    #[cfg(feature = "work-counters")]
    WORK.with(|w| w.iter().for_each(|v| v.set(0)));
}
