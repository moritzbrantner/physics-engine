//! The physics world: fixed-step rigid bodies with persistent contacts.
//!
//! Physical state uses [`Real`] (`f32`). Elapsed time stays [`numeric::Scalar`] (`f64`); each
//! substep narrows its `dt` to `Real` once. See docs/numerics.md for the f32 precision envelope.
//!
//! External impulses change velocity once; forces act for the requested duration. Contacts are
//! prepared once per step and reused by its bounded substeps (#378, see
//! docs/fixed-step-approximation.md); each substep accumulates clamped sequential impulses, then
//! integrates the new linear/angular velocity. Contact impulses persist for warm starting. No integer quantization,
//! rational remainder tree, event-restart loop, or whole-world sleep proxy conversion is used.
//!
//! CCD sweeps translation over each substep for fast shapes. Orientations are held fixed during
//! those sweeps and integrated between substeps, so this is NOT analytic rotational CCD; only a
//! pair with a turning kinematic body is swept with its rotation (conservative advancement).

/// Physical-state scalar. Elapsed time stays [`numeric::Scalar`] (`f64`).
pub type Real = f32;

/// Rounding allowance, in units of `Real::EPSILON`, for re-checking a swept impact after
/// conservative narrowing from the f64 kernels.
const NARROWING_ULPS: Real = 16.0;

/// Rounding-only test tolerance: `ulps` of `Real::EPSILON` scaled by the magnitude under test,
/// and never below the absolute floor `reference`.
#[cfg(test)]
fn rounding_tolerance(reference: Real, ulps: Real, scale: Real) -> Real {
    reference.max(ulps * Real::EPSILON * scale)
}

/// Narrows f64 time to the solver scalar once per substep.
fn narrow_time(seconds: Scalar) -> Real {
    seconds as Real
}
/// Widens a solver substep exactly into the f64 time domain.
fn widen_time(seconds: Real) -> Scalar {
    Scalar::from(seconds)
}
/// Substep length in solver precision. The division happens in f64 before one narrowing.
fn substep_length(dt: Scalar, substeps: u8) -> Real {
    narrow_time(dt / Scalar::from(substeps))
}

mod bookkeeping;
mod compound;
pub use compound::{CompoundChild, CompoundShape, MAX_COMPOUND_CHILDREN, PreparedCompound};
mod contact;
mod mass;
mod medium;
mod position;
mod primitive;
pub use mass::{MassProperties, MassPropertiesError};
pub use medium::Medium;
mod query;
pub use position::PositionReport;
pub use query::{
    QueryFailure, QueryFailureReason, QueryFilter, QueryHit, QueryPose, QueryStats, RayCast,
    RayFeature, RayHit, ShapeCast,
};
mod convergence;
mod islands;
pub use convergence::{Convergence, ConvergenceStats};
pub use islands::{ConvergenceScope, IslandStats};
mod geometry;
mod joint;
mod narrow;
pub use bookkeeping::BookkeepingStats;
use bookkeeping::{Scratch, reserve};
use geometry::GeometryCache;
pub use geometry::GeometryStats;
pub use joint::{DistanceJoint, JointId};
mod revolute;
pub use revolute::{Motor, RevoluteJoint, RevoluteState};
mod ccd;
mod character;
mod convex_hull;
mod static_sphere;
mod terrain;
mod triangle_mesh;
pub use character::{
    Autostep, CharacterMove, CharacterMoveResult, CharacterSettings, Embedded, Tether,
};
pub use convex_hull::{ConvexHullDesc, ConvexHullId, ConvexHullStats, PreparedConvexHull};
pub use terrain::{HeightfieldDesc, HeightfieldPreparation, PreparedHeightfield, TerrainId};
pub use triangle_mesh::{
    PreparedTriangleMesh, TriangleMeshDesc, TriangleMeshId, TriangleMeshMemory, TriangleMeshStats,
};
mod math;
mod response;
mod step;
use crate::{BodyId, numeric};
pub use math::{Quaternion, Vector};
use numeric::Scalar;
use response::PreparedResponse;
use std::collections::BTreeMap;
mod transaction;
pub use transaction::{FailedStepWork, TransactionStats};
#[cfg(feature = "checkpoints")]
mod checkpoint;
#[cfg(feature = "checkpoints")]
pub use checkpoint::{
    Checkpoint, CheckpointContext, CheckpointError, CheckpointLimits, CheckpointStats,
};

mod capabilities;
pub use capabilities::PRIMITIVE_CAPABILITIES_JSON;
mod body;
mod config;
mod control;
mod error;
mod lifecycle;
mod material;
mod parked;
mod report;
mod shape;
mod sleep;
mod storage;
pub use body::Body;
pub(crate) use body::Order;
pub use config::{BodyStorage, Config, ContactGeneration, PositionCorrection};
use control::drop_boxes_near;
pub use error::{Error, SweepFailure};
pub use material::{CombineRule, Material};
use material::{pair_friction, pair_restitution};
pub use report::{ContactEvent, ContactImpulse, Report};
pub use shape::Shape;

#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
struct CachedPoint {
    a: Vector,
    b: Vector,
    normal: Vector,
    impulse: Real,
    tangent: Vector,
}
#[derive(Clone, Debug)]
struct Constraint {
    a: usize,
    b: usize,
    n: Vector,
    ra: Vector,
    rb: Vector,
    t1: Vector,
    t2: Vector,
    /// Per side (a, b): the world inverse inertia applied to `r × d` for d = n, t1, t2, the
    /// angular velocity change per unit impulse along `d` (zero where the side does not
    /// spin). Prepared once per row, as Rapier's solver contacts do (#424).
    angular: [[Vector; 3]; 2],
    /// Zero impulses may omit updates only when every applied coefficient is finite.
    finite_response: bool,
    normal_mass: Real,
    tangent_mass: [Real; 2],
    bias: Real,
    friction: Real,
    normal_impulse: Real,
    tangent_impulse: [Real; 2],
    sep: Real,
    swept: bool,
    response: [bool; 2],
    spin: bool,
    /// Centre offset `b - a` when `sep` was last measured: later substeps of the step advance
    /// `sep` by the bodies' relative motion along `n` instead of regenerating the contact
    /// (#378).
    offset: Vector,
    /// Restitution coefficient while the pair has no cached contact yet; zero afterwards.
    restitution: Real,
    /// Normal velocity this new contact bounces to at the end of the step (Rapier's
    /// restitution seed, `-restitution * approach` at preparation); zero when it does not.
    bounce: Real,
    /// The compound child indices (sides a, b) of the row's manifold
    /// ([`contact::NO_CHILD`] for a primitive side), for the contact impulse report.
    children: [u32; 2],
}

const FREE_SLOT: u32 = u32::MAX;
/// One id slot: its current generation and the body's index while live.
#[derive(Clone, Copy, Debug)]
struct Slot {
    generation: u32,
    index: u32,
}

#[derive(Clone, Debug)]
pub struct World {
    /// The configuration in scene units: metre-valued fields scaled by `length_unit`.
    scene: Config,
    /// The configuration as given, returned by [`World::config`] and checkpointed.
    config: Config,
    /// Closing speed above which restitution applies: 1 m/s in scene units.
    restitution_speed: Real,
    bodies: Vec<Body>,
    /// Contact history of the pairs with an awake side: the only pairs the step walks.
    cache: BTreeMap<(Order, Order), Vec<CachedPoint>>,
    /// Contact history of the pairs with no awake side (#524).
    parked: parked::ParkedContacts,
    /// A body fell asleep, so pairs in `cache` may have lost their last awake side: the next
    /// step parks them. A delay only widens one step's walks; nothing reads the difference.
    park_pending: bool,
    /// Prior substep length. Time composition and its checkpoint value stay f64.
    last_h: Scalar,
    // Derived substep scratch, indexed like bodies. Refresh contents; reuse allocated capacity.
    responses: Vec<PreparedResponse>,
    bookkeeping: Scratch,
    geometry: GeometryCache,
    island_scratch: islands::Scratch,
    constraints: Vec<Constraint>,
    manifold_scratch: Vec<(usize, usize, contact::Manifold)>,
    pub last_report: Report,
    transaction: transaction::Journal,
    last_transaction: TransactionStats,
    query_tree: query::QueryTree,
    terrains: Vec<terrain::Terrain>,
    triangle_meshes: Vec<Option<triangle_mesh::TriangleMesh>>,
    /// Static hull geometry, retained by live bodies and shared by cloned worlds.
    hulls: Vec<Option<std::sync::Arc<convex_hull::PreparedHull>>>,
    /// Compound children by body slot (#567), shared by cloned worlds. Removing the body
    /// clears its slot (#614); only a live compound body reads it.
    compounds: Vec<Option<std::sync::Arc<PreparedCompound>>>,
    /// Halfspace bodies, which every query tests (they have no finite bounds).
    halfspaces: Vec<BodyId>,
    slots: Vec<Slot>,
    /// Free slots, descending: `pop` returns the lowest.
    free: Vec<u32>,
    keys: BTreeMap<u64, BodyId>,
    /// Creation serial of the next keyless body (its order after every keyed body).
    next_serial: u64,
    characters: character::Characters,
    failed_work: Option<FailedStepWork>,
    elapsed: Scalar,
    /// Removed bodies still occupying a storage record (`id == BodyId::NONE`).
    tombstones: usize,
    /// Leading records in body order; `Indexed` appends out-of-order bodies after them.
    sorted_len: usize,
    /// `Indexed` only: every live body in body order.
    order_index: BTreeMap<Order, BodyId>,
    /// Reused merge buffer for sorting `Indexed` storage.
    settle_scratch: Vec<Body>,
    /// This step's bouncing new contacts by pair, sorted: rows regenerated after the pair is
    /// cached keep the bounce it was first prepared with.
    bounces: Vec<((Order, Order), Real)>,
    /// Contact cache insertions (`true`) and removals in the order they happened: removals by
    /// `remove_body` since the last successful step, then the current step's.
    contact_changes: Vec<ContactChange>,
    /// How many leading `contact_changes` precede the current step (`remove_body` removals and
    /// held impacts); a failed step keeps them.
    removed_contacts: usize,
    /// Reused buffer for the impacts `take_contact_events` holds for the next step.
    held_contacts: Vec<ContactChange>,
    /// This step's contact impulses while `report_contact_impulses` is on, in the order
    /// recorded; `take_contact_impulses` sorts and merges them into the report.
    impulses: Vec<report::ImpulseRecord>,
    /// Joints in canonical row order (#453).
    joints: joint::Joints,
    /// Pose targets for the next step (`set_next_kinematic_pose`, #520), sorted by body id bits.
    kinematic_poses: Vec<(u64, Vector, Quaternion)>,
    /// [`World::static_revision`].
    static_revision: u64,
    /// [`World::static_revision`] without the moves of [`World::set_static_position`]: what a
    /// zero-motion character move's kept outcome is keyed by (#526). A moved static body
    /// drops the outcomes kept within its reach instead (#633).
    still_revision: u64,
    /// Live bodies with [`Body::additional_solver_iterations`] above zero. While zero, the
    /// solver never looks for elevated islands.
    elevated_bodies: usize,
    /// The first failed medium computation of a substep's force phase (`apply_substep_forces`
    /// has no error path of its own); taken by `advance_substeps`, which rolls the step back.
    force_failure: Option<Error>,
}
/// One contact cache insertion or removal, with the pair's ids at that moment.
#[derive(Clone, Copy, Debug)]
struct ContactChange {
    key: (Order, Order),
    ids: (BodyId, BodyId),
    started: bool,
    /// The end of an impact the cache does not hold (an uncached pair took a normal impulse):
    /// its `Stopped` waits for the next step, which drops it if the pair is cached by then.
    held: bool,
}
impl ContactChange {
    /// An impact between `a` and `b` (in body order) that the contact cache does not hold.
    fn impact(a: &Body, b: &Body) -> [Self; 2] {
        let (key, ids) = ((a.order, b.order), (a.id, b.id));
        [
            Self {
                key,
                ids,
                started: true,
                held: false,
            },
            Self {
                key,
                ids,
                started: false,
                held: true,
            },
        ]
    }
}
impl World {
    pub fn new(config: Config) -> Result<Self, Error> {
        if !config.gravity.finite()
            || config.substeps == 0
            || config.substeps > 32
            || config.velocity_iterations == 0
            || config.velocity_iterations > 64
            || config.fixed_position_iterations > 8
            || config.convergence.is_some_and(|c| !c.valid())
            || !config.contact_slop.is_finite()
            || config.contact_slop <= 0.0
            || !config.length_unit.is_finite()
            || !(1e-6..=1e6).contains(&config.length_unit)
            || !config.sleep_speed.is_finite()
            || config.sleep_speed <= 0.0
            || !config.sleep_seconds.is_finite()
            || config.sleep_seconds <= 0.0
        {
            return Err(Error::InvalidInput);
        }
        let settings = config;
        let unit = config.length_unit;
        let config = Config {
            gravity: config.gravity * unit,
            contact_slop: config.contact_slop * unit,
            sleep_speed: config.sleep_speed * unit,
            ..config
        };
        if !config.gravity.finite()
            || !config.contact_slop.is_normal()
            || !config.sleep_speed.is_normal()
        {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            scene: config,
            config: settings,
            restitution_speed: unit,
            bodies: Vec::new(),
            cache: BTreeMap::new(),
            parked: parked::ParkedContacts::default(),
            park_pending: false,
            last_h: 0.0,
            responses: Vec::new(),
            bookkeeping: Scratch::default(),
            geometry: GeometryCache::default(),
            island_scratch: islands::Scratch::default(),
            constraints: Vec::new(),
            manifold_scratch: Vec::new(),
            last_report: Report::default(),
            transaction: transaction::Journal::default(),
            last_transaction: TransactionStats::default(),
            query_tree: query::QueryTree::new(config.length_unit),
            terrains: Vec::new(),
            triangle_meshes: Vec::new(),
            hulls: Vec::new(),
            compounds: Vec::new(),
            halfspaces: Vec::new(),
            slots: Vec::new(),
            free: Vec::new(),
            keys: BTreeMap::new(),
            next_serial: 0,
            characters: character::Characters::default(),
            failed_work: None,
            elapsed: 0.0,
            tombstones: 0,
            sorted_len: 0,
            order_index: BTreeMap::new(),
            settle_scratch: Vec::new(),
            bounces: Vec::new(),
            contact_changes: Vec::new(),
            removed_contacts: 0,
            held_contacts: Vec::new(),
            impulses: Vec::new(),
            joints: joint::Joints::default(),
            kinematic_poses: Vec::new(),
            static_revision: 0,
            still_revision: 0,
            elevated_bodies: 0,
            force_failure: None,
        })
    }
    /// Work from the most recent step attempt, including a numerical failure.
    /// A call that does not enter the solver journals nothing. Capacities describe
    /// vector storage observed during the attempt, excluding allocator/tree overhead.
    /// This observation never substitutes for a success report.
    pub fn last_step_transaction(&self) -> TransactionStats {
        self.last_transaction
    }
    /// Discarded work if the most recent attempt entered the solver and failed.
    /// Early input rejection and successful attempts return None. Actual time,
    /// body state, events and the successful report remain the prior boundary.
    pub fn last_failed_step_work(&self) -> Option<&FailedStepWork> {
        self.failed_work.as_ref()
    }
    /// Releases disposable rollback storage at a call boundary. Physical contact
    /// history, pending input and the previous successful report are retained.
    pub fn release_transaction_scratch(&mut self) {
        self.transaction = transaction::Journal::default();
        self.last_transaction = TransactionStats::default();
        self.failed_work = None;
    }
    pub fn elapsed_seconds(&self) -> Scalar {
        self.elapsed
    }
    /// A counter that changes whenever static geometry a query can see changes: a static body
    /// (mass 0, not external; halfspaces, heightfields, meshes and hulls included) is added,
    /// removed (retirement and a failed step's rollback included) or moved by
    /// [`World::set_static_position`], or its layers change ([`World::set_layers`]). It only
    /// increases. Dynamic and external (kinematic, character) bodies never change it, nor do
    /// steps that leave static bodies alone. A query result that admits only static bodies, from
    /// a pose the caller keeps, therefore stands while the revision is unchanged (MMORPG's
    /// ground probes). Zero-motion character moves reuse their support test the same way
    /// (#526), except that a static body moved in place costs only the characters within its
    /// reach their kept outcome (#633).
    /// Compare revisions of one world only: [`World::new`] and a checkpoint restore start at 0.
    pub fn static_revision(&self) -> u64 {
        self.static_revision
    }
    /// Static geometry changed ([`World::static_revision`]): a static body was added or
    /// removed, so every kept zero-motion outcome is void too.
    pub(super) fn static_changed(&mut self, body: &Body) {
        self.static_revision += u64::from(body.is_static());
        self.still_revision += u64::from(body.is_static());
    }
    pub fn is_quiescent(&self) -> bool {
        self.bookkeeping.activity.count == 0
    }
    /// The configuration as given to [`World::new`], metre-valued fields unscaled.
    pub fn config(&self) -> Config {
        self.config
    }
}
