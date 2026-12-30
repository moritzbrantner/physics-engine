//! Read-only queries against current authoritative poses; reusable geometry remains upstream.
use super::{
    Body, BodyId, Quaternion, Real, Shape, SweepFailure, Vector as V, World, contact, primitive,
};
use crate::CollisionLayers3d;
use geometry_kernels::{halfspace, primitive3::PrimitiveWork3};
use std::{error::Error, fmt, mem::size_of};

mod ray;
mod tree;
pub use ray::{RayCast, RayFeature, RayHit};
pub(super) use tree::QueryTree;

/// A query shape in world units. Orientation must already be a unit quaternion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QueryPose {
    pub shape: Shape,
    pub position: V,
    pub orientation: Quaternion,
}
impl QueryPose {
    pub const fn new(shape: Shape, position: V) -> Self {
        Self {
            shape,
            position,
            orientation: Quaternion::IDENTITY,
        }
    }
    pub(super) fn body(self) -> Option<Body> {
        if matches!(
            self.shape,
            Shape::TriangleMesh { .. } | Shape::ConvexHull { .. } | Shape::Compound(_)
        ) || !self.shape.valid_dimensions()
            || !self.position.finite()
            || self.position.abs().max_component() >= 1e12
            || !unit_orientation(self.orientation)
        {
            return None;
        }
        let mut body = Body::new(self.shape, self.position, 0.0);
        body.orientation = self.orientation;
        Some(body)
    }
}

/// A shape query's body and the bounds it sweeps, prepared once for all that read them.
pub(super) struct Swept {
    query: Body,
    pub bounds: (V, V),
}
impl Swept {
    /// `None` for a pose no query takes.
    pub fn new(pose: QueryPose, displacement: V) -> Option<Self> {
        let query = pose.body()?;
        let (min, max) = contact::bounds(&query);
        Some(Self {
            query,
            bounds: (min.min(min + displacement), max.max(max + displacement)),
        })
    }
}

/// Who asks a shape query, which decides what a cast that starts touching a triangle mesh
/// reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Asker {
    /// [`World::overlap_shape`] and [`World::cast_shape`]: an initial overlap or touch is a
    /// zero-fraction hit whatever the motion does, so a later hit never replaces it (#615).
    Public,
    /// A character move, whose filter also leaves out body `also` (its
    /// [`CharacterMove::exclude`](super::CharacterMove::exclude) beside the character itself).
    /// Its casts report a mesh's surface the motion runs into: a starting touch the motion leaves
    /// or follows loses to a later hit, as Rapier's character controller casts with
    /// `stop_at_penetration: false`, so the floor a character slides along cannot hide a wall
    /// of the same mesh.
    /// `wants` names what the move reads of the hits; the query may leave out the rest.
    Character { also: Option<BodyId>, wants: Wants },
}

/// What a character move reads of a query's hits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Wants {
    /// Every hit, complete.
    All,
    /// Every hit, but not whether it `starts_overlapping`: `false` for a terrain hit whose sweep
    /// already tells the rest of it.
    Approach,
    /// Hits on static bodies only: what can support a character.
    Static,
}

/// The bodies a shape query tests.
pub(super) enum Among<'a> {
    /// Those the query tree finds.
    Tree,
    /// Those `Nearby` holds, gathered from the query tree when the query reaches past it.
    Nearby(&'a mut Nearby),
    /// The body at this storage position alone.
    One(usize),
    /// Every body, without any bound test (the tests' exhaustive reference), the bodies a move
    /// pushed where it put them.
    #[cfg_attr(not(test), expect(dead_code))]
    Every(&'a [Displaced]),
}

/// The bodies around one character move with their bounds, so its queries, which all reach
/// about the same place, share one descent of the query tree. The world does not change during
/// the move; the bodies it pushes are kept here until it is committed.
#[derive(Clone, Debug, Default)]
pub(super) struct Nearby {
    /// `list` holds every body whose bounds meet this region; `None` before the first query.
    region: Option<(V, V)>,
    /// The region a gathering covers beside the query that needs it.
    ahead: Option<(V, V)>,
    /// In body order. Halfspaces, which every query tests, are left out.
    list: Vec<Near>,
    /// Bodies the move has pushed, where it put them: the world still holds them where they
    /// stood, since a move changes nothing until it is committed.
    displaced: Vec<Displaced>,
}

/// A body around a character move: its storage position and bounds, and the plane the move's
/// latest exact test of it found it behind.
#[derive(Clone, Copy, Debug)]
struct Near {
    index: u32,
    bounds: (V, V),
    behind: Option<Plane>,
}

/// A plane through the closest point of a convex body to a query: all of the body lies on or
/// behind it.
#[derive(Clone, Copy, Debug)]
struct Plane {
    /// Out of the body, toward the query.
    normal: V,
    point: V,
    /// The body's [`Shape::radius`], over which the normal's rounding tilts the plane.
    radius: Real,
}
impl Plane {
    /// Whether a query capsule stays in front of the plane, by more than its rounding, all
    /// along `displacement`: no exact test of the body can then find a hit.
    fn clears(&self, (p, q, r): ([f64; 3], [f64; 3], f64), displacement: V) -> bool {
        let wide = |v: V| [v.0, v.1, v.2].map(f64::from);
        let (n, o, d) = (wide(self.normal), wide(self.point), wide(displacement));
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let height = |a: [f64; 3]| dot(n, [a[0] - o[0], a[1] - o[1], a[2] - o[2]]);
        let largest = |a: [f64; 3]| a[0].abs().max(a[1].abs()).max(a[2].abs());
        let scale = largest(o) + largest(p) + largest(q) + largest(d) + r;
        let margin = 5e-7 * (1.0 + scale + 2.0 * f64::from(self.radius));
        height(p).min(height(q)) - r + dot(n, d).min(0.0) > margin
    }
}

/// A body a character move pushed: its storage position, and where the move put it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Displaced {
    index: u32,
    position: V,
    bounds: (V, V),
}
impl Displaced {
    fn find(displaced: &[Self], index: usize) -> Option<&Self> {
        displaced.iter().find(|d| d.index as usize == index)
    }
}

impl Nearby {
    /// Starts a move whose queries mostly stay within `ahead`, when that is known.
    pub fn start(&mut self, ahead: Option<(V, V)>) {
        self.region = None;
        self.ahead = ahead;
        self.displaced.clear();
    }
    /// The move puts the body `body` stored at `index` at `position`.
    pub fn displace(&mut self, index: usize, body: &Body, position: V) {
        self.region = None;
        let at = Displaced {
            index: index as u32,
            position,
            bounds: contact::bounds(&Body {
                position,
                ..body.clone()
            }),
        };
        match self.displaced.iter_mut().find(|d| d.index == at.index) {
            Some(d) => *d = at,
            None => self.displaced.push(at),
        }
    }
    /// Where the move put the body stored at `index`, if it pushed it.
    pub fn displaced(&self, index: usize) -> Option<V> {
        Displaced::find(&self.displaced, index).map(|d| d.position)
    }
    /// Every body the move pushed (for [`Among::Every`]).
    #[cfg(test)]
    pub fn every(&self) -> Among<'_> {
        Among::Every(&self.displaced)
    }
    pub fn capacity_bytes(&self) -> usize {
        self.list.capacity() * size_of::<Near>()
            + self.displaced.capacity() * size_of::<Displaced>()
    }
    fn holds(&self, (lo, hi): (V, V)) -> bool {
        self.region.is_some_and(|(min, max)| {
            min.0 <= lo.0
                && min.1 <= lo.1
                && min.2 <= lo.2
                && hi.0 <= max.0
                && hi.1 <= max.1
                && hi.2 <= max.2
        })
    }
}

/// Translation only, across the complete displacement, with both orientations held fixed.
/// Target poses stay at their current snapshot, irrespective of their physical velocity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShapeCast {
    pub pose: QueryPose,
    pub displacement: V,
    /// Per-target conservative-advance/SAT budget, in 1..=128. Exhaustion is an error.
    pub max_iterations: u32,
}
impl ShapeCast {
    pub const fn new(pose: QueryPose, displacement: V) -> Self {
        Self {
            pose,
            displacement,
            max_iterations: 128,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct QueryFilter {
    pub layers: CollisionLayers3d,
    pub exclude: Option<BodyId>,
    pub include_sensors: bool,
}
impl Default for QueryFilter {
    fn default() -> Self {
        Self {
            layers: CollisionLayers3d::ALL,
            exclude: None,
            include_sensors: false,
        }
    }
}
impl QueryFilter {
    pub(super) fn admits(self, body: &Body) -> bool {
        self.exclude != Some(body.id)
            && (self.include_sensors || !body.sensor)
            && self.layers.collides_with(body.layers)
    }
}

/// Contact witnesses use the upstream primitive kernel's separation/normal contract.
/// Triangle surfaces expose their stable input triangle; primitive clipped manifolds are not supplied.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QueryHit {
    pub body: BodyId,
    /// The compound child hit (its index in the authored list); `None` for other bodies.
    pub child: Option<u32>,
    /// Stable surface identity for triangle terrain; primitives currently return `None`.
    pub feature: Option<RayFeature>,
    /// Fraction of the requested displacement, in [0, 1]; overlaps/touching start at zero.
    pub fraction: Real,
    pub distance: Real,
    /// Outward from the target toward the query; deterministic at degenerate contacts.
    pub normal: V,
    pub query_point: V,
    pub target_point: V,
    /// Signed separation along the selected normal; negative denotes penetration.
    pub separation: Real,
    /// Strict geometric penetration at the initial pose, before sweeping.
    pub starts_overlapping: bool,
    /// Current target velocity at its witness point, including angular velocity.
    pub support_velocity: V,
    pub sensor: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct QueryStats {
    pub bodies_visited: u64,
    pub filtered_bodies: u64,
    pub bound_tests: u64,
    pub exact_candidates: u64,
    pub query_bound_preparations: u64,
    /// Kernel body-frame adapters, including preparation on a failed search.
    pub geometry_preparations: u64,
    /// Explicit initial/witness contact queries, excluding queries inside conservative advance.
    pub current_queries: u64,
    pub primitive_queries: u64,
    pub sweep_iterations: u64,
    pub axes_tested: u64,
    pub support_evaluations: u64,
    pub vertex_tests: u64,
    /// Entered closest-segment problems, including work discarded on query failure.
    pub segment_distance_evaluations: u64,
    /// Segment endpoint regions, box slabs/breakpoints and distance candidates visited.
    pub segment_feature_tests: u64,
    pub mesh_nodes_visited: u64,
    pub mesh_triangles_tested: u64,
    pub ray_queries: u64,
    pub ray_planes_tested: u64,
    pub ray_quadratic_tests: u64,
    /// Deterministic rock geometry work, including segment-to-hull pruning.
    pub hull_segment_queries: u64,
    pub hull_segment_plane_tests: u64,
    pub hull_segment_triangles_considered: u64,
    pub hull_segment_triangles_pruned: u64,
    pub hull_segment_edges_considered: u64,
    pub hull_segment_edges_pruned: u64,
    pub hull_distance_queries: u64,
    pub hull_gjk_iterations: u64,
    pub hull_gjk_intersection_iterations: u64,
    pub hull_gjk_limit_queries: u64,
    pub hull_epa_iterations: u64,
    pub hull_face_planes_tested: u64,
    pub hull_face_hits: u64,
    /// Includes admitted hits subsequently discarded on error.
    pub hits_admitted: u64,
    pub output_capacity_growths: u64,
    /// Caller output vector payload only; excludes allocator overhead. No query state is retained.
    pub output_capacity_bytes: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum QueryFailureReason {
    InvalidInput,
    Search { body: BodyId, reason: SweepFailure },
}
/// Output is empty on error; diagnostics include all work and hits discarded before failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct QueryFailure {
    pub reason: QueryFailureReason,
    pub stats: QueryStats,
}
impl fmt::Display for QueryFailure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "floating geometry query failed: {:?}", self.reason)
    }
}
impl Error for QueryFailure {}

/// Tree candidates: inline for the usual handful, spilling to the heap beyond that.
#[derive(Default)]
struct Candidates {
    inline: [u32; 16],
    len: usize,
    spill: Vec<u32>,
}
impl Candidates {
    fn push(&mut self, index: u32) {
        if self.len < self.inline.len() {
            self.inline[self.len] = index;
        } else {
            if self.spill.is_empty() {
                self.spill.extend_from_slice(&self.inline);
            }
            self.spill.push(index);
        }
        self.len += 1;
    }
    fn sort(&mut self) {
        if self.spill.is_empty() {
            self.inline[..self.len].sort_unstable();
        } else {
            self.spill.sort_unstable();
        }
    }
    /// Sorts by body order when storage positions are not in body order (`Indexed` storage
    /// between steps), so candidates are tested in the same order in every storage mode.
    fn sort_by_order(&mut self, bodies: &[Body]) {
        let key = |&i: &u32| bodies[i as usize].order;
        if self.spill.is_empty() {
            self.inline[..self.len].sort_unstable_by_key(key);
        } else {
            self.spill.sort_unstable_by_key(key);
        }
    }
    fn len(&self) -> usize {
        self.len
    }
    fn get(&self, n: usize) -> u32 {
        if self.spill.is_empty() {
            self.inline[n]
        } else {
            self.spill[n]
        }
    }
}

impl World {
    /// Bounds of the bodies `filter` admits that may be moving: external ones and dynamic ones
    /// that are awake.
    pub(crate) fn mover_bounds(&self, filter: QueryFilter) -> impl Iterator<Item = (V, V)> {
        self.bodies
            .iter()
            .filter(move |b| {
                b.id != BodyId::NONE
                    && !b.is_static()
                    && (b.external || !b.sleeping)
                    && filter.admits(b)
            })
            .map(contact::bounds)
    }

    /// All current overlaps, including exact touching, in stable BodyId order.
    /// Reuses caller output capacity, clearing its previous contents on success or error.
    /// This does not step, wake bodies, consume input, or alter solver/contact history.
    pub fn overlap_shape(
        &self,
        pose: QueryPose,
        filter: QueryFilter,
        hits: &mut Vec<QueryHit>,
    ) -> Result<QueryStats, Box<QueryFailure>> {
        self.shape_query(pose, None, (filter, Asker::Public), hits, Among::Tree)
    }
    /// All translation-only hits ordered by fraction then BodyId. Initial overlap/touching
    /// is included even for separating/tangential movement; response policy belongs to callers.
    /// Positive residual separation within the shared scale-aware sweep tolerance may be returned.
    pub fn cast_shape(
        &self,
        cast: ShapeCast,
        filter: QueryFilter,
        hits: &mut Vec<QueryHit>,
    ) -> Result<QueryStats, Box<QueryFailure>> {
        self.shape_query(
            cast.pose,
            Some(cast),
            (filter, Asker::Public),
            hits,
            Among::Tree,
        )
    }
    /// A shape query for `asker` of the bodies `among`. The hit it lists for a body does not
    /// depend on which others are tested.
    pub(super) fn shape_query(
        &self,
        pose: QueryPose,
        cast: Option<ShapeCast>,
        ask: (QueryFilter, Asker),
        hits: &mut Vec<QueryHit>,
        among: Among<'_>,
    ) -> Result<QueryStats, Box<QueryFailure>> {
        let mut swept = Swept::new(pose, cast.map_or(V::ZERO, |cast| cast.displacement));
        self.swept_query(swept.as_mut(), pose, cast, ask, hits, among)
    }
    /// [`Self::shape_query`] with `pose` and the displacement of `cast` already prepared.
    pub(super) fn swept_query(
        &self,
        swept: Option<&mut Swept>,
        pose: QueryPose,
        cast: Option<ShapeCast>,
        ask: (QueryFilter, Asker),
        hits: &mut Vec<QueryHit>,
        among: Among<'_>,
    ) -> Result<QueryStats, Box<QueryFailure>> {
        hits.clear();
        let mut stats = QueryStats::default();
        let result = match swept {
            Some(swept) => self.collect_shape_hits(swept, pose, cast, ask, hits, among, &mut stats),
            None => Err(QueryFailureReason::InvalidInput),
        };
        if result.is_err() {
            hits.clear();
        }
        stats.output_capacity_bytes = (hits.capacity() * size_of::<QueryHit>()) as u64;
        match result {
            Ok(()) => {
                let order = |id| self.index(id).map(|i| self.bodies[i].order).ok();
                hits.sort_unstable_by(|a, b| {
                    a.fraction
                        .total_cmp(&b.fraction)
                        .then_with(|| order(a.body).cmp(&order(b.body)))
                });
                Ok(stats)
            }
            Err(reason) => Err(Box::new(QueryFailure { reason, stats })),
        }
    }
    /// Halfspaces are unbounded: every query tests them.
    fn push_halfspaces(&self, found: &mut Candidates) {
        for &id in &self.halfspaces {
            if let Ok(index) = self.index(id) {
                found.push(index as u32);
            }
        }
    }
    #[allow(clippy::too_many_arguments)]
    fn collect_shape_hits(
        &self,
        swept: &mut Swept,
        pose: QueryPose,
        cast: Option<ShapeCast>,
        (filter, asker): (QueryFilter, Asker),
        hits: &mut Vec<QueryHit>,
        among: Among<'_>,
        stats: &mut QueryStats,
    ) -> Result<(), QueryFailureReason> {
        let (query, sweep_bounds) = (&mut swept.query, swept.bounds);
        let displacement = cast.map_or(V::ZERO, |cast| cast.displacement);
        if !displacement.finite()
            || !(pose.position + displacement).finite()
            || (pose.position + displacement).abs().max_component() >= 1e12
            || cast.is_some_and(|cast| !(1..=128).contains(&cast.max_iterations))
        {
            return Err(QueryFailureReason::InvalidInput);
        }
        let distance = displacement.length();
        stats.query_bound_preparations += 1;
        // The tree's candidates, in body order so results and failures match a full scan.
        let gather = |(lo, hi): (V, V), found: &mut dyn FnMut(u32)| {
            let nodes = self.query_tree.visit_aabb(
                spatial_kernels::Aabb {
                    min: [lo.0, lo.1, lo.2],
                    max: [hi.0, hi.1, hi.2],
                },
                |leaf| {
                    let index = self.slot_index(leaf.id);
                    if self.bodies[index].shape != Shape::HalfSpace {
                        found(index as u32);
                    }
                },
            );
            crate::work::add(crate::work::Counter::TreeNodes, nodes as u64);
        };
        let radius = pose.shape.radius();
        let magnitude = pose
            .position
            .abs()
            .max_component()
            .max(displacement.abs().max_component());
        // The bounds a body must meet to be hit at all.
        let reach = || {
            // Only this query's rounding: a leaf already keeps room for its own
            // (`tree::aabb`).
            let pad = 8.0 * Real::EPSILON * (1.0 + magnitude + radius)
                + if cast.is_some() {
                    1e-9 * (1.0 + radius)
                } else {
                    0.0
                };
            (
                sweep_bounds.0 - V(pad, pad, pad),
                sweep_bounds.1 + V(pad, pad, pad),
            )
        };
        let current = self.query_tree.current(self.bookkeeping.generation);
        let prune = !matches!(among, Among::Every(_));
        let mut found = Candidates::default();
        let mut scan = None;
        let mut displaced: &[Displaced] = &[];
        let mut planes: Option<&mut Vec<Near>> = None;
        match among {
            // One named body is tested on its own, as it is among any candidates: each target
            // gives its hit without regard to the others.
            Among::One(index) => found.push(index as u32),
            Among::Every(moved) => {
                displaced = moved;
                scan = Some(self.ordered_positions());
            }
            Among::Nearby(nearby) if !current => {
                displaced = &nearby.displaced;
                scan = Some(self.stale_tree_scan());
            }
            _ if !current => scan = Some(self.stale_tree_scan()),
            Among::Tree => {
                gather(reach(), &mut |index| found.push(index));
                self.push_halfspaces(&mut found);
                if self.storage_sorted() {
                    found.sort();
                } else {
                    found.sort_by_order(&self.bodies);
                }
            }
            Among::Nearby(nearby) => {
                let (lo, hi) = reach();
                if !nearby.holds((lo, hi)) {
                    let region = nearby
                        .ahead
                        .map_or((lo, hi), |(min, max)| (min.min(lo), max.max(hi)));
                    let list = &mut nearby.list;
                    list.clear();
                    let moved = &nearby.displaced;
                    gather(region, &mut |index| {
                        if Displaced::find(moved, index as usize).is_none() {
                            list.push(Near {
                                index,
                                bounds: self.bodies[index as usize].cached_bounds,
                                behind: None,
                            });
                        }
                    });
                    list.extend(moved.iter().map(|d| Near {
                        index: d.index,
                        bounds: d.bounds,
                        behind: None,
                    }));
                    if self.storage_sorted() {
                        list.sort_unstable_by_key(|near| near.index);
                    } else {
                        list.sort_unstable_by_key(|near| self.bodies[near.index as usize].order);
                    }
                    nearby.region = Some(region);
                }
                let capsule = super::terrain::capsule_of(query);
                for near in &nearby.list {
                    let (min, max) = near.bounds;
                    if min.0 <= hi.0
                        && lo.0 <= max.0
                        && min.2 <= hi.2
                        && lo.2 <= max.2
                        && min.1 <= hi.1
                        && lo.1 <= max.1
                        && !near
                            .behind
                            .zip(capsule)
                            .is_some_and(|(plane, capsule)| plane.clears(capsule, displacement))
                    {
                        found.push(near.index);
                    }
                }
                if !self.halfspaces.is_empty() {
                    self.push_halfspaces(&mut found);
                    found.sort_by_order(&self.bodies);
                }
                displaced = &nearby.displaced;
                planes = Some(&mut nearby.list);
            }
        }
        let count = scan.as_ref().map_or(found.len(), Vec::len);
        for n in 0..count {
            let index = scan
                .as_ref()
                .map_or_else(|| found.get(n) as usize, |scan| scan[n]);
            let pushed;
            let target = match Displaced::find(displaced, index) {
                None => &self.bodies[index],
                Some(d) => {
                    pushed = Body {
                        position: d.position,
                        cached_bounds: d.bounds,
                        ..self.bodies[index].clone()
                    };
                    &pushed
                }
            };
            stats.bodies_visited += 1;
            let left_out = match asker {
                Asker::Public => false,
                Asker::Character { also, wants } => {
                    also == Some(target.id) || (wants == Wants::Static && !target.is_static())
                }
            };
            if left_out || !filter.admits(target) {
                stats.filtered_bodies += 1;
                continue;
            }
            let failure = |reason| QueryFailureReason::Search {
                body: target.id,
                reason,
            };
            if !unit_orientation(target.orientation) {
                return Err(failure(SweepFailure::InvalidGeometryInput));
            }
            if prune && target.shape != Shape::HalfSpace {
                stats.bound_tests += 1;
                // Cover floating-point addition rounding and the shared sweep admission tolerance.
                let magnitude = magnitude.max(target.position.abs().max_component());
                let radii = radius + target.shape.radius();
                let pad = 8.0 * Real::EPSILON * (1.0 + magnitude + radii)
                    + if cast.is_some() {
                        1e-9 * (1.0 + radii)
                    } else {
                        0.0
                    };
                let (target_min, target_max) = target.cached_bounds;
                let (lo, hi) = sweep_bounds;
                if hi.0 + pad < target_min.0
                    || target_max.0 + pad < lo.0
                    || hi.1 + pad < target_min.1
                    || target_max.1 + pad < lo.1
                    || hi.2 + pad < target_min.2
                    || target_max.2 + pad < lo.2
                {
                    continue;
                }
            }
            stats.exact_candidates += 1;
            crate::work::add(crate::work::Counter::ExactTests, 1);
            query.position = pose.position;
            if target.shape == Shape::HalfSpace {
                let (point, normal) = super::terrain::plane_of(target);
                // A box or wedge meets the plane first at its deepest point, which translation
                // keeps deepest: a capsule with a collapsed segment and no radius there.
                let polytope = || {
                    matches!(query.shape, Shape::Box(_) | Shape::Wedge(_)).then(|| {
                        let low = primitive::deepest_along(query, normal);
                        (low, low, 0.0)
                    })
                };
                let Some((p, q, r)) = super::terrain::capsule_of(query).or_else(polytope) else {
                    return Err(failure(SweepFailure::InvalidGeometryInput));
                };
                let initial = halfspace::capsule_halfspace_contact(p, q, r, point, normal);
                let outcome = if initial.separation <= 0.0 {
                    Some((0.0, initial))
                } else if cast.is_some() {
                    let d = [displacement.0, displacement.1, displacement.2].map(f64::from);
                    halfspace::capsule_halfspace_sweep(p, q, r, d, point, normal)
                        .map(|(t, c)| (primitive::toward_zero(t), c))
                } else {
                    None
                };
                let Some((fraction, contact)) = outcome else {
                    continue;
                };
                let n = V(
                    primitive::nearest(normal[0]),
                    primitive::nearest(normal[1]),
                    primitive::nearest(normal[2]),
                );
                let point = V(
                    primitive::nearest(contact.point[0]),
                    primitive::nearest(contact.point[1]),
                    primitive::nearest(contact.point[2]),
                );
                let separation = primitive::round_down(contact.separation);
                let capacity = hits.capacity();
                hits.push(QueryHit {
                    body: target.id,
                    child: None,
                    feature: None,
                    fraction,
                    distance: distance * fraction,
                    normal: n,
                    query_point: point + n * separation,
                    target_point: point,
                    separation,
                    starts_overlapping: initial.separation < 0.0,
                    support_velocity: V::ZERO,
                    sensor: target.sensor,
                });
                stats.output_capacity_growths += u64::from(hits.capacity() > capacity);
                stats.hits_admitted += 1;
                continue;
            }
            if let Shape::Heightfield { terrain, .. } = target.shape {
                let field = self.terrain(terrain);
                let mut terrain_work = geometry_kernels::heightfield::HeightfieldWork3::default();
                let capsule = super::terrain::capsule_of(query);
                let approach_only = matches!(
                    asker,
                    Asker::Character {
                        wants: Wants::Approach,
                        ..
                    }
                );
                // A terrain is one body, so a cast reports one contact with it: the triangle the
                // motion runs into first (most head-on among those it starts touching), never
                // one it starts touching and leaves. A capsule at a cliff's foot or in a corner
                // touches several faces; the deepest of them can be one the motion leaves while
                // it runs into another (#396). Only a cast that runs into nothing reports the
                // initial contact, at fraction 0, as for any body it starts touching. The
                // initial contact decides nothing for a hit later in the motion, so it is
                // computed only for a miss or a hit at fraction 0.
                let (outcome, starts_overlapping) = match (capsule, cast) {
                    (Some((p, q, r)), Some(cast)) => {
                        let d = [displacement.0, displacement.1, displacement.2].map(f64::from);
                        stats.sweep_iterations += 1;
                        let swept = field
                            .capsule_sweep_counted(
                                p,
                                q,
                                r,
                                d,
                                cast.max_iterations.max(64),
                                &mut terrain_work,
                            )
                            .map_err(|_| failure(SweepFailure::NonFiniteComputation))?
                            .map(|hit| (primitive::toward_zero(hit.fraction), hit.contact));
                        match swept {
                            Some((fraction, _)) if fraction != 0.0 || approach_only => {
                                (swept, false)
                            }
                            _ => {
                                let initial =
                                    field.capsule_contact_counted(p, q, r, 0.0, &mut terrain_work);
                                (
                                    swept.or(initial.map(|c| (0.0, c))),
                                    initial.is_some_and(|c| c.separation < 0.0),
                                )
                            }
                        }
                    }
                    (Some((p, q, r)), None) => {
                        let initial =
                            field.capsule_contact_counted(p, q, r, 0.0, &mut terrain_work);
                        (
                            initial.map(|c| (0.0, c)),
                            initial.is_some_and(|c| c.separation < 0.0),
                        )
                    }
                    // Boxes and wedges: overlap only (door probes); terrain casts take
                    // spheres and capsules.
                    (None, None) => {
                        let Some(polytope) = primitive::polytope_of(query) else {
                            return Err(failure(SweepFailure::InvalidGeometryInput));
                        };
                        let initial = field.polytope_contact_counted(
                            geometry_kernels::heightfield::ConvexPolytope3 {
                                vertices: &polytope.vertices,
                                face_normals: &polytope.face_normals,
                                edges: &polytope.edges,
                            },
                            &mut terrain_work,
                        );
                        (
                            initial.map(|c| (0.0, c)),
                            initial.is_some_and(|c| c.separation < 0.0),
                        )
                    }
                    (None, Some(_)) => {
                        return Err(failure(SweepFailure::InvalidGeometryInput));
                    }
                };
                crate::work::add(
                    crate::work::Counter::TerrainCells,
                    terrain_work.cells_visited,
                );
                crate::work::add(
                    crate::work::Counter::TerrainTriangles,
                    terrain_work.triangles_tested,
                );
                let Some((fraction, contact)) = outcome else {
                    continue;
                };
                let (separation, normal, point) = super::terrain::narrow(contact);
                let capacity = hits.capacity();
                hits.push(QueryHit {
                    body: target.id,
                    child: None,
                    feature: Some(RayFeature::HeightfieldTriangle(contact.triangle)),
                    fraction,
                    distance: distance * fraction,
                    normal,
                    query_point: point + normal * separation,
                    target_point: point,
                    separation,
                    starts_overlapping,
                    support_velocity: V::ZERO,
                    sensor: target.sensor,
                });
                stats.output_capacity_growths += u64::from(hits.capacity() > capacity);
                stats.hits_admitted += 1;
                continue;
            }
            if let Shape::ConvexHull { hull, .. } = target.shape {
                let prepared = self.convex_hull(hull);
                let mut hull_work = super::convex_hull::HullWork::default();
                let outcome = if matches!(query.shape, Shape::Box(_)) && cast.is_none() {
                    primitive::box_hull_overlap(prepared, query, target, stats)
                        .map(|contact| contact.map(|c| (0.0, c, c.separation < 0.0, 0)))
                } else {
                    prepared.capsule_query(
                        query,
                        target,
                        displacement,
                        cast.map(|c| c.max_iterations),
                        &mut hull_work,
                    )
                };
                stats.hull_segment_queries += hull_work.segment_queries;
                stats.hull_segment_plane_tests += hull_work.segment_plane_tests;
                stats.hull_segment_triangles_considered += hull_work.segment_triangles_considered;
                stats.hull_segment_triangles_pruned += hull_work.segment_triangles_pruned;
                stats.hull_segment_edges_considered += hull_work.segment_edges_considered;
                stats.hull_segment_edges_pruned += hull_work.segment_edges_pruned;
                stats.hull_distance_queries += hull_work.distance_queries;
                stats.hull_gjk_iterations += hull_work.gjk_iterations;
                stats.hull_gjk_intersection_iterations += hull_work.gjk_intersection_iterations;
                stats.hull_gjk_limit_queries += hull_work.gjk_limit_queries;
                stats.hull_epa_iterations += hull_work.epa_iterations;
                stats.hull_face_planes_tested += hull_work.face_planes_tested;
                stats.hull_face_hits += hull_work.face_hits;
                let outcome = outcome.map_err(failure)?;
                let Some((fraction, contact, starts_overlapping, iterations)) = outcome else {
                    continue;
                };
                stats.current_queries += u64::from(iterations) + 1;
                stats.sweep_iterations += u64::from(iterations);
                let capacity = hits.capacity();
                hits.push(QueryHit {
                    body: target.id,
                    child: None,
                    feature: contact.face.map(RayFeature::ConvexHullFace),
                    fraction,
                    distance: distance * fraction,
                    normal: -contact.normal,
                    query_point: contact.point_query,
                    target_point: contact.point_hull,
                    separation: contact.separation,
                    starts_overlapping,
                    support_velocity: V::ZERO,
                    sensor: target.sensor,
                });
                stats.output_capacity_growths += u64::from(hits.capacity() > capacity);
                stats.hits_admitted += 1;
                continue;
            }
            if matches!(target.shape, Shape::TriangleMesh { .. }) {
                if let Some(hit) = self
                    .mesh_shape_hit(target, query, cast, asker, stats)
                    .map_err(failure)?
                {
                    let capacity = hits.capacity();
                    hits.push(hit);
                    stats.output_capacity_growths += u64::from(hits.capacity() > capacity);
                    stats.hits_admitted += 1;
                }
                continue;
            }
            // A compound reports its earliest child hit (ties keep the lower child), with the
            // child's index; a primitive is its own one child.
            let children = super::compound::children(&self.compounds, target);
            let hit = if children.is_empty() {
                let mut behind = None;
                let hit = primitive_hit(
                    query,
                    pose.position,
                    target,
                    cast,
                    displacement,
                    stats,
                    &mut behind,
                )
                .map_err(failure)?;
                if behind.is_some()
                    && let Some(near) = planes
                        .as_deref_mut()
                        .and_then(|list| list.iter_mut().find(|near| near.index == index as u32))
                {
                    near.behind = behind;
                }
                hit
            } else {
                let mut best: Option<QueryHit> = None;
                for (k, c) in children.iter().enumerate() {
                    let child = super::compound::bounded(super::compound::child_body(target, c));
                    if prune {
                        let magnitude = pose
                            .position
                            .abs()
                            .max_component()
                            .max(child.position.abs().max_component())
                            .max(displacement.abs().max_component());
                        let radii = pose.shape.radius() + child.shape.radius();
                        let pad = 8.0 * Real::EPSILON * (1.0 + magnitude + radii)
                            + if cast.is_some() {
                                1e-9 * (1.0 + radii)
                            } else {
                                0.0
                            };
                        let (lo, hi) = child.cached_bounds;
                        if (0..3).any(|axis| {
                            sweep_bounds.1.at(axis) + pad < lo.at(axis)
                                || hi.at(axis) + pad < sweep_bounds.0.at(axis)
                        }) {
                            continue;
                        }
                    }
                    if let Some(mut hit) = primitive_hit(
                        query,
                        pose.position,
                        &child,
                        cast,
                        displacement,
                        stats,
                        &mut None,
                    )
                    .map_err(failure)?
                        && best.is_none_or(|best| hit.fraction < best.fraction)
                    {
                        hit.child = Some(k as u32);
                        best = Some(hit);
                    }
                }
                best
            };
            if let Some(mut hit) = hit {
                hit.distance = distance * hit.fraction;
                let capacity = hits.capacity();
                hits.push(hit);
                stats.output_capacity_growths += u64::from(hits.capacity() > capacity);
                stats.hits_admitted += 1;
            }
        }
        Ok(())
    }
}

/// Whether `displacement` leaves a gap, by more than rounding, along the normal of the contact
/// two apart convex shapes start with: they are then apart all the way, as the sweep's first
/// step would find from the same contact.
fn motion_stays_clear(
    initial: &primitive::PrimitiveContact,
    displacement: V,
    query: &Body,
    target: &Body,
) -> bool {
    let wide = |v: V| [v.0, v.1, v.2].map(f64::from);
    let (n, d) = (wide(initial.normal), wide(displacement));
    let closing = n[0] * d[0] + n[1] * d[1] + n[2] * d[2];
    let length = d[0].abs() + d[1].abs() + d[2].abs();
    let radii = f64::from(query.shape.radius()) + f64::from(target.shape.radius());
    let magnitude = query.position.abs().max(target.position.abs());
    let margin =
        1e-6 * length + 1e-8 * (1.0 + radii) + 1e-14 * f64::from(magnitude.max_component());
    f64::from(initial.separation) - closing.max(0.0) > margin
}

/// The hit of `query` (moved from `start` by `displacement` for a cast) on primitive `target`.
fn primitive_hit(
    query: &mut Body,
    start: V,
    target: &Body,
    cast: Option<ShapeCast>,
    displacement: V,
    stats: &mut QueryStats,
    behind: &mut Option<Plane>,
) -> Result<Option<QueryHit>, SweepFailure> {
    query.position = start;
    let initial = current(query, target, stats)?;
    // As long as the capsule's core is outside the target, the plane through the target's
    // closest point across the contact normal has all of the target behind it.
    let mut keep = |contact: &primitive::PrimitiveContact| {
        if let Shape::Capsule { radius, .. } = query.shape
            && contact.separation + radius > 1e-3 * radius
        {
            *behind = Some(Plane {
                normal: -contact.normal,
                point: contact.point_b,
                radius: target.shape.radius(),
            });
        }
    };
    keep(&initial);
    let fraction = if initial.separation <= 0.0 {
        0.0
    } else if let Some(cast) = cast {
        if motion_stays_clear(&initial, displacement, query, target) {
            return Ok(None);
        }
        let mut work = PrimitiveWork3::default();
        stats.geometry_preparations += 2;
        let result =
            primitive::snapshot_sweep(query, target, displacement, cast.max_iterations, &mut work);
        accumulate(stats, work);
        match result? {
            Some(fraction) => fraction,
            None => return Ok(None),
        }
    } else {
        return Ok(None);
    };
    if !fraction.is_finite() || !(0.0..=1.0).contains(&fraction) {
        return Err(SweepFailure::NonFiniteComputation);
    }
    let contact = if fraction == 0.0 {
        initial
    } else {
        query.position = start + displacement * fraction;
        let contact = current(query, target, stats)?;
        keep(&contact);
        contact
    };
    let support_velocity = target.velocity
        + target
            .angular_velocity
            .cross(contact.point_b - target.position);
    if !support_velocity.finite() {
        return Err(SweepFailure::NonFiniteComputation);
    }
    Ok(Some(QueryHit {
        body: target.id,
        child: None,
        feature: None,
        fraction,
        distance: 0.0,
        normal: -contact.normal,
        query_point: contact.point_a,
        target_point: contact.point_b,
        separation: contact.separation,
        starts_overlapping: initial.separation < 0.0,
        support_velocity,
        sensor: target.sensor,
    }))
}

/// Unit-length admission for query poses: the rounding of one `Real` normalization
/// (64 ulps of 1).
const UNIT_ORIENTATION_TOLERANCE: Real = 64.0 * Real::EPSILON;
fn unit_orientation(q: Quaternion) -> bool {
    q.finite()
        && (q.0 * q.0 + q.1 * q.1 + q.2 * q.2 + q.3 * q.3 - 1.0).abs() <= UNIT_ORIENTATION_TOLERANCE
}
fn current(
    query: &Body,
    target: &Body,
    stats: &mut QueryStats,
) -> Result<primitive::PrimitiveContact, SweepFailure> {
    let mut work = PrimitiveWork3::default();
    stats.geometry_preparations += 2;
    let contact = primitive::snapshot_query(query, target, &mut work);
    stats.current_queries += 1;
    accumulate(stats, work);
    if !contact.separation.is_finite()
        || !contact.normal.finite()
        || !contact.point_a.finite()
        || !contact.point_b.finite()
        || (contact.normal.dot(contact.normal) - 1.0).abs() > 1e-6
    {
        Err(SweepFailure::NonFiniteComputation)
    } else {
        Ok(contact)
    }
}
fn accumulate(stats: &mut QueryStats, work: PrimitiveWork3) {
    stats.primitive_queries += work.pair_dispatches.into_iter().sum::<u64>();
    stats.sweep_iterations += work.sweep_iterations;
    stats.axes_tested += work.axes_tested;
    stats.support_evaluations += work.support_evaluations;
    stats.vertex_tests += work.vertex_tests;
    stats.segment_distance_evaluations += work.segment_distance_evaluations;
    stats.segment_feature_tests += work.segment_feature_tests;
}

#[cfg(test)]
mod tests;
