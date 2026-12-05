//! Immutable authored static surfaces. Geometry and acceleration remain in rust-kernels.

use super::{
    Body, BodyId, Error, Material, Real, Shape, SweepFailure, Vector as V, World, primitive,
};
use geometry_kernels::heightfield::{HeightfieldWork3, PreparedHeightfield3};
use geometry_kernels::triangle_mesh::{
    PreparedTriangleMesh3, TriangleMeshData3, TriangleMeshError3, TriangleMeshWork3,
};
use std::sync::Arc;

/// Stable geometry slot. Removing its body releases the geometry reference.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub struct TriangleMeshId(pub(super) u32);

/// Authored local vertices and input-ordered triangles. Surfaces are two-sided; holes stay
/// open. Invalid indices, non-finite vertices and degenerate triangles are rejected.
/// Geometry is immutable after admission; move its fixed body or remove/re-admit a chunk.
#[derive(Clone, Debug, PartialEq)]
pub struct TriangleMeshDesc {
    pub position: V,
    pub vertices: Vec<V>,
    pub triangles: Vec<[u32; 3]>,
    pub material: Material,
}

/// Immutable retained geometry, excluding the world's body/query tree and allocator overhead.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct TriangleMeshStats {
    pub triangles: u64,
    pub nodes: u64,
    pub retained_bytes: usize,
}

/// Sampled triangle-mesh payload referenced by a set of worlds.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct TriangleMeshMemory {
    /// Live mesh admissions across the sampled worlds.
    pub references: usize,
    /// Distinct preparations by allocation identity, including separately prepared equal meshes.
    pub unique_preparations: usize,
    /// Immutable payload counted once per distinct preparation.
    pub unique_geometry_bytes: usize,
    /// Immutable payload summed once per admission. Subtract unique bytes to find the
    /// duplicate payload avoided by sharing within the sample.
    pub referenced_geometry_bytes: usize,
    /// Per-world mesh slot vector capacities, including released slots.
    pub owned_slot_bytes: usize,
}

#[derive(Clone, Debug)]
pub(super) struct TriangleMesh {
    pub prepared: Arc<PreparedTriangleMesh3>,
    pub topology: Arc<Topology>,
}

impl TriangleMesh {
    fn stats(&self) -> TriangleMeshStats {
        let stats = self.prepared.preparation();
        TriangleMeshStats {
            triangles: stats.triangles_prepared,
            nodes: stats.nodes_prepared,
            retained_bytes: stats.retained_bytes + self.topology.bytes(),
        }
    }

    #[cfg(feature = "checkpoints")]
    pub(super) fn new(prepared: Arc<PreparedTriangleMesh3>) -> Self {
        let topology = Arc::new(Topology::new(prepared.data()));
        Self { prepared, topology }
    }
}

/// A mesh prepared once ([`Self::new`], its local BVH build) and admitted into any number of
/// worlds with [`World::add_prepared_triangle_mesh`]. Clones and admissions share the
/// immutable prepared bytes through an `Arc`.
#[derive(Clone, Debug)]
pub struct PreparedTriangleMesh {
    prepared: Arc<PreparedTriangleMesh3>,
    topology: Arc<Topology>,
    centre: V,
    half_extents: V,
}

impl PreparedTriangleMesh {
    /// Prepares authored local vertices and triangles (see [`TriangleMeshDesc`]; same validation
    /// as [`World::add_triangle_mesh`]).
    pub fn new(vertices: &[V], triangles: Vec<[u32; 3]>) -> Result<Self, Error> {
        if vertices.is_empty()
            || vertices
                .iter()
                .any(|v| !v.finite() || v.abs().max_component() >= 1e12)
        {
            return Err(Error::InvalidInput);
        }
        let (min, max) = vertices.iter().fold(
            (
                V(Real::INFINITY, Real::INFINITY, Real::INFINITY),
                V(Real::NEG_INFINITY, Real::NEG_INFINITY, Real::NEG_INFINITY),
            ),
            |(min, max), &v| (min.min(v), max.max(v)),
        );
        let centre = min * 0.5 + max * 0.5;
        let vertices = vertices
            .iter()
            .map(|v| {
                [
                    f64::from(v.0) - f64::from(centre.0),
                    f64::from(v.1) - f64::from(centre.1),
                    f64::from(v.2) - f64::from(centre.2),
                ]
            })
            .collect();
        let prepared = PreparedTriangleMesh3::try_new(TriangleMeshData3 {
            vertices,
            triangles,
        })
        .map_err(|_| Error::InvalidInput)?;
        let (min, max) = prepared.bounds();
        let half_extents = V(
            primitive::round_up(min[0].abs().max(max[0].abs())),
            primitive::round_up(min[1].abs().max(max[1].abs())),
            primitive::round_up(min[2].abs().max(max[2].abs())),
        );
        crate::work::add(
            crate::work::Counter::MeshPreparations,
            prepared.data().triangles.len() as u64,
        );
        Ok(Self {
            topology: Arc::new(Topology::new(prepared.data())),
            prepared: Arc::new(prepared),
            centre,
            half_extents,
        })
    }
}

pub(super) fn failure(error: TriangleMeshError3) -> SweepFailure {
    match error {
        TriangleMeshError3::NonFiniteComputation => SweepFailure::NonFiniteComputation,
        TriangleMeshError3::IterationLimit => SweepFailure::IterationLimit,
        _ => SweepFailure::InvalidGeometryInput,
    }
}

pub(super) fn counted(work: TriangleMeshWork3, stats: &mut super::QueryStats) {
    stats.mesh_nodes_visited += work.nodes_visited;
    stats.mesh_triangles_tested += work.triangles_tested;
    stats.sweep_iterations += work.sweep_iterations;
    crate::work::add(crate::work::Counter::MeshNodes, work.nodes_visited);
    crate::work::add(crate::work::Counter::MeshTriangles, work.triangles_tested);
}

pub(super) fn local(p: [f64; 3], position: V) -> [f64; 3] {
    [
        p[0] - f64::from(position.0),
        p[1] - f64::from(position.1),
        p[2] - f64::from(position.2),
    ]
}

/// Adapt a spherical contact or deepest box patch for positional correction. Box response
/// emits every triangle manifold through the primitive adapter. Capsule
/// movement uses the shape-query surface; rotating rigid capsule/mesh response is unsupported.
pub(super) fn manifold(
    prepared: &PreparedTriangleMesh3,
    a: &Body,
    b: &Body,
    margin: Real,
    sweep: Option<Real>,
    stats: &mut super::GeometryStats,
) -> Result<Option<super::contact::Manifold>, SweepFailure> {
    let mesh_first = matches!(a.shape, Shape::TriangleMesh { .. });
    let (target, query) = if mesh_first { (a, b) } else { (b, a) };
    if matches!(query.shape, Shape::Box(_)) {
        if sweep.is_some() {
            return Err(SweepFailure::InvalidGeometryInput);
        }
        let mut deepest = None;
        let mut depth = Real::INFINITY;
        primitive::box_mesh_manifolds(prepared, a, b, margin, stats, |m| {
            let separation = (&m.points)
                .into_iter()
                .map(|p| p.separation)
                .fold(Real::INFINITY, Real::min);
            if separation < depth {
                depth = separation;
                deepest = Some(m);
            }
        })?;
        return Ok(deepest);
    }
    let Shape::Sphere(radius) = query.shape else {
        return Err(SweepFailure::InvalidGeometryInput);
    };
    let p = local(
        [query.position.0, query.position.1, query.position.2].map(f64::from),
        target.position,
    );
    let mut work = TriangleMeshWork3::default();
    let result = if let Some(dt) = sweep {
        stats.sweep_queries += 1;
        let displacement = query.velocity * dt;
        prepared
            .capsule_sweep_counted(
                p,
                p,
                f64::from(radius),
                [displacement.0, displacement.1, displacement.2].map(f64::from),
                128,
                &mut work,
            )
            .map(|hit| hit.map(|hit| (primitive::toward_zero(hit.fraction), hit.contact)))
    } else {
        stats.current_queries += 1;
        prepared
            .capsule_contact_counted(p, p, f64::from(radius), f64::from(margin), &mut work)
            .map(|hit| hit.map(|contact| (0.0, contact)))
    };
    stats.mesh_nodes_visited += work.nodes_visited;
    stats.mesh_triangles_tested += work.triangles_tested;
    crate::work::add(crate::work::Counter::MeshNodes, work.nodes_visited);
    crate::work::add(crate::work::Counter::MeshTriangles, work.triangles_tested);
    let result = result.map_err(failure)?;
    Ok(result.map(|(time, contact)| {
        let normal = V(
            primitive::nearest(contact.normal[0]),
            primitive::nearest(contact.normal[1]),
            primitive::nearest(contact.normal[2]),
        );
        let surface = V(
            primitive::nearest(contact.point[0] + f64::from(target.position.0)),
            primitive::nearest(contact.point[1] + f64::from(target.position.1)),
            primitive::nearest(contact.point[2] + f64::from(target.position.2)),
        );
        let separation = primitive::round_down(contact.separation);
        super::static_sphere::sphere_manifold(
            a, b, mesh_first, time, normal, surface, separation, sweep,
        )
    }))
}

impl World {
    pub fn triangle_mesh_stats(&self, body: BodyId) -> Result<TriangleMeshStats, Error> {
        let body = &self.bodies[self.index(body)?];
        let Shape::TriangleMesh { mesh, .. } = body.shape else {
            return Err(Error::InvalidInput);
        };
        Ok(self.triangle_meshes[mesh.0 as usize]
            .as_ref()
            .expect("a live mesh body has prepared geometry")
            .stats())
    }

    /// Measures triangle-mesh payload across distinct worlds. Use a single quiescent sample
    /// outside the tick hot path. Costs one pass over mesh slots and temporary storage
    /// proportional to distinct preparations. Capacity estimates exclude allocator overhead,
    /// handle headers, world body/query trees and any geometry held only outside these worlds.
    pub fn triangle_mesh_memory<'a>(
        worlds: impl IntoIterator<Item = &'a Self>,
    ) -> TriangleMeshMemory {
        let mut seen_prepared = std::collections::HashSet::new();
        let mut seen_topology = std::collections::HashSet::new();
        let mut memory = TriangleMeshMemory::default();
        for world in worlds {
            memory.owned_slot_bytes += super::bookkeeping::bytes(&world.triangle_meshes);
            for mesh in world.triangle_meshes.iter().flatten() {
                let prepared_bytes = mesh.prepared.preparation().retained_bytes;
                let topology_bytes = mesh.topology.bytes();
                memory.references += 1;
                memory.referenced_geometry_bytes += prepared_bytes + topology_bytes;
                if seen_prepared.insert(Arc::as_ptr(&mesh.prepared)) {
                    memory.unique_preparations += 1;
                    memory.unique_geometry_bytes += prepared_bytes;
                }
                if seen_topology.insert(Arc::as_ptr(&mesh.topology)) {
                    memory.unique_geometry_bytes += topology_bytes;
                }
            }
        }
        memory
    }

    pub(super) fn mesh_shape_hit(
        &self,
        target: &Body,
        query: &Body,
        cast: Option<super::ShapeCast>,
        asker: super::query::Asker,
        stats: &mut super::QueryStats,
    ) -> Result<Option<super::QueryHit>, SweepFailure> {
        let Shape::TriangleMesh { mesh, .. } = target.shape else {
            unreachable!("mesh target")
        };
        let prepared = self.triangle_mesh(mesh);
        let mut work = TriangleMeshWork3::default();
        let result = (|| {
            let capsule = super::terrain::capsule_of(query)
                .map(|(p, q, r)| (local(p, target.position), local(q, target.position), r));
            let initial = match capsule {
                Some((p, q, r)) => prepared.capsule_contact_counted(p, q, r, 0.0, &mut work)?,
                None if cast.is_none() => {
                    let polytope =
                        primitive::polytope_of(query).ok_or(TriangleMeshError3::InvalidQuery)?;
                    let vertices = polytope
                        .vertices
                        .iter()
                        .map(|&p| local(p, target.position))
                        .collect::<Vec<_>>();
                    prepared.polytope_contact_counted(
                        geometry_kernels::heightfield::ConvexPolytope3 {
                            vertices: &vertices,
                            face_normals: &polytope.face_normals,
                            edges: &polytope.edges,
                        },
                        &mut work,
                    )?
                }
                None => return Err(TriangleMeshError3::InvalidQuery),
            };
            let outcome = match (cast, capsule) {
                (Some(cast), Some((p, q, r))) => {
                    let d = [
                        cast.displacement.0,
                        cast.displacement.1,
                        cast.displacement.2,
                    ]
                    .map(f64::from);
                    let swept = prepared
                        .capsule_sweep_counted(p, q, r, d, cast.max_iterations, &mut work)?
                        .map(|hit| (primitive::toward_zero(hit.fraction), hit.contact));
                    // The sweep ignores a starting touch the motion leaves or follows. A public
                    // cast still reports it at fraction 0 (#615): only a triangle the motion runs
                    // into at once, the most head-on, replaces the deepest initial contact.
                    match (swept, asker) {
                        (Some((fraction, _)), super::query::Asker::Public)
                            if fraction != 0.0 && initial.is_some() =>
                        {
                            initial.map(|c| (0.0, c))
                        }
                        _ => swept.or(initial.map(|c| (0.0, c))),
                    }
                }
                _ => initial.map(|c| (0.0, c)),
            };
            Ok(outcome.map(|(fraction, contact)| {
                let normal = V(
                    primitive::nearest(contact.normal[0]),
                    primitive::nearest(contact.normal[1]),
                    primitive::nearest(contact.normal[2]),
                );
                let point = V(
                    primitive::nearest(contact.point[0] + f64::from(target.position.0)),
                    primitive::nearest(contact.point[1] + f64::from(target.position.1)),
                    primitive::nearest(contact.point[2] + f64::from(target.position.2)),
                );
                let separation = primitive::round_down(contact.separation);
                super::QueryHit {
                    body: target.id,
                    child: None,
                    feature: Some(super::RayFeature::TriangleMeshTriangle(contact.triangle)),
                    fraction,
                    distance: cast.map_or(0.0, |c| c.displacement.length() * fraction),
                    normal,
                    query_point: point + normal * separation,
                    target_point: point,
                    separation,
                    starts_overlapping: fraction == 0.0
                        && initial.is_some_and(|c| c.separation < 0.0),
                    support_velocity: V::ZERO,
                    sensor: target.sensor,
                }
            }))
        })();
        counted(work, stats);
        result.map_err(failure)
    }
}

impl World {
    /// Admit one fixed chunk. Triangle IDs are its input indices, including after world
    /// cloning and body-storage reordering. Clones share immutable prepared geometry.
    pub fn add_triangle_mesh(
        &mut self,
        desc: TriangleMeshDesc,
        key: Option<u64>,
    ) -> Result<BodyId, Error> {
        if !desc.position.finite() || desc.position.abs().max_component() >= 1e12 {
            return Err(Error::InvalidInput);
        }
        let prepared = PreparedTriangleMesh::new(&desc.vertices, desc.triangles)?;
        self.add_prepared_triangle_mesh(&prepared, desc.position, desc.material, key)
    }

    /// [`Self::add_triangle_mesh`] for geometry already prepared by
    /// [`PreparedTriangleMesh::new`]: results are identical and no preparation runs.
    pub fn add_prepared_triangle_mesh(
        &mut self,
        prepared: &PreparedTriangleMesh,
        position: V,
        material: Material,
        key: Option<u64>,
    ) -> Result<BodyId, Error> {
        if !position.finite() || position.abs().max_component() >= 1e12 {
            return Err(Error::InvalidInput);
        }
        let mesh = TriangleMeshId(
            u32::try_from(self.triangle_meshes.len()).map_err(|_| Error::InvalidInput)?,
        );
        self.triangle_meshes.push(Some(TriangleMesh {
            prepared: prepared.prepared.clone(),
            topology: prepared.topology.clone(),
        }));
        let mut body = Body::new(
            Shape::TriangleMesh {
                mesh,
                half_extents: prepared.half_extents,
            },
            position + prepared.centre,
            0.0,
        );
        body.key = key;
        body.set_material(material);
        self.insert_body(body).inspect_err(|_| {
            self.triangle_meshes.pop();
        })
    }

    pub(super) fn triangle_mesh(&self, id: TriangleMeshId) -> &PreparedTriangleMesh3 {
        &self.triangle_meshes[id.0 as usize]
            .as_ref()
            .expect("a live mesh body has prepared geometry")
            .prepared
    }
}

/// Which triangles meet at each vertex, with vertices at the same local position welded, so a
/// contact at a shared edge or vertex finds every face that meets there (#603).
#[derive(Debug)]
pub(super) struct Topology {
    /// Welded vertex of each input vertex.
    weld: Vec<u32>,
    /// `incident[offsets[w]..offsets[w + 1]]`: triangles touching welded vertex `w`, ascending.
    offsets: Vec<u32>,
    incident: Vec<u32>,
}

impl Topology {
    fn new(data: &TriangleMeshData3) -> Self {
        let vertices = &data.vertices;
        let mut order: Vec<u32> = (0..vertices.len() as u32).collect();
        order.sort_by(|&a, &b| {
            let (p, q) = (vertices[a as usize], vertices[b as usize]);
            p[0].total_cmp(&q[0])
                .then(p[1].total_cmp(&q[1]))
                .then(p[2].total_cmp(&q[2]))
                .then(a.cmp(&b))
        });
        let mut weld = vec![0; vertices.len()];
        let mut welded = 0;
        for (k, &v) in order.iter().enumerate() {
            if k > 0 && vertices[v as usize] != vertices[order[k - 1] as usize] {
                welded += 1;
            }
            weld[v as usize] = welded;
        }
        let mut offsets = vec![0u32; welded as usize + 2];
        for t in &data.triangles {
            for &v in t {
                offsets[weld[v as usize] as usize + 1] += 1;
            }
        }
        for w in 1..offsets.len() {
            offsets[w] += offsets[w - 1];
        }
        let mut fill = offsets.clone();
        let mut incident = vec![0; data.triangles.len() * 3];
        for (i, t) in data.triangles.iter().enumerate() {
            for &v in t {
                let slot = &mut fill[weld[v as usize] as usize];
                incident[*slot as usize] = i as u32;
                *slot += 1;
            }
        }
        Self {
            weld,
            offsets,
            incident,
        }
    }

    fn bytes(&self) -> usize {
        size_of::<u32>() * (self.weld.len() + self.offsets.len() + self.incident.len())
    }

    fn around(&self, vertex: u32) -> &[u32] {
        let w = self.weld[vertex as usize] as usize;
        &self.incident[self.offsets[w] as usize..self.offsets[w + 1] as usize]
    }
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Adds a terrain visit's cells and triangles to the work counters, as terrain queries do.
fn count_terrain(work: HeightfieldWork3) {
    crate::work::add(crate::work::Counter::TerrainCells, work.cells_visited);
    crate::work::add(
        crate::work::Counter::TerrainTriangles,
        work.triangles_tested,
    );
}

/// Squared distance from `p` to triangle `abc`.
fn distance_squared(p: [f64; 3], triangle: [[f64; 3]; 3]) -> f64 {
    let d = sub(p, closest_point(p, triangle));
    dot(d, d)
}

/// The point of triangle `abc` closest to `p` (Ericson's closest point by Voronoi region).
fn closest_point(p: [f64; 3], [a, b, c]: [[f64; 3]; 3]) -> [f64; 3] {
    let (ab, ac, ap) = (sub(b, a), sub(c, a), sub(p, a));
    let near = |q: [f64; 3]| q;
    let along =
        |o: [f64; 3], e: [f64; 3], t: f64| [o[0] + e[0] * t, o[1] + e[1] * t, o[2] + e[2] * t];
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return near(a);
    }
    let bp = sub(p, b);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0.0 && d4 <= d3 {
        return near(b);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return near(along(a, ab, d1 / (d1 - d3)));
    }
    let cp = sub(p, c);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0.0 && d5 <= d6 {
        return near(c);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return near(along(a, ac, d2 / (d2 - d6)));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        return near(along(b, sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    let denom = 1.0 / (va + vb + vc);
    let (v, w) = (vb * denom, vc * denom);
    near([
        a[0] + ab[0] * v + ac[0] * w,
        a[1] + ab[1] * v + ac[1] * w,
        a[2] + ab[2] * v + ac[2] * w,
    ])
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

impl World {
    /// Whether a contact `hit` on a triangle mesh or a terrain touches walkable ground: its
    /// triangle, or at a shared edge or vertex any face meeting there, faces up by at least
    /// `min_up` on the side the contact faces. A point or ridge whose faces are all steeper, such
    /// as a stake's tip or a terrain crease between two faces just past the slope limit, is not,
    /// though its contact normal may face up within it (#603, mmorpg#1580). Hits on other shapes
    /// pass.
    pub(super) fn feature_walkable(&self, hit: &super::QueryHit, min_up: Real) -> bool {
        let side = [hit.normal.0, hit.normal.1, hit.normal.2].map(f64::from);
        let min_up = f64::from(min_up);
        let faces_up = |[a, b, c]: [[f64; 3]; 3]| {
            let n = cross(sub(b, a), sub(c, a));
            let up = if dot(n, side) < 0.0 { -n[1] } else { n[1] };
            up >= min_up * dot(n, n).sqrt()
        };
        // A millimetre (or the contact point's rounding) around the contact.
        let target = hit.target_point;
        let reach = |origin: V| {
            let magnitude = target
                .abs()
                .max_component()
                .max(origin.abs().max_component());
            (1e-3 * f64::from(self.scene.length_unit))
                .max(f64::from(magnitude) * 16.0 * f64::from(Real::EPSILON))
        };
        let target = [target.0, target.1, target.2].map(f64::from);
        if let Some((body, mesh, triangle)) = self.mesh_hit(hit) {
            let data = mesh.prepared.data();
            let corners = |t: u32| data.triangles[t as usize].map(|v| data.vertices[v as usize]);
            if faces_up(corners(triangle)) {
                return true;
            }
            // The faces meeting at the contact: those of the triangle's vertices' fans.
            let point = local(target, body.position);
            let reach = reach(body.position);
            return data.triangles[triangle as usize].iter().any(|&v| {
                mesh.topology.around(v).iter().any(|&t| {
                    t != triangle
                        && faces_up(corners(t))
                        && distance_squared(point, corners(t)) <= reach * reach
                })
            });
        }
        if let Some((field, triangle)) = self.terrain_hit(hit) {
            let Some(corners) = field.triangle_vertices(triangle) else {
                return true;
            };
            if faces_up(corners) {
                return true;
            }
            // The faces meeting at the contact: the terrain's triangles around it.
            let reach = reach(V::ZERO);
            let (min, max) = (
                [target[0] - reach, target[2] - reach],
                [target[0] + reach, target[2] + reach],
            );
            let mut walkable = false;
            let mut work = HeightfieldWork3::default();
            field.visit_triangles_counted(min, max, &mut work, |t, corners, _| {
                walkable |= t != triangle
                    && faces_up(corners)
                    && distance_squared(target, corners) <= reach * reach;
            });
            count_terrain(work);
            return walkable;
        }
        true
    }
}

impl World {
    /// The mesh body, its geometry and the triangle a query hit touched, for a mesh hit.
    fn mesh_hit(&self, hit: &super::QueryHit) -> Option<(&Body, &TriangleMesh, u32)> {
        let Some(super::RayFeature::TriangleMeshTriangle(triangle)) = hit.feature else {
            return None;
        };
        let body = &self.bodies[self.index(hit.body).ok()?];
        let Shape::TriangleMesh { mesh, .. } = body.shape else {
            return None;
        };
        let mesh = self.triangle_meshes[mesh.0 as usize].as_ref()?;
        Some((body, mesh, triangle))
    }

    /// The terrain's prepared geometry and the triangle a query hit touched, for a terrain hit.
    fn terrain_hit(&self, hit: &super::QueryHit) -> Option<(&PreparedHeightfield3, u32)> {
        let Some(super::RayFeature::HeightfieldTriangle(triangle)) = hit.feature else {
            return None;
        };
        let Shape::Heightfield { terrain, .. } = self.bodies[self.index(hit.body).ok()?].shape
        else {
            return None;
        };
        Some((self.terrain(terrain), triangle))
    }

    /// A terrain reports one contact per cast, the triangle met first, so a face too steep to
    /// stand on can hide the walkable face beside it that a character rests on (mmorpg#1580):
    /// on the edge where a steep face meets a walkable one, the slide stops on the walkable
    /// face's contact while a straight-down cast meets the steep face a hair earlier. For such a
    /// `hit` of `cast`, this is the contact of the capsule's nearer end with the walkable
    /// triangles of the same terrain within the cast's reach, as the slide judges a contact:
    /// the closest point on a triangle facing up by at least `min_up`, whose contact normal
    /// does too. The nearest straight down (contact separation over its normal's rise) wins,
    /// ties to the lower triangle id; it is returned as a hit of the cast whose target point is
    /// that closest point at the cast's start, at no greater fraction than `hit`'s (a snap to it
    /// stops at the steep face). `None` when there is none, or when `cast` is not
    /// a capsule cast straight down. It reads only the pose and the terrain, so a move and a
    /// consumer's own cast from the same pose agree.
    pub(super) fn terrain_support(
        &self,
        hit: &super::QueryHit,
        cast: super::ShapeCast,
        min_up: Real,
    ) -> Option<super::QueryHit> {
        let (field, _) = self.terrain_hit(hit)?;
        let Shape::Capsule {
            half_segment,
            radius,
        } = cast.pose.shape
        else {
            return None;
        };
        let reach = -cast.displacement.1;
        if cast.displacement.0 != 0.0 || cast.displacement.2 != 0.0 || reach <= 0.0 {
            return None;
        }
        let f = |v: V| [v.0, v.1, v.2].map(f64::from);
        let axis = cast.pose.orientation.rotate(V::Y) * half_segment;
        let ends = [f(cast.pose.position - axis), f(cast.pose.position + axis)];
        let (radius, reach, min_up) = (f64::from(radius), f64::from(reach), f64::from(min_up));
        // A contact within reach lies at most the radius plus the reach sideways of an end.
        let span = radius + reach;
        let min = [
            ends[0][0].min(ends[1][0]) - span,
            ends[0][2].min(ends[1][2]) - span,
        ];
        let max = [
            ends[0][0].max(ends[1][0]) + span,
            ends[0][2].max(ends[1][2]) + span,
        ];
        // Drop straight down to the contact, triangle, contact normal, point, separation.
        type Contact = (f64, u32, [f64; 3], [f64; 3], f64);
        let mut best: Option<Contact> = None;
        let mut work = HeightfieldWork3::default();
        field.visit_triangles_counted(min, max, &mut work, |id, triangle, n| {
            if n[1] < min_up {
                return;
            }
            for end in ends {
                // An end at or below the face's plane does not rest on it.
                if dot(sub(end, triangle[0]), n) <= 0.0 {
                    continue;
                }
                let point = closest_point(end, triangle);
                let toward = sub(end, point);
                let distance = dot(toward, toward).sqrt();
                // An end on the face has no contact normal (and lies below no plane above).
                if distance <= 0.0 {
                    continue;
                }
                let normal = toward.map(|x| x / distance);
                if normal[1] < min_up {
                    continue;
                }
                let separation = distance - radius;
                let drop = separation.max(0.0) / normal[1];
                if drop <= reach && best.is_none_or(|(d, i, ..)| (drop, id) < (d, i)) {
                    best = Some((drop, id, normal, point, separation));
                }
            }
        });
        count_terrain(work);
        let (drop, triangle, normal, point, separation) = best?;
        let narrow = |p: [f64; 3]| {
            V(
                primitive::nearest(p[0]),
                primitive::nearest(p[1]),
                primitive::nearest(p[2]),
            )
        };
        let normal = narrow(normal);
        // Never farther straight down than the steep face the cast met first: snapping to the
        // support must not sink the capsule into that face.
        let fraction = primitive::round_down(drop / reach).clamp(0.0, hit.fraction);
        let starts_overlapping = separation < 0.0;
        let separation = if starts_overlapping {
            primitive::round_down(separation)
        } else {
            0.0
        };
        let target_point = narrow(point);
        Some(super::QueryHit {
            body: hit.body,
            child: None,
            feature: Some(super::RayFeature::HeightfieldTriangle(triangle)),
            fraction,
            distance: cast.displacement.length() * fraction,
            normal,
            query_point: target_point + normal * separation,
            target_point,
            separation,
            starts_overlapping,
            support_velocity: V::ZERO,
            sensor: hit.sensor,
        })
    }

    /// The unit normal of the mesh or terrain triangle a query hit touched, on the contact's
    /// side.
    pub(super) fn face_normal(&self, hit: &super::QueryHit) -> Option<V> {
        let [a, b, c] = if let Some((_, mesh, triangle)) = self.mesh_hit(hit) {
            let data = mesh.prepared.data();
            data.triangles[triangle as usize].map(|v| data.vertices[v as usize])
        } else {
            let (field, triangle) = self.terrain_hit(hit)?;
            field.triangle_vertices(triangle)?
        };
        let n = cross(sub(b, a), sub(c, a));
        let side = [hit.normal.0, hit.normal.1, hit.normal.2].map(f64::from);
        let sign = if dot(n, side) < 0.0 { -1.0 } else { 1.0 } / dot(n, n).sqrt();
        Some(V(
            primitive::nearest(n[0] * sign),
            primitive::nearest(n[1] * sign),
            primitive::nearest(n[2] * sign),
        ))
    }
}
