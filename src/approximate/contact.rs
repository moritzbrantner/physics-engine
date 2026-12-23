use super::{Body, Quaternion, Real, Shape, Vector as V, geometry::GeometryStats, primitive};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Point {
    pub ra: V,
    pub rb: V,
    pub separation: Real,
}
/// A generated manifold already has at most four points. Keep that bounded result inline,
/// so copying a cache hit into solver scratch never allocates another point vector.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Points {
    values: [Point; 4],
    len: usize,
}
impl Points {
    pub(super) fn selected(input: &[Point]) -> Self {
        let mut out = Self {
            values: [Point::default(); 4],
            len: input.len().min(4),
        };
        for i in 0..out.len {
            out.values[i] = input[if input.len() > 4 {
                i * input.len() / 4
            } else {
                i
            }];
        }
        out
    }
    pub(super) fn one(p: Point) -> Self {
        Self::selected(&[p])
    }
    fn with_speculative(input: &[Point], admission_margin: Real) -> Self {
        // No reduction is needed when every candidate fits. Keep geometric traversal order.
        if input.len() <= 4 {
            return Self::selected(input);
        }
        let admitted = input
            .iter()
            .filter(|p| p.separation <= admission_margin)
            .count();
        let mut out = Self {
            values: [Point::default(); 4],
            len: admitted.min(4),
        };
        // Preserve the ordinary manifold's selection and order before adding future corners.
        for slot in 0..out.len {
            let ordinal = if admitted > 4 {
                slot * admitted / 4
            } else {
                slot
            };
            if let Some(point) = input
                .iter()
                .filter(|p| p.separation <= admission_margin)
                .nth(ordinal)
            {
                out.values[slot] = *point;
            }
        }
        let separated = input.len() - admitted;
        let extra = (4 - out.len).min(separated);
        for slot in 0..extra {
            let ordinal = slot * separated / extra;
            if let Some(point) = input
                .iter()
                .filter(|p| p.separation > admission_margin)
                .nth(ordinal)
            {
                out.values[out.len] = *point;
                out.len += 1;
            }
        }
        out
    }
    pub fn len(&self) -> usize {
        self.len
    }
}
impl IntoIterator for Points {
    type Item = Point;
    type IntoIter = std::iter::Take<std::array::IntoIter<Point, 4>>;
    fn into_iter(self) -> Self::IntoIter {
        self.values.into_iter().take(self.len)
    }
}
impl<'a> IntoIterator for &'a Points {
    type Item = &'a Point;
    type IntoIter = std::slice::Iter<'a, Point>;
    fn into_iter(self) -> Self::IntoIter {
        self.values[..self.len].iter()
    }
}
impl<'a> IntoIterator for &'a mut Points {
    type Item = &'a mut Point;
    type IntoIter = std::slice::IterMut<'a, Point>;
    fn into_iter(self) -> Self::IntoIter {
        self.values[..self.len].iter_mut()
    }
}

#[derive(Clone, Debug, PartialEq)]
pub(super) struct Manifold {
    pub normal: V,
    pub points: Points,
    pub swept: bool,
    /// First translation-only time of contact in [0, 1] of this substep.
    pub time: Real,
    /// The compound child indices (sides a, b) the manifold touches; [`NO_CHILD`] for a
    /// primitive side.
    pub children: [u32; 2],
}
/// A manifold side that is not a compound child.
pub(super) const NO_CHILD: u32 = u32::MAX;
pub(super) const NO_CHILDREN: [u32; 2] = [NO_CHILD; 2];

pub(super) fn bounds(b: &Body) -> (V, V) {
    let e = match b.shape {
        Shape::Heightfield { half_extents, .. }
        | Shape::ConvexHull { half_extents, .. }
        | Shape::TriangleMesh { half_extents, .. } => half_extents,
        // Halfspaces are tested outside the bounds structures.
        Shape::HalfSpace => return (b.position, b.position),
        // A compound's bounding sphere about its centre of mass holds every child.
        Shape::Compound(c) => V(c.radius(), c.radius(), c.radius()),
        // A box's extents are |R| h, a few roundings off the exact value at most: well inside
        // the padding below, without widening every awake box each substep (#426).
        Shape::Box(h) if b.orientation != Quaternion::IDENTITY => {
            let [x, y, z] = b.orientation.axes();
            x.abs() * h.0 + y.abs() * h.1 + z.abs() * h.2
        }
        _ => primitive::bounds_extents(b),
    };
    // Bounds admission must not depend on contact_slop covering arithmetic error.
    // Quaternion rotations, weighted extents and translation can differ by several ULPs.
    // Match the ray-pruning error budget using pose/extent magnitude; this only widens
    // candidate bounds and never changes narrow-phase geometry or physical correction.
    let rounding =
        64.0 * Real::EPSILON * (1.0 + b.position.abs().max_component() + e.max_component());
    let pad = V(rounding, rounding, rounding);
    (b.position - e - pad, b.position + e + pad)
}
fn radius(b: &Body, n: V) -> Real {
    match b.shape {
        Shape::Sphere(r) => r,
        Shape::Capsule {
            half_segment,
            radius,
        } => n.dot(b.orientation.rotate(V::Y)).abs() * half_segment + radius,
        Shape::Box(h) | Shape::Wedge(h) => {
            let a = b.orientation.axes();
            n.dot(a[0]).abs() * h.0 + n.dot(a[1]).abs() * h.1 + n.dot(a[2]).abs() * h.2
        }
        // Terrain never enters rigid contact pairs; compounds enter as their children.
        Shape::Heightfield { .. }
        | Shape::ConvexHull { .. }
        | Shape::TriangleMesh { .. }
        | Shape::Compound(_)
        | Shape::HalfSpace => 0.0,
    }
}
fn axes(a: &Body, b: &Body) -> Vec<(V, usize)> {
    let aa = a.orientation.axes();
    let bb = b.orientation.axes();
    let mut out = Vec::with_capacity(15);
    for (i, n) in aa.into_iter().chain(bb).enumerate() {
        out.push((n, i));
    }
    for u in aa {
        for v in bb {
            let n = u.cross(v);
            if n.dot(n) > 1e-12 {
                out.push((n.unit(), 6));
            }
        }
    }
    out
}
/// Polygon buffers belong to the geometry cache, but never carry geometric authority:
/// every fresh manifold starts with freshly calculated incident vertices.
#[derive(Clone, Debug, Default)]
pub(super) struct ClipScratch {
    polygon: Vec<V>,
    clipped: Vec<V>,
    points: Vec<Point>,
}
impl ClipScratch {
    pub fn retained_bytes(&self) -> usize {
        (self.polygon.capacity() + self.clipped.capacity()) * std::mem::size_of::<V>()
            + self.points.capacity() * std::mem::size_of::<Point>()
    }
}
fn clip_into(input: &[V], n: V, limit: Real, out: &mut Vec<V>) {
    out.clear();
    if input.is_empty() {
        return;
    }
    let mut a = *input.last().unwrap();
    let mut da = a.dot(n) - limit;
    for &b in input {
        let db = b.dot(n) - limit;
        if (da <= 0.0) != (db <= 0.0) {
            out.push(a + (b - a) * (da / (da - db)));
        }
        if db <= 0.0 {
            out.push(b);
        }
        a = b;
        da = db;
    }
}

/// Contact policy selects the center of tied box features, preserving the lever arm.
/// The shared kernel may choose any extreme point for a geometric support query.
fn box_contact_support(b: &Body, n: V, work: &mut GeometryStats) -> V {
    let Shape::Box(half) = b.shape else {
        unreachable!()
    };
    work.support_evaluations += 1;
    let mut point = b.position;
    for (index, axis) in b.orientation.axes().into_iter().enumerate() {
        let dot = n.dot(axis);
        if dot.abs() > 1e-12 {
            point += axis * (half.at(index) * dot.signum());
        }
    }
    point
}
/// Shape/orientation-dependent support projections. Centers are deliberately not cached here.
#[derive(Clone, Debug, Default)]
pub(super) struct BoxProjections {
    axes: Vec<(V, usize, Real, Real)>,
}
impl BoxProjections {
    pub fn refresh(&mut self, a: &Body, b: &Body, aa: [V; 3], bb: [V; 3]) {
        self.axes.clear();
        let Shape::Box(ha) = a.shape else {
            unreachable!()
        };
        let Shape::Box(hb) = b.shape else {
            unreachable!()
        };
        let project = |n: V, axes: [V; 3], h: V| {
            // Same products, additions and ordering as radius(), not a regrouped expression.
            n.dot(axes[0]).abs() * h.0 + n.dot(axes[1]).abs() * h.1 + n.dot(axes[2]).abs() * h.2
        };
        for (feature, n) in aa.into_iter().chain(bb).enumerate() {
            self.axes
                .push((n, feature, project(n, aa, ha), project(n, bb, hb)));
        }
        for u in aa {
            for v in bb {
                let n = u.cross(v);
                if n.dot(n) > 1e-12 {
                    let n = n.unit();
                    self.axes
                        .push((n, 6, project(n, aa, ha), project(n, bb, hb)));
                }
            }
        }
    }
    pub fn retained_bytes(&self) -> usize {
        self.axes.capacity() * std::mem::size_of::<(V, usize, Real, Real)>()
    }
}

fn select_axis(
    a: &Body,
    b: &Body,
    margin: Real,
    axes: impl IntoIterator<Item = (V, usize, Real, Real)>,
    work: &mut GeometryStats,
) -> Option<(Real, V, usize)> {
    work.sat_queries += 1;
    let d = b.position - a.position;
    let mut best = (-Real::INFINITY, V::X, 0);
    for (axis, feature, ar, br) in axes {
        work.sat_axes_tested += 1;
        let projected = d.dot(axis);
        let sep = projected.abs() - ar - br;
        if sep > margin {
            return None;
        }
        // Prefer face normals at near ties; preserve the original feature order and thresholds.
        if sep
            > best.0
                + if feature >= 6 {
                    margin * 2.0 + 0.01
                } else {
                    1e-7
                }
        {
            best = (
                sep,
                axis * if projected < 0.0 { -1.0 } else { 1.0 },
                feature,
            );
        }
    }
    Some(best)
}

fn box_manifold(a: &Body, b: &Body, margin: Real, work: &mut GeometryStats) -> Option<Manifold> {
    let best = select_axis(
        a,
        b,
        margin,
        axes(a, b)
            .into_iter()
            .map(|(n, feature)| (n, feature, radius(a, n), radius(b, n))),
        work,
    )?;
    box_points(
        a,
        b,
        ContactMargins {
            admission: margin,
            points: margin,
        },
        best,
        [a.orientation.axes(), b.orientation.axes()],
        work,
        &mut ClipScratch::default(),
    )
}

/// Lazy SAT projections with a small explicit cursor rather than nested iterator state.
/// Axis/feature order and each dot-product expression match the uncached reference.
struct FrameProjections {
    frames: [[V; 3]; 2],
    halves: [V; 2],
    next_axis: usize,
}
impl Iterator for FrameProjections {
    type Item = (V, usize, Real, Real);

    #[inline]
    fn next(&mut self) -> Option<Self::Item> {
        while self.next_axis < 15 {
            let index = self.next_axis;
            self.next_axis += 1;
            let (n, feature) = if index < 6 {
                (self.frames[index / 3][index % 3], index)
            } else {
                let edge = index - 6;
                let n = self.frames[0][edge / 3].cross(self.frames[1][edge % 3]);
                if n.dot(n) <= 1e-12 {
                    continue;
                }
                (n.unit(), 6)
            };
            let project = |axes: [V; 3], h: V| {
                n.dot(axes[0]).abs() * h.0 + n.dot(axes[1]).abs() * h.1 + n.dot(axes[2]).abs() * h.2
            };
            return Some((
                n,
                feature,
                project(self.frames[0], self.halves[0]),
                project(self.frames[1], self.halves[1]),
            ));
        }
        None
    }
}
fn frame_projection_axes(a: &Body, b: &Body, frames: [[V; 3]; 2]) -> FrameProjections {
    let (Shape::Box(ha), Shape::Box(hb)) = (a.shape, b.shape) else {
        unreachable!()
    };
    FrameProjections {
        frames,
        halves: [ha, hb],
        next_axis: 0,
    }
}

/// Reuses frames within one read-only pass, without retaining a rotating pair's contact result.
pub(super) fn box_current_with_frames(
    a: &Body,
    b: &Body,
    margin: Real,
    frames: [[V; 3]; 2],
    work: &mut GeometryStats,
    scratch: &mut ClipScratch,
) -> Option<Manifold> {
    box_with_point_margin([a, b], margin, margin, frames, work, scratch)
}

/// Extend an admitted fixed-box manifold to corners reachable during this interval.
/// The SAT admission margin and normal selection remain unchanged.
pub(super) fn fixed_box_interval(a: &Body, b: &Body) -> bool {
    matches!((a.shape, b.shape), (Shape::Box(_), Shape::Box(_)))
        && (a.mass == 0.0 || b.mass == 0.0)
        && [(a, b), (b, a)].into_iter().any(|(moving, fixed)| {
            fixed.mass == 0.0
                && moving.movable()
                && !moving.sleeping
                && !moving.rotation_locked
                && moving.angular_velocity != V::ZERO
        })
}
pub(super) fn box_current_interval_with_frames(
    bodies: [&Body; 2],
    h: Real,
    margin: Real,
    frames: [[V; 3]; 2],
    work: &mut GeometryStats,
    scratch: &mut ClipScratch,
) -> Option<Manifold> {
    let [a, b] = bodies;
    // Translation plus radius * angular travel bounds how far any corner can move.
    let reach = (b.velocity - a.velocity).length() * h
        + (a.angular_velocity.length() * a.shape.radius()
            + b.angular_velocity.length() * b.shape.radius())
            * h;
    box_with_point_margin([a, b], margin, margin + reach, frames, work, scratch)
}
fn box_with_point_margin(
    bodies: [&Body; 2],
    admission_margin: Real,
    point_margin: Real,
    frames: [[V; 3]; 2],
    work: &mut GeometryStats,
    scratch: &mut ClipScratch,
) -> Option<Manifold> {
    let [a, b] = bodies;
    work.specialized_pair_dispatches[primitive::PrimitivePair::BoxBox.index()] += 1;
    let projected_axes = frame_projection_axes(a, b, frames);
    let manifold = select_axis(a, b, admission_margin, projected_axes, work).and_then(|best| {
        box_points(
            a,
            b,
            ContactMargins {
                admission: admission_margin,
                points: point_margin,
            },
            best,
            frames,
            work,
            scratch,
        )
    });
    work.manifold_candidates += u64::from(manifold.is_some());
    manifold
}

pub(super) fn current_interval_counted(
    a: &Body,
    b: &Body,
    h: Real,
    margin: Real,
    work: &mut GeometryStats,
) -> Option<Manifold> {
    if !fixed_box_interval(a, b) {
        return current_counted(a, b, margin, work);
    }
    work.current_queries += 1;
    work.manifold_refreshes += 1;
    box_current_interval_with_frames(
        [a, b],
        h,
        margin,
        [a.orientation.axes(), b.orientation.axes()],
        work,
        &mut ClipScratch::default(),
    )
}

pub(super) fn box_prepared(
    a: &Body,
    b: &Body,
    margin: Real,
    projections: &BoxProjections,
    frames: [[V; 3]; 2],
    work: &mut GeometryStats,
    scratch: &mut ClipScratch,
) -> Option<Manifold> {
    work.specialized_pair_dispatches[primitive::PrimitivePair::BoxBox.index()] += 1;
    let manifold =
        select_axis(a, b, margin, projections.axes.iter().copied(), work).and_then(|best| {
            box_points(
                a,
                b,
                ContactMargins {
                    admission: margin,
                    points: margin,
                },
                best,
                frames,
                work,
                scratch,
            )
        });
    work.manifold_candidates += u64::from(manifold.is_some());
    manifold
}

struct ContactMargins {
    admission: Real,
    points: Real,
}
fn box_points(
    a: &Body,
    b: &Body,
    margins: ContactMargins,
    best: (Real, V, usize),
    frames: [[V; 3]; 2],
    work: &mut GeometryStats,
    scratch: &mut ClipScratch,
) -> Option<Manifold> {
    let (separation, n, feature) = best;
    scratch.points.clear();
    let points = &mut scratch.points;
    if feature < 6 {
        let swap = feature >= 3;
        let (reference, incident, rn, face) = if swap {
            (b, a, -n, feature - 3)
        } else {
            (a, b, n, feature)
        };
        let Shape::Box(rh) = reference.shape else {
            unreachable!()
        };
        let Shape::Box(ih) = incident.shape else {
            unreachable!()
        };
        let [ra, ia] = if swap { [frames[1], frames[0]] } else { frames };
        let ref_center = reference.position + rn * rh.at(face);
        let inc_face = (0..3)
            .max_by(|&i, &j| rn.dot(ia[i]).abs().total_cmp(&rn.dot(ia[j]).abs()))
            .unwrap();
        let ic =
            incident.position - ia[inc_face] * (ih.at(inc_face) * rn.dot(ia[inc_face]).signum());
        let u = (inc_face + 1) % 3;
        let v = (inc_face + 2) % 3;
        scratch.polygon.clear();
        scratch.polygon.extend([
            ic + ia[u] * ih.at(u) + ia[v] * ih.at(v),
            ic - ia[u] * ih.at(u) + ia[v] * ih.at(v),
            ic - ia[u] * ih.at(u) - ia[v] * ih.at(v),
            ic + ia[u] * ih.at(u) - ia[v] * ih.at(v),
        ]);
        for (i, basis) in ra.iter().enumerate() {
            if i != face {
                for sign in [-1.0, 1.0] {
                    let axis = *basis * sign;
                    work.clip_passes += 1;
                    clip_into(
                        &scratch.polygon,
                        axis,
                        reference.position.dot(axis) + rh.at(i),
                        &mut scratch.clipped,
                    );
                    std::mem::swap(&mut scratch.polygon, &mut scratch.clipped);
                }
            }
        }
        for &p in &scratch.polygon {
            let sep = (p - ref_center).dot(rn);
            if sep <= margins.points {
                let projected = p - rn * sep;
                let (pa, pb) = if swap { (p, projected) } else { (projected, p) };
                points.push(Point {
                    ra: pa - a.position,
                    rb: pb - b.position,
                    separation: sep,
                });
            }
        }
    }
    if !points.iter().any(|p| p.separation <= margins.admission) {
        let a_support = box_contact_support(a, n, work);
        let b_support = box_contact_support(b, -n, work);
        let p = (a_support + b_support) * 0.5;
        points.push(Point {
            ra: p - a.position,
            rb: p - b.position,
            separation,
        });
    }
    Some(Manifold {
        normal: n,
        points: if margins.points > margins.admission {
            Points::with_speculative(points, margins.admission)
        } else {
            Points::selected(points)
        },
        swept: false,
        time: 0.0,
        children: NO_CHILDREN,
    })
}
fn sphere_box(s: &Body, b: &Body, r: Real, margin: Real) -> Option<Manifold> {
    let Shape::Box(h) = b.shape else {
        unreachable!()
    };
    let local = b.orientation.inverse_rotate(s.position - b.position);
    let closest = V(
        local.0.clamp(-h.0, h.0),
        local.1.clamp(-h.1, h.1),
        local.2.clamp(-h.2, h.2),
    );
    let delta = closest - local;
    let distance = delta.length();
    let (n, separation, p) = if distance > 1e-10 {
        (
            b.orientation.rotate(delta / distance),
            distance - r,
            b.position + b.orientation.rotate(closest),
        )
    } else {
        let axis = (0..3)
            .min_by(|&i, &j| {
                (h.at(i) - local.at(i).abs()).total_cmp(&(h.at(j) - local.at(j).abs()))
            })
            .unwrap();
        let basis = [V::X, V::Y, V::Z][axis] * if local.at(axis) < 0.0 { -1.0 } else { 1.0 };
        let depth = h.at(axis) - local.at(axis).abs();
        let out = b.orientation.rotate(basis);
        (-out, -depth - r, s.position + out * depth)
    };
    if separation > margin {
        return None;
    }
    Some(Manifold {
        normal: n,
        points: Points::one(Point {
            ra: n * r,
            rb: p - b.position,
            separation,
        }),
        swept: false,
        time: 0.0,
        children: NO_CHILDREN,
    })
}

fn sphere_sphere(a: &Body, b: &Body, ra: Real, rb: Real, margin: Real) -> Option<Manifold> {
    let d = b.position - a.position;
    let l = d.length();
    let separation = l - ra - rb;
    if separation > margin {
        return None;
    }
    let n = if l > 1e-10 { d / l } else { V::X };
    Some(Manifold {
        normal: n,
        points: Points::one(Point {
            ra: n * ra,
            rb: -n * rb,
            separation,
        }),
        swept: false,
        time: 0.0,
        children: NO_CHILDREN,
    })
}

/// Whether `body`'s bounding sphere (`radius`) is farther than `margin` above `plane` (unit normal `n`), so
/// [`halfspace`] has no point to give. The pad covers the rounding of both computations, as in
/// [`bounds`]: a point the contact would keep is never dropped.
pub(super) fn clear_of_plane(plane: &Body, n: V, body: &Body, radius: Real, margin: Real) -> bool {
    let offset = body.position - plane.position;
    let size = 1.0 + offset.abs().max_component() + body.position.abs().max_component() + radius;
    offset.dot(n) - radius > margin + 64.0 * Real::EPSILON * size
}

/// Rigid contact of a primitive with a static halfspace, one of `a` and `b` (pair order).
/// The plane's outward normal is its local +Y. Support points of the primitive within
/// `margin` of the plane become contact points, at most the four deepest (ties by vertex
/// order); speculative points (positive separation) let the solver close up to the surface.
pub(super) fn halfspace(a: &Body, b: &Body, margin: Real, horizon: Real) -> Option<Manifold> {
    let flipped = !matches!(a.shape, Shape::HalfSpace);
    let (plane, body) = if flipped { (b, a) } else { (a, b) };
    debug_assert!(plane.shape == Shape::HalfSpace && !body.shape.query_only());
    let n = plane.orientation.rotate(V::Y);
    let mut support = [(V::ZERO, 0.0); 8];
    let count = match body.shape {
        Shape::Sphere(r) => {
            support[0] = (body.position, r);
            1
        }
        Shape::Capsule {
            half_segment,
            radius,
        } => {
            let axis = body.orientation.rotate(V::Y) * half_segment;
            support[0] = (body.position - axis, radius);
            support[1] = (body.position + axis, radius);
            2
        }
        Shape::Box(h) => {
            // An identity rotation returns every corner exactly: its components are nonzero, so
            // the rotation's zero terms cannot change them (#375: upright crates).
            let identity =
                body.orientation.0 == 0.0 && body.orientation.1 == 0.0 && body.orientation.2 == 0.0;
            // The scaled world axes, rotated once: every corner is a signed sum of them (#426).
            let [x, y, z] = if identity {
                [V(h.0, 0.0, 0.0), V(0.0, h.1, 0.0), V(0.0, 0.0, h.2)]
            } else {
                let [x, y, z] = body.orientation.axes();
                [x * h.0, y * h.1, z * h.2]
            };
            for (k, slot) in support.iter_mut().enumerate() {
                let pick = |bit: usize, e: V| if k & bit == 0 { -e } else { e };
                let offset = pick(1, x) + pick(2, y) + pick(4, z);
                *slot = (body.position + offset, 0.0);
            }
            8
        }
        // Right prism: the full bottom face plus the top edge over -X.
        Shape::Wedge(h) => {
            let local = [
                V(-h.0, -h.1, -h.2),
                V(h.0, -h.1, -h.2),
                V(-h.0, -h.1, h.2),
                V(h.0, -h.1, h.2),
                V(-h.0, h.1, -h.2),
                V(-h.0, h.1, h.2),
            ];
            for (slot, local) in support.iter_mut().zip(local) {
                *slot = (body.position + body.orientation.rotate(local), 0.0);
            }
            6
        }
        Shape::Heightfield { .. }
        | Shape::ConvexHull { .. }
        | Shape::TriangleMesh { .. }
        | Shape::Compound(_)
        | Shape::HalfSpace => {
            unreachable!("terrain is query-only; compounds take halfspace contacts per child")
        }
    };
    let mut points = [(0.0, Point::default()); 8];
    let mut len = 0;
    for &(centre, radius) in &support[..count] {
        let separation = (centre - plane.position).dot(n) - radius;
        if separation > margin {
            continue;
        }
        let on_body = centre - n * radius;
        let rb = on_body - body.position;
        points[len] = (
            predicted(body, rb, n, separation, horizon),
            Point {
                ra: on_body - n * separation - plane.position,
                rb,
                separation,
            },
        );
        len += 1;
    }
    if len == 0 {
        return None;
    }
    let deepest = deepest_four(&mut points[..len]);
    let manifold = Manifold {
        normal: n,
        points: Points::selected(&deepest[..len.min(4)]),
        swept: false,
        time: 0.0,
        children: NO_CHILDREN,
    };
    Some(if flipped {
        flip_manifold(manifold)
    } else {
        manifold
    })
}

/// The lower of a point's separation now and after `horizon` seconds of the body's current
/// motion along `n` (toward the plane): a tumbling body's corner about to swing into the
/// plane ranks with the corners already touching it.
fn predicted(body: &Body, r: V, n: V, separation: Real, horizon: Real) -> Real {
    let approach = (body.velocity + body.angular_velocity.cross(r)).dot(n) * horizon;
    separation + approach.min(0.0)
}

/// The four lowest-ranked points, ties in input order (stable insertion sort of few points).
fn deepest_four(points: &mut [(Real, Point)]) -> [Point; 4] {
    for x in 1..points.len() {
        let mut y = x;
        while y > 0 && points[y - 1].0.total_cmp(&points[y].0).is_gt() {
            points.swap(y - 1, y);
            y -= 1;
        }
    }
    let mut deepest = [Point::default(); 4];
    for (out, (_, point)) in deepest.iter_mut().zip(points.iter()) {
        *out = *point;
    }
    deepest
}

/// Rigid contacts of a box with heightfield terrain, one of `a` and `b` (pair order): one
/// manifold per triangle under the box, as Rapier's per-triangle manifolds. The triangle's
/// upward normal is the contact normal; the box face most opposed to it is clipped to the
/// triangle's prism, so a ridge or a peak under a face gives points where it meets the face.
/// Points within `margin` of the triangle's plane are kept (speculative when positive).
pub(super) fn heightfield_box(
    a: &Body,
    b: &Body,
    terrain: &geometry_kernels::heightfield::PreparedHeightfield3,
    margin: Real,
    horizon: Real,
    mut emit: impl FnMut(Manifold),
) {
    let flipped = !matches!(a.shape, Shape::Heightfield { .. });
    let (field, body) = if flipped { (b, a) } else { (a, b) };
    let Shape::Box(h) = body.shape else {
        unreachable!("heightfield contacts are box-only")
    };
    let axes = body.orientation.axes();
    let reach = h.length() + margin.max(0.0);
    let c = body.position;
    let min = [f64::from(c.0 - reach), f64::from(c.2 - reach)];
    let max = [f64::from(c.0 + reach), f64::from(c.2 + reach)];
    let narrow = |p: [f64; 3]| {
        V(
            primitive::nearest(p[0]),
            primitive::nearest(p[1]),
            primitive::nearest(p[2]),
        )
    };
    terrain.visit_triangles(min, max, |_, triangle, normal| {
        let v = triangle.map(narrow);
        let n = narrow(normal);
        // The box's lowest point along the normal: nothing within reach of this plane.
        let extent =
            n.dot(axes[0]).abs() * h.0 + n.dot(axes[1]).abs() * h.1 + n.dot(axes[2]).abs() * h.2;
        if n.dot(c - v[0]) - extent > margin {
            return;
        }
        // Incident face: the box face most opposed to the normal.
        let k = (0..3)
            .max_by(|&i, &j| n.dot(axes[i]).abs().total_cmp(&n.dot(axes[j]).abs()))
            .unwrap();
        let face = c - axes[k] * (h.at(k) * n.dot(axes[k]).signum());
        let (u, w) = (
            axes[(k + 1) % 3] * h.at((k + 1) % 3),
            axes[(k + 2) % 3] * h.at((k + 2) % 3),
        );
        let mut polygon = [V::ZERO; 8];
        polygon[..4].copy_from_slice(&[face + u + w, face - u + w, face - u - w, face + u - w]);
        let mut len = 4;
        // Clip to the triangle's prism along its normal: keep the inner side of each edge.
        for e in 0..3 {
            let (p0, p1, p2) = (v[e], v[(e + 1) % 3], v[(e + 2) % 3]);
            let mut inward = n.cross(p1 - p0);
            if inward.dot(p2 - p0) < 0.0 {
                inward = -inward;
            }
            let limit = inward.dot(p0);
            let mut clipped = [V::ZERO; 8];
            let mut count = 0;
            let mut prev = polygon[len - 1];
            let mut dp = inward.dot(prev) - limit;
            for &next in &polygon[..len] {
                let dn = inward.dot(next) - limit;
                if (dp >= 0.0) != (dn >= 0.0) && count < 8 {
                    clipped[count] = prev + (next - prev) * (dp / (dp - dn));
                    count += 1;
                }
                if dn >= 0.0 && count < 8 {
                    clipped[count] = next;
                    count += 1;
                }
                prev = next;
                dp = dn;
            }
            polygon = clipped;
            len = count;
            if len == 0 {
                return;
            }
        }
        let mut points = [(0.0, Point::default()); 8];
        let mut count = 0;
        for &p in &polygon[..len] {
            let separation = n.dot(p - v[0]);
            if separation <= margin {
                let rb = p - body.position;
                points[count] = (
                    predicted(body, rb, n, separation, horizon),
                    Point {
                        ra: p - n * separation - field.position,
                        rb,
                        separation,
                    },
                );
                count += 1;
            }
        }
        if count == 0 {
            return;
        }
        let deepest = deepest_four(&mut points[..count]);
        let manifold = Manifold {
            normal: n,
            points: Points::selected(&deepest[..count.min(4)]),
            swept: false,
            time: 0.0,
            children: NO_CHILDREN,
        };
        emit(if flipped {
            flip_manifold(manifold)
        } else {
            manifold
        });
    });
}

fn flip_manifold(mut manifold: Manifold) -> Manifold {
    manifold.normal = -manifold.normal;
    for point in &mut manifold.points {
        std::mem::swap(&mut point.ra, &mut point.rb);
    }
    manifold
}

pub(super) fn current(a: &Body, b: &Body, margin: Real) -> Option<Manifold> {
    current_counted(a, b, margin, &mut GeometryStats::default())
}

pub(super) fn current_counted(
    a: &Body,
    b: &Body,
    margin: Real,
    work: &mut GeometryStats,
) -> Option<Manifold> {
    work.current_queries += 1;
    work.manifold_refreshes += 1;

    let (pair, reversed) = primitive::canonical_pair(a.shape, b.shape);
    work.specialized_pair_dispatches[pair.index()] += 1;
    let (left, right) = if reversed { (b, a) } else { (a, b) };

    let manifold = match pair {
        primitive::PrimitivePair::SphereSphere => {
            let Shape::Sphere(ra) = left.shape else {
                unreachable!()
            };
            let Shape::Sphere(rb) = right.shape else {
                unreachable!()
            };
            sphere_sphere(left, right, ra, rb, margin)
        }
        primitive::PrimitivePair::SphereBox => {
            let Shape::Sphere(radius) = left.shape else {
                unreachable!()
            };
            sphere_box(left, right, radius, margin)
        }
        primitive::PrimitivePair::BoxBox => box_manifold(left, right, margin, work),
        _ => primitive::query_canonical(pair, left, right, work).and_then(|contact| {
            if contact.separation > margin {
                return None;
            }
            Some(Manifold {
                normal: contact.normal,
                points: Points::one(Point {
                    ra: contact.point_a - left.position,
                    rb: contact.point_b - right.position,
                    separation: contact.separation,
                }),
                swept: false,
                time: 0.0,
                children: NO_CHILDREN,
            })
        }),
    };
    let manifold = if reversed {
        manifold.map(flip_manifold)
    } else {
        manifold
    };
    work.manifold_candidates += u64::from(manifold.is_some());
    manifold
}

#[cfg(test)]
fn reference_current_counted(
    a: &Body,
    b: &Body,
    margin: Real,
    work: &mut GeometryStats,
) -> Option<Manifold> {
    match (a.shape, b.shape) {
        (Shape::Box(_), Shape::Box(_)) => box_manifold(a, b, margin, work),
        (Shape::Sphere(r), Shape::Box(_)) => sphere_box(a, b, r, margin),
        (Shape::Box(_), Shape::Sphere(r)) => sphere_box(b, a, r, margin).map(flip_manifold),
        (Shape::Sphere(ra), Shape::Sphere(rb)) => sphere_sphere(a, b, ra, rb, margin),
        _ => primitive::reference_query(a, b, work).and_then(|contact| {
            if contact.separation > margin {
                return None;
            }
            Some(Manifold {
                normal: contact.normal,
                points: Points::one(Point {
                    ra: contact.point_a - a.position,
                    rb: contact.point_b - b.position,
                    separation: contact.separation,
                }),
                swept: false,
                time: 0.0,
                children: NO_CHILDREN,
            })
        }),
    }
}

// Earliest ray intersection with the actual rounded box: faces, edge cylinders and corner spheres.
// Unlike an expanded AABB alone, a diagonal near miss does not become a hit.
// Evaluated in f64: over a substep's travel of many radii, the f32 rounding of `p + v * t` and of
// the quadratics' discriminants exceeds the surface tolerance and rejected the real impact.
fn sphere_box_time(s: &Body, b: &Body, r: Real, dt: Real) -> Option<Real> {
    let Shape::Box(h) = b.shape else {
        unreachable!()
    };
    let (p, v) = primitive::relative_motion(s, b, dt);
    let h = [h.0, h.1, h.2].map(f64::from);
    let r = f64::from(r);
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let tolerance = 1e-6 * (1.0 + r);
    let speed = dot(v, v).sqrt();
    let mut best: f64 = 2.0;
    let mut admit = |t: f64| {
        // A start touching within the tolerance is an impact at zero while the sphere closes.
        let touching = t < 0.0 && -t * speed <= tolerance;
        let t = if touching { 0.0 } else { t };
        if (0.0..=1.0).contains(&t) {
            let q: [f64; 3] = std::array::from_fn(|k| p[k] + v[k] * t);
            let out: [f64; 3] = std::array::from_fn(|k| q[k] - q[k].clamp(-h[k], h[k]));
            if (dot(out, out).sqrt() - r).abs() <= tolerance && !(touching && dot(out, v) >= 0.0) {
                best = best.min(t);
            }
        }
    };
    for axis in 0..3 {
        for sign in [-1.0, 1.0] {
            if v[axis].abs() > 1e-14 {
                admit((sign * (h[axis] + r) - p[axis]) / v[axis]);
            }
        }
    }
    for axis in 0..3 {
        let u = (axis + 1) % 3;
        let w = (axis + 2) % 3;
        for su in [-1.0, 1.0] {
            for sw in [-1.0, 1.0] {
                let x = p[u] - su * h[u];
                let y = p[w] - sw * h[w];
                let dx = v[u];
                let dy = v[w];
                for t in roots(
                    dx * dx + dy * dy,
                    2.0 * (x * dx + y * dy),
                    x * x + y * y - r * r,
                )
                .into_iter()
                .flatten()
                {
                    if (p[axis] + t * v[axis]).abs() <= h[axis] + 1e-8 {
                        admit(t);
                    }
                }
            }
        }
    }
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                let d = [p[0] - h[0] * sx, p[1] - h[1] * sy, p[2] - h[2] * sz];
                for t in roots(dot(v, v), 2.0 * dot(d, v), dot(d, d) - r * r)
                    .into_iter()
                    .flatten()
                {
                    admit(t);
                }
            }
        }
    }
    (best <= 1.0).then(|| primitive::toward_zero(best))
}
fn roots(a: f64, b: f64, c: f64) -> [Option<f64>; 2] {
    if a <= 1e-20 {
        return [None, None];
    }
    let d = b * b - 4.0 * a * c;
    if d < 0.0 {
        return [None, None];
    }
    let q = -0.5 * (b + if b < 0.0 { -d.sqrt() } else { d.sqrt() });
    if q.abs() < 1e-20 {
        return [Some(-b / (2.0 * a)), None];
    }
    [Some(q / a), Some(c / q)]
}
/// Translation-only CCD for the current substep. Rotation is integrated between substeps,
/// not analytically swept: this is an explicit approximation, not general rotational CCD.
pub(super) fn swept(
    a: &Body,
    b: &Body,
    dt: Real,
    margin: Real,
    work: &mut GeometryStats,
) -> Result<Option<Manifold>, super::SweepFailure> {
    work.sweep_queries += 1;
    if driven_spin(a, b) {
        return Ok(turning_sweep(a, b, dt, margin, work));
    }
    let (pair, reversed) = primitive::canonical_pair(a.shape, b.shape);
    let (left, right) = if reversed { (b, a) } else { (a, b) };
    let time = match pair {
        primitive::PrimitivePair::SphereBox => {
            let Shape::Sphere(radius) = left.shape else {
                unreachable!()
            };
            sphere_box_time(left, right, radius, dt)
        }
        primitive::PrimitivePair::SphereSphere => {
            // Physical impact time is at surface contact. The caller's margin is
            // admission-only (below), not an early restitution trigger.
            // Shared f64 math handles initial overlaps and relative motion.
            primitive::swept_time(left, right, dt, 0.0, work)?
        }
        primitive::PrimitivePair::BoxBox => box_sweep_time(
            left,
            right,
            dt,
            axes(left, right)
                .into_iter()
                .map(|(axis, feature)| (axis, feature, radius(left, axis), radius(right, axis))),
        ),
        _ => primitive::swept_time(left, right, dt, margin, work)?,
    };
    let Some(time) = time else {
        return Ok(None);
    };
    let admission = impact_margin(a, b, dt, margin);
    Ok(finish_sweep(a, b, dt, time, |aa, bb| {
        current_interval_counted(aa, bb, dt * (1.0 - time), admission, work)
    }))
}

fn box_sweep_time(
    a: &Body,
    b: &Body,
    dt: Real,
    projections: impl IntoIterator<Item = (V, usize, Real, Real)>,
) -> Option<Real> {
    let d = b.position - a.position;
    let v = (b.velocity - a.velocity) * dt;
    let mut enter: Real = 0.0;
    let mut exit: Real = 1.0;
    for (axis, _, ar, br) in projections {
        let r = ar + br;
        let x = d.dot(axis);
        let dx = v.dot(axis);
        if dx.abs() < 1e-14 {
            if x.abs() > r {
                return None;
            }
            continue;
        }
        let t1 = (-r - x) / dx;
        let t2 = (r - x) / dx;
        enter = enter.max(t1.min(t2));
        exit = exit.min(t1.max(t2));
        if enter > exit {
            return None;
        }
    }
    if !(0.0..=1.0).contains(&enter) {
        return None;
    }
    Some(enter)
}

/// Only orientation-derived axes are reused; requested time, trajectory and first hit are fresh.
pub(super) fn box_swept_with_frames(
    a: &Body,
    b: &Body,
    dt: Real,
    margin: Real,
    frames: [[V; 3]; 2],
    work: &mut GeometryStats,
    scratch: &mut ClipScratch,
) -> Option<Manifold> {
    work.sweep_queries += 1;
    let time = box_sweep_time(a, b, dt, frame_projection_axes(a, b, frames))?;
    let admission = impact_margin(a, b, dt, margin);
    finish_sweep(a, b, dt, time, |aa, bb| {
        work.current_queries += 1;
        work.manifold_refreshes += 1;
        if fixed_box_interval(aa, bb) {
            box_current_interval_with_frames(
                [aa, bb],
                dt * (1.0 - time),
                admission,
                frames,
                work,
                scratch,
            )
        } else {
            box_current_with_frames(aa, bb, admission, frames, work, scratch)
        }
    })
}

/// Admission margin for the current query at a swept impact pose.
///
/// With f32 state, the impact time rounds earlier and the advanced poses round to `Real`, so
/// the surfaces can sit a few ulps beyond the sweep's own target. The allowance covers only
/// that rounding ([`super::NARROWING_ULPS`]), scaled by the pose and travel magnitudes.
fn impact_margin(a: &Body, b: &Body, dt: Real, margin: Real) -> Real {
    let scale = a
        .position
        .abs()
        .max_component()
        .max(b.position.abs().max_component())
        + ((b.velocity - a.velocity) * dt).abs().max_component()
        + a.shape.radius()
        + b.shape.radius();
    margin.max(1e-6) + super::NARROWING_ULPS * Real::EPSILON * (1.0 + scale)
}

/// Whether the pair holds an external (kinematic) body that turns a non-spherical shape: its
/// sweep follows that rotation (`turning_sweep`) instead of holding orientations fixed (#520).
pub(super) fn driven_spin(a: &Body, b: &Body) -> bool {
    [a, b]
        .into_iter()
        .any(|x| x.external && spin_reach(x) > 0.0)
}
/// The farthest any point of `b` moves per second through its rotation about its centre.
pub(super) fn spin_reach(b: &Body) -> Real {
    if matches!(b.shape, Shape::Sphere(_) | Shape::HalfSpace) || b.rotation_locked {
        0.0
    } else {
        b.angular_velocity.length() * b.shape.radius()
    }
}
/// `b` after `t` seconds of its velocity and rotation, as the substep integrates them.
fn advanced(b: &Body, t: Real) -> Body {
    let mut x = b.clone();
    x.position += b.velocity * t;
    if spin_reach(b) > 0.0 {
        x.orientation = b.orientation.integrate(b.angular_velocity, t);
    }
    x
}
/// Conservative advancement over `dt` for a pair whose kinematic side turns (#520): no point
/// of either body moves faster than `|v_b - v_a| + spin_reach(a) + spin_reach(b)`, so the
/// pair cannot touch before its current gap closes at that speed. Each round advances both
/// bodies (translation and rotation) by that lower bound until the gap is within the stop
/// distance; a pair whose gap the bound cannot close within `dt` has no impact. The manifold
/// is taken at the impact poses, its separations moved back to the substep start along the
/// contact points' relative velocity, as `finish_sweep` does for translation. The round
/// budget ends early at the last proven-safe time, never later than the impact.
fn turning_sweep(
    a: &Body,
    b: &Body,
    dt: Real,
    margin: Real,
    work: &mut GeometryStats,
) -> Option<Manifold> {
    const ROUNDS: usize = 32;
    let speed = (b.velocity - a.velocity).length() + spin_reach(a) + spin_reach(b);
    let stop = impact_margin(a, b, dt, margin)
        .max(0.01 * a.shape.radius().min(b.shape.radius()).max(1e-3));
    if !(speed > 0.0 && speed.is_finite() && dt > 0.0) {
        return None;
    }
    let mut time: Real = 0.0;
    for round in 0..ROUNDS {
        work.primitive_sweep_iterations += 1;
        let (aa, bb) = (advanced(a, dt * time), advanced(b, dt * time));
        let reach = speed * dt * (1.0 - time);
        let m = current_counted(&aa, &bb, stop + reach, work)?;
        let gap = (&m.points)
            .into_iter()
            .map(|p| p.separation)
            .fold(Real::INFINITY, Real::min);
        if gap <= stop || round + 1 == ROUNDS {
            let mut m = m;
            for p in &mut m.points {
                let relative = (b.velocity + b.angular_velocity.cross(p.rb))
                    - (a.velocity + a.angular_velocity.cross(p.ra));
                p.separation -= relative.dot(m.normal) * dt * time;
            }
            m.swept = true;
            m.time = time;
            return Some(m);
        }
        let next = time + (gap - 0.5 * stop) / (speed * dt);
        if next.is_nan() || next >= 1.0 {
            return None;
        }
        time = next;
    }
    None
}

fn finish_sweep(
    a: &Body,
    b: &Body,
    dt: Real,
    time: Real,
    mut current: impl FnMut(&Body, &Body) -> Option<Manifold>,
) -> Option<Manifold> {
    let mut aa = a.clone();
    let mut bb = b.clone();
    aa.position += a.velocity * (dt * time);
    bb.position += b.velocity * (dt * time);
    let mut m = current(&aa, &bb)?;
    for p in &mut m.points {
        p.separation -= (b.velocity - a.velocity).dot(m.normal) * dt * time;
    }
    m.swept = true;
    m.time = time;
    Some(m)
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod bounds_tests;
