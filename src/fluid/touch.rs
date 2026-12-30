//! How particles meet the world: rays along their motion and planes that hold them out.

use crate::BodyId;
use crate::approximate::{
    Error, QueryFailure, QueryFailureReason, QueryFilter, QueryPose, RayCast, RayHit, Real, Shape,
    Vector, World,
};

/// The surface a particle lies on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Support {
    pub body: BodyId,
    /// Out of the surface, unit.
    pub normal: Vector,
    /// A point of the surface, scene units.
    pub point: Vector,
    /// The body's velocity there.
    pub velocity: Vector,
}

/// A particle that met a surface it did not touch before.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Impact {
    /// The particle's id ([`Droplet::id`](super::Droplet::id), [`Parcel::id`](super::Parcel::id)).
    pub particle: u32,
    pub body: BodyId,
    /// The compound child met.
    pub child: Option<u32>,
    pub point: Vector,
    /// Out of the surface, unit.
    pub normal: Vector,
    /// The particle's velocity as it arrived, relative to the surface.
    pub velocity: Vector,
    /// How much arrived: kilograms of liquid, or of vapour.
    pub mass: Real,
    /// The particle's [`tag`](super::DropletDesc::tag).
    pub tag: u32,
}

/// Up to three planes a particle is held in front of during one substep.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Planes {
    held: [Option<Support>; 3],
}

impl Planes {
    /// Adds a plane, in place of one facing the same way.
    pub fn add(&mut self, plane: Support) {
        let same = |s: &Support| s.normal.dot(plane.normal) > 0.98;
        let slot = self
            .held
            .iter()
            .position(|s| s.as_ref().is_none_or(same))
            .unwrap_or(2);
        self.held[slot] = Some(plane);
    }
    pub fn iter(&self) -> impl Iterator<Item = &Support> {
        self.held.iter().flatten()
    }
    /// `p` moved out to `radius` in front of every plane.
    pub fn clamp(&self, mut p: Vector, radius: Real) -> Vector {
        // Twice, so a corner's planes settle against each other.
        for _ in 0..2 {
            for plane in self.iter() {
                let depth = radius - (p - plane.point).dot(plane.normal);
                if depth > 0.0 {
                    p += plane.normal * depth;
                }
            }
        }
        p
    }
}

pub(super) fn failed(failure: &QueryFailure) -> Error {
    match failure.reason {
        QueryFailureReason::InvalidInput => Error::InvalidInput,
        QueryFailureReason::Search { body, reason } => Error::CollisionSearchFailed {
            bodies: [BodyId::NONE, body],
            reason,
        },
    }
}

/// The first surface on the way from `from` along `way`; none for no way at all.
pub(super) fn ahead(
    world: &World,
    filter: QueryFilter,
    from: Vector,
    way: Vector,
) -> Result<Option<RayHit>, Error> {
    if way == Vector::ZERO {
        return Ok(None);
    }
    crate::work::add(crate::work::Counter::FluidRays, 1);
    world
        .cast_ray_first(RayCast::new(from, way), filter)
        .map_err(|e| failed(&e))
}

pub(super) fn support_of(hit: &RayHit) -> Support {
    Support {
        body: hit.body,
        normal: hit.normal,
        point: hit.point,
        velocity: hit.support_velocity,
    }
}

/// Bodies that move (kinematic, character and awake dynamic bodies), with their bounds: they can
/// run into particles, which a ray along the particle's own way does not see.
#[derive(Clone, Debug, Default)]
pub(super) struct Movers {
    bounds: Vec<(Vector, Vector)>,
}

impl Movers {
    pub fn gather(&mut self, world: &World, filter: QueryFilter, margin: Real) {
        self.bounds.clear();
        let m = Vector(margin, margin, margin);
        self.bounds.extend(
            world
                .mover_bounds(filter)
                .map(|(min, max)| (min - m, max + m)),
        );
    }
    pub fn bounds(&self) -> &[(Vector, Vector)] {
        &self.bounds
    }
    pub fn reach(&self, p: Vector) -> bool {
        self.bounds.iter().any(|(min, max)| {
            min.0 <= p.0
                && p.0 <= max.0
                && min.1 <= p.1
                && p.1 <= max.1
                && min.2 <= p.2
                && p.2 <= max.2
        })
    }
}

/// The surfaces of bodies a ball of `radius` at `p` overlaps, as planes.
pub(super) fn overlapping(
    world: &World,
    filter: QueryFilter,
    p: Vector,
    radius: Real,
    mut found: impl FnMut(Support, Option<u32>),
) -> Result<(), Error> {
    let mut hits = Vec::new();
    world
        .overlap_shape(QueryPose::new(Shape::Sphere(radius), p), filter, &mut hits)
        .map_err(|e| failed(&e))?;
    for hit in &hits {
        found(
            Support {
                body: hit.body,
                normal: hit.normal,
                point: hit.target_point,
                velocity: hit.support_velocity,
            },
            hit.child,
        );
    }
    Ok(())
}
