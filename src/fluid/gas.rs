//! Parcels of warm, moist or smoky air: each one a thermal (Morton, Taylor & Turner 1956) that
//! rises by its buoyancy and takes in the air it moves through, which slows, cools and thins it.
//! Parcels carry each other along, share the space under a ceiling and swirl.

use super::grid::Grid;
use super::liquid::Vapour;
use super::noise::{disc, eddy};
use super::touch::{Impact, Movers, Planes, Support, ahead, overlapping, support_of};
use crate::approximate::{Error, QueryFilter, Real, Vector, World};

/// Settings of a [`Gas`], metric; scaled by the world's `length_unit`. The default is steam in
/// a room.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GasConfig {
    /// m/s², default (0, −9.81, 0). The world's own gravity is not read.
    pub gravity: Vector,
    /// Kelvin of the air, 293 by default.
    pub air_temperature: Real,
    /// kg/m³ of water the air takes up before a cloud shows: 0.0086 for air at 20 °C and 50 %
    /// humidity. Drier air makes steam vanish sooner; 0 suits smoke, which only thins out.
    pub dryness: Real,
    /// m²/kg: how strongly a kilogram of droplets (or soot) dims light. 150 for steam's 10 µm
    /// droplets; about 8000 for soot.
    pub dimming: Real,
    /// Share of its speed at which a parcel's radius grows by the air it takes in.
    pub entrainment: Real,
    /// Share of its speed that a parcel swirls at.
    pub turbulence: Real,
    /// Metres across an eddy.
    pub eddy: Real,
    /// How fast neighbouring parcels take each other's velocity, 1/s.
    pub drag: Real,
    /// Share of its warmth a parcel loses each second besides mixing.
    pub cooling: Real,
    /// Share of its load that drops out each second (soot settling, steam drying).
    pub decay: Real,
    /// Share of its vapour a parcel leaves each second on a surface it touches.
    pub condensation: Real,
    /// m/s the air moves at.
    pub wind: Vector,
    /// The most parcels; past it the oldest go.
    pub capacity: usize,
    /// Which bodies hold the gas in.
    pub filter: QueryFilter,
}

impl Default for GasConfig {
    fn default() -> Self {
        Self {
            gravity: Vector(0.0, -9.81, 0.0),
            air_temperature: 293.0,
            dryness: 0.0086,
            dimming: 150.0,
            entrainment: 0.12,
            turbulence: 0.35,
            eddy: 0.7,
            drag: 4.0,
            cooling: 0.05,
            decay: 0.0,
            condensation: 0.15,
            wind: Vector::ZERO,
            capacity: 2048,
            filter: QueryFilter::default(),
        }
    }
}

/// A parcel to add.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParcelDesc {
    pub position: Vector,
    pub velocity: Vector,
    /// Scene units.
    pub radius: Real,
    /// Kelvin.
    pub temperature: Real,
    /// Kilograms of vapour, droplets or soot in it.
    pub load: Real,
    /// The consumer's own mark.
    pub tag: u32,
}

/// A parcel of a [`Gas`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Parcel {
    /// Never reused; parcels are stored in ascending id.
    pub id: u32,
    pub position: Vector,
    pub velocity: Vector,
    /// Scene units. The gas thins out towards it.
    pub radius: Real,
    /// Kelvin.
    pub temperature: Real,
    /// Kilograms of vapour, droplets or soot in it.
    pub load: Real,
    /// How much light it takes away over a metre, 1/m: light crossing `x` metres of it keeps
    /// `exp(−extinction · x)`. What a renderer draws; 0 once dry air has taken it all up.
    pub extinction: Real,
    /// Seconds since it was added.
    pub age: Real,
    pub tag: u32,
    /// The surface it lies against.
    pub support: Option<Support>,
    /// Kilograms condensed and not given out yet.
    wet: Real,
}

/// Liquid that condensed on a surface in the last step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Condensate {
    pub position: Vector,
    /// Out of the surface, unit.
    pub normal: Vector,
    /// Kilograms.
    pub mass: Real,
    pub tag: u32,
}

/// Air at 293 K, kg/m³.
const AIR: Real = 1.2;
/// Steam as it leaves boiling water, kg/m³.
const STEAM: Real = 0.6;
/// Dimmer than this over its own width a parcel is gone.
const UNSEEN: Real = 0.01;
/// Condensed water is given out in drops of this many kilograms.
const DROP: Real = 1e-4;
/// Parcels keep at least this share of their radius from a surface, up to [`NARROW`] metres, so
/// they pass through openings narrower than they are.
const SKIN: Real = 0.5;
const NARROW: Real = 0.25;
/// Metres a parcel grows to at most.
const WIDEST: Real = 2.0;
const TOP_SPEED: Real = 100.0;

/// A cloud, or several, of steam or smoke. See the [module documentation](super).
#[derive(Clone, Debug)]
pub struct Gas {
    config: GasConfig,
    unit: Real,
    parcels: Vec<Parcel>,
    next_id: u32,
    time: f64,
    impacts: Vec<Impact>,
    condensate: Vec<Condensate>,
    scratch: Scratch,
}

#[derive(Clone, Debug, Default)]
struct Scratch {
    before: Vec<Parcel>,
    at: Vec<Vector>,
    velocity: Vec<Vector>,
    shift: Vec<Vector>,
    /// Away from the neighbours, the more the closer they are.
    lean: Vec<Vector>,
    /// Share of a parcel's surface that meets still air, not its neighbours.
    open: Vec<Real>,
    grid: Grid,
    movers: Movers,
}

fn volume(radius: Real) -> Real {
    4.188_79 * radius * radius * radius
}

impl Gas {
    /// An empty gas for `world`.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidInput`] for settings out of range.
    pub fn new(world: &World, config: GasConfig) -> Result<Self, Error> {
        let ranged = |x: Real| (0.0..1e6).contains(&x);
        if !config.gravity.finite()
            || config.gravity.length() > 1e4
            || !config.wind.finite()
            || config.wind.length() > TOP_SPEED
            || !(config.air_temperature > 0.0 && config.air_temperature < 1e5)
            || ![
                config.dryness,
                config.dimming,
                config.turbulence,
                config.drag,
                config.cooling,
                config.decay,
                config.condensation,
            ]
            .into_iter()
            .all(ranged)
            || !(0.0..=1.0).contains(&config.entrainment)
            || !(1e-3..1e3).contains(&config.eddy)
            || config.capacity == 0
            || config.capacity > 1 << 20
        {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            config,
            unit: world.config().length_unit,
            parcels: Vec::new(),
            next_id: 0,
            time: 0.0,
            impacts: Vec::new(),
            condensate: Vec::new(),
            scratch: Scratch::default(),
        })
    }

    pub fn config(&self) -> GasConfig {
        self.config
    }
    /// Sets the wind, m/s.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidInput`] for a wind that is not finite or too fast.
    pub fn set_wind(&mut self, wind: Vector) -> Result<(), Error> {
        if !wind.finite() || wind.length() > TOP_SPEED {
            return Err(Error::InvalidInput);
        }
        self.config.wind = wind;
        Ok(())
    }
    /// Every parcel, in ascending id.
    pub fn parcels(&self) -> &[Parcel] {
        &self.parcels
    }
    /// What met a surface in the last step.
    pub fn impacts(&self) -> &[Impact] {
        &self.impacts
    }
    /// What condensed in the last step.
    pub fn condensate(&self) -> &[Condensate] {
        &self.condensate
    }

    /// Adds a parcel and returns its id. Past the capacity the oldest goes.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidInput`] for values out of range; nothing is added.
    pub fn add(&mut self, desc: ParcelDesc) -> Result<u32, Error> {
        if !desc.position.finite()
            || desc.position.abs().max_component() >= 1e9
            || !desc.velocity.finite()
            || !(desc.radius > 0.0 && desc.radius <= WIDEST * self.unit)
            || !(desc.temperature > 0.0 && desc.temperature < 1e5)
            || !(desc.load > 0.0 && desc.load < 1e6)
        {
            return Err(Error::InvalidInput);
        }
        if self.parcels.len() >= self.config.capacity {
            self.parcels.remove(0);
        }
        let id = self.next_id;
        self.next_id = self.next_id.wrapping_add(1);
        let mut parcel = Parcel {
            id,
            position: desc.position,
            velocity: capped(desc.velocity, TOP_SPEED * self.unit),
            radius: desc.radius,
            temperature: desc.temperature,
            load: desc.load,
            extinction: 0.0,
            age: 0.0,
            tag: desc.tag,
            support: None,
            wet: 0.0,
        };
        parcel.extinction = self.extinction(&parcel);
        self.parcels.push(parcel);
        Ok(id)
    }

    /// Takes over what a [`Liquid`](super::Liquid) boiled off: each puff at the size its steam
    /// has, pushed upwards by its own expansion.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidInput`] for vapour out of range; the puffs before it are added.
    pub fn add_vapour(&mut self, vapour: &[Vapour]) -> Result<(), Error> {
        for v in vapour {
            let radius = libm::cbrtf(v.mass / STEAM / 4.188_79).min(WIDEST);
            let (x, z) = disc(self.next_id, 60);
            let up = -self.config.gravity.unit();
            self.add(ParcelDesc {
                position: v.position + up * (0.5 * radius * self.unit),
                velocity: v.velocity * 0.3 + (up + Vector(x, 0.0, z) * 0.5) * (0.6 * self.unit),
                radius: radius * self.unit,
                temperature: v.temperature,
                load: v.mass,
                tag: v.tag,
            })?;
        }
        Ok(())
    }

    /// A shock from `centre`: parcels within `radius` are driven away from it, at `speed`
    /// (scene units a second) in the middle and less towards the edge.
    pub fn blast(&mut self, centre: Vector, radius: Real, speed: Real) {
        let top = TOP_SPEED * self.unit;
        for p in &mut self.parcels {
            let away = p.position - centre;
            let distance = away.length();
            if distance < radius {
                p.velocity = capped(
                    p.velocity + away.unit() * (speed * (1.0 - distance / radius)),
                    top,
                );
            }
        }
    }

    /// Keeps the parcels `keep` says.
    pub fn retain(&mut self, keep: impl FnMut(&mut Parcel) -> bool) {
        self.parcels.retain_mut(keep);
    }

    pub fn clear(&mut self) {
        self.parcels.clear();
        self.impacts.clear();
        self.condensate.clear();
    }

    /// Extinction of `p` as it stands, 1/m.
    fn extinction(&self, p: &Parcel) -> Real {
        let held = p.load / volume(p.radius / self.unit);
        (held - self.config.dryness).max(0.0) * self.config.dimming
    }

    /// Advances the gas by `dt` seconds against `world` as it stands.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidInput`] for a `dt` outside `0..=1`, or a failed world query; the parcels
    /// are then as before.
    pub fn step(&mut self, world: &World, dt: f64) -> Result<(), Error> {
        if !(dt > 0.0 && dt <= 1.0) {
            return Err(Error::InvalidInput);
        }
        self.impacts.clear();
        self.condensate.clear();
        if self.parcels.is_empty() {
            self.time += dt;
            return Ok(());
        }
        let mut s = std::mem::take(&mut self.scratch);
        s.before.clear();
        s.before.extend_from_slice(&self.parcels);
        let result = self.advance(world, dt as Real, &mut s);
        if result.is_ok() {
            self.time += dt;
        } else {
            self.parcels.clear();
            self.parcels.extend_from_slice(&s.before);
            self.impacts.clear();
            self.condensate.clear();
        }
        self.scratch = s;
        result
    }

    fn advance(&mut self, world: &World, h: Real, s: &mut Scratch) -> Result<(), Error> {
        let c = self.config;
        let u = self.unit;
        let filter = c.filter;
        let wind = c.wind * u;
        let widest = self.parcels.iter().map(|p| p.radius).fold(0.0, Real::max);
        s.movers
            .gather(world, filter, SKIN * widest.min(NARROW * u));
        s.at.clear();
        s.at.extend(self.parcels.iter().map(|p| p.position));
        s.grid
            .rebuild(widest.max(1e-3 * u), &s.at, 0..self.parcels.len() as u32);

        // Neighbours carry each other along and make room for each other.
        s.velocity.clear();
        s.shift.clear();
        s.lean.clear();
        s.open.clear();
        for (i, p) in self.parcels.iter().enumerate() {
            let (mut sum, mut mean) = (0.0, Vector::ZERO);
            let (mut push, mut lean) = (Vector::ZERO, Vector::ZERO);
            let parcels = &self.parcels;
            s.grid.near(p.position, p.radius + widest, |j| {
                let j = j as usize;
                if j == i {
                    return;
                }
                let o = &parcels[j];
                let away = p.position - o.position;
                let (r, both) = (away.length(), p.radius + o.radius);
                if r >= both {
                    return;
                }
                let close = 1.0 - r / both;
                let bulk = o.radius * o.radius * o.radius;
                let share = bulk / (bulk + p.radius * p.radius * p.radius);
                sum += close * share;
                mean += (o.velocity - p.velocity) * (close * share);
                // Parcels mix freely where they only half overlap.
                let deep = (0.6 - r / both).max(0.0);
                let way = if r > 1e-4 * both {
                    away / r
                } else {
                    let (x, z) = disc(p.id.min(o.id), 80);
                    Vector(x, 0.0, z).unit() * if p.id < o.id { 1.0 } else { -1.0 }
                };
                push += way * (deep * both * share);
                lean += way * (close * share);
            });
            let share = 1.0 - 1.0 / (1.0 + c.drag * sum * h);
            s.velocity.push(if sum > 0.0 {
                mean * (share / sum)
            } else {
                Vector::ZERO
            });
            // Crowded parcels part over about a third of a second.
            s.shift.push(capped(push * (3.0 * h), 0.25 * p.radius));
            s.lean.push(capped(lean, 1.0));
            s.open.push(1.0 / (1.0 + 3.0 * sum));
        }

        let time = self.time as Real;
        for i in 0..self.parcels.len() {
            let mut p = self.parcels[i];
            p.velocity += s.velocity[i];
            let space = volume(p.radius / u);
            // Its own weight against the air it takes the place of, and the air it drags along.
            let warm = AIR * c.air_temperature / p.temperature;
            let moist = (p.load / (warm * space)).min(1.0);
            let density = warm * (1.0 - 0.378 * moist);
            let lift = c.gravity * (u * (density - AIR) / (density + 0.5 * AIR));
            p.velocity += lift * h;
            // Under a ceiling (or, colder than the air, on a floor) its lift presses it against
            // the surface, and the layer that gathers there runs out along it.
            if let Some(on) = p.support {
                let pressed = (-lift.dot(on.normal)).max(0.0);
                let lean = s.lean[i];
                p.velocity += (lean - on.normal * lean.dot(on.normal)) * (4.0 * pressed * h);
            }

            // It takes in air at rest: more of it, moving and warm as much less. Among others it
            // meets less of that, so a column of steam rises faster than a lone puff.
            let through = p.velocity - wind;
            let speed = through.length();
            let grown = (p.radius + c.entrainment * s.open[i] * speed * h).min(WIDEST * u);
            let thinner = (p.radius / grown) * (p.radius / grown) * (p.radius / grown);
            p.radius = grown;
            p.velocity = wind + through * thinner;
            p.temperature = c.air_temperature
                + (p.temperature - c.air_temperature) * thinner / (1.0 + c.cooling * h);

            let size = c.eddy * u;
            let drift = Vector(0.0, 0.35 * time, 0.0);
            let swirl =
                eddy(p.position / size + drift) * (c.turbulence * (speed * thinner + 0.05 * u));
            let from = p.position;
            let mut to = from + (p.velocity + swirl) * h + s.shift[i];

            let skin = (SKIN * p.radius).min(NARROW * u);
            let mut planes = Planes::default();
            let mut on = None;
            if let Some(support) = p.support {
                on = ahead(world, filter, from, support.normal * (-1.5 * skin))?
                    .filter(|hit| !hit.starts_overlapping)
                    .map(|hit| support_of(&hit));
                if let Some(plane) = on {
                    planes.add(plane);
                    to = planes.clamp(to, skin);
                }
            }
            if s.movers.reach(from) || s.movers.reach(to) {
                overlapping(world, filter, from, skin, |plane, _| {
                    planes.add(plane);
                    on.get_or_insert(plane);
                })?;
                to = planes.clamp(to, skin);
            }
            let way = to - from;
            let length = way.length();
            if length > 1e-3 * skin {
                let far = way * ((length + skin) / length);
                if let Some(hit) = ahead(world, filter, from, far)?
                    && !hit.starts_overlapping
                {
                    let plane = support_of(&hit);
                    if on.is_none() {
                        self.impacts.push(Impact {
                            particle: p.id,
                            body: hit.body,
                            child: hit.child,
                            point: hit.point,
                            normal: hit.normal,
                            velocity: p.velocity - hit.support_velocity,
                            mass: p.load,
                            tag: p.tag,
                        });
                    }
                    planes.add(plane);
                    on = Some(plane);
                    to = planes.clamp(to, skin);
                    // Held by a corner's planes it still never crosses a surface.
                    let way = to - from;
                    if let Some(hit) = ahead(world, filter, from, way)?
                        && !hit.starts_overlapping
                    {
                        to = from + way * (0.9 * hit.fraction);
                    }
                }
            }
            for plane in planes.iter() {
                // A surface turns the flow along itself.
                let into = (p.velocity - plane.velocity).dot(plane.normal);
                if into < 0.0 && (to - plane.point).dot(plane.normal) < 1.05 * skin {
                    let along = p.velocity - plane.normal * into;
                    let kept = along.length();
                    // What came straight on spreads out as a ring instead of stopping dead.
                    let (x, z) = disc(p.id, 90);
                    let (a, b) = super::noise::frame(plane.normal);
                    p.velocity = along + (a * x + b * z) * (0.6 * (-into - kept).max(0.0));
                }
            }
            p.support = on;
            p.position = to;
            if let Some(on) = on {
                let left = p.load * (1.0 - 1.0 / (1.0 + c.condensation * h));
                p.load -= left;
                p.wet += left;
                if p.wet >= DROP {
                    self.condensate.push(Condensate {
                        position: to - on.normal * (to - on.point).dot(on.normal),
                        normal: on.normal,
                        mass: p.wet,
                        tag: p.tag,
                    });
                    p.wet = 0.0;
                }
            }
            p.load /= 1.0 + c.decay * h;
            p.age += h;
            p.extinction = self.extinction(&p);
            self.parcels[i] = p;
        }
        self.parcels
            .retain(|p| p.extinction * 2.0 * (p.radius / u) > UNSEEN && p.position.within(1e9));
        Ok(())
    }
}

fn capped(v: Vector, top: Real) -> Vector {
    let length = v.length();
    if length > top { v * (top / length) } else { v }
}
