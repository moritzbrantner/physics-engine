//! Droplets: position-based incompressible flow (Macklin & Müller 2013) in the air and in deep
//! liquid, and shallow-water pressure between the droplets that lie on one surface, so a pool
//! goes on spreading by its own weight until it is a film.

use super::grid::Grid;
use super::noise::{disc, frame, unit};
use super::touch::{Impact, Movers, Planes, Support, ahead, overlapping, support_of};
use crate::approximate::{Error, QueryFilter, Real, Vector, World};

/// Settings of a [`Liquid`], metric; scaled by the world's `length_unit`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LiquidConfig {
    /// Metres between droplets in deep liquid, 0.05 by default. A full droplet holds
    /// `spacing³`: half the spacing takes eight times the droplets for the same liquid.
    pub spacing: Real,
    /// Metres deep that a pool on level ground spreads to, 0.008 by default.
    pub film: Real,
    /// m/s², default (0, −9.81, 0). The world's own gravity is not read: a game that integrates
    /// gravity itself keeps the world's at zero.
    pub gravity: Vector,
    /// The most droplets; past it the oldest go.
    pub capacity: usize,
    pub substeps: u8,
    /// Incompressibility passes a substep.
    pub iterations: u8,
    /// Kelvin of the air, 293 by default.
    pub air_temperature: Real,
    /// Which bodies hold the liquid out.
    pub filter: QueryFilter,
}

impl Default for LiquidConfig {
    fn default() -> Self {
        Self {
            spacing: 0.05,
            film: 0.008,
            gravity: Vector(0.0, -9.81, 0.0),
            capacity: 4096,
            substeps: 1,
            iterations: 3,
            air_temperature: 293.0,
            filter: QueryFilter::default(),
        }
    }
}

/// What a droplet is made of. The default is water.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Substance {
    /// kg/m³.
    pub density: Real,
    /// How fast neighbouring droplets take each other's velocity, 1/s: 2 for water, 30 for oil,
    /// 200 for slime.
    pub viscosity: Real,
    /// How fast a surface takes the velocity of a film on it, 1/s; deeper liquid slides more
    /// freely. A film runs down a slope of angle a at `9.81 · sin(a) / friction` m/s.
    pub friction: Real,
    /// Pull between droplets in the air, m/s²: holds a jet together and beads what breaks off.
    pub cohesion: Real,
    /// Pull towards the surface a droplet lies on, m/s². Below gravity it drips off ceilings and
    /// overhangs; it always keeps a film on a wall it runs down.
    pub adhesion: Real,
    /// Share of the speed of an impact that goes into splashing, 0 to 1.
    pub splash: Real,
    /// Share of a full droplet that dries up each second, in the air and on surfaces.
    pub evaporation: Real,
    /// Kelvin at which it boils; `None` never.
    pub boils_at: Option<Real>,
    /// Kelvin of further heating that turns all of it into vapour (water: 540).
    pub latent_heat: Real,
}

impl Default for Substance {
    fn default() -> Self {
        Self {
            density: 1000.0,
            viscosity: 2.0,
            friction: 4.0,
            cohesion: 6.0,
            adhesion: 5.0,
            splash: 0.35,
            evaporation: 0.0,
            boils_at: Some(373.0),
            latent_heat: 540.0,
        }
    }
}

impl Substance {
    fn valid(&self) -> bool {
        let ranged = |x: Real| (0.0..1e6).contains(&x);
        self.density > 0.0
            && ranged(self.density)
            && ranged(self.viscosity)
            && ranged(self.friction)
            && ranged(self.cohesion)
            && ranged(self.adhesion)
            && (0.0..=1.0).contains(&self.splash)
            && ranged(self.evaporation)
            && self.boils_at.is_none_or(|t| t > 0.0 && ranged(t))
            && self.latent_heat > 0.0
            && ranged(self.latent_heat)
    }
}

/// A droplet to add.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DropletDesc {
    pub position: Vector,
    pub velocity: Vector,
    /// Index into the liquid's substances.
    pub substance: u8,
    /// How full it is, above 0 to 1.
    pub amount: Real,
    /// Kelvin; `None` for the air's.
    pub temperature: Option<Real>,
    /// The consumer's own mark (who poured it), carried along and into [`Impact`] and
    /// [`Vapour`].
    pub tag: u32,
}

impl DropletDesc {
    /// A full droplet of the first substance.
    pub const fn new(position: Vector, velocity: Vector) -> Self {
        Self {
            position,
            velocity,
            substance: 0,
            amount: 1.0,
            temperature: None,
            tag: 0,
        }
    }
}

/// A droplet of a [`Liquid`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Droplet {
    /// Never reused; droplets are stored in ascending id.
    pub id: u32,
    pub position: Vector,
    pub velocity: Vector,
    pub substance: u8,
    pub tag: u32,
    /// How full it is: 1 holds `spacing³`.
    pub amount: Real,
    /// Kelvin.
    pub temperature: Real,
    /// The surface it lies on.
    pub support: Option<Support>,
    /// How deep the liquid stands on that surface here, scene units; 0 in the air.
    pub depth: Real,
    /// It lies still and costs next to nothing until something moves it.
    pub resting: bool,
    still: Real,
    /// Vapour boiled off and not given out yet, as a share of a full droplet.
    steam: Real,
}

/// Vapour a boiling droplet gave off in the last step ([`super::Gas::add_vapour`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vapour {
    pub position: Vector,
    pub velocity: Vector,
    /// Kilograms.
    pub mass: Real,
    /// Kelvin.
    pub temperature: Real,
    pub substance: u8,
    pub tag: u32,
}

/// Where and how a jet leaves ([`Liquid::pour`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Nozzle {
    pub position: Vector,
    /// Of the jet, scene units a second.
    pub velocity: Vector,
    /// Of the opening, scene units.
    pub radius: Real,
    /// How far the jet fans out: sideways speed at its edge as a share of its speed.
    pub spread: Real,
    /// Droplets a second.
    pub rate: Real,
    pub substance: u8,
    pub temperature: Option<Real>,
    pub tag: u32,
}

/// Heat a region takes during the next step.
#[derive(Clone, Copy, Debug)]
struct Heat {
    centre: Vector,
    radius: Real,
    /// Kelvin a second.
    rate: Real,
}

/// Lengths and rates in scene units.
#[derive(Clone, Copy, Debug)]
struct Scale {
    unit: Real,
    gravity: Vector,
    spacing: Real,
    /// Reach of the droplets' forces on each other.
    reach: Real,
    /// Distance a droplet's centre keeps from a surface.
    radius: Real,
    film: Real,
    /// Reach of the film's pressure along a surface.
    film_reach: Real,
    /// Density sum of the rest lattice.
    rest: Real,
    /// The gradient's scale against that sum.
    slope: Real,
}

/// Sum of the film kernel over a hexagonal film at rest, itself included.
const FILM_REST: Real = 1.764;
/// Slower than this (m/s), for [`STILL_SECONDS`], a droplet on a surface comes to rest.
const REST_SPEED: Real = 0.04;
const STILL_SECONDS: Real = 0.4;
/// Faster than this (m/s) a droplet wakes the resting ones it runs into.
const WAKE_SPEED: Real = 0.25;
/// Nothing in a fluid moves faster (m/s).
const TOP_SPEED: Real = 100.0;
/// What is left of a droplet when it is gone.
const DRY: Real = 0.03;
/// Boiled-off vapour is given out in puffs of this share of a droplet.
const PUFF: Real = 0.02;
/// After static geometry changed, resting droplets look for their surface again over this many
/// steps, a share of them each step.
const RECHECKS: u32 = 8;

/// A body, or several, of liquid. See the [module documentation](super).
#[derive(Clone, Debug)]
pub struct Liquid {
    config: LiquidConfig,
    scale: Scale,
    substances: Vec<Substance>,
    droplets: Vec<Droplet>,
    next_id: u32,
    steps: u32,
    poured: Real,
    heat: Vec<Heat>,
    impacts: Vec<Impact>,
    vapour: Vec<Vapour>,
    static_revision: u64,
    rechecks: u32,
    scratch: Scratch,
}

/// Buffers of one step, indexed like the droplets unless they say otherwise.
#[derive(Clone, Debug, Default)]
struct Scratch {
    before: Vec<Droplet>,
    awake: Vec<u32>,
    at: Vec<Vector>,
    planes: Vec<Planes>,
    splash: Vec<Vector>,
    pressure: Vec<Real>,
    spread: Vec<Real>,
    shift: Vec<Vector>,
    velocity: Vec<Vector>,
    grid: Grid,
    film: Grid,
    /// Neighbours of `awake[k]`: `list[starts[k]..starts[k + 1]]`.
    starts: Vec<u32>,
    list: Vec<u32>,
    film_starts: Vec<u32>,
    film_list: Vec<u32>,
    movers: Movers,
}

fn cube(x: Real) -> Real {
    x * x * x
}

/// The density kernel at `q`, a share of the reach.
fn weight(q: Real) -> Real {
    cube((1.0 - q * q).max(0.0))
}

/// Its (steeper) gradient's size.
fn steepness(q: Real) -> Real {
    let k = (1.0 - q).max(0.0);
    k * k
}

impl Liquid {
    /// An empty liquid for `world`, made of `substances` (at least one, at most 256).
    ///
    /// # Errors
    ///
    /// [`Error::InvalidInput`] for settings out of range.
    pub fn new(
        world: &World,
        config: LiquidConfig,
        substances: &[Substance],
    ) -> Result<Self, Error> {
        let unit = world.config().length_unit;
        if !(1e-4..=100.0).contains(&config.spacing)
            || !(config.film > 0.0 && config.film <= config.spacing)
            || !config.gravity.finite()
            || config.gravity.length() > 1e4
            || config.capacity == 0
            || config.capacity > 1 << 20
            || !(1..=16).contains(&config.substeps)
            || !(1..=32).contains(&config.iterations)
            || !(config.air_temperature > 0.0 && config.air_temperature < 1e5)
            || substances.is_empty()
            || substances.len() > 256
            || !substances.iter().all(Substance::valid)
        {
            return Err(Error::InvalidInput);
        }
        let spacing = config.spacing * unit;
        let reach = 2.0 * spacing;
        let mut rest = 0.0;
        for x in -2i32..=2 {
            for y in -2i32..=2 {
                for z in -2i32..=2 {
                    let r = ((x * x + y * y + z * z) as Real).sqrt();
                    rest += weight((r / 2.0).min(1.0));
                }
            }
        }
        // A film `film` deep of full droplets spreads them this far apart.
        let apart = spacing * (config.spacing / config.film).sqrt();
        Ok(Self {
            config,
            scale: Scale {
                unit,
                gravity: config.gravity * unit,
                spacing,
                reach,
                radius: 0.5 * spacing,
                film: config.film * unit,
                film_reach: 2.0 * apart,
                rest,
                // 45/π h⁻⁴ (1 − q)² against 315/64π h⁻³ (1 − q²)³.
                slope: 45.0 / (4.921_875 * rest * reach),
            },
            substances: substances.to_vec(),
            droplets: Vec::new(),
            next_id: 0,
            steps: 0,
            poured: 0.0,
            heat: Vec::new(),
            impacts: Vec::new(),
            vapour: Vec::new(),
            static_revision: world.static_revision(),
            rechecks: 0,
            scratch: Scratch::default(),
        })
    }

    pub fn config(&self) -> LiquidConfig {
        self.config
    }
    pub fn substances(&self) -> &[Substance] {
        &self.substances
    }
    /// Scene units between droplets in deep liquid.
    pub fn spacing(&self) -> Real {
        self.scale.spacing
    }
    /// How far a droplet's centre keeps from the surface it lies on, scene units.
    pub fn radius(&self) -> Real {
        self.scale.radius
    }
    /// Every droplet, in ascending id.
    pub fn droplets(&self) -> &[Droplet] {
        &self.droplets
    }
    /// How many droplets are moving; the rest lie still.
    pub fn moving(&self) -> usize {
        self.droplets.iter().filter(|d| !d.resting).count()
    }
    /// What met a surface in the last step.
    pub fn impacts(&self) -> &[Impact] {
        &self.impacts
    }
    /// What boiled off in the last step.
    pub fn vapour(&self) -> &[Vapour] {
        &self.vapour
    }
    /// Cubic metres of liquid.
    pub fn volume(&self) -> Real {
        self.droplets.iter().map(|d| d.amount).sum::<Real>() * cube(self.config.spacing)
    }

    /// Adds a droplet and returns its id. Past the capacity the oldest goes.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidInput`] for values out of range; nothing is added.
    pub fn add(&mut self, desc: DropletDesc) -> Result<u32, Error> {
        let temperature = desc.temperature.unwrap_or(self.config.air_temperature);
        if !desc.position.finite()
            || desc.position.abs().max_component() >= 1e9
            || !desc.velocity.finite()
            || usize::from(desc.substance) >= self.substances.len()
            || !(desc.amount > 0.0 && desc.amount <= 1.0)
            || !(temperature > 0.0 && temperature < 1e5)
        {
            return Err(Error::InvalidInput);
        }
        if self.droplets.len() >= self.config.capacity {
            self.droplets.remove(0);
        }
        let id = self.next_id;
        self.next_id = self.next_id.wrapping_add(1);
        self.droplets.push(Droplet {
            id,
            position: desc.position,
            velocity: self.capped(desc.velocity),
            substance: desc.substance,
            tag: desc.tag,
            amount: desc.amount,
            temperature,
            support: None,
            depth: 0.0,
            resting: false,
            still: 0.0,
            steam: 0.0,
        });
        Ok(id)
    }

    /// `seconds` of a jet: its droplets leave one after another, scattered over the nozzle, and
    /// are already as far along as their time since leaving takes them. The share of a droplet
    /// left over goes with the next pour.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidInput`] for values out of range; nothing is added.
    pub fn pour(&mut self, nozzle: &Nozzle, seconds: f64) -> Result<(), Error> {
        let dt = seconds as Real;
        if !(0.0..=1.0).contains(&dt)
            || !(0.0..=1e5).contains(&nozzle.rate)
            || !(0.0..1e6).contains(&nozzle.radius)
            || !(0.0..=10.0).contains(&nozzle.spread)
            || !nozzle.velocity.finite()
            || !nozzle.position.finite()
        {
            return Err(Error::InvalidInput);
        }
        let total = self.poured + nozzle.rate * dt;
        let count = total.floor();
        let speed = nozzle.velocity.length();
        let (u, v) = frame(nozzle.velocity.unit());
        for k in 0..count as u32 {
            let (x, y) = disc(self.next_id, 0);
            // How long ago it left, evenly over the step.
            let age = dt * (1.0 - (k as Real + unit(self.next_id, 20)) / count);
            let side = u * x + v * y;
            let velocity = nozzle.velocity + side * (speed * nozzle.spread);
            self.add(DropletDesc {
                position: nozzle.position + side * nozzle.radius + velocity * age,
                velocity,
                substance: nozzle.substance,
                amount: 1.0,
                temperature: nozzle.temperature,
                tag: nozzle.tag,
            })?;
        }
        self.poured = total - count;
        Ok(())
    }

    /// Heats the droplets within `radius` of `centre` by `rate` kelvin a second during the next
    /// step; negative cools. A region that stays hot is given before every step.
    pub fn heat(&mut self, centre: Vector, radius: Real, rate: Real) {
        self.heat.push(Heat {
            centre,
            radius,
            rate,
        });
    }

    /// A shock from `centre`: droplets within `radius` are thrown away from it, at `speed`
    /// (scene units a second) in the middle and less towards the edge.
    pub fn blast(&mut self, centre: Vector, radius: Real, speed: Real) {
        let lift = self.scale.gravity.unit() * -0.6;
        for i in 0..self.droplets.len() {
            let away = self.droplets[i].position - centre;
            let distance = away.length();
            if distance < radius {
                let push = (away.unit() + lift).unit() * (speed * (1.0 - distance / radius));
                let velocity = self.capped(self.droplets[i].velocity + push);
                let d = &mut self.droplets[i];
                d.velocity = velocity;
                (d.resting, d.still) = (false, 0.0);
            }
        }
    }

    /// Keeps the droplets `keep` says; it may change what it is shown (an amount used up).
    pub fn retain(&mut self, mut keep: impl FnMut(&mut Droplet) -> bool) {
        self.droplets.retain_mut(|d| keep(d) && d.amount > DRY);
    }

    pub fn clear(&mut self) {
        self.droplets.clear();
        self.impacts.clear();
        self.vapour.clear();
        self.heat.clear();
        self.poured = 0.0;
    }

    fn capped(&self, v: Vector) -> Vector {
        let (speed, top) = (v.length(), TOP_SPEED * self.scale.unit);
        if speed > top { v * (top / speed) } else { v }
    }

    /// Advances the liquid by `dt` seconds against `world` as it stands.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidInput`] for a `dt` outside `0..=1`, or a failed world query; the droplets
    /// are then as before.
    pub fn step(&mut self, world: &World, dt: f64) -> Result<(), Error> {
        if !(dt > 0.0 && dt <= 1.0) {
            return Err(Error::InvalidInput);
        }
        self.impacts.clear();
        self.vapour.clear();
        if self.droplets.is_empty() {
            self.heat.clear();
            self.static_revision = world.static_revision();
            return Ok(());
        }
        let mut s = std::mem::take(&mut self.scratch);
        s.before.clear();
        s.before.extend_from_slice(&self.droplets);
        let h = (dt / f64::from(self.config.substeps)) as Real;
        let mut result = self.wake_unsupported(world);
        for _ in 0..self.config.substeps {
            if result.is_err() {
                break;
            }
            result = self.substep(world, h, &mut s);
        }
        if result.is_ok() {
            self.steps = self.steps.wrapping_add(1);
            self.change(dt as Real);
        } else {
            self.droplets.clear();
            self.droplets.extend_from_slice(&s.before);
            self.impacts.clear();
        }
        self.heat.clear();
        self.scratch = s;
        result
    }

    /// Resting droplets whose surface is gone wake: looked at only for a while after static
    /// geometry changed.
    fn wake_unsupported(&mut self, world: &World) -> Result<(), Error> {
        if world.static_revision() != self.static_revision {
            self.static_revision = world.static_revision();
            self.rechecks = RECHECKS;
        }
        if self.rechecks == 0 {
            return Ok(());
        }
        self.rechecks -= 1;
        let phase = self.rechecks;
        let way = 1.5 * self.scale.radius;
        for d in self
            .droplets
            .iter_mut()
            .filter(|d| d.resting && d.id % RECHECKS == phase)
        {
            let Some(support) = d.support else { continue };
            let hit = ahead(world, self.config.filter, d.position, support.normal * -way)?;
            let held = hit.is_some_and(|hit| {
                !hit.starts_overlapping && (hit.point - support.point).length() < 0.25 * way
            });
            if !held {
                (d.resting, d.still) = (false, 0.0);
            }
        }
        Ok(())
    }

    fn substep(&mut self, world: &World, h: Real, s: &mut Scratch) -> Result<(), Error> {
        let k = self.scale;
        let filter = self.config.filter;
        let n = self.droplets.len();
        s.movers.gather(world, filter, k.radius);
        if !s.movers.bounds().is_empty() {
            for d in self.droplets.iter_mut().filter(|d| d.resting) {
                if s.movers.reach(d.position) {
                    (d.resting, d.still) = (false, 0.0);
                }
            }
        }
        s.awake.clear();
        s.awake
            .extend((0..n as u32).filter(|&i| !self.droplets[i as usize].resting));
        if s.awake.is_empty() {
            return Ok(());
        }

        // Where gravity takes each droplet, and who is near it there.
        s.at.clear();
        s.at.extend(self.droplets.iter().map(|d| d.position));
        for &i in &s.awake {
            let d = &mut self.droplets[i as usize];
            d.velocity += k.gravity * h;
            s.at[i as usize] = d.position + d.velocity * h;
        }
        s.grid.rebuild(k.reach, &s.at, 0..n as u32);
        s.starts.clear();
        s.list.clear();
        for &i in &s.awake {
            s.starts.push(s.list.len() as u32);
            let p = s.at[i as usize];
            // A little past the reach: the passes below move droplets.
            let r = 1.1 * k.reach;
            let (at, list) = (&s.at, &mut s.list);
            s.grid.near(p, k.reach, |j| {
                let d = at[j as usize] - p;
                if j != i && d.dot(d) < r * r {
                    list.push(j);
                }
            });
        }
        s.starts.push(s.list.len() as u32);
        crate::work::add(crate::work::Counter::FluidNeighbours, s.list.len() as u64);
        self.films(h, s);
        self.cohere(h, s);

        // What holds each droplet out.
        s.planes.clear();
        s.planes.resize(n, Planes::default());
        s.splash.clear();
        s.splash.resize(n, Vector::ZERO);
        for a in 0..s.awake.len() {
            let i = s.awake[a] as usize;
            self.meet(world, i, h, s)?;
        }

        // Push apart what is denser than the liquid at rest.
        s.pressure.clear();
        s.pressure.resize(n, 0.0);
        s.shift.clear();
        s.shift.resize(s.awake.len(), Vector::ZERO);
        for _ in 0..self.config.iterations {
            for (a, &i) in s.awake.iter().enumerate() {
                let p = s.at[i as usize];
                let me = self.droplets[i as usize].amount;
                let (mut density, mut sum, mut own) = (me, 0.0, Vector::ZERO);
                for &j in &s.list[s.starts[a] as usize..s.starts[a + 1] as usize] {
                    let to = p - s.at[j as usize];
                    let r = to.length();
                    let q = r / k.reach;
                    if q >= 1.0 {
                        continue;
                    }
                    let m = self.droplets[j as usize].amount;
                    density += m * weight(q);
                    let g = k.slope * m * steepness(q);
                    sum += g * g;
                    own += to * (g / r.max(1e-6 * k.reach));
                }
                let excess = density / k.rest - 1.0;
                s.pressure[i as usize] = if excess > 0.0 {
                    // Softened by the gradient two droplets at rest feel.
                    let soft = 0.5 * k.slope * k.slope * 0.0625;
                    excess / (sum + own.dot(own) + soft)
                } else {
                    0.0
                };
            }
            for (a, &i) in s.awake.iter().enumerate() {
                let p = s.at[i as usize];
                let mine = s.pressure[i as usize];
                let mut shift = Vector::ZERO;
                for &j in &s.list[s.starts[a] as usize..s.starts[a + 1] as usize] {
                    let both = mine + s.pressure[j as usize];
                    if both == 0.0 {
                        continue;
                    }
                    let to = p - s.at[j as usize];
                    let r = to.length();
                    let q = r / k.reach;
                    if q >= 1.0 {
                        continue;
                    }
                    let g = both * k.slope * self.droplets[j as usize].amount * steepness(q);
                    shift += if r > 1e-6 * k.reach {
                        to * (g / r)
                    } else {
                        // On one spot: apart along a direction of their own.
                        let (x, y) = disc(i.min(j), 40);
                        Vector(x, 0.5, y).unit() * if i < j { g } else { -g }
                    };
                }
                let (length, most) = (shift.length(), 0.25 * k.spacing);
                s.shift[a] = if length > most {
                    shift * (most / length)
                } else {
                    shift
                };
            }
            for (a, &i) in s.awake.iter().enumerate() {
                let i = i as usize;
                s.at[i] = s.planes[i].clamp(s.at[i] + s.shift[a], k.radius);
            }
        }
        self.settle(world, h, s)
    }

    /// Shallow-water pressure among the droplets on one surface: they spread until the liquid is
    /// a film. Also measures each one's depth.
    fn films(&mut self, h: Real, s: &mut Scratch) {
        let k = self.scale;
        let lies = |d: &Droplet| d.support.is_some();
        s.spread.clear();
        s.spread.resize(self.droplets.len(), 0.0);
        s.film_starts.clear();
        s.film_list.clear();
        let droplets = &self.droplets;
        let lying = (0..droplets.len() as u32).filter(|&i| lies(&droplets[i as usize]));
        s.film.rebuild(k.film_reach, &s.at, lying);
        // Awake ones and their neighbours need their depth; resting ones keep theirs.
        for &i in &s.awake {
            s.film_starts.push(s.film_list.len() as u32);
            let d = &self.droplets[i as usize];
            let Some(support) = d.support else {
                self.droplets[i as usize].depth = 0.0;
                continue;
            };
            let p = s.at[i as usize];
            let mut sum = d.amount;
            let (at, list, droplets) = (&s.at, &mut s.film_list, &self.droplets);
            s.film.near(p, k.film_reach, |j| {
                let other = &droplets[j as usize];
                let to = p - at[j as usize];
                let r = to.length();
                let level = other
                    .support
                    .is_some_and(|o| o.normal.dot(support.normal) > 0.7);
                if j != i && r < k.film_reach && level && to.dot(support.normal).abs() < k.spacing {
                    sum += other.amount * cube(1.0 - r / k.film_reach);
                    list.push(j);
                }
            });
            self.droplets[i as usize].depth = k.film * sum / FILM_REST;
        }
        s.film_starts.push(s.film_list.len() as u32);
        for (i, d) in self.droplets.iter().enumerate() {
            s.spread[i] = if d.depth > k.film {
                1.0 - k.film / d.depth
            } else {
                0.0
            };
        }
        for (a, &i) in s.awake.iter().enumerate() {
            let Some(support) = self.droplets[i as usize].support else {
                continue;
            };
            // A wall's film has no weight on it to spread it.
            let weight = -k.gravity.dot(support.normal);
            if weight <= 0.0 {
                continue;
            }
            let p = s.at[i as usize];
            let mut push = Vector::ZERO;
            for &j in &s.film_list[s.film_starts[a] as usize..s.film_starts[a + 1] as usize] {
                let share = 0.5 * (s.spread[i as usize] + s.spread[j as usize]);
                let to = p - s.at[j as usize];
                let r = to.length();
                if share > 0.0 && r > 1e-6 * k.spacing {
                    push += to
                        * (share
                            * self.droplets[j as usize].amount
                            * 3.0
                            * steepness(r / k.film_reach)
                            / r);
                }
            }
            push = push * (weight * k.film / (FILM_REST * k.film_reach) * h);
            push -= support.normal * push.dot(support.normal);
            self.droplets[i as usize].velocity += push;
            s.at[i as usize] += push * h;
        }
    }

    /// Droplets in the air pull on each other from beyond their spacing.
    fn cohere(&mut self, h: Real, s: &mut Scratch) {
        let k = self.scale;
        s.shift.clear();
        for (a, &i) in s.awake.iter().enumerate() {
            let me = &self.droplets[i as usize];
            let mut pull = Vector::ZERO;
            if me.support.is_none() {
                for &j in &s.list[s.starts[a] as usize..s.starts[a + 1] as usize] {
                    let other = &self.droplets[j as usize];
                    let to = s.at[j as usize] - s.at[i as usize];
                    let r = to.length();
                    if other.support.is_some() || r <= k.spacing || r >= k.reach {
                        continue;
                    }
                    let both = 0.5
                        * (self.substances[usize::from(me.substance)].cohesion
                            + self.substances[usize::from(other.substance)].cohesion);
                    // 0 at the spacing and at the reach, 1 between.
                    let q = (r - k.spacing) * (k.reach - r) * 4.0 / (k.spacing * k.spacing);
                    pull += to * (both * k.unit * other.amount * q / r);
                }
            }
            s.shift.push(pull * h);
        }
        for (a, &i) in s.awake.iter().enumerate() {
            self.droplets[i as usize].velocity += s.shift[a];
            s.at[i as usize] += s.shift[a] * h;
        }
    }

    /// Finds the surfaces droplet `i` lies on or runs into on its way, and holds it before them.
    fn meet(&mut self, world: &World, i: usize, h: Real, s: &mut Scratch) -> Result<(), Error> {
        let k = self.scale;
        let filter = self.config.filter;
        let d = self.droplets[i];
        let substance = self.substances[usize::from(d.substance)];
        let mut on = None;
        if let Some(support) = d.support {
            let way = support.normal * (-1.6 * k.radius);
            on = ahead(world, filter, d.position, way)?
                .filter(|hit| !hit.starts_overlapping)
                .map(|hit| support_of(&hit));
            if let Some(support) = on {
                let moved = Support {
                    point: support.point + support.velocity * h,
                    ..support
                };
                s.planes[i].add(moved);
                s.at[i] -= support.normal * (substance.adhesion * k.unit * h * h);
                s.at[i] = s.planes[i].clamp(s.at[i], k.radius);
            }
        }
        if s.movers.reach(d.position) || s.movers.reach(s.at[i]) {
            let planes = &mut s.planes[i];
            let mut met = None;
            overlapping(world, filter, d.position, k.radius, |plane, child| {
                planes.add(Support {
                    point: plane.point + plane.velocity * h,
                    ..plane
                });
                met.get_or_insert((plane, child));
            })?;
            s.at[i] = s.planes[i].clamp(s.at[i], k.radius);
            if let (None, Some((plane, child))) = (d.support, met) {
                self.arrive(i, plane, child, d.velocity);
                on = Some(plane);
            }
        }
        let way = s.at[i] - d.position;
        let length = way.length();
        if length > 0.02 * k.radius {
            let far = way * ((length + k.radius) / length);
            if let Some(hit) = ahead(world, filter, d.position, far)?
                && !hit.starts_overlapping
            {
                let plane = support_of(&hit);
                s.planes[i].add(Support {
                    point: plane.point + plane.velocity * h,
                    ..plane
                });
                s.at[i] = s.planes[i].clamp(s.at[i], k.radius);
                let known = on.is_some_and(|o| o.normal.dot(plane.normal) > 0.9);
                if !known {
                    let speed = self.arrive(i, plane, hit.child, d.velocity);
                    if speed > k.unit {
                        // What the impact throws back up and out.
                        let lane = (self.steps & 0xffff) * 32;
                        let (x, y) = disc(d.id, lane);
                        let (u, v) = frame(plane.normal);
                        let up = 0.45 * unit(d.id, lane + 20);
                        s.splash[i] =
                            (u * x + v * y + plane.normal * up) * (speed * substance.splash);
                    }
                }
                // The flattest surface carries it.
                let up = -k.gravity;
                if on.is_none_or(|o| plane.normal.dot(up) >= o.normal.dot(up)) {
                    on = Some(plane);
                }
            }
        }
        self.droplets[i].support = on;
        Ok(())
    }

    /// Records the impact of droplet `i` on `plane` and returns its speed into the surface.
    fn arrive(&mut self, i: usize, plane: Support, child: Option<u32>, velocity: Vector) -> Real {
        let d = &self.droplets[i];
        let relative = velocity - plane.velocity;
        self.impacts.push(Impact {
            particle: d.id,
            body: plane.body,
            child,
            point: plane.point,
            normal: plane.normal,
            velocity: relative,
            mass: d.amount
                * cube(self.config.spacing)
                * self.substances[usize::from(d.substance)].density,
            tag: d.tag,
        });
        (-relative.dot(plane.normal)).max(0.0)
    }

    /// The substep's end: no droplet passes through anything on the way it finally took, and its
    /// velocity is that way's, with viscosity and the surfaces' friction taken off.
    fn settle(&mut self, world: &World, h: Real, s: &mut Scratch) -> Result<(), Error> {
        let k = self.scale;
        s.velocity.clear();
        s.velocity.extend(self.droplets.iter().map(|d| d.velocity));
        for &i in &s.awake {
            let i = i as usize;
            let d = &mut self.droplets[i];
            let way = s.at[i] - d.position;
            if way.length() > 0.02 * k.radius
                && let Some(hit) = ahead(world, self.config.filter, d.position, way)?
                && !hit.starts_overlapping
            {
                // Stop short of the surface, by as much of the radius as the way leaves.
                let back = (-way.unit().dot(hit.normal)).max(0.05);
                let room = (way.length() * hit.fraction - k.radius / back).max(0.0);
                s.at[i] = d.position + way.unit() * room;
                d.support = Some(support_of(&hit));
            }
            let substance = self.substances[usize::from(d.substance)];
            let mut v = (s.at[i] - d.position) / h + s.splash[i];
            if let Some(on) = d.support {
                // A thin film sticks; the top of deep liquid slides on what is below it.
                let grip = substance.friction * (k.film / d.depth.max(k.film)).max(0.1);
                let rub = 1.0 / (1.0 + grip * h);
                let slide = v - on.velocity;
                let out = on.normal * slide.dot(on.normal);
                v = on.velocity + (slide - out) * rub + out;
            }
            s.velocity[i] = v;
        }
        for (a, &i) in s.awake.iter().enumerate() {
            let i = i as usize;
            let me = &self.droplets[i];
            let (mut sum, mut mean) = (0.0, Vector::ZERO);
            for &j in &s.list[s.starts[a] as usize..s.starts[a + 1] as usize] {
                let j = j as usize;
                let w = self.droplets[j].amount * weight((s.at[i] - s.at[j]).length() / k.reach);
                sum += w;
                mean += (s.velocity[j] - s.velocity[i]) * w;
            }
            let viscosity = self.substances[usize::from(me.substance)].viscosity;
            let share = 1.0 - 1.0 / (1.0 + viscosity * h);
            s.shift[a] = if sum > 0.0 {
                mean * (share / (sum + 1.0))
            } else {
                Vector::ZERO
            };
        }
        let (rest, wake) = (REST_SPEED * k.unit, WAKE_SPEED * k.unit);
        for (a, &i) in s.awake.iter().enumerate() {
            let i = i as usize;
            let velocity = self.capped(s.velocity[i] + s.shift[a]);
            let d = &mut self.droplets[i];
            d.position = s.at[i];
            d.velocity = velocity;
            let slow = velocity.length() < rest;
            d.still = if slow && (d.support.is_some() || s.starts[a + 1] > s.starts[a]) {
                d.still + h
            } else {
                0.0
            };
            if d.still > STILL_SECONDS {
                d.resting = true;
                d.velocity = Vector::ZERO;
            }
        }
        for (a, &i) in s.awake.iter().enumerate() {
            let d = self.droplets[i as usize];
            if d.velocity.length() > wake {
                for &j in &s.list[s.starts[a] as usize..s.starts[a + 1] as usize] {
                    let other = &mut self.droplets[j as usize];
                    if other.resting && (other.position - d.position).length() < 1.2 * k.spacing {
                        (other.resting, other.still) = (false, 0.0);
                    }
                }
            }
        }
        Ok(())
    }

    /// Heat, boiling and drying over the whole step.
    fn change(&mut self, dt: Real) {
        let full = cube(self.config.spacing);
        for d in &mut self.droplets {
            let substance = &self.substances[usize::from(d.substance)];
            let mut heat = 0.0;
            for region in &self.heat {
                if (d.position - region.centre).length() < region.radius {
                    heat += region.rate * dt;
                }
            }
            if heat == 0.0 {
                // The air takes a droplet's warmth over a few seconds.
                d.temperature +=
                    (self.config.air_temperature - d.temperature) * (0.2 * dt).min(1.0);
            }
            d.temperature = (d.temperature + heat).max(1.0);
            if let Some(boiling) = substance.boils_at
                && d.temperature > boiling
            {
                let gone = ((d.temperature - boiling) / substance.latent_heat).min(d.amount);
                d.temperature = boiling;
                d.amount -= gone;
                d.steam += gone;
                if d.steam >= PUFF || d.amount <= DRY {
                    self.vapour.push(Vapour {
                        position: d.position,
                        velocity: d.velocity,
                        mass: d.steam * full * substance.density,
                        temperature: boiling,
                        substance: d.substance,
                        tag: d.tag,
                    });
                    d.steam = 0.0;
                }
            }
            d.amount -= substance.evaporation * dt;
        }
        let far = 1e9;
        self.droplets
            .retain(|d| d.amount > DRY && d.position.within(far));
    }
}
