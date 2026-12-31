//! Droplets that fly on their own, and the puddles they leave: a few broad discs that widen to a
//! film, fill, overflow outwards, slide downhill and empty over an edge. No droplet knows
//! another, so a step costs a ray for each that flies and two for each puddle that slides.

use super::noise::{disc, frame, unit};
use super::touch::{Impact, ahead};
use crate::BodyId;
use crate::approximate::{Error, QueryFilter, Real, Vector, World};

/// Settings of a [`Liquid`], metric; scaled by the world's `length_unit`. The default is water.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LiquidConfig {
    /// m/s², default (0, −9.81, 0). The world's own gravity is not read: a game that integrates
    /// gravity itself keeps the world's at zero.
    pub gravity: Vector,
    /// kg/m³, 1000 by default ([`Impact::mass`]).
    pub density: Real,
    /// Kinematic, m²/s: how thick it is. 1e-6 by default; olive oil 1e-4, honey 7e-3. Thicker
    /// liquid slides ([`Liquid::slides`]), spreads and drains more slowly.
    pub viscosity: Real,
    /// Metres deep that it lies, 0.008 by default.
    pub film: Real,
    /// Metres from the middle of the widest puddle to its rim, 0.4 by default. What falls on a
    /// full one lies down beside it, so a pool is several.
    pub widest: Real,
    /// Seconds it is there, in the air and on the ground; for ever by default.
    pub lasts: Real,
    /// The most droplets and the most puddles; past them the oldest go. Without puddles a
    /// droplet is gone where it lands.
    pub droplets: usize,
    pub puddles: usize,
    /// Which bodies hold the liquid out.
    pub filter: QueryFilter,
}

impl Default for LiquidConfig {
    fn default() -> Self {
        Self {
            gravity: Vector(0.0, -9.81, 0.0),
            density: 1000.0,
            viscosity: 1e-6,
            film: 0.008,
            widest: 0.4,
            lasts: Real::INFINITY,
            droplets: 2048,
            puddles: 256,
            filter: QueryFilter::default(),
        }
    }
}

/// A droplet to add.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DropletDesc {
    pub position: Vector,
    pub velocity: Vector,
    /// Cubic metres.
    pub volume: Real,
    /// Seconds of its time already gone ([`LiquidConfig::lasts`]).
    pub age: Real,
    /// The consumer's own mark (who poured it), carried into [`Puddle`] and [`Impact`]. Liquid
    /// of different marks does not mix.
    pub tag: u32,
}

/// A droplet of a [`Liquid`], in the air.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Droplet {
    /// Never reused; droplets are stored in ascending id, and puddles too, from the same count.
    pub id: u32,
    pub position: Vector,
    pub velocity: Vector,
    /// Cubic metres.
    pub volume: Real,
    /// Seconds since it was poured.
    pub age: Real,
    pub tag: u32,
}

/// Liquid that lies on a surface: a disc.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Puddle {
    pub id: u32,
    /// What it lies on.
    pub body: BodyId,
    /// Its middle, on the surface.
    pub point: Vector,
    /// Out of the surface, unit.
    pub normal: Vector,
    /// How it slides, with the body it lies on.
    pub velocity: Vector,
    /// Scene units from its middle to its rim, and how deep it stands.
    pub radius: Real,
    pub depth: Real,
    /// Cubic metres.
    pub volume: Real,
    /// Seconds since the newest of it was poured.
    pub age: Real,
    pub tag: u32,
    /// Where the body stood when the puddle was last there, to ride along with it.
    stood: Option<Vector>,
    /// It has come to an edge or to the foot of its slope and empties there.
    empties: Option<Spot>,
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
    /// Of a droplet, cubic metres.
    pub volume: Real,
    pub tag: u32,
}

/// A place for liquid: on a body, or in the air past its edge.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Spot {
    point: Vector,
    normal: Vector,
    body: Option<BodyId>,
}

/// Some liquid on its way out of a puddle.
#[derive(Clone, Copy, Debug)]
struct Spill {
    to: Spot,
    volume: Real,
    age: Real,
    tag: u32,
}

/// Rays along a surface run this far above it (metres).
const LIFT: Real = 0.02;
/// How far below its own surface overflowing liquid finds the next one (metres): a step, not a
/// ledge.
const STEP: Real = 0.15;
/// Slopes gentler than this (sine) hold a puddle.
const LEVEL: Real = 0.03;
/// A surface whose normal points down further than this (cosine) holds nothing: it drips.
const OVERHANG: Real = -0.2;
/// Surfaces whose normals agree this well (cosine) are one, to a puddle.
const FLAT: Real = 0.95;
/// How far from a full puddle's middle its overflow lies down, in full radii: a drop there still
/// touches it, so a pool grows in one piece.
const BESIDE: Real = 1.2;
/// Full puddles that overflowing liquid passes at most, before it stays and stands deeper.
const HOPS: u32 = 6;
/// A puddle of water at an edge empties in this many steps, if full.
const POURS: Real = 16.0;
/// How fast a puddle of water takes its width, 1/s.
const WIDENS: Real = 5.0;
/// At this viscosity (m²/s) both take twice as long.
const THICK: Real = 1e-3;
/// A surface's drag on a fast film: its share of the speed squared over the depth.
const DRAG: Real = 0.013;
/// Nothing in a fluid moves faster (m/s).
const TOP_SPEED: Real = 100.0;
const PI: Real = std::f32::consts::PI;

/// A liquid in the air and on the ground. See the [module documentation](super).
#[derive(Clone, Debug)]
pub struct Liquid {
    config: LiquidConfig,
    unit: Real,
    droplets: Vec<Droplet>,
    puddles: Vec<Puddle>,
    next_id: u32,
    poured: Real,
    /// Counted, to scatter them.
    overflows: u32,
    impacts: Vec<Impact>,
    static_revision: u64,
    /// Buffers of a step.
    before: (Vec<Droplet>, Vec<Puddle>),
    flying: Vec<Droplet>,
    spills: Vec<Spill>,
}

impl Liquid {
    /// An empty liquid for `world`.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidInput`] for settings out of range.
    pub fn new(world: &World, config: LiquidConfig) -> Result<Self, Error> {
        if !config.gravity.finite()
            || config.gravity.length() > 1e4
            || !(config.density > 0.0 && config.density < 1e6)
            || !(0.0..=1e3).contains(&config.viscosity)
            || !(1e-3..=100.0).contains(&config.widest)
            || !(config.film > 0.0 && config.film <= config.widest)
            || config.lasts.is_nan()
            || config.lasts <= 0.0
            || !(1..=1 << 20).contains(&config.droplets)
            || config.puddles > 1 << 16
        {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            config,
            unit: world.config().length_unit,
            droplets: Vec::new(),
            puddles: Vec::new(),
            next_id: 0,
            poured: 0.0,
            overflows: 0,
            impacts: Vec::new(),
            static_revision: world.static_revision(),
            before: (Vec::new(), Vec::new()),
            flying: Vec::new(),
            spills: Vec::new(),
        })
    }

    pub fn config(&self) -> LiquidConfig {
        self.config
    }
    /// What flies, in ascending id.
    pub fn droplets(&self) -> &[Droplet] {
        &self.droplets
    }
    /// What lies, in ascending id.
    pub fn puddles(&self) -> &[Puddle] {
        &self.puddles
    }
    pub fn is_empty(&self) -> bool {
        self.droplets.is_empty() && self.puddles.is_empty()
    }
    /// Droplets, and puddles that slide or empty: what a step casts rays for.
    pub fn moving(&self) -> usize {
        let on = |p: &&Puddle| p.velocity != Vector::ZERO || p.empties.is_some();
        self.droplets.len() + self.puddles.iter().filter(on).count()
    }
    /// The droplets that met a surface in the last step.
    pub fn impacts(&self) -> &[Impact] {
        &self.impacts
    }
    /// Cubic metres of liquid.
    pub fn volume(&self) -> Real {
        self.droplets.iter().map(|d| d.volume).sum::<Real>()
            + self.puddles.iter().map(|p| p.volume).sum::<Real>()
    }
    /// Cubic metres in the widest puddle.
    pub fn full(&self) -> Real {
        PI * self.config.widest * self.config.widest * self.config.film
    }

    /// Adds a droplet and returns its id. Past the most there may be, the oldest goes.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidInput`] for values out of range; nothing is added.
    pub fn add(&mut self, desc: DropletDesc) -> Result<u32, Error> {
        if !desc.position.finite()
            || desc.position.abs().max_component() >= 1e9
            || !desc.velocity.finite()
            || !(desc.volume > 0.0 && desc.volume < 1e3)
            || !(desc.age >= 0.0 && desc.age.is_finite())
        {
            return Err(Error::InvalidInput);
        }
        if self.droplets.len() >= self.config.droplets {
            self.droplets.remove(0);
        }
        let id = self.id();
        let (speed, top) = (desc.velocity.length(), TOP_SPEED * self.unit);
        self.droplets.push(Droplet {
            id,
            position: desc.position,
            velocity: desc.velocity * (top / speed.max(top)),
            volume: desc.volume,
            age: desc.age,
            tag: desc.tag,
        });
        Ok(id)
    }

    fn id(&mut self) -> u32 {
        let id = self.next_id;
        self.next_id = id.wrapping_add(1);
        id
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
            || !(nozzle.volume > 0.0 && nozzle.volume < 1e3)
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
            let left = nozzle.velocity + side * (speed * nozzle.spread);
            let velocity = left + self.config.gravity * (self.unit * age);
            self.add(DropletDesc {
                position: nozzle.position + side * nozzle.radius + (left + velocity) * (0.5 * age),
                velocity,
                volume: nozzle.volume,
                age,
                tag: nozzle.tag,
            })?;
        }
        self.poured = total - count;
        Ok(())
    }

    /// Keeps the droplets `keep` says; it may change what it is shown.
    pub fn retain(&mut self, keep: impl FnMut(&mut Droplet) -> bool) {
        self.droplets.retain_mut(keep);
    }

    /// Keeps the puddles `keep` says: oil that burnt away is gone.
    pub fn retain_puddles(&mut self, keep: impl FnMut(&Puddle) -> bool) {
        self.puddles.retain(keep);
    }

    pub fn clear(&mut self) {
        self.droplets.clear();
        self.puddles.clear();
        self.impacts.clear();
        self.poured = 0.0;
    }

    /// Advances the liquid by `dt` seconds against `world` as it stands.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidInput`] for a `dt` outside `0..=1`, or a failed world query; the liquid
    /// is then as before.
    pub fn step(&mut self, world: &World, dt: f64) -> Result<(), Error> {
        if !(dt > 0.0 && dt <= 1.0) {
            return Err(Error::InvalidInput);
        }
        self.impacts.clear();
        self.spills.clear();
        let revision = world.static_revision();
        let changed = std::mem::replace(&mut self.static_revision, revision) != revision;
        if self.is_empty() {
            return Ok(());
        }
        self.before.0.clone_from(&self.droplets);
        self.before.1.clone_from(&self.puddles);
        let dt = dt as Real;
        let result = (self.slide(world, dt, changed)).and_then(|()| self.fly(world, dt));
        if result.is_err() {
            std::mem::swap(&mut self.droplets, &mut self.before.0);
            std::mem::swap(&mut self.puddles, &mut self.before.1);
            self.impacts.clear();
            return result;
        }
        let (config, unit, widens) = (self.config, self.unit, WIDENS * self.runs());
        self.droplets.retain(|d| d.age < config.lasts);
        self.puddles.retain_mut(|p| {
            p.age += dt;
            let wide = (p.volume / (PI * config.film)).sqrt().min(config.widest) * unit;
            p.radius += (wide - p.radius) * (widens * dt).min(1.0);
            p.depth = p.volume / (PI * (p.radius / unit) * (p.radius / unit)) * unit;
            p.volume > 0.0 && p.age < config.lasts
        });
        Ok(())
    }

    /// How fast a full puddle slides down a slope of this `sine`, m/s: gravity against the film's
    /// viscosity (Nusselt's `3 ν v / film²`) and its drag on the surface (`0.013 v² / film`).
    pub fn slides(&self, sine: Real) -> Real {
        let (film, viscosity) = (self.config.film, self.config.viscosity);
        let pull = sine * self.config.gravity.length();
        let (thick, fast) = (3.0 * viscosity / (film * film), DRAG / film);
        2.0 * pull / (thick + (thick * thick + 4.0 * fast * pull).sqrt()).max(1e-9)
    }

    /// How readily the liquid spreads and drains, against water's 1.
    fn runs(&self) -> Real {
        1.0 / (1.0 + self.config.viscosity / THICK)
    }

    /// Gravity along a surface of normal `n`; none where it holds a puddle.
    fn downhill(&self, n: Vector) -> Vector {
        let g = self.config.gravity * self.unit;
        let down = g - n * n.dot(g);
        if down.length() > LEVEL * g.length() {
            down
        } else {
            Vector::ZERO
        }
    }

    fn drips(&self, n: Vector) -> bool {
        -n.dot(self.config.gravity) < OVERHANG * self.config.gravity.length()
    }

    /// Puddles slide, and those at an edge or the foot of their slope empty there. One that lies
    /// still on a static body is only looked at when static geometry `changed`.
    fn slide(&mut self, world: &World, dt: Real, changed: bool) -> Result<(), Error> {
        let (filter, lift) = (self.config.filter, LIFT * self.unit);
        let pour = self.full() * self.runs() / POURS;
        for i in 0..self.puddles.len() {
            let mut p = self.puddles[i];
            if let Some(to) = p.empties {
                let volume = p.volume.min(pour);
                p.volume -= volume;
                self.puddles[i] = p;
                self.spills.push(Spill {
                    to,
                    volume,
                    age: p.age,
                    tag: p.tag,
                });
                continue;
            }
            let down = self.downhill(p.normal);
            let sine = down.length() / (self.config.gravity.length() * self.unit).max(1e-9);
            let flow = down.unit() * (self.slides(sine) * self.unit);
            let body = world.body(p.body);
            let held = body.is_some_and(|b| b.mass == 0.0 && !b.external);
            if flow == Vector::ZERO && held && !changed {
                continue;
            }
            let stands = body.map(|b| b.position);
            let ride = match (p.stood, stands) {
                (Some(before), Some(now)) => now - before,
                _ => Vector::ZERO,
            };
            p.stood = stands;
            let above = p.point + p.normal * lift;
            let way = flow * dt + ride;
            let falls = |point| Spot {
                point,
                normal: p.normal,
                body: None,
            };
            let met = ahead(world, filter, above, way + way.unit() * lift)?;
            let under = match met {
                Some(_) => None,
                None => ahead(world, filter, above + way, p.normal * (-2.0 * lift))?,
            };
            match (met, under) {
                // Something was put on it.
                (Some(hit), _) | (_, Some(hit)) if hit.starts_overlapping => p.volume = 0.0,
                (Some(hit), _) => {
                    p.empties = Some(Spot {
                        point: hit.point,
                        normal: hit.normal,
                        body: Some(hit.body),
                    });
                }
                (None, Some(hit)) if !self.drips(hit.normal) => {
                    if p.body != hit.body {
                        p.stood = None;
                    }
                    (p.body, p.point, p.normal) = (hit.body, hit.point, hit.normal);
                    p.velocity = way * (1.0 / dt);
                    if flow != Vector::ZERO && self.downhill(p.normal) == Vector::ZERO {
                        p.empties = Some(Spot {
                            point: hit.point,
                            normal: hit.normal,
                            body: Some(hit.body),
                        });
                    }
                }
                _ => p.empties = Some(falls(above + way)),
            }
            if p.empties.is_some() {
                p.velocity = Vector::ZERO;
            }
            self.puddles[i] = p;
        }
        let mut spills = std::mem::take(&mut self.spills);
        let result = spills.drain(..).try_for_each(|s| self.land(world, s));
        self.spills = spills;
        result
    }

    /// Droplets fly their parabolas until something is in the way.
    fn fly(&mut self, world: &World, dt: Real) -> Result<(), Error> {
        let g = self.config.gravity * self.unit;
        let mut flying = std::mem::take(&mut self.flying);
        std::mem::swap(&mut flying, &mut self.droplets);
        let mut result = Ok(());
        for mut d in flying.drain(..) {
            result = self.fly_one(world, dt, g, &mut d);
            if result.is_err() {
                break;
            }
        }
        flying.clear();
        self.flying = flying;
        // What overflowed an edge meanwhile is newer than what flies on.
        self.droplets.sort_unstable_by_key(|d| d.id);
        result
    }

    fn fly_one(
        &mut self,
        world: &World,
        dt: Real,
        g: Vector,
        d: &mut Droplet,
    ) -> Result<(), Error> {
        let way = (d.velocity + g * (0.5 * dt)) * dt;
        d.age += dt;
        let Some(hit) = ahead(world, self.config.filter, d.position, way)? else {
            d.position += way;
            d.velocity += g * dt;
            self.droplets.push(*d);
            return Ok(());
        };
        if hit.starts_overlapping {
            return Ok(());
        }
        self.impacts.push(Impact {
            particle: d.id,
            body: hit.body,
            child: hit.child,
            point: hit.point,
            normal: hit.normal,
            velocity: d.velocity - hit.support_velocity,
            mass: d.volume * self.config.density,
            tag: d.tag,
        });
        if self.drips(hit.normal) {
            d.position = hit.point + hit.normal * (LIFT * self.unit);
            d.velocity = hit.support_velocity;
            self.droplets.push(*d);
            return Ok(());
        }
        self.land(
            world,
            Spill {
                to: Spot {
                    point: hit.point,
                    normal: hit.normal,
                    body: Some(hit.body),
                },
                volume: d.volume,
                age: d.age,
                tag: d.tag,
            },
        )
    }

    /// Liquid lies down: in the puddle there; if that is full, beside it, straight on past the
    /// full ones, down a step or over an edge; if there is none, as a new one.
    fn land(&mut self, world: &World, spill: Spill) -> Result<(), Error> {
        let Spill {
            mut to,
            volume,
            age,
            tag,
        } = spill;
        let (filter, unit) = (self.config.filter, self.unit);
        let (lift, widest) = (LIFT * unit, self.config.widest * unit);
        let mut out = Vector::ZERO;
        for hop in 0..=HOPS {
            let Some(body) = to.body else {
                let id = self.id();
                if self.droplets.len() >= self.config.droplets {
                    self.droplets.remove(0);
                }
                self.droplets.push(Droplet {
                    id,
                    position: to.point,
                    velocity: out * (0.5 * unit),
                    volume,
                    age,
                    tag,
                });
                return Ok(());
            };
            let full = self.full();
            let there = (self.puddles.iter().enumerate())
                .filter(|(_, p)| p.tag == tag && p.body == body && p.empties.is_none())
                .filter(|(_, p)| p.normal.dot(to.normal) > FLAT)
                .map(|(i, p)| {
                    let over = p.volume + volume > full;
                    (over, (p.point - to.point).length(), i)
                })
                .filter(|&(_, gap, _)| gap <= widest)
                .min_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
            let Some((over, _, i)) = there else {
                self.puddle(to, body, volume, age, tag);
                return Ok(());
            };
            let p = &mut self.puddles[i];
            if !over || hop == HOPS {
                p.volume += volume;
                p.point += (to.point - p.point) * (volume / p.volume);
                p.age = p.age.min(age);
                return Ok(());
            }
            let (n, middle) = (p.normal, p.point);
            if out == Vector::ZERO {
                self.overflows = self.overflows.wrapping_add(1);
                let (x, y) = disc(self.overflows, 40);
                let (u, v) = frame(n);
                let down =
                    self.downhill(n) * (2.0 / (self.config.gravity.length() * unit).max(1e-9));
                out = (u * x + v * y + down).unit();
            }
            out = (out - n * n.dot(out)).unit();
            let above = middle + n * lift;
            let mut way = out * (BESIDE * widest);
            if let Some(hit) = ahead(world, filter, above, way)? {
                way = hit.point - out * lift - above;
                out -= hit.normal * (2.0 * out.dot(hit.normal));
            }
            let floor = ahead(world, filter, above + way, n * -(lift + STEP * unit))?;
            to = match floor {
                Some(hit) if !hit.starts_overlapping && !self.drips(hit.normal) => Spot {
                    point: hit.point,
                    normal: hit.normal,
                    body: Some(hit.body),
                },
                _ => Spot {
                    point: above + way,
                    normal: n,
                    body: None,
                },
            };
        }
        Ok(())
    }

    fn puddle(&mut self, at: Spot, body: BodyId, volume: Real, age: Real, tag: u32) {
        if self.config.puddles == 0 {
            return;
        }
        if self.puddles.len() >= self.config.puddles {
            self.puddles.remove(0);
        }
        let id = self.id();
        let radius = libm::cbrtf(volume * 0.75 / PI) * self.unit;
        self.puddles.push(Puddle {
            id,
            body,
            point: at.point,
            normal: at.normal,
            velocity: Vector::ZERO,
            radius: radius.min(self.config.widest * self.unit),
            depth: 0.0,
            volume,
            age,
            tag,
            stood: None,
            empties: None,
        });
    }
}
