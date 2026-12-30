# Fluids

`physics_engine::fluid` simulates liquids and gases that a game pours, sprays, boils and vents: acid
from a gun, water down steps, blood, steam from a pipe, smoke. A `Liquid` is a set of droplets, a `Gas`
a set of parcels. Both step **beside** a `World`: they read its surfaces through its queries and never
change it. What they do to bodies is the game's to decide from what they report. The way fluids are
modelled here is [D9](technical-decisions.md).

```rust
use physics_engine::approximate::{Body, Config, Shape, Vector as V, World};
use physics_engine::fluid::{Gas, GasConfig, Liquid, LiquidConfig, Nozzle, Substance};

let mut world = World::new(Config::default())?;
world.add_body(Body::new(Shape::HalfSpace, V::ZERO, 0.0))?;

let acid = Substance { viscosity: 6.0, boils_at: None, ..Substance::default() };
let mut liquid = Liquid::new(&world, LiquidConfig::default(), &[acid, Substance::default()])?;
let mut steam = Gas::new(&world, GasConfig::default())?;

for _ in 0..60 {
    let nozzle = Nozzle {
        position: V(0.0, 1.5, 0.0),
        velocity: V(8.0, 0.0, 0.0),
        radius: 0.03,
        spread: 0.02,
        rate: 120.0, // droplets a second: here 15 litres
        substance: 0,
        temperature: None,
        tag: 7, // who poured it
    };
    liquid.pour(&nozzle, 1.0 / 60.0)?;
    liquid.step(&world, 1.0 / 60.0)?;
    steam.add_vapour(liquid.vapour())?;
    steam.step(&world, 1.0 / 60.0)?;
}
for hit in liquid.impacts() { /* a droplet met `hit.body`: damage, sound, a hiss */ }
# Ok::<(), physics_engine::approximate::Error>(())
```

## Liquid

A droplet holds `spacing³` of liquid (0.05 scene metres: an eighth of a litre) and less as it dries.

- **In the air** droplets are position-based fluid particles (Macklin and Müller 2013): a density
  constraint keeps the liquid from being squeezed, cohesion draws a jet into drops, neighbours share
  their motion by the substance's viscosity.
- **On a surface** a droplet is a patch of film. The film's depth is the liquid within reach over the
  area it covers, and the droplets of one surface push each other apart by the difference in depth, as
  in shallow water, until the liquid stands `film` deep (8 mm). So a splash spreads into a puddle,
  runs down slopes and walls against friction and adhesion, gathers in hollows and pours over edges.
- **Contact** is a ray along each droplet's way, so a fast jet does not pass through a thin wall, and an
  overlap test only near bodies that move. A droplet that arrives fast throws off part of its speed
  (`splash`).
- **Rest**: a droplet that lies still sleeps and casts no more rays. A moving body, a neighbour in
  motion, `blast`, or the loss of its surface wakes it.
- **Heat**: `heat` warms droplets in a ball, `Droplet::temperature` can be set through `retain`, and a
  substance past `boils_at` gives off `vapour` against its latent heat. `evaporation` dries puddles.

A `Substance` says how a liquid behaves: `viscosity` is how fast neighbouring droplets take each other's
velocity (1/s: 2 for water, 200 for slime), `friction` how fast a surface stops a film (1/s, so it runs
down a slope of angle a at `g · sin(a) / friction`). Several substances share a `Liquid` and push each
other.

## Gas

A parcel is a round thermal (Morton, Taylor and Turner 1956): lighter than the air by its warmth and its
vapour, it rises, takes in air as it goes, and so widens, slows and cools. Parcels carry their
neighbours along, make room for each other, and are stirred by a divergence-free noise. A surface
turns them aside; the warm layer under a ceiling runs out along it and leaves by any opening.
Condensation on surfaces is reported (`condensate`), and steam turns invisible as dry air takes it up;
with `dryness: 0` it is smoke.

`Parcel::extinction` (1/m) is what a renderer draws: light crossing `x` metres keeps
`exp(−extinction · x)`.

## Units, determinism, cost

- Lengths are scene units and follow `Config::length_unit`; gravity, wind and speeds *in the config* are
  metres. The world's own gravity is not read, because games that integrate their characters themselves
  leave it zero.
- The same calls give the same bits on one build and target, for a clone too, and the pinned
  [cross-target hash](numerics.md#portable-float-math-576) covers a jet and its steam. `Liquid` and `Gas` are
  `Clone`; they are not part of a world checkpoint.
- A step that fails (a query that found no answer) leaves the fluid as it was.
- Work follows the droplets in motion: one or two rays each per substep and their neighbours, neither the
  size of the world nor the puddles at rest (`liquid-step` in `.performance/contract.json`). The step
  passes once over the world's bodies to find those that move.
- `capacity` bounds both; past it the oldest go.

## What it is not

Fluids do not push bodies: a body floats by its `Medium`, and a game that wants a jet to shove a crate
applies the impulse from `impacts`. A deep pool is better as a `Medium` with a drawn surface than as
droplets. Pressure does not travel through a closed pipe.
