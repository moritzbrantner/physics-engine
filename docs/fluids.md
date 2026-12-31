# Fluids

`physics_engine::fluid` simulates liquids and gases that a game pours, sprays and vents: acid from a
gun, water down steps, blood, steam from a pipe, smoke. A `Liquid` is droplets and the puddles they
leave, a `Gas` a set of parcels. Both step **beside** a `World`: they read its surfaces through its
queries and never change it. What they do to bodies is the game's to decide from what they report. The way
fluids are modelled here is [D9](technical-decisions.md).

```rust
use physics_engine::approximate::{Body, Config, Shape, Vector as V, World};
use physics_engine::fluid::{Gas, GasConfig, Liquid, LiquidConfig, Nozzle, ParcelDesc};

let mut world = World::new(Config::default())?;
world.add_body(Body::new(Shape::HalfSpace, V::ZERO, 0.0))?;

let mut acid = Liquid::new(&world, LiquidConfig { viscosity: 3e-4, lasts: 11.0, ..Default::default() })?;
let mut steam = Gas::new(&world, GasConfig::default())?;

for _ in 0..60 {
    let nozzle = Nozzle {
        position: V(0.0, 1.5, 0.0),
        velocity: V(8.0, 0.0, 0.0),
        radius: 0.03,
        spread: 0.02,
        rate: 60.0,       // droplets a second
        volume: 0.000_25, // of a quarter of a litre
        tag: 7,           // who poured it
    };
    acid.pour(&nozzle, 1.0 / 60.0)?;
    acid.step(&world, 1.0 / 60.0)?;
    for hit in acid.impacts() {
        // A droplet met `hit.body`: damage, a sound, a wisp of steam.
        steam.add(ParcelDesc {
            position: hit.point + hit.normal * 0.1,
            velocity: V::Y,
            radius: 0.1,
            temperature: 370.0,
            load: 0.002,
            tag: hit.tag,
        })?;
    }
    steam.step(&world, 1.0 / 60.0)?;
}
# Ok::<(), physics_engine::approximate::Error>(())
```

## Liquid

The model is as simple as spilt liquid allows: no droplet knows another.

- **A droplet** flies its parabola until a ray along its way meets a surface. It does not splash. `impacts`
  reports what it met; under a ceiling it drops off again.
- **A puddle** is a disc on one surface, `film` deep (8 mm) and up to `widest` (0.4 m) in radius. What lands
  within that distance of its middle joins it. What lands on a full one lies down at its rim, past the full
  ones, down a step, or over the edge, so a pool is several puddles and spreads as more is poured.
- **On a slope** or a wall a puddle slides, as fast as `viscosity` (m²/s) lets a film this deep: water 2.4 m/s down
  a wall, olive oil 1.4 m/s, honey 3 cm/s (`Liquid::slides`). Where the slope ends, at another surface or an
  edge, it stops and empties there, water a sixteenth of a full puddle a step.
- **Viscosity** also slows how fast a puddle takes its width and empties: half as fast as water at 1e-3 m²/s. The
  thicker the liquid, the longer it stands as a mound.
- **At rest** it costs nothing until static geometry changes. On a body that moves it rides along.
- Liquid is gone after `lasts` seconds, or when the game takes a puddle away (`Liquid::retain_puddles`: oil that
  burnt). Liquid of different `tag`s does not mix.

With `puddles: 0` droplets vanish where they land: a jet that is only drawn.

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
  [cross-target hash](numerics.md#portable-float-math-576) covers a jet and steam. `Liquid` and `Gas` are
  `Clone`; they are not part of a world checkpoint.
- A step that fails (a query that found no answer) leaves the fluid as it was.
- A liquid's work follows what moves: a ray for each droplet, two for each puddle that slides, neither the
  size of the world nor the puddles at rest (`liquid-step` in `.performance/contract.json`).
- `droplets`, `puddles` and the gas's `capacity` bound them; past those the oldest go.

## What it is not

Fluids do not push bodies: a body floats by its `Medium`, and a game that wants a jet to shove a crate
applies the impulse from `impacts`. A deep pool is better as a `Medium` with a drawn surface than as
droplets. Pressure does not travel through a closed pipe. Droplets do not splash, hold
together or push each other, and liquid does not boil: a game that wants steam adds parcels.
