//! Liquids and gases as particles that collide with an [`approximate::World`](crate::approximate).
//!
//! - [`Liquid`]: droplets that fly, splash, merge into an incompressible body of liquid, spread
//!   over a floor down to a film, run down slopes and walls, pour off ledges, evaporate and boil.
//! - [`Gas`]: warm parcels of steam or smoke that rise by their buoyancy, take in the air they
//!   pass, spread under ceilings, find openings, cool, thin out and condense on what they touch.
//!
//! Both step *beside* the world, not inside it: a step reads the world's geometry through its
//! queries and changes nothing there, so a world with a fluid in it steps, checkpoints and
//! queries exactly as one without. What a fluid does to bodies is reported ([`Impact`]) and left
//! to the consumer. Cloning a fluid is its snapshot: the clone continues bit for bit.
//!
//! Settings are metric and scaled by the world's `length_unit` once; positions, velocities and
//! sizes are in scene units, as a body's are. The arithmetic takes no platform libm, so native
//! and WASM builds agree. See docs/fluids.md.

mod gas;
mod grid;
mod liquid;
mod noise;
mod touch;

pub use gas::{Condensate, Gas, GasConfig, Parcel, ParcelDesc};
pub use liquid::{Droplet, DropletDesc, Liquid, LiquidConfig, Nozzle, Substance, Vapour};
pub use touch::{Impact, Support};
