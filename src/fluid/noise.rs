//! Deterministic scatter: hashes of integers and a smooth, divergence-free eddy field, in plain
//! arithmetic so every target agrees.

use crate::approximate::{Real, Vector};

/// `splitmix64`'s finalizer over a counter and a lane.
pub(super) fn bits(n: u32, lane: u32) -> u32 {
    let mut z = ((u64::from(n) << 32) | u64::from(lane)).wrapping_add(0x9e37_79b9_7f4a_7c15);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    (z ^ (z >> 31)) as u32
}

/// In `0.0..1.0`.
pub(super) fn unit(n: u32, lane: u32) -> Real {
    (bits(n, lane) >> 8) as Real / 16_777_216.0
}

/// A point of the unit disc's plane: uniform over the disc, by rejection over a few lanes.
pub(super) fn disc(n: u32, lane: u32) -> (Real, Real) {
    for k in 0..8 {
        let (x, y) = (
            2.0 * unit(n, lane + 2 * k) - 1.0,
            2.0 * unit(n, lane + 2 * k + 1) - 1.0,
        );
        if x * x + y * y <= 1.0 {
            return (x, y);
        }
    }
    (0.0, 0.0)
}

/// Two unit vectors that complete `n` (unit) to a frame.
pub(super) fn frame(n: Vector) -> (Vector, Vector) {
    let other = if n.0.abs() < 0.6 {
        Vector::X
    } else {
        Vector::Z
    };
    let u = n.cross(other).unit();
    (u, n.cross(u))
}

/// The gradient of smooth value noise at `p` (lattice of 1, values in −1..1).
fn slope(p: Vector, lane: u32) -> Vector {
    let base = [p.0.floor(), p.1.floor(), p.2.floor()];
    let f = [p.0 - base[0], p.1 - base[1], p.2 - base[2]];
    let c = base.map(|x| x as i32);
    let u = f.map(|t| t * t * (3.0 - 2.0 * t));
    let du = f.map(|t| 6.0 * t * (1.0 - t));
    let mut g = Vector::ZERO;
    for corner in 0..8u32 {
        let o = [corner & 1, (corner >> 1) & 1, corner >> 2];
        let at: [i32; 3] = std::array::from_fn(|i| c[i].wrapping_add(o[i] as i32));
        let n = (at[0] as u32).wrapping_mul(0x8da6_b343)
            ^ (at[1] as u32).wrapping_mul(0xd816_3841)
            ^ (at[2] as u32).wrapping_mul(0xcb1a_b31f);
        let value = 2.0 * unit(n, lane) - 1.0;
        let w = |i: usize| if o[i] == 1 { u[i] } else { 1.0 - u[i] };
        let d = |i: usize| if o[i] == 1 { du[i] } else { -du[i] };
        g += Vector(d(0) * w(1) * w(2), w(0) * d(1) * w(2), w(0) * w(1) * d(2)) * value;
    }
    g
}

/// Eddies of size 1 at `p`: the curl of a noise potential, so parcels carried by it swirl round
/// each other without gathering anywhere. About unit speed.
pub(super) fn eddy(p: Vector) -> Vector {
    let (a, b, c) = (slope(p, 11), slope(p, 12), slope(p, 13));
    Vector(c.1 - b.2, a.2 - c.0, b.0 - a.1) * 0.8
}
