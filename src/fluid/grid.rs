//! A hashed uniform grid over particle positions, rebuilt every substep without allocating.

use crate::approximate::{Real, Vector};

/// Particles bucketed by the hash of their cell. Buckets hold particles in index order, so what a
/// visit yields, and in which order, depends on the positions alone.
#[derive(Clone, Debug, Default)]
pub(super) struct Grid {
    cell: Real,
    mask: u32,
    /// `starts[b]..starts[b + 1]` are bucket `b`'s entries.
    starts: Vec<u32>,
    entries: Vec<([i32; 3], u32)>,
}

fn cell_of(p: Vector, size: Real) -> [i32; 3] {
    [p.0, p.1, p.2].map(|x| (x / size).floor() as i32)
}

fn hash([x, y, z]: [i32; 3]) -> u32 {
    let h = (x as u32).wrapping_mul(0x8da6_b343)
        ^ (y as u32).wrapping_mul(0xd816_3841)
        ^ (z as u32).wrapping_mul(0xcb1a_b31f);
    h ^ (h >> 15)
}

impl Grid {
    /// Holds the particles `chosen` (ascending indices into `at`), in cells of `cell`.
    pub fn rebuild(
        &mut self,
        cell: Real,
        at: &[Vector],
        chosen: impl Iterator<Item = u32> + Clone,
    ) {
        let count = chosen.clone().count();
        let buckets = (count * 2).next_power_of_two().max(16);
        self.cell = cell;
        self.mask = buckets as u32 - 1;
        self.starts.clear();
        self.starts.resize(buckets + 1, 0);
        self.entries.clear();
        self.entries.resize(count, ([0; 3], 0));
        let mask = self.mask;
        let bucket = |i: u32| (hash(cell_of(at[i as usize], cell)) & mask) as usize;
        for i in chosen.clone() {
            self.starts[bucket(i) + 1] += 1;
        }
        for b in 0..buckets {
            self.starts[b + 1] += self.starts[b];
        }
        // Fill from the back of each bucket, highest index first, so `starts` ends up as each
        // bucket's start and its entries ascend.
        for i in chosen {
            let b = bucket(i);
            let slot = self.starts[b] as usize;
            self.entries[slot] = (cell_of(at[i as usize], cell), i);
            self.starts[b] += 1;
        }
        for b in (1..=buckets).rev() {
            self.starts[b] = self.starts[b - 1];
        }
        self.starts[0] = 0;
    }

    /// Every held particle in the cells that `min..=max` meets.
    pub fn visit(&self, min: Vector, max: Vector, mut found: impl FnMut(u32)) {
        if self.entries.is_empty() {
            return;
        }
        let (lo, hi) = (cell_of(min, self.cell), cell_of(max, self.cell));
        let span = |i: usize| i64::from(hi[i]) - i64::from(lo[i]) + 1;
        // A box over more cells than there are particles: look at the particles instead.
        if (0..3).any(|i| span(i) > 64)
            || span(0) * span(1) * span(2) > self.entries.len() as i64 * 4 + 64
        {
            for &(c, i) in &self.entries {
                if (0..3).all(|k| lo[k] <= c[k] && c[k] <= hi[k]) {
                    found(i);
                }
            }
            return;
        }
        for x in lo[0]..=hi[0] {
            for y in lo[1]..=hi[1] {
                for z in lo[2]..=hi[2] {
                    let c = [x, y, z];
                    let b = (hash(c) & self.mask) as usize;
                    for &(cell, i) in
                        &self.entries[self.starts[b] as usize..self.starts[b + 1] as usize]
                    {
                        if cell == c {
                            found(i);
                        }
                    }
                }
            }
        }
    }

    /// Every held particle that may lie within `reach` of `p`.
    pub fn near(&self, p: Vector, reach: Real, found: impl FnMut(u32)) {
        let r = Vector(reach, reach, reach);
        self.visit(p - r, p + r, found);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fluid::noise::unit;

    #[test]
    fn finds_what_a_full_scan_finds_once_each() {
        let at: Vec<Vector> = (0..400)
            .map(|i| Vector(unit(i, 0), unit(i, 1), unit(i, 2)) * 6.0 - Vector(3.0, 3.0, 3.0))
            .collect();
        let mut grid = Grid::default();
        grid.rebuild(0.5, &at, (0..400).filter(|i| i % 3 != 0));
        for p in &at {
            let mut found = Vec::new();
            grid.near(*p, 0.5, |j| {
                if (at[j as usize] - *p).length() < 0.5 {
                    found.push(j);
                }
            });
            found.sort_unstable();
            let all: Vec<u32> = (0..400u32)
                .filter(|j| j % 3 != 0 && (at[*j as usize] - *p).length() < 0.5)
                .collect();
            assert_eq!(found, all);
        }
    }
}
