//! The batch whose moves are found side by side ([`World::move_characters_parallel`]).
//!
//! A batch runs in rounds. Each round finds every open move against the world as it stands when
//! the round begins ([`World::plan_move`], read-only, on any number of threads), then takes the
//! moves in body order on the calling thread and commits those that nothing committed before
//! them in the same round stands in the way of. The others stay open and are found again next
//! round, now against the new positions. The rounds, their order and what they commit follow
//! from the inputs alone, never from which thread found what.

use super::{CharacterMove, CharacterMoveResult, Entry, Hits, Plan};
use crate::approximate::{Body, BodyId, Error, QueryFilter, Real, Shape, Vector as V, World};

/// Moves found by one job, at least: about 50 microseconds of work, well above what handing a
/// job to a thread costs.
const JOB: usize = 6;
/// The most jobs a round is cut into, each with query buffers of its own.
const JOBS: usize = 128;
/// So few open moves are found one after another, each against the last one's outcome.
const TAIL: usize = 4;
/// After this many rounds the open moves are found one after another too. A round always commits
/// its first move and in a dense crowd most of them, so this only bounds contrived chains.
const ROUNDS: usize = 8;
/// The part of a character's offset that a committed move keeps to a character that moved
/// earlier in its round; to all others it keeps the whole offset.
const KEEP: Real = 0.9;
/// Horizontal part of a capsule's axis up to which it counts as upright.
const UPRIGHT: Real = 1e-4;

/// Scratch of a parallel batch, kept between calls so a warm batch allocates nothing.
#[derive(Clone, Debug, Default)]
pub(super) struct Rounds {
    /// The moves not committed yet, in body order.
    open: Vec<Entry>,
    /// What this round found for each open move.
    found: Vec<Found>,
    /// Query buffers, one per job.
    hits: Vec<Hits>,
    /// Whether each batch entry overlaps another character before anyone moves.
    overlapping: Vec<bool>,
    /// The current round, counted over all batches.
    round: u64,
    /// The latest round each character moved or was pushed in, by body slot.
    moved: Vec<u64>,
}

#[derive(Clone, Debug)]
struct Found {
    plan: Plan,
    outcome: Result<(), Error>,
}

impl Rounds {
    pub fn capacity_bytes(&self) -> usize {
        use crate::approximate::bookkeeping::bytes;
        bytes(&self.open)
            + bytes(&self.found)
            + self
                .found
                .iter()
                .map(|f| f.plan.capacity_bytes())
                .sum::<usize>()
            + bytes(&self.hits)
            + self.hits.iter().map(Hits::capacity_bytes).sum::<usize>()
            + bytes(&self.overlapping)
            + bytes(&self.moved)
    }

    fn moved_this_round(&self, id: BodyId) -> bool {
        self.moved.get(id.slot() as usize) == Some(&self.round)
    }

    fn set_moved(&mut self, id: BodyId) {
        let slot = id.slot() as usize;
        if slot >= self.moved.len() {
            self.moved.resize(slot + 1, 0);
        }
        self.moved[slot] = self.round;
    }
}

/// Runs `job` on every chunk of `outputs` with the matching chunk of `entries` and query
/// buffers of its own: on the current rayon thread pool with the `parallel` feature, else (and
/// with `work-counters`, which count per thread) one after another.
fn for_each_job<T: Send>(
    entries: &[Entry],
    outputs: &mut [T],
    hits: &mut Vec<Hits>,
    job: impl Fn(&[Entry], &mut [T], &mut Hits) + Sync,
) {
    let size = entries.len().div_ceil(JOBS).max(JOB);
    let jobs = entries.len().div_ceil(size);
    if hits.len() < jobs {
        hits.resize_with(jobs, Hits::default);
    }
    #[cfg(feature = "parallel")]
    if jobs > 1 && !cfg!(feature = "work-counters") {
        use rayon::prelude::*;
        entries
            .par_chunks(size)
            .zip(outputs.par_chunks_mut(size))
            .zip(hits.par_iter_mut())
            .for_each(|((entries, outputs), hits)| job(entries, outputs, hits));
        return;
    }
    for ((entries, outputs), hits) in entries.chunks(size).zip(outputs.chunks_mut(size)).zip(hits) {
        job(entries, outputs, hits);
    }
}

/// The least distance between the axes of two upright capsules, the first passing from `from`
/// to `to` relative to the second. `height` is the sum of their half segments.
fn closest(from: V, to: V, height: Real) -> Real {
    let leg = to - from;
    let distance = |t: Real| {
        let at = from + leg * t;
        let rise = (at.1.abs() - height).max(0.0);
        V(at.0, rise, at.2).length()
    };
    // The squared distance is a parabola along each part of the leg: beside the other's axis,
    // above its top and below its bottom. The least one is at a part's vertex or end.
    let flat = V(leg.0, 0.0, leg.2);
    let vertex = |to: V, along: V| -(from - to).dot(along) / along.dot(along);
    let (top, bottom) = (V(0.0, height, 0.0), V(0.0, -height, 0.0));
    [
        vertex(V::ZERO, flat),
        vertex(top, leg),
        vertex(bottom, leg),
        (height - from.1) / leg.1,
        (-height - from.1) / leg.1,
    ]
    .into_iter()
    .filter(|t| *t > 0.0 && *t < 1.0)
    .map(distance)
    .fold(distance(0.0).min(distance(1.0)), Real::min)
}

/// Half segment and radius of an upright capsule.
fn upright(body: &Body) -> Option<(Real, Real)> {
    let Shape::Capsule {
        half_segment,
        radius,
    } = body.shape
    else {
        return None;
    };
    let axis = body.orientation.rotate(V::Y);
    (axis.0.abs().max(axis.2.abs()) <= UPRIGHT).then_some((half_segment, radius))
}

impl World {
    /// Moves characters by their desired translations as [`Self::move_characters`] does, with
    /// the same solver, but finds the moves side by side: every character is resolved against
    /// the others where they stood when the batch began, not where earlier movers went.
    ///
    /// Then the moves are applied in body order. One that would come too close to a character
    /// that has just moved, or whose character was itself just pushed, is not applied; it is
    /// resolved again against the new positions, with all others left over. So no two
    /// characters run into or pass through each other, whichever moves first, and characters
    /// that meet are kept apart as in a sequential batch: by at least nine tenths of their
    /// [`CharacterSettings::offset`](super::CharacterSettings::offset).
    ///
    /// The outcome depends only on the world and the moves, bit for bit: not on the order of
    /// `moves` (given one move per character), the number of threads, or whether the `parallel`
    /// feature is on. With the feature, the current rayon thread pool is used (`ThreadPool::install`
    /// chooses another); without it everything runs on the calling thread.
    ///
    /// Outcomes differ from [`Self::move_characters`] where characters meet: a follower in
    /// touch with the one ahead sees it where it was, not already gone. Batches of one world
    /// may use either.
    pub fn move_characters_parallel(
        &mut self,
        moves: &[CharacterMove],
        out: &mut Vec<CharacterMoveResult>,
    ) -> Result<(), Error> {
        crate::work::add(crate::work::Counter::CharacterBatches, 1);
        crate::work::add(crate::work::Counter::CharacterMoves, moves.len() as u64);
        out.clear();
        let mut rounds = std::mem::take(&mut self.characters.rounds);
        let result = self.with_batch(moves, |world, batch, separation| {
            world.find_overlapping(moves, batch, &mut rounds);
            let overlapping = Some(&rounds.overlapping[..]);
            world.separate_characters(moves, batch, separation, overlapping)?;
            out.resize(moves.len(), CharacterMoveResult::none(BodyId::NONE));
            world.run_rounds(moves, batch, separation, &mut rounds, out)
        });
        self.characters.rounds = rounds;
        result?;
        self.report_pushes(out);
        Ok(())
    }

    /// Tells for every entry whether separation has anything to do for it before anyone moves.
    fn find_overlapping(&self, moves: &[CharacterMove], batch: &[Entry], rounds: &mut Rounds) {
        let Rounds {
            overlapping, hits, ..
        } = rounds;
        overlapping.clear();
        overlapping.resize(batch.len(), false);
        let generation = self.bookkeeping.generation;
        let unclear = |entry: &Entry| !self.characters.is_clear(moves[entry.1].body, generation);
        if !batch.iter().any(unclear) {
            return;
        }
        for_each_job(batch, overlapping, hits, |entries, overlapping, hits| {
            for (entry, overlaps) in entries.iter().zip(overlapping) {
                // A failed query is left to the separation, which reports it.
                *overlaps = unclear(entry)
                    && (self.separation_hits(moves[entry.1].body, hits).is_err()
                        || hits
                            .iter()
                            .any(|h| h.separation < 0.0 && self.characters.contains(h.body)));
            }
        });
    }

    fn run_rounds(
        &mut self,
        moves: &[CharacterMove],
        batch: &[Entry],
        separation: &[V],
        rounds: &mut Rounds,
        out: &mut [CharacterMoveResult],
    ) -> Result<(), Error> {
        rounds.open.clear();
        rounds.open.extend_from_slice(batch);
        if rounds.found.len() < batch.len() {
            rounds.found.resize_with(batch.len(), || Found {
                plan: Plan::default(),
                outcome: Ok(()),
            });
        }
        for _ in 0..ROUNDS {
            if rounds.open.len() <= TAIL {
                break;
            }
            let Rounds {
                open, found, hits, ..
            } = rounds;
            let world = &*self;
            for_each_job(open, &mut found[..open.len()], hits, |open, found, hits| {
                for (&(_, n, state), found) in open.iter().zip(found) {
                    found.outcome = world.plan_move(&moves[n], state, hits, &mut found.plan);
                }
            });

            rounds.round += 1;
            let mut left = 0;
            let mut last = None;
            for k in 0..rounds.open.len() {
                let entry = rounds.open[k];
                let (order, n, _) = entry;
                rounds.found[k].outcome?;
                // The second move of a character that has two follows from the first.
                let repeated = last.replace(order) == Some(order);
                if repeated || !self.stands_free(&rounds.found[k].plan, rounds) {
                    rounds.open[left] = entry;
                    left += 1;
                    continue;
                }
                let plan = &mut rounds.found[k].plan;
                self.commit_move(plan)?;
                out[n] = plan.result;
                out[n].depenetration += separation[n];
                let id = plan.result.body;
                let moved = plan.path.first() != plan.path.last();
                for p in 0..rounds.found[k].plan.pushes.len() {
                    let pushed = rounds.found[k].plan.pushes[p].body;
                    rounds.set_moved(pushed);
                }
                if moved {
                    rounds.set_moved(id);
                }
            }
            rounds.open.truncate(left);
        }
        self.move_in_turn(moves, &rounds.open, separation, out)
    }

    /// Whether `plan` still holds after the moves already committed this round: its character
    /// and those it pushes are where it found them, and none of their paths comes too close to
    /// a character that moved.
    fn stands_free(&self, plan: &Plan, rounds: &Rounds) -> bool {
        let id = plan.result.body;
        if rounds.moved_this_round(id)
            || plan
                .pushes
                .iter()
                .any(|push| rounds.moved_this_round(push.body))
        {
            return false;
        }
        self.path_free(id, &plan.path, rounds)
            && plan
                .pushes
                .iter()
                .all(|push| self.path_free(push.body, &[push.from, push.to], rounds))
    }

    /// Whether character `id`, passing along `path` from where it stands, stays clear of every
    /// character that moved this round: at least [`KEEP`] of its offset away, or no closer than
    /// it already was.
    fn path_free(&self, id: BodyId, path: &[V], rounds: &Rounds) -> bool {
        let (Some(&start), Some(state), Ok(i)) =
            (path.first(), self.characters.get(id), self.index(id))
        else {
            return true;
        };
        if path.iter().all(|&at| at == start) {
            return true;
        }
        let body = &self.bodies[i];
        let (min, max) = path
            .iter()
            .fold((start, start), |(lo, hi), &at| (lo.min(at), hi.max(at)));
        let offset = state.settings.offset;
        let room = V(offset, offset, offset);
        let (lo, hi) = body.cached_bounds;
        let (lo, hi) = (lo + (min - start) - room, hi + (max - start) + room);
        let excluded = self.characters.exclude(id);
        let own = upright(body);
        let mut free = true;
        let nodes = self.query_tree.visit_moving_aabb(
            spatial_kernels::Aabb {
                min: [lo.0, lo.1, lo.2],
                max: [hi.0, hi.1, hi.2],
            },
            |leaf| {
                let other = &self.bodies[self.slot_index(leaf.id)];
                if !free
                    || other.id == id
                    || !rounds.moved_this_round(other.id)
                    || excluded == Some(other.id)
                    || !QueryFilter::default().admits(other)
                {
                    return;
                }
                let (Some((half, radius)), Some((other_half, other_radius))) =
                    (own, upright(other))
                else {
                    // A tilted capsule: resolved again rather than measured here.
                    free = false;
                    return;
                };
                let height = half + other_half;
                let from = start - other.position;
                let least =
                    (radius + other_radius + KEEP * offset).min(closest(from, from, height));
                free = path.windows(2).all(|leg| {
                    closest(leg[0] - other.position, leg[1] - other.position, height) >= least
                });
            },
        );
        crate::work::add(crate::work::Counter::TreeNodes, nodes as u64);
        free
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The closest approach of two capsule axes agrees with a dense sampling of the leg.
    #[test]
    fn closest_is_the_least_sampled_distance() {
        let at = |k: usize| {
            let c = |n: usize| ((k * n) % 101) as Real / 25.0 - 2.0;
            V(c(37), c(53) * 1.5, c(71))
        };
        for k in 0..2000 {
            let (from, to) = (at(k), if k % 50 == 0 { at(k) } else { at(k * 7 + 13) });
            let height = 0.25 * (k % 7) as Real;
            let sampled = (0..=2000)
                .map(|n| {
                    let p = from + (to - from) * (n as Real / 2000.0);
                    V(p.0, (p.1.abs() - height).max(0.0), p.2).length()
                })
                .fold(Real::INFINITY, Real::min);
            let exact = closest(from, to, height);
            assert!(
                exact <= sampled + 1e-5 && sampled <= exact + 3e-3,
                "{from:?} to {to:?} at {height}: {exact}, sampled {sampled}"
            );
        }
    }
}
