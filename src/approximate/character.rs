//! Kinematic character movement (consumer capability C4/C5): collide-and-slide for upright
//! capsules, moved only through the batched [`World::move_characters`].
//!
//! A character is an ordinary capsule body marked `external` (kinematic); the World keeps its
//! settings and support state. Motion keeps a gap of `offset` to everything it touches, so a
//! character pushing into a wall, a ceiling or its floor stays exactly where it is, and zero
//! desired motion never moves it. Penetration is resolved first and reported separately from
//! the requested motion, unless the character's [`Embedded`] setting leaves it in place.

mod batch;

use super::query::{Among, Asker, Nearby, Swept, Wants};
use super::{
    Body, BodyId, Error, QueryFilter, QueryHit, QueryPose, Real, Shape, ShapeCast, Vector as V,
    World,
};

/// Per-character movement settings, fixed when the character is added. Lengths are scene
/// units; [`Default`] gives the metre values (a 2.5 mm offset, 5 cm snap) and
/// [`World::character_settings`] the same values in the world's
/// [`Config::length_unit`](super::Config::length_unit).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CharacterSettings {
    /// Gap kept to everything the character touches, in scene units.
    pub offset: Real,
    /// Steepest walkable slope, radians from up. Steeper surfaces are walls: sliding along one
    /// never climbs it unless the desired motion rises.
    pub max_slope: Real,
    /// Distance below the character within which it follows the ground down while grounded
    /// (`None`: never). Also the reach of the grounded test beyond `offset`.
    pub snap_to_ground: Option<Real>,
    /// Collide-and-slide passes per move, one for each surface met. Passes that are all used
    /// up between surfaces leave a descent, which is cast once more along the line the last two
    /// meet in, unless the move stepped up. That takes two passes: with 1 nothing more is cast,
    /// and a move ends at the first surface it meets.
    pub max_slides: u8,
    /// Planar movement: the character stays at its height and moves only horizontally. Such a
    /// character needs no floor collider and is always grounded, with `support` `None`.
    pub plane: Option<Real>,
    /// Bounded pushing between characters (`None`: never pushes nor is pushed). A moving
    /// character pushes a blocking one horizontally by at most the smaller of their two
    /// ceilings per move, in scene units; the pushed character keeps its gap to everything
    /// else, so it is never pushed into walls or other characters.
    pub max_push: Option<Real>,
    /// How a move that starts embedded in geometry is handled.
    pub embedded: Embedded,
}

/// What a character's move does when it starts inside geometry (other characters aside: the
/// batch always separates overlapping characters).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Embedded {
    /// Push the character out first, reported in [`CharacterMoveResult::depenetration`].
    #[default]
    PushOut,
    /// Leave it in place, as Rapier's `move_shape` does for a moving character: only the
    /// requested motion is resolved, a surface the character is inside blocks only motion into
    /// it, and each such contact steps it Rapier's 0.1 mm normal nudge off that surface.
    Stay,
}

/// Automatic step-up for one move ([`CharacterMove::autostep`]), in scene units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Autostep {
    /// Highest step climbed, measured from the character's lowest point.
    pub max_height: Real,
    /// Free depth needed on top of the step.
    pub min_width: Real,
}

impl Default for CharacterSettings {
    fn default() -> Self {
        Self {
            offset: 0.0025,
            max_slope: core::f32::consts::FRAC_PI_4,
            snap_to_ground: Some(0.05),
            max_slides: 4,
            plane: None,
            max_push: None,
            embedded: Embedded::PushOut,
        }
    }
}

/// One character's requested translation for this move.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CharacterMove {
    pub body: BodyId,
    pub desired: V,
    /// A body this move ignores entirely, as [`QueryFilter::exclude`] does for a query: the
    /// slide, leaving penetration, stepping, snapping and the grounded test all pass through
    /// it, as Rapier's `move_shape` and support cast do through a filter that excludes one
    /// static collider (MMORPG opens its floor halfspace over a lake basin this way). Pushes
    /// the character receives exclude it too, until its next move.
    pub exclude: Option<BodyId>,
    /// Stepping up onto ledges low enough to climb without jumping on this move (`None`:
    /// never), as Rapier's `autostep` with dynamic bodies excluded. The consumer chooses it
    /// per move, as it chooses Rapier's controller: ARPG steps only on walks, moves whose
    /// previous result had [`CharacterMoveResult::ground_contact`] and that do not take off,
    /// so jumps and falls never step.
    pub autostep: Option<Autostep>,
}

/// What one move did.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CharacterMoveResult {
    pub body: BodyId,
    /// Translation applied for the requested motion (slides and snapping included).
    pub translation: V,
    /// Translation applied to leave penetration, never part of `translation`.
    pub depenetration: V,
    /// Translation received from other characters' pushes during the batch, never part of
    /// `translation` or `depenetration`.
    pub pushed: V,
    /// Standing on walkable static support within reach after the move.
    pub grounded: bool,
    /// Rapier's `grounded` after the move: some static contact within the ground prediction
    /// (true distance, in any direction) faces up at all, a step's rounded edge beside the
    /// character included. Implied by `grounded`; a consumer walking up stairs chooses the
    /// next move's [`CharacterMove::autostep`] by it.
    pub ground_contact: bool,
    /// The supporting static body when grounded.
    pub support: Option<BodyId>,
    /// Number of surfaces the motion touched (at most `max_slides`).
    pub contacts: u8,
    /// What the character's [`Tether`] added to `desired` before the slide: the outward motion
    /// it took out and the pull back of a stretched rope (zero without one, or while slack).
    /// A consumer deriving its velocity from `translation` sees it there already.
    pub tether: V,
}

/// A rope from a fixed world point to a character ([`World::tether_character`]; a grapple
/// hook). Each move of the character keeps the attachment within `length` of `anchor`: the
/// part of the desired motion that would take it past the rope's length is removed (motion
/// across the rope is kept, so the character swings), a rope already stretched draws it back
/// by up to `max_pull`, and the slide then resolves collisions as for any move. Scene units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tether {
    /// The fixed world point the rope holds on.
    pub anchor: V,
    /// Where the rope holds on the character, relative to its centre (characters stay
    /// upright, so this is a world-frame offset: the shooter's eye is `(0, 0.75, 0)`).
    pub attachment: V,
    /// The rope's length: the most the attachment may be from `anchor` after a move.
    pub length: Real,
    /// The most one move draws a stretched rope's character back toward `anchor` (the
    /// shooter's 24 m/s at 60 Hz: 0.4 m).
    pub max_pull: Real,
}

impl Tether {
    fn valid(&self) -> bool {
        let point = |p: V| p.finite() && p.abs().max_component() < 1e12;
        point(self.anchor)
            && point(self.attachment)
            && valid_length(self.length)
            && self.max_pull.is_finite()
            && (0.0..1e12).contains(&self.max_pull)
    }

    /// `desired` from a character centred at `centre`, with the rope's change to it.
    fn constrain(&self, centre: V, desired: V, offset: Real) -> V {
        let to_anchor = self.anchor - (centre + self.attachment);
        let span = to_anchor.length();
        if span <= offset * 1e-3 {
            return V::ZERO;
        }
        let toward = to_anchor * (1.0 / span);
        // Linearized about the start: the move's motion toward the anchor must make up what
        // the attachment stands beyond the rope's length (bounded by `max_pull`); a slack rope
        // admits outward motion up to its slack.
        let wanted = (span - self.length).min(self.max_pull);
        let inward = desired.dot(toward);
        if inward < wanted {
            toward * (wanted - inward)
        } else {
            V::ZERO
        }
    }
}

fn valid_length(length: Real) -> bool {
    length.is_finite() && length > 0.0 && length < 1e12
}

#[derive(Clone, Copy, Debug)]
struct CharacterState {
    settings: CharacterSettings,
}

/// Character state in dense arrays indexed by body slot (no hashing per move).
#[derive(Clone, Debug, Default)]
pub(super) struct Characters {
    /// Owning body per slot; [`BodyId::NONE`] where the slot has no character.
    ids: Vec<BodyId>,
    settings: Vec<CharacterSettings>,
    /// Translation received from pushes in the current batch.
    pushed: Vec<V>,
    /// Layout/placement hint for avoiding redundant character/character separation.
    /// [`DIRTY`] means unknown. This is never an authoritative decision about static
    /// penetration: only an exact pose verified by an overlap query can skip that query.
    clear: Vec<(u64, u64)>,
    /// An exact pose actually observed free of overlap, valid until placement or stepping.
    verified_clear: Vec<Option<(QueryPose, f64)>>,
    /// The body the latest move excluded ([`CharacterMove::exclude`]).
    exclude: Vec<Option<BodyId>>,
    /// The latest zero-motion move's support outcome, reused by the next zero-motion move from
    /// the same verified pose while nothing it depends on changed (#526).
    still: Vec<Option<StillMove>>,
    /// What a kept blocked move's outcome holds beyond `still` ([`StillMove::blocked`], #635).
    blocked: Vec<BlockedMove>,
    /// Incremented when a character is added, removed or given other settings, and when any
    /// body changes layers: a slide treats the characters it meets apart from other bodies and
    /// meets only the layers it collides with, so a kept blocked move depends on both.
    roster: u64,
    /// The farthest beyond a character's bounds that the tests behind any kept outcome reached
    /// (#633): its support cast below it and its inflated ground-contact probe all round, and
    /// for a blocked move every cast of its slide (#635). It only grows, so it bounds every
    /// outcome in `still`.
    still_reach: Real,
    /// The character's rope ([`World::tether_character`]).
    tether: Vec<Option<Tether>>,
    /// How many characters hold a tether (checkpoints reject a world with any).
    tethers: usize,
    /// Incremented whenever a character is placed rather than moved: a placed character can
    /// overlap any other, so every character checks again once.
    placements: u64,
    /// Batch scratch kept between calls so a warm batch allocates nothing.
    batch: Vec<Entry>,
    separation: Vec<V>,
    hits: Hits,
    nearby: Vec<BodyId>,
    plan: Plan,
    rounds: batch::Rounds,
}

/// One move of a batch: its body's order, its index in the caller's slice and its character.
type Entry = (super::Order, usize, CharacterState);

/// A move's reusable hit buffer, with the bounds of every query made into it since
/// [`Hits::watch`]: what a kept blocked move depends on (#635).
#[derive(Clone, Debug, Default)]
pub(super) struct Hits {
    list: Vec<QueryHit>,
    /// The union of the queries' swept bounds, or `None` when one could not be bounded.
    seen: Option<(V, V)>,
    /// Whether any query was made since the last [`Hits::watch`].
    any: bool,
    /// The bodies around the move under way.
    nearby: Nearby,
    /// The bodies near a blocked move, gathered to compare with the ones it was kept beside.
    beside: Vec<Near>,
}

/// What one character move does, found without changing the world ([`World::plan_move`]) and
/// applied by [`World::commit_move`].
#[derive(Clone, Debug)]
struct Plan {
    result: CharacterMoveResult,
    /// The points the character passes in straight lines, its start first and its end last.
    path: Vec<V>,
    /// The characters it pushed, in order.
    pushes: Vec<Push>,
    /// Whether the character ends free of overlap.
    clear: bool,
    /// The character's [`Characters::verified_clear`] after the move.
    verified: Option<(QueryPose, f64)>,
    kept: Kept,
    /// The rest of a kept blocked move, when `kept` is one.
    blocked: BlockedMove,
}

/// One push of another character during a move.
#[derive(Clone, Copy, Debug)]
struct Push {
    body: BodyId,
    from: V,
    to: V,
    /// The translation it received, `to - from` before rounding.
    by: V,
}

/// What becomes of a character's kept outcome ([`Characters::still`]) after a move.
#[derive(Clone, Copy, Debug)]
enum Kept {
    /// The move reused it.
    Reused,
    Nothing,
    /// This one, whose tests reached the given distance beyond the character's bounds.
    Outcome(StillMove, Real),
}

impl Default for Plan {
    fn default() -> Self {
        Self {
            result: CharacterMoveResult::none(BodyId::NONE),
            path: Vec::new(),
            pushes: Vec::new(),
            clear: false,
            verified: None,
            kept: Kept::Nothing,
            blocked: BlockedMove::default(),
        }
    }
}

impl CharacterMoveResult {
    /// The result of a move that did nothing.
    fn none(body: BodyId) -> Self {
        Self {
            body,
            translation: V::ZERO,
            depenetration: V::ZERO,
            pushed: V::ZERO,
            grounded: false,
            ground_contact: false,
            support: None,
            contacts: 0,
            tether: V::ZERO,
        }
    }
}

impl core::ops::Deref for Hits {
    type Target = Vec<QueryHit>;
    fn deref(&self) -> &Self::Target {
        &self.list
    }
}

impl core::ops::DerefMut for Hits {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.list
    }
}

impl Plan {
    fn capacity_bytes(&self) -> usize {
        use super::bookkeeping::bytes;
        bytes(&self.path) + bytes(&self.pushes) + bytes(&self.blocked.near)
    }
}

impl Hits {
    fn capacity_bytes(&self) -> usize {
        use super::bookkeeping::bytes;
        bytes(&self.list) + self.nearby.capacity_bytes() + bytes(&self.beside)
    }

    /// Starts recording the bounds of the queries that follow.
    fn watch(&mut self) {
        self.seen = None;
        self.any = false;
    }

    /// A query of `swept` follows: its candidates are the bodies whose bounds meet its swept
    /// bounds (`World::swept_query`).
    fn see(&mut self, swept: Option<&Swept>) {
        let bounds = swept.map(|swept| swept.bounds);
        self.seen = match (self.any, self.seen, bounds) {
            (false, _, bounds) => bounds,
            (true, Some((lo, hi)), Some((min, max))) => Some((lo.min(min), hi.max(max))),
            _ => None,
        };
        self.any = true;
    }
}

/// A non-static body near a blocked move: its slot and its pose bitwise (position, then
/// orientation).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Near {
    slot: u32,
    pose: [u32; 7],
}

/// The most bodies a kept blocked move may have near it; a move in a denser crowd is not kept.
const MAX_NEAR: usize = 16;

/// What a move with motion that left the character exactly where it stood keeps beside its
/// [`StillMove`] (#635): a walker pressed against a wall, a ledge it cannot step or a crowd.
/// Unlike a zero-motion move it slides, so its outcome also depends on the request and on every
/// body its casts could meet. `seen` bounds those casts; the static bodies in it are covered as
/// for a zero-motion outcome (the world's still revision, and `World::still_changed_within`
/// through `Characters::still_reach`), the others by `near`, compared pose by pose before the
/// outcome is reused. Which of them are characters, and their layers, are covered by `roster`.
/// A move that tried to push another character is never kept: how far that one can move depends
/// on its own surroundings.
#[derive(Clone, Debug, Default)]
struct BlockedMove {
    /// The requested displacement (after any tether) bitwise.
    desired: [u32; 3],
    /// The step-up's height and width bitwise.
    autostep: Option<[u32; 2]>,
    roster: u64,
    translation: V,
    contacts: u8,
    /// The bounds of the move's queries, padded by the queries' own rounding allowance.
    seen: (V, V),
    /// Every non-static body whose bounds meet `seen`, in slot order.
    near: Vec<Near>,
}

impl BlockedMove {
    fn request(desired: V, autostep: Option<Autostep>) -> ([u32; 3], Option<[u32; 2]>) {
        (
            [desired.0, desired.1, desired.2].map(Real::to_bits),
            autostep.map(|step| [step.max_height, step.min_width].map(Real::to_bits)),
        )
    }
}

const DIRTY: (u64, u64) = (u64::MAX, u64::MAX);

/// What a zero-motion move from a verified clear pose found below the character, and the key
/// it holds for (#526). Such a move neither slides nor depenetrates, and its support and ground
/// contact tests admit only static bodies, so it is a function of the exact pose, the move's
/// exclusion and the static geometry. The layout generation and the world's still revision
/// cover static bodies added, removed or given other layers; a static body moved in place
/// ([`World::set_static_position`]) drops only the outcomes kept within reach of its bounds
/// before and after the move (`World::still_changed_within`, #633), because the tests of a
/// character farther off cannot see it. Only a move that did not snap is kept (it left the
/// pose unchanged).
#[derive(Clone, Copy, Debug)]
struct StillMove {
    /// The pose bitwise: position, orientation, then the capsule's half segment and radius.
    pose: [u32; 9],
    exclude: Option<BodyId>,
    generation: u64,
    /// The world's still revision the outcome was found at.
    revision: u64,
    support: Option<BodyId>,
    ground_contact: bool,
    /// Whether the move had motion and was blocked where it stood (#635): the slot's
    /// [`BlockedMove`] holds the rest of its key and outcome.
    blocked: bool,
}

impl StillMove {
    fn key(pose: QueryPose) -> [u32; 9] {
        let (half_segment, radius) = match pose.shape {
            Shape::Capsule {
                half_segment,
                radius,
            } => (half_segment, radius),
            _ => (Real::NAN, Real::NAN),
        };
        let (p, q) = (pose.position, pose.orientation);
        [p.0, p.1, p.2, q.0, q.1, q.2, q.3, half_segment, radius].map(Real::to_bits)
    }
}

impl Characters {
    fn slot(&self, id: BodyId) -> Option<usize> {
        let slot = id.slot() as usize;
        (self.ids.get(slot) == Some(&id)).then_some(slot)
    }
    pub fn contains(&self, id: BodyId) -> bool {
        self.slot(id).is_some()
    }
    fn get(&self, id: BodyId) -> Option<CharacterState> {
        self.slot(id).map(|s| CharacterState {
            settings: self.settings[s],
        })
    }
    fn insert(&mut self, id: BodyId, settings: CharacterSettings) {
        let slot = id.slot() as usize;
        if slot >= self.ids.len() {
            self.ids.resize(slot + 1, BodyId::NONE);
            self.settings.resize(slot + 1, CharacterSettings::default());
            self.pushed.resize(slot + 1, V::ZERO);
            self.clear.resize(slot + 1, DIRTY);
            self.verified_clear.resize(slot + 1, None);
            self.exclude.resize(slot + 1, None);
            self.still.resize(slot + 1, None);
            self.blocked.resize(slot + 1, BlockedMove::default());
            self.tether.resize(slot + 1, None);
        }
        self.release(slot);
        self.ids[slot] = id;
        self.settings[slot] = settings;
        self.clear[slot] = DIRTY;
        self.verified_clear[slot] = None;
        self.exclude[slot] = None;
        self.still[slot] = None;
        self.roster += 1;
    }
    /// Whether the character is known free of overlap at layout `generation`.
    fn is_clear(&self, id: BodyId, generation: u64) -> bool {
        self.slot(id)
            .is_some_and(|s| self.clear[s] == (generation, self.placements))
    }
    fn set_clear(&mut self, id: BodyId, generation: Option<u64>) {
        let state = generation.map_or(DIRTY, |g| (g, self.placements));
        if let Some(slot) = self.slot(id) {
            self.clear[slot] = state;
            if generation.is_none() {
                self.verified_clear[slot] = None;
            }
        }
    }
    /// A body changed what a slide makes of it without moving: its layers. Every kept blocked
    /// move is void (#635).
    pub(super) fn surroundings_changed(&mut self) {
        self.roster += 1;
    }
    /// Overlap is unknown again for every character.
    fn placed_all(&mut self) {
        self.placements += 1;
    }
    /// Every registration in slot order with the state a next move reads: its settings, the
    /// body its latest move excluded and whether it is known free of overlap at `generation`
    /// (checkpoint capture, #452). Push totals and batch scratch are per batch.
    #[cfg(feature = "checkpoints")]
    pub fn entries(
        &self,
        generation: u64,
    ) -> impl Iterator<Item = (BodyId, CharacterSettings, Option<BodyId>, bool)> + '_ {
        (0..self.ids.len())
            .filter(|&s| self.ids[s] != BodyId::NONE)
            .map(move |s| {
                (
                    self.ids[s],
                    self.settings[s],
                    self.exclude[s],
                    self.clear[s] == (generation, self.placements),
                )
            })
    }
    /// Registers a restored character with its latest exclusion, free of overlap at
    /// `clear` (a layout generation) when known.
    #[cfg(feature = "checkpoints")]
    pub fn restore(
        &mut self,
        id: BodyId,
        settings: CharacterSettings,
        exclude: Option<BodyId>,
        clear: Option<u64>,
    ) {
        self.insert(id, settings);
        let slot = id.slot() as usize;
        self.exclude[slot] = exclude;
        self.set_clear(id, clear);
    }
    pub fn remove(&mut self, id: BodyId) {
        if let Some(slot) = self.slot(id) {
            self.ids[slot] = BodyId::NONE;
            self.still[slot] = None;
            self.roster += 1;
            self.release(slot);
        }
    }
    fn release(&mut self, slot: usize) -> Option<Tether> {
        let tether = self.tether[slot].take();
        self.tethers -= usize::from(tether.is_some());
        tether
    }
    /// Whether any character holds a tether.
    #[cfg(feature = "checkpoints")]
    pub fn any_tether(&self) -> bool {
        self.tethers > 0
    }
    fn pushed(&mut self, id: BodyId) -> Option<&mut V> {
        self.slot(id).map(|s| &mut self.pushed[s])
    }
    /// The body the character's latest move excluded.
    fn exclude(&self, id: BodyId) -> Option<BodyId> {
        self.slot(id).and_then(|s| self.exclude[s])
    }
    /// Records a move's exclusion. A changed one can uncover overlap the last move kept clear
    /// of (a floor it moved under while excluded), so overlap is unknown again.
    fn set_exclude(&mut self, id: BodyId, exclude: Option<BodyId>) {
        if let Some(slot) = self.slot(id)
            && self.exclude[slot] != exclude
        {
            self.exclude[slot] = exclude;
            self.clear[slot] = DIRTY;
            self.verified_clear[slot] = None;
        }
    }
}

/// Rapier's ground prediction beyond `offset`, in metres.
const GROUND_PREDICTION: Real = 0.05;

/// How far, as a fraction of `offset`, a slide's next cast leans off the surface it slid along
/// (Rapier's `normal_nudge_factor`: 1e-4 against its 0.01 offset). Well above the rounding of
/// the projected motion, well below the offset.
const NORMAL_NUDGE: Real = 1e-2;

/// Rapier's `normal_nudge_factor` in metres: the step off a surface an embedded character
/// runs into.
const EMBEDDED_NUDGE: Real = 1e-4;

/// Contact normals within about 5 degrees of the motion count as head-on.
const HEAD_ON_COS: Real = 0.996;

/// Horizontal part of unit contact normals below which points with no walkable face hold a
/// character exactly balanced, so it runs off along their ridge or down a face instead (#603).
const PERCH_LEAN: Real = 1e-3;

/// Sine of the angle below which two steep faces a slide meets in turn are one face: their
/// crease line is too short a cross product to follow, so the slide stops instead (mmorpg#1526).
const CREASE_SIN: Real = 1e-3;

impl CharacterSettings {
    pub(super) fn valid(&self) -> bool {
        self.offset.is_finite()
            && self.offset > 0.0
            && self.max_slope.is_finite()
            && (0.0..core::f32::consts::FRAC_PI_2).contains(&self.max_slope)
            && self
                .snap_to_ground
                .is_none_or(|s| s.is_finite() && s >= 0.0)
            && self.max_slides > 0
            && self.plane.is_none_or(Real::is_finite)
            && self.max_push.is_none_or(|p| p.is_finite() && p >= 0.0)
    }
}

/// Characters are external (kinematic) capsules.
pub(super) fn can_be_character(b: &Body) -> bool {
    matches!(b.shape, Shape::Capsule { .. }) && b.external
}

fn is_static(b: &Body) -> bool {
    b.is_static()
}

/// Whether a cast by `displacement` approaches a surface with the unit normal `normal`.
/// Sliding along a surface at the offset approaches it only by rounding; motion that closes
/// the gap by under a thousandth of the offset does not count as approaching.
fn approaches(displacement: V, normal: V, offset: Real) -> bool {
    normal.dot(displacement) < -offset * 1e-3
}

impl World {
    /// Capacity bytes of the reusable character batch/query buffers. The character records,
    /// caller-owned output, tree and allocator metadata are separate.
    pub fn character_scratch_bytes(&self) -> usize {
        use super::bookkeeping::bytes;
        let c = &self.characters;
        bytes(&c.batch)
            + bytes(&c.separation)
            + c.hits.capacity_bytes()
            + bytes(&c.nearby)
            + c.plan.capacity_bytes()
            + c.rounds.capacity_bytes()
    }

    /// Default character settings in this world's length unit.
    pub fn character_settings(&self) -> CharacterSettings {
        let unit = self.scene.length_unit;
        let metres = CharacterSettings::default();
        CharacterSettings {
            offset: metres.offset * unit,
            snap_to_ground: metres.snap_to_ground.map(|s| s * unit),
            ..metres
        }
    }

    /// Whether a query `hit` is walkable support for a slope limit of `max_slope` radians from
    /// up, as a character move's grounded test judges it: its contact normal faces up within
    /// the limit and, on a triangle mesh, so does some face at the touched point, so a stake's
    /// tip is no ground (#603). For consumers' own support casts.
    pub fn walkable_support(&self, hit: &QueryHit, max_slope: Real) -> bool {
        let min_up = libm::cosf(max_slope);
        hit.normal.dot(V::Y) >= min_up && self.feature_walkable(hit, min_up)
    }

    /// Makes an existing upright capsule body a kinematic character.
    pub fn add_character(&mut self, id: BodyId, settings: CharacterSettings) -> Result<(), Error> {
        let i = self.index(id)?;
        if !settings.valid() || !can_be_character(&self.bodies[i]) {
            return Err(Error::InvalidInput);
        }
        self.characters.insert(id, settings);
        Ok(())
    }

    /// Ties character `id` to a fixed world point by `tether` (a grapple hook), replacing any
    /// tether it held: every later move keeps its attachment within the rope's length of the
    /// anchor (see [`Tether`]). Adding the character again or removing its body releases it.
    pub fn tether_character(&mut self, id: BodyId, tether: Tether) -> Result<(), Error> {
        let slot = self.characters.slot(id).ok_or(Error::MissingBody(id))?;
        if !tether.valid() {
            return Err(Error::InvalidInput);
        }
        self.characters.release(slot);
        self.characters.tether[slot] = Some(tether);
        self.characters.tethers += 1;
        Ok(())
    }

    /// Sets the length of character `id`'s tether (reeling in or paying out).
    pub fn set_tether_length(&mut self, id: BodyId, length: Real) -> Result<(), Error> {
        let slot = self.characters.slot(id).ok_or(Error::MissingBody(id))?;
        match &mut self.characters.tether[slot] {
            Some(tether) if valid_length(length) => {
                tether.length = length;
                Ok(())
            }
            _ => Err(Error::InvalidInput),
        }
    }

    /// Releases character `id`'s tether, returning it (`None` without one).
    pub fn release_tether(&mut self, id: BodyId) -> Option<Tether> {
        let slot = self.characters.slot(id)?;
        self.characters.release(slot)
    }

    /// Character `id`'s tether.
    pub fn tether(&self, id: BodyId) -> Option<Tether> {
        self.characters
            .slot(id)
            .and_then(|slot| self.characters.tether[slot])
    }

    /// Moves characters by their desired translations. Moves run once each in body order
    /// (keyed bodies by key, then keyless by creation), independent of the order of `moves`;
    /// each later mover sees the earlier ones at their new positions. Characters of the batch
    /// that overlap each other are first separated horizontally, half each. A mover pushes
    /// blocking characters within [`CharacterSettings::max_push`]. `out[i]` is the result of
    /// `moves[i]`.
    pub fn move_characters(
        &mut self,
        moves: &[CharacterMove],
        out: &mut Vec<CharacterMoveResult>,
    ) -> Result<(), Error> {
        crate::work::add(crate::work::Counter::CharacterBatches, 1);
        crate::work::add(crate::work::Counter::CharacterMoves, moves.len() as u64);
        out.clear();
        self.with_batch(moves, |world, batch, separation| {
            world.separate_characters(moves, batch, separation, None)?;
            out.resize(moves.len(), CharacterMoveResult::none(BodyId::NONE));
            world.move_in_turn(moves, batch, separation, out)
        })?;
        self.report_pushes(out);
        Ok(())
    }

    /// Runs `f` with the validated moves of a batch in body order and their zeroed separations.
    fn with_batch(
        &mut self,
        moves: &[CharacterMove],
        f: impl FnOnce(&mut Self, &[Entry], &mut [V]) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let mut batch = std::mem::take(&mut self.characters.batch);
        let mut separation = std::mem::take(&mut self.characters.separation);
        separation.clear();
        separation.resize(moves.len(), V::ZERO);
        let result = self
            .collect_batch(moves, &mut batch)
            .and_then(|()| f(self, &batch, &mut separation));
        self.characters.batch = batch;
        self.characters.separation = separation;
        result
    }

    fn collect_batch(
        &mut self,
        moves: &[CharacterMove],
        batch: &mut Vec<Entry>,
    ) -> Result<(), Error> {
        batch.clear();
        for (n, m) in moves.iter().enumerate() {
            let step_valid = m.autostep.is_none_or(|a| {
                a.max_height.is_finite()
                    && a.max_height > 0.0
                    && a.min_width.is_finite()
                    && a.min_width >= 0.0
            });
            if !m.desired.finite() || m.desired.abs().max_component() >= 1e12 || !step_valid {
                return Err(Error::InvalidInput);
            }
            let state = self
                .characters
                .get(m.body)
                .ok_or(Error::MissingBody(m.body))?;
            batch.push((self.bodies[self.index(m.body)?].order, n, state));
            self.characters.set_exclude(m.body, m.exclude);
            if let Some(pushed) = self.characters.pushed(m.body) {
                *pushed = V::ZERO;
            }
        }
        batch.sort_unstable_by_key(|&(order, n, _)| (order, n));
        Ok(())
    }

    /// Moves the characters of `batch` one after another, each against the world as the last
    /// one left it, and records their results.
    fn move_in_turn(
        &mut self,
        moves: &[CharacterMove],
        batch: &[Entry],
        separation: &[V],
        out: &mut [CharacterMoveResult],
    ) -> Result<(), Error> {
        let mut hits = std::mem::take(&mut self.characters.hits);
        let mut plan = std::mem::take(&mut self.characters.plan);
        let mut result = Ok(());
        for &(_, n, state) in batch {
            result = self
                .plan_move(&moves[n], state, &mut hits, &mut plan)
                .and_then(|()| self.commit_move(&mut plan));
            if result.is_err() {
                break;
            }
            out[n] = plan.result;
            out[n].depenetration += separation[n];
        }
        self.characters.hits = hits;
        self.characters.plan = plan;
        result
    }

    /// Fills in what each character of a finished batch received from pushes.
    fn report_pushes(&mut self, out: &mut [CharacterMoveResult]) {
        for result in out {
            if let Some(pushed) = self.characters.pushed(result.body) {
                result.pushed = *pushed;
            }
        }
    }

    /// Separates overlapping characters of one batch horizontally, half each, in body order.
    /// A character overlapping one outside the batch moves the whole way. `overlapping`, when
    /// given, tells per batch entry whether it overlaps another character where it now stands.
    fn separate_characters(
        &mut self,
        moves: &[CharacterMove],
        batch: &[Entry],
        separation: &mut [V],
        overlapping: Option<&[bool]>,
    ) -> Result<(), Error> {
        let mut hits = std::mem::take(&mut self.characters.hits);
        let result = self.separate_with(moves, batch, separation, overlapping, &mut hits);
        self.characters.hits = hits;
        result
    }

    /// The bodies character `id` overlaps or touches where it stands, for separation.
    fn separation_hits(&self, id: BodyId, hits: &mut Hits) -> Result<(), Error> {
        let pose = self.character_pose(id)?;
        let filter = QueryFilter {
            exclude: Some(id),
            ..QueryFilter::default()
        };
        crate::work::add(crate::work::Counter::CharacterOverlaps, 1);
        self.overlap_shape(pose, filter, hits)
            .map_err(|_| Error::InvalidInput)?;
        Ok(())
    }

    fn separate_with(
        &mut self,
        moves: &[CharacterMove],
        batch: &[Entry],
        separation: &mut [V],
        overlapping: Option<&[bool]>,
        hits: &mut Hits,
    ) -> Result<(), Error> {
        let generation = self.bookkeeping.generation;
        // Nobody has moved yet, so what `overlapping` tells still holds.
        let mut told = overlapping;
        for (k, &(_, n, state)) in batch.iter().enumerate() {
            let id = moves[n].body;
            // Two characters can only overlap if one of them was placed or the layout changed.
            if self.characters.is_clear(id, generation) || told.is_some_and(|told| !told[k]) {
                continue;
            }
            self.separation_hits(id, hits)?;
            for h in hits.iter().filter(|h| h.separation < 0.0) {
                if !self.characters.contains(h.body) {
                    continue;
                }
                told = None;
                let n_flat = V(h.normal.0, 0.0, h.normal.2);
                if n_flat == V::ZERO {
                    continue;
                }
                let push = n_flat.unit() * (state.settings.offset - h.separation);
                // The batch is sorted by body order, then input index. Keep the first
                // request for a partner when the caller supplied that character twice.
                let order = self.bodies[self.slot_index(h.body.slot())].order;
                let at = batch.partition_point(|entry| {
                    crate::work::add(crate::work::Counter::BatchSearchProbes, 1);
                    entry.0 < order
                });
                match batch.get(at).filter(|entry| entry.0 == order) {
                    Some(&(_, other, _)) => {
                        let half = push * 0.5;
                        self.shift_character(id, half)?;
                        self.shift_character(h.body, -half)?;
                        separation[n] += half;
                        separation[other] += -half;
                    }
                    None => {
                        self.shift_character(id, push)?;
                        separation[n] += push;
                    }
                }
            }
        }
        Ok(())
    }

    /// Has a move push character `id` by up to `by` (horizontal), stopping `offset` short of
    /// whatever it would run into; the pusher behind it is passed by. The push joins `pushes`,
    /// and the move's later queries meet the character where it was pushed to. Returns the
    /// distance moved.
    fn push_character(
        &self,
        id: BodyId,
        pusher: BodyId,
        by: V,
        settings: CharacterSettings,
        hits: &mut Hits,
        pushes: &mut Vec<Push>,
    ) -> Result<Real, Error> {
        let length = by.length();
        let direction = by * (1.0 / length);
        let index = self.index(id)?;
        let mut pose = self.character_pose(id)?;
        if let Some(position) = hits.nearby.displaced(index) {
            pose.position = position;
        }
        let reach = length + settings.offset;
        let travel =
            match self.blocking_hit(id, pose, direction * reach, hits, |b| b.id != pusher)? {
                None => length,
                Some(hit) => {
                    let approach = -direction.dot(hit.normal);
                    let allowed = if approach > 0.0 {
                        (hit.fraction * reach - settings.offset / approach).max(0.0)
                    } else {
                        0.0
                    };
                    if allowed <= settings.offset * 1e-2 {
                        0.0
                    } else {
                        allowed.min(length)
                    }
                }
            };
        if travel > 0.0 {
            let to = pose.position + direction * travel;
            hits.nearby.displace(index, &self.bodies[index], to);
            pushes.push(Push {
                body: id,
                from: pose.position,
                to,
                by: direction * travel,
            });
        }
        Ok(travel)
    }

    fn shift_character(&mut self, id: BodyId, by: V) -> Result<(), Error> {
        let p = self.bodies[self.index(id)?].position + by;
        self.place_kinematic(id, p)?;
        self.body_placed(id);
        Ok(())
    }

    /// Body `id` was placed instead of moved, so it can overlap anything: it (if a character)
    /// and every character whose bounds it touches check for overlap again (all of them when
    /// the query tree is stale).
    pub(super) fn body_placed(&mut self, id: BodyId) {
        let Ok(i) = self.index(id) else {
            return;
        };
        let pad = match self.characters.get(id) {
            Some(state) => state.settings.offset,
            None => self.character_settings().offset,
        };
        if !self.query_tree.current(self.bookkeeping.generation) {
            // Unreachable through the public API: every mutator keeps the tree current (#414).
            debug_assert!(false, "query tree stale outside a step");
            crate::work::add(
                crate::work::Counter::FullScanBodies,
                self.characters.ids.len() as u64,
            );
            self.characters.placed_all();
            return;
        }
        let (lo, hi) = self.bodies[i].cached_bounds;
        let mut nearby = std::mem::take(&mut self.characters.nearby);
        nearby.clear();
        let nodes = self.query_tree.visit_moving_aabb(
            spatial_kernels::Aabb {
                min: [lo.0 - pad, lo.1 - pad, lo.2 - pad],
                max: [hi.0 + pad, hi.1 + pad, hi.2 + pad],
            },
            |leaf| nearby.push(self.bodies[self.slot_index(leaf.id)].id),
        );
        crate::work::add(crate::work::Counter::TreeNodes, nodes as u64);
        self.characters.set_clear(id, None);
        for &other in &nearby {
            self.characters.set_clear(other, None);
        }
        self.characters.nearby = nearby;
    }

    /// A static body moved from or to the bounds `(lo, hi)` (#633): the characters within
    /// reach of them forget their kept zero-motion outcome, whose support and ground-contact
    /// tests could have seen the body there. A character farther off keeps its outcome: those
    /// tests reach at most `still_reach` beyond its bounds, and the lookup pads by twice that.
    /// One descent of the moving-body tree (every character when the query tree is stale).
    pub(super) fn still_changed_within(&mut self, (lo, hi): (V, V)) {
        if self.characters.still_reach == 0.0 {
            // No outcome was ever kept (planar characters keep none): nothing to forget.
            return;
        }
        if !self.query_tree.current(self.bookkeeping.generation) {
            // Unreachable through the public API: every mutator keeps the tree current (#414).
            debug_assert!(false, "query tree stale outside a step");
            crate::work::add(
                crate::work::Counter::FullScanBodies,
                self.characters.ids.len() as u64,
            );
            self.characters.still.fill(None);
            return;
        }
        let pad = 2.0 * self.characters.still_reach;
        let mut nearby = std::mem::take(&mut self.characters.nearby);
        nearby.clear();
        let nodes = self.query_tree.visit_moving_aabb(
            spatial_kernels::Aabb {
                min: [lo.0 - pad, lo.1 - pad, lo.2 - pad],
                max: [hi.0 + pad, hi.1 + pad, hi.2 + pad],
            },
            |leaf| nearby.push(self.bodies[self.slot_index(leaf.id)].id),
        );
        crate::work::add(crate::work::Counter::TreeNodes, nodes as u64);
        for &other in &nearby {
            if let Some(slot) = self.characters.slot(other) {
                self.characters.still[slot] = None;
            }
        }
        self.characters.nearby = nearby;
    }

    /// Every non-static body whose bounds meet `(lo, hi)`, character `id` aside, in slot order
    /// with its pose, into `beside`. `false` when they cannot be told (a stale query tree) or
    /// are more than [`MAX_NEAR`]. One descent of the moving-body tree.
    fn bodies_beside(&self, id: BodyId, (lo, hi): (V, V), beside: &mut Vec<Near>) -> bool {
        beside.clear();
        if !self.query_tree.current(self.bookkeeping.generation) {
            return false;
        }
        let own = id.slot();
        let nodes = self.query_tree.visit_moving_aabb(
            spatial_kernels::Aabb {
                min: [lo.0, lo.1, lo.2],
                max: [hi.0, hi.1, hi.2],
            },
            |leaf| {
                if leaf.id != own && beside.len() <= MAX_NEAR {
                    let body = &self.bodies[self.slot_index(leaf.id)];
                    let (p, q) = (body.position, body.orientation);
                    beside.push(Near {
                        slot: leaf.id,
                        pose: [p.0, p.1, p.2, q.0, q.1, q.2, q.3].map(Real::to_bits),
                    });
                }
            },
        );
        crate::work::add(crate::work::Counter::TreeNodes, nodes as u64);
        beside.sort_unstable_by_key(|near| near.slot);
        beside.len() <= MAX_NEAR
    }

    /// Whether the blocked move kept for character `id` answers this request: the same
    /// displacement and step-up, the same characters in the world and the same bodies beside
    /// it, each where it was (#635). The pose, exclusion, layout and static geometry are the
    /// caller's to compare, as for a zero-motion outcome.
    fn blocked_stands(
        &self,
        id: BodyId,
        slot: usize,
        desired: V,
        autostep: Option<Autostep>,
        beside: &mut Vec<Near>,
    ) -> bool {
        let kept = &self.characters.blocked[slot];
        if (kept.desired, kept.autostep) != BlockedMove::request(desired, autostep)
            || kept.roster != self.characters.roster
        {
            return false;
        }
        self.bodies_beside(id, kept.seen, beside) && *beside == kept.near
    }

    /// Fills `blocked` to keep the outcome `result` of a move with motion that left character `id` where it
    /// stood, for the next same request (#635). `seen` bounds the move's queries. Returns how
    /// far beyond the character's bounds they reached, or `None` when the move is not kept: its
    /// queries are unbounded or reach farther than the character is tall (a fast fall stopped
    /// where it stands; `Characters::still_reach` must stay small, since a static body moved in
    /// place drops every outcome within twice that), or the bodies beside it cannot be told.
    fn keep_blocked(
        &self,
        id: BodyId,
        (desired, autostep): (V, Option<Autostep>),
        result: &CharacterMoveResult,
        seen: Option<(V, V)>,
        blocked: &mut BlockedMove,
    ) -> Option<Real> {
        let (lo, hi) = seen?;
        // A query takes the bodies whose bounds meet its own within a rounding allowance of 8
        // ulps of its own coordinates and radius; their bounds hold the room for theirs.
        let magnitude = lo.abs().max_component().max(hi.abs().max_component());
        let pad = 32.0 * Real::EPSILON * (1.0 + 3.0 * magnitude);
        let seen = (lo - V(pad, pad, pad), hi + V(pad, pad, pad));
        let body = &self.bodies[self.index(id).ok()?];
        let Shape::Capsule {
            half_segment,
            radius,
        } = body.shape
        else {
            return None;
        };
        let (min, max) = body.cached_bounds;
        let beyond = (0..3)
            .map(|axis| (min.at(axis) - seen.0.at(axis)).max(seen.1.at(axis) - max.at(axis)))
            .fold(0.0, Real::max);
        if beyond.is_nan() || beyond > 2.0 * (half_segment + radius) {
            return None;
        }
        let mut near = std::mem::take(&mut blocked.near);
        let told = self.bodies_beside(id, seen, &mut near);
        let (desired, autostep) = BlockedMove::request(desired, autostep);
        *blocked = BlockedMove {
            desired,
            autostep,
            roster: self.characters.roster,
            translation: result.translation,
            contacts: result.contacts,
            seen,
            near,
        };
        told.then_some(beyond)
    }

    fn character_pose(&self, id: BodyId) -> Result<QueryPose, Error> {
        let b = &self.bodies[self.index(id)?];
        Ok(QueryPose {
            shape: b.shape,
            position: b.position,
            orientation: b.orientation,
        })
    }

    fn asker(&self, id: BodyId, wants: Wants) -> Asker {
        let also = self.characters.exclude(id);
        Asker::Character { also, wants }
    }

    /// Earliest hit of `pose` swept by `displacement` that the motion runs into (touching
    /// surfaces it moves away from are ignored), excluding the character itself.
    fn blocking_hit(
        &self,
        id: BodyId,
        pose: QueryPose,
        displacement: V,
        hits: &mut Hits,
        admit: impl Fn(&Body) -> bool,
    ) -> Result<Option<QueryHit>, Error> {
        self.cast_hits(id, pose, displacement, hits, Wants::All)?;
        Ok(hits.iter().copied().find(|h| {
            (h.starts_overlapping || h.normal.dot(displacement) < 0.0)
                && self.index(h.body).is_ok_and(|i| admit(&self.bodies[i]))
        }))
    }

    /// Earliest surface `displacement` approaches with the character inflated by `offset`, as
    /// Rapier's cast with that target distance: the hit's `fraction` is where the true gap
    /// closes to `offset`, and surfaces already within `offset` count only when approached.
    fn offset_hit(
        &self,
        id: BodyId,
        mut pose: QueryPose,
        displacement: V,
        offset: Real,
        hits: &mut Hits,
    ) -> Result<Option<QueryHit>, Error> {
        if let Shape::Capsule { radius, .. } = &mut pose.shape {
            *radius += offset;
        }
        self.cast_hits(id, pose, displacement, hits, Wants::Approach)?;
        let tolerance = offset * 1e-3;
        // A tangential terrain contact can win the body's earliest-hit tie by rounding,
        // hiding the next triangle. Recast leaning off that contact just as a later slide
        // does, while still judging approach against the requested displacement.
        if let Some(normal) = hits.iter().find_map(|hit| {
            (matches!(hit.feature, Some(super::RayFeature::HeightfieldTriangle(_)))
                && hit.normal.dot(displacement).abs() <= tolerance)
                .then_some(hit.normal)
        }) {
            self.cast_hits(
                id,
                pose,
                displacement + normal * (offset * NORMAL_NUDGE),
                hits,
                Wants::Approach,
            )?;
        }
        Ok(hits
            .iter()
            .copied()
            .find(|h| approaches(displacement, h.normal, offset)))
    }

    /// The hits of `pose`, swept by `cast` when given, on every body but character `id` and its
    /// move's exclusion.
    fn ask(
        &self,
        id: BodyId,
        pose: QueryPose,
        cast: Option<ShapeCast>,
        hits: &mut Hits,
        wants: Wants,
    ) -> Result<(), super::QueryFailureReason> {
        let mut swept = Swept::new(pose, cast.map_or(V::ZERO, |cast| cast.displacement));
        hits.see(swept.as_ref());
        let filter = QueryFilter {
            exclude: Some(id),
            ..QueryFilter::default()
        };
        let Hits { list, nearby, .. } = hits;
        #[cfg(test)]
        if still_tests::ASK_EVERY.with(core::cell::Cell::get) {
            let ask = (filter, self.asker(id, Wants::All));
            return match self.shape_query(pose, cast, ask, list, nearby.every()) {
                Ok(_) => Ok(()),
                Err(failure) => Err(failure.reason),
            };
        }
        let ask = (filter, self.asker(id, wants));
        match self.swept_query(swept.as_mut(), pose, cast, ask, list, Among::Nearby(nearby)) {
            Ok(_) => Ok(()),
            Err(failure) => Err(failure.reason),
        }
    }

    fn cast_hits(
        &self,
        id: BodyId,
        pose: QueryPose,
        displacement: V,
        hits: &mut Hits,
        wants: Wants,
    ) -> Result<(), Error> {
        crate::work::add(crate::work::Counter::CharacterCasts, 1);
        let cast = ShapeCast::new(pose, displacement);
        self.ask(id, pose, Some(cast), hits, wants)
            .map_err(|reason| match reason {
                super::QueryFailureReason::Search { body, reason } => {
                    Error::CollisionSearchFailed {
                        bodies: [id, body],
                        reason,
                    }
                }
                super::QueryFailureReason::InvalidInput => Error::InvalidInput,
            })
    }

    /// The hit of `pose` swept by `displacement` on the solid body `blocker` alone, when the
    /// motion runs into it: what [`Self::blocking_hit`] finds on that body among the world's.
    /// `None` when the cast misses it, leaves it or fails.
    fn blocker_hit(
        &self,
        id: BodyId,
        pose: QueryPose,
        displacement: V,
        blocker: BodyId,
        hits: &mut Hits,
    ) -> Option<QueryHit> {
        #[cfg(test)]
        if still_tests::ASK_WORLD.with(core::cell::Cell::get) {
            return None;
        }
        let target = self.index(blocker).ok()?;
        if self.bodies[target].movable() || hits.nearby.displaced(target).is_some() {
            return None;
        }
        crate::work::add(crate::work::Counter::CharacterCasts, 1);
        let mut swept = Swept::new(pose, displacement);
        hits.see(swept.as_ref());
        let filter = QueryFilter {
            exclude: Some(id),
            ..QueryFilter::default()
        };
        let cast = ShapeCast::new(pose, displacement);
        let ask = (filter, self.asker(id, Wants::All));
        self.swept_query(
            swept.as_mut(),
            pose,
            Some(cast),
            ask,
            hits,
            Among::One(target),
        )
        .ok()?;
        hits.iter()
            .copied()
            .find(|h| h.starts_overlapping || h.normal.dot(displacement) < 0.0)
    }

    /// Rapier's step-up: room above, room on top of the step for `min_width`, and no
    /// too-steep slope there. Returns the lift and the forward nudge onto the step, or `None`
    /// when the character cannot step. `blocker` is the body the slide ran into.
    fn step_up(
        &self,
        id: BodyId,
        pose: QueryPose,
        rest: V,
        s: CharacterSettings,
        (step, blocker): (Autostep, BodyId),
        hits: &mut Hits,
    ) -> Result<Option<V>, Error> {
        let up = V::Y;
        let min_width = step.min_width + s.offset;
        let max_height = step.max_height + s.offset;
        let horizontal = rest - up * rest.dot(up);
        if horizontal == V::ZERO {
            return Ok(None);
        }
        let forward = horizontal.unit();
        let solid = |b: &Body| !b.movable();
        // Stops `offset` short along a hit's normal, as a cast with Rapier's target distance.
        let stop = |h: &QueryHit, direction: V, reach: Real| {
            let approach = -direction.dot(h.normal);
            if h.starts_overlapping || approach <= 0.0 {
                0.0
            } else {
                (h.fraction * reach - s.offset / approach).max(0.0)
            }
        };
        let mut lifted = pose;
        lifted.position += up * max_height;
        let forward_reach = min_width + s.offset;
        // The body the slide ran into often blocks the lifted character as well: a wall or a
        // character taller than the step. When the lifted cast forward meets that body at
        // least half an offset before its end, the same cast against the whole world reports
        // that hit or an earlier one, and any such hit stops within `min_width` (`stop` is at
        // most `fraction * reach - offset`): no step, whatever is above. So that body alone is
        // asked first, and the two casts against the world are spared (#635). A clear or failed
        // test decides nothing.
        if self
            .blocker_hit(id, lifted, forward * forward_reach, blocker, hits)
            .is_some_and(|h| {
                h.starts_overlapping || h.fraction * forward_reach <= min_width + 0.5 * s.offset
            })
        {
            return Ok(None);
        }
        let reach = max_height + s.offset;
        if self
            .blocking_hit(id, pose, up * reach, hits, solid)?
            .is_some_and(|h| stop(&h, up, reach) <= max_height)
        {
            return Ok(None);
        }
        let reach = forward_reach;
        if self
            .blocking_hit(id, lifted, forward * reach, hits, solid)?
            .is_some_and(|h| stop(&h, forward, reach) <= min_width)
        {
            return Ok(None);
        }
        let mut above = lifted;
        above.position += forward * min_width;
        let reach = max_height + s.offset;
        let fall = match self.blocking_hit(id, above, -up * reach, hits, solid)? {
            // Another character's head is nothing to step onto.
            Some(h) if self.characters.contains(h.body) => return Ok(None),
            Some(h) => {
                let n = h.normal;
                if n.dot(up) < libm::cosf(s.max_slope) {
                    let along = rest - n * rest.dot(n).min(0.0);
                    if along.dot(up) >= 0.0 {
                        return Ok(None);
                    }
                }
                stop(&h, -up, reach).min(max_height)
            }
            None => max_height,
        };
        if max_height - fall <= s.offset * 1e-2 {
            // Nothing to step onto: the character only clips the obstacle's corner, and slides
            // around it rather than through it (#650).
            return Ok(None);
        }
        // The top was measured `min_width` ahead; where the character ends up, nearer the edge,
        // the step may still be higher.
        let nudge = forward * forward.dot(rest).min(min_width).max(0.0);
        lifted.position += nudge;
        let fall = self.free_drop(id, lifted, fall, s.offset, hits, Wants::All)?;
        Ok(Some(up * (max_height - fall) + nudge))
    }

    /// The nearest static surface below `pose` within `reach` that a downward cast runs into
    /// and whose normal points up by at least `min_up` on a walkable feature (a mesh point or
    /// ridge whose faces are all too steep is none, #603). Too-steep surfaces met first (a steep
    /// ramp's face at its foot) are passed over, as Rapier's consumers recast past them, so the
    /// floor beneath still supports the character (#395); the second value tells whether any was,
    /// so that the way down to the support is not free (#650).
    fn support_hit(
        &self,
        id: BodyId,
        pose: QueryPose,
        reach: Real,
        min_up: Real,
        hits: &mut Hits,
    ) -> Result<Option<(QueryHit, bool)>, Error> {
        let displacement = -V::Y * reach;
        self.cast_hits(id, pose, displacement, hits, Wants::Static)?;
        let cast = ShapeCast::new(pose, displacement);
        let mut passed = false;
        Ok(hits.iter().filter(|h| self.stops_descent(h)).find_map(|h| {
            // A terrain's support lies no farther down than its steep face met first.
            let support = self.support_from(h, cast, min_up);
            passed |= support.is_none();
            support.map(|support| (support, passed))
        }))
    }

    /// Whether `hit` of a downward cast is static and in the way.
    fn stops_descent(&self, hit: &QueryHit) -> bool {
        (hit.starts_overlapping || hit.normal.1 > 0.0)
            && self
                .index(hit.body)
                .is_ok_and(|i| is_static(&self.bodies[i]))
    }

    /// How far of `drop` character `id` can go straight down from `pose` until its gap to some
    /// solid surface, however steep, closes to `offset`. `wants` may leave out all but static
    /// bodies.
    fn free_drop(
        &self,
        id: BodyId,
        mut pose: QueryPose,
        drop: Real,
        offset: Real,
        hits: &mut Hits,
        wants: Wants,
    ) -> Result<Real, Error> {
        if let Shape::Capsule { radius, .. } = &mut pose.shape {
            *radius += offset;
        }
        self.cast_hits(id, pose, -V::Y * drop, hits, wants)?;
        // A wall beside the character, at the offset too, is not in its way.
        Ok(hits
            .iter()
            .find(|h| {
                h.normal.1 * drop > offset * 1e-3
                    && self.index(h.body).is_ok_and(|i| !self.bodies[i].movable())
            })
            .map_or(drop, |h| h.fraction * drop))
    }

    /// The walkable support a straight-down support cast `cast` found in its `hit`, as a
    /// character move's grounded test takes it, for consumers' own support casts: `hit` itself
    /// when it is walkable for a slope limit of `max_slope` radians
    /// ([`Self::walkable_support`]), or, when it is a terrain triangle too steep to stand on,
    /// the walkable contact of the same terrain that the capsule rests on within the cast's
    /// reach, which the steep face met first hid (mmorpg#1580). `None`: no support.
    pub fn support_of(&self, hit: &QueryHit, cast: ShapeCast, max_slope: Real) -> Option<QueryHit> {
        self.support_from(hit, cast, libm::cosf(max_slope))
    }

    fn support_from(&self, hit: &QueryHit, cast: ShapeCast, min_up: Real) -> Option<QueryHit> {
        if hit.normal.dot(V::Y) >= min_up && self.feature_walkable(hit, min_up) {
            Some(*hit)
        } else {
            self.terrain_support(hit, cast, min_up)
        }
    }

    /// Rapier's grounded: some static contact within the ground prediction (true distance, in
    /// any direction) faces up at all, a step's rounded edge beside the character included.
    fn ground_contact_at(
        &self,
        id: BodyId,
        pose: QueryPose,
        s: CharacterSettings,
        hits: &mut Hits,
    ) -> Result<bool, Error> {
        let Shape::Capsule {
            half_segment,
            radius,
        } = pose.shape
        else {
            return Ok(false);
        };
        let mut probe = pose;
        probe.shape = Shape::Capsule {
            half_segment,
            radius: radius + self.ground_prediction(s),
        };
        self.character_overlap(id, probe, hits, Wants::Static)?;
        Ok(hits.iter().any(|h| {
            h.normal.dot(V::Y) >= 1e-3
                && self.index(h.body).is_ok_and(|i| is_static(&self.bodies[i]))
        }))
    }

    /// Everything `pose` overlaps except character `id` and its move's exclusion.
    fn character_overlap(
        &self,
        id: BodyId,
        pose: QueryPose,
        hits: &mut Hits,
        wants: Wants,
    ) -> Result<(), Error> {
        crate::work::add(crate::work::Counter::CharacterOverlaps, 1);
        self.ask(id, pose, None, hits, wants)
            .map_err(|_| Error::InvalidInput)
    }

    /// Distance below a character within which walkable ground counts as support: Rapier's
    /// ground prediction, `offset` plus 5 cm in this world's length unit.
    fn ground_prediction(&self, s: CharacterSettings) -> Real {
        s.offset + GROUND_PREDICTION * self.scene.length_unit
    }

    /// Applies what [`Self::plan_move`] found for a character in the unchanged world.
    fn commit_move(&mut self, plan: &mut Plan) -> Result<(), Error> {
        for push in &plan.pushes {
            self.place_kinematic(push.body, push.to)?;
            if let Some(pushed) = self.characters.pushed(push.body) {
                *pushed += push.by;
            }
        }
        let id = plan.result.body;
        if let (Some(&start), Some(&end)) = (plan.path.first(), plan.path.last())
            && end != start
        {
            self.place_kinematic(id, end)?;
        }
        let slot = self.characters.slot(id).ok_or(Error::MissingBody(id))?;
        let c = &mut self.characters;
        c.verified_clear[slot] = plan.verified;
        match plan.kept {
            Kept::Reused => {}
            Kept::Nothing => c.still[slot] = None,
            Kept::Outcome(still, reach) => {
                c.still[slot] = Some(still);
                c.still_reach = c.still_reach.max(reach);
                if still.blocked {
                    // The buffers trade places, so neither side allocates once warm.
                    std::mem::swap(&mut c.blocked[slot], &mut plan.blocked);
                }
            }
        }
        // Keep the inter-character separation hint. Static penetration is checked
        // independently from the physical pose on the next move.
        let generation = self.bookkeeping.generation;
        self.characters
            .set_clear(id, plan.clear.then_some(generation));
        Ok(())
    }

    /// Finds what `movement` does against the world as it is, without changing it: the
    /// character's path and result, the characters it pushes and what is kept for its next
    /// move, all in `plan`.
    fn plan_move(
        &self,
        &CharacterMove {
            body: id,
            desired,
            autostep,
            ..
        }: &CharacterMove,
        state: CharacterState,
        hits: &mut Hits,
        plan: &mut Plan,
    ) -> Result<(), Error> {
        let s = state.settings;
        let up = V::Y;
        let min_up = libm::cosf(s.max_slope);
        let planar = s.plane.is_some();
        // Planar characters see only the horizontal part of motion and surface normals.
        let flat = |v: V| if planar { V(v.0, 0.0, v.2) } else { v };
        let mut pose = self.character_pose(id)?;
        let start_pose = pose;
        let Plan {
            result,
            path,
            pushes,
            clear,
            verified: verified_clear,
            kept,
            blocked,
        } = plan;
        *result = CharacterMoveResult::none(id);
        path.clear();
        path.push(pose.position);
        pushes.clear();
        let mut push_budget = s.max_push.unwrap_or(0.0);

        // How far below it the character finds ground, once it has moved.
        let predict = self.ground_prediction(s);
        let reach = (predict / min_up).max(s.offset + s.snap_to_ground.unwrap_or(0.0)) + s.offset;
        // Most moves stay within their requested displacement and a slide's turn aside from it.
        // One without motion mostly asks a single question, so nothing is gathered ahead for it.
        let length = flat(desired).length();
        let ahead = if length > s.offset * 1e-3 {
            let (lo, hi) = self.bodies[self.index(id)?].cached_bounds;
            let aside = predict + length.min(2.0 * predict);
            Some((
                lo.min(lo + desired) - V(aside, aside + reach, aside),
                hi.max(hi + desired) + V(aside, aside, aside),
            ))
        } else {
            None
        };
        hits.nearby.start(ahead);

        // Leave penetration first; reported apart from the requested motion. A few passes
        // resolve overlap with several bodies at once (a pillar against a wall).
        let generation = self.bookkeeping.generation;
        // Clearance cached by a previous move is not an authoritative penetration
        // decision. Terrain motion can leave a small overlap; a reconstructed world
        // must resolve exactly the same physical pose as an uninterrupted one (#500).
        let slot = self.characters.slot(id).ok_or(Error::MissingBody(id))?;
        *verified_clear = self.characters.verified_clear[slot];
        let verified = self.characters.is_clear(id, generation)
            && *verified_clear == Some((pose, self.elapsed));
        let mut resolved = verified;
        if !verified && s.embedded == Embedded::Stay {
            // Left in geometry: clear once no other character overlaps it (the batch
            // separates those).
            self.character_overlap(id, pose, hits, Wants::All)?;
            resolved = !hits
                .iter()
                .any(|h| h.separation < 0.0 && self.characters.contains(h.body));
        }
        let passes = if verified || s.embedded == Embedded::Stay {
            0
        } else {
            4
        };
        for _ in 0..passes {
            self.character_overlap(id, pose, hits, Wants::All)?;
            let mut push = V::ZERO;
            // Other characters are separated by the character interaction rules, not here.
            for h in hits
                .iter()
                .filter(|h| h.separation < 0.0 && !self.characters.contains(h.body))
            {
                let n = flat(h.normal);
                if n != V::ZERO {
                    // Only what the push so far leaves along this normal: coincident surfaces
                    // (a floor plane under flat terrain) push once, not once each.
                    let n = n.unit();
                    let need = s.offset - h.separation - push.dot(n);
                    if need > 0.0 {
                        push += n * need;
                    }
                }
            }
            if push == V::ZERO {
                // Still inside another character (or pushed into one): not clear, so the
                // next batch separates them, as it would after a restore.
                resolved = !hits
                    .iter()
                    .any(|h| h.separation < 0.0 && self.characters.contains(h.body));
                if resolved {
                    *verified_clear = Some((pose, self.elapsed));
                }
                break;
            }
            pose.position += push;
            path.push(pose.position);
            result.depenetration += push;
        }

        // A tether takes out what would carry the character past its rope from where it now
        // stands, then the slide resolves the rest as for any move.
        let mut desired = desired;
        if let Some(tether) = self.characters.tether[slot] {
            result.tether = tether.constrain(pose.position, desired, s.offset);
            desired += result.tether;
        }

        // A zero-motion move from a verified clear pose neither slides nor depenetrates: what
        // it finds below depends only on the pose, its exclusion and static geometry, so the
        // last such move's outcome stands while none of them changed (#526).
        //
        // A move with motion from such a pose that left the character exactly there (a walker
        // pressed against a wall or a crowd) slides, so its outcome depends on the request
        // and the bodies near it too: it stands while those are unchanged as well (#635).
        let motionless = flat(desired).length() <= s.offset * 1e-3;
        let still = (!planar
            && result.depenetration == V::ZERO
            && *verified_clear == Some((pose, self.elapsed)))
        .then(|| StillMove::key(pose));
        let (exclude, revision) = (self.characters.exclude[slot], self.still_revision);
        if let Some(key) = still
            && let Some(last) = self.characters.still[slot].filter(|last| {
                last.pose == key
                    && last.exclude == exclude
                    && last.generation == generation
                    && last.revision == revision
                    && last.blocked != motionless
            })
            && (motionless || self.blocked_stands(id, slot, desired, autostep, &mut hits.beside))
        {
            if last.blocked {
                let kept = &self.characters.blocked[slot];
                result.translation = kept.translation;
                result.contacts = kept.contacts;
            }
            result.grounded = last.support.is_some();
            result.support = last.support;
            result.ground_contact = last.ground_contact;
            *kept = Kept::Reused;
            *clear = resolved;
            return Ok(());
        }
        // From here on the queries' bounds are recorded: what a kept blocked move depends on.
        hits.watch();
        let mut pushing = false;

        // Collide and slide, keeping `offset` to every surface.
        let mut translation = V::ZERO;
        let mut remaining = flat(desired);
        let mut support = None;
        // The surface the slide last met: the next cast leans off it by the nudge.
        let mut leaving = V::ZERO;
        let mut crossed_support = false;
        // Points with no walkable face the slide met (#603): the first one's contact normal and
        // touched face, the sum of their contact normals and the ridge two of them make.
        let mut perch: Option<(V, V)> = None;
        let mut lean = V::ZERO;
        let mut ridge = V::ZERO;
        // The static surface the slide met last, if the last hit was one, and whether it was too
        // steep to stand on.
        let mut last_face: Option<(V, bool)> = None;
        // Whether the slide has followed a crease of two such surfaces.
        let mut creased = false;
        // The last two surfaces the slide met that hold no character up, a face too steep to
        // stand on or another character, by their contact normals (more than `CREASE_SIN` apart;
        // zero: none). Ground under the character and a step-up forget them.
        let mut walls = [V::ZERO; 2];
        // Whether a pass of this move stepped up.
        let mut stepped = false;
        for _ in 0..s.max_slides {
            path.push(pose.position);
            let length = remaining.length();
            if length <= s.offset * 1e-3 {
                break;
            }
            let direction = remaining * (1.0 / length);
            // Cast the character inflated by `offset` (Rapier's target distance): a hit is
            // where the true gap to a surface the motion approaches closes to `offset`. The
            // cast leans off the surface just slid along (Rapier's normal nudge), so rounding
            // in the projection never makes that surface the first contact, at fraction 0, of
            // a terrain whose next triangle the slide runs into (#394). Only the cast leans;
            // the character moves by `remaining`.
            let cast = remaining + leaving * (s.offset * NORMAL_NUDGE);
            let Some(hit) = self.offset_hit(id, pose, cast, s.offset, hits)? else {
                // A positive-time grazing triangle contact crosses a support edge.
                // Preserve height through that move, like Rapier's edge slide,
                // instead of turning a rounded tangent into an immediate snap.
                // This does not retain support after the character leaves the edge.
                crossed_support |= hits.iter().any(|hit| {
                    matches!(
                        hit.feature,
                        Some(
                            super::RayFeature::TriangleMeshTriangle(_)
                                | super::RayFeature::HeightfieldTriangle(_)
                        )
                    ) && hit.fraction > 0.0
                        && hit.fraction < 1.0
                        && hit.normal.dot(up) >= min_up
                        && hit.normal.dot(remaining).abs() <= s.offset * 1e-3
                });
                pose.position += remaining;
                translation += remaining;
                break;
            };
            let normal = flat(hit.normal);
            if normal == V::ZERO {
                // A planar character meeting a purely horizontal surface: nothing blocks it.
                pose.position += remaining;
                translation += remaining;
                break;
            }
            let normal = normal.unit();
            let approach = -direction.dot(normal);
            let allowed = hit.fraction * length;
            if allowed >= length {
                pose.position += remaining;
                translation += remaining;
                break;
            }
            // Only static bodies ground a character (#309), so another character's rounded top
            // is no ground either, however level the contact: the character slips off it as off
            // a face too steep to stand on. A mesh point or ridge whose faces are all too steep
            // (a stake's tip) is no ground, though its contact normal faces up: the character
            // slips off it (#603).
            let mut walkable = normal.dot(up) >= min_up && !self.characters.contains(hit.body);
            if walkable
                && !planar
                && !self.feature_walkable(&hit, min_up)
                && let Some(face) = self.face_normal(&hit)
            {
                walkable = false;
                match perch {
                    None => perch = Some((normal, face)),
                    Some((first, _)) if ridge == V::ZERO => {
                        let crest = first.cross(normal);
                        let crest = V(crest.0, 0.0, crest.2);
                        if crest.length() > PERCH_LEAN {
                            ridge = crest;
                        }
                    }
                    Some(_) => {}
                }
                lean += V(normal.0, 0.0, normal.2);
            }
            result.contacts += 1;
            leaving = normal;
            if walkable {
                walls = [V::ZERO; 2];
            } else if walls[1] == V::ZERO || walls[1].cross(normal).length() > CREASE_SIN {
                walls = [walls[1], normal];
            } else {
                walls[1] = normal;
            }
            if s.embedded == Embedded::Stay && hit.separation + s.offset < 0.0 {
                // Inside the surface it runs into: Rapier's slide steps off it by its normal
                // nudge, so a character left embedded works its way out at that rate.
                let nudge = normal * (EMBEDDED_NUDGE * self.scene.length_unit);
                pose.position += nudge;
                translation += nudge;
            }
            // Already at the gap (within rounding): stay put rather than creep by an ulp.
            let travel = if allowed <= s.offset * 1e-2 {
                0.0
            } else {
                allowed
            };
            pose.position += direction * travel;
            translation += direction * travel;
            let rest = remaining - direction * travel;
            // Room past a character this one may push, from the hits the cast already found: the
            // step-up test below overwrites them.
            let room = if push_budget > 0.0 && self.characters.contains(hit.body) {
                hits.iter()
                    .filter(|h| h.body != hit.body)
                    .filter(|h| {
                        let n = flat(h.normal);
                        n != V::ZERO && direction.dot(n) < 0.0
                    })
                    .map(|h| h.fraction * length)
                    .fold(Real::INFINITY, Real::min)
                    - travel
            } else {
                0.0
            };
            // A low ledge in the way of a stepping move is stepped onto instead of slid along,
            // as Rapier's autostep does on a wall.
            if let Some(step) = autostep
                && !planar
                && normal.dot(up) >= 0.0
                && normal.dot(up) < min_up
                && self
                    .index(hit.body)
                    .is_ok_and(|i| !self.bodies[i].movable())
                && let Some(lift) = self.step_up(id, pose, rest, s, (step, hit.body), hits)?
            {
                path.push(pose.position);
                pose.position += lift;
                path.push(pose.position);
                translation += lift;
                remaining = rest - lift;
                last_face = None;
                walls = [V::ZERO; 2];
                stepped = true;
                continue;
            }
            // On walkable ground the character never slips down the slope unless its
            // horizontal intent leads downhill (a swimmer diving down a basin's slope keeps
            // its descent): as Rapier's non-slip slopes, motion whose slide would point down
            // the slope keeps only its part along the slope's contour.
            let tangent = rest - normal * rest.dot(normal);
            let rest = if !planar
                && walkable
                && tangent.dot(up) < 0.0
                && V(desired.0, 0.0, desired.2).dot(normal) <= 0.0
            {
                let contour = normal.cross(up);
                if contour == V::ZERO {
                    V::ZERO
                } else {
                    let contour = contour.unit();
                    contour * tangent.dot(contour)
                }
            } else {
                rest
            };
            remaining = flat(rest - normal * rest.dot(normal));
            // A slope too steep to walk is a wall: the slide keeps no motion up along it
            // unless the intent itself rises (as Rapier's `max_slope_climb_angle`). Only the
            // horizontal push's share up the face is taken out: the fall's share still slides
            // the character down it, so running into the face while falling never pins it
            // there until the fall outweighs the push (mmorpg#1580; Rapier drops both).
            if !planar && !walkable && desired.dot(up) <= 0.0 {
                let uphill = up - normal * normal.dot(up);
                if uphill != V::ZERO && remaining.dot(uphill) > 0.0 {
                    let uphill = uphill.unit();
                    let rising = remaining.dot(uphill);
                    let push = V(rest.0, 0.0, rest.2).dot(uphill).max(0.0);
                    remaining -= uphill * (rising - (rising - push).min(0.0));
                }
            }
            // Between two static faces at least one of which is too steep to stand on: two steep
            // faces in a V (mmorpg#1526), or the ground and an overhang a character presses in
            // under (mmorpg#1660). The slide along this one runs back into the last, whose slide
            // ran into this one, so bouncing between them wears the motion down to nothing
            // within `max_slides` although the crease they meet in is free. The slide follows
            // that crease line instead, keeping its offset to both. Between two steep faces, as
            // on either one, it never rises along the line unless the intent does; where one is
            // walkable ground the line runs along that ground, and the character walks up it
            // beside the steep face as it would without one (#653). The slide runs back into the
            // last face by more than rounding, or the next cast, leaning off this one, would
            // meet the last again. Between faces more than a right angle apart that lean alone
            // does, however small the motion's own share into the last face is beside a fall: a
            // pocket of two upright faces lets a fall through, whatever its speed. Faces within
            // `CREASE_SIN` of one another (coplanar triangles) are one face.
            let face =
                (!planar && !self.characters.contains(hit.body)).then_some((normal, !walkable));
            if let (Some((last, last_steep)), Some((face, face_steep))) = (last_face, face)
                && (last_steep || face_steep)
                && (remaining.dot(last) < -remaining.length() * CREASE_SIN
                    || approaches(
                        remaining + leaving * (s.offset * NORMAL_NUDGE),
                        last,
                        s.offset,
                    ))
                && let line = last.cross(face)
                && line.length() > CREASE_SIN
            {
                let line = line.unit();
                let along = line * rest.dot(line);
                let climbs = along.dot(up) > 0.0 && desired.dot(up) <= 0.0;
                remaining = if last_steep && face_steep && climbs {
                    V::ZERO
                } else {
                    along
                };
                // The next cast leans off both faces, not into the last one.
                leaving = last + face;
                creased = true;
            }
            // A crease that runs into a third face ends in a corner. The slide along that face
            // leads back out against the intent, and the next move's back in, so the character
            // would never come to rest there (#653): it stops in the corner instead.
            if creased && face.is_some() && remaining.dot(desired) < 0.0 {
                remaining = V::ZERO;
            }
            last_face = face;
            if let Some(other) = self.characters.get(hit.body) {
                let mut rest = rest;
                let away = V(-normal.0, 0.0, -normal.2);
                if let Some(ceiling) = other.settings.max_push
                    && push_budget > 0.0
                    && away != V::ZERO
                {
                    let away = away.unit();
                    let wanted = V(rest.0, 0.0, rest.2)
                        .dot(away)
                        .min(push_budget)
                        .min(ceiling);
                    if wanted > s.offset * 1e-2 {
                        pushing = true;
                        let pushed = self.push_character(
                            hit.body,
                            id,
                            away * wanted,
                            other.settings,
                            hits,
                            pushes,
                        )?;
                        push_budget -= pushed;
                        // Follow the pushed character along the motion, keeping the gap to it.
                        let follow = (pushed * away.dot(-normal) / approach)
                            .min(room)
                            .min(rest.dot(direction))
                            .max(0.0);
                        pose.position += direction * follow;
                        translation += direction * follow;
                        rest -= direction * follow;
                        remaining = flat(rest - normal * rest.dot(normal));
                    }
                }
                // Head-on against another character: sidestep to the right instead of locking.
                if approach > HEAD_ON_COS {
                    let side = V(direction.0, 0.0, direction.2).cross(up);
                    let blocked = V(rest.0, 0.0, rest.2).length();
                    if side != V::ZERO {
                        remaining = side.unit() * blocked + V(0.0, remaining.1, 0.0);
                    }
                }
            }
        }

        path.push(pose.position);

        // Passes used up, each on a surface, leave the motion they did not resolve: the slide
        // went to and fro between surfaces that share no crease it follows (a wall and another
        // character, two characters, the walls round a nook). What that leaves of a descent is
        // cast once more, along the line the last two such surfaces meet in: both let the
        // character go along it, straight down between upright ones, down beside a head that
        // lies against a wall. Where that line is level it carries no descent, so a level crease
        // still holds a fall, and only the motion's share along it is cast (a character wedged
        // square between a wall and a head steers out along the wall). Where there is no line,
        // or it would lead up, the descent is cast straight down, so that otherwise only a
        // surface facing up holds a fall.
        //
        // A move that stepped up casts nothing more. The step-up leaves its lift as a descent for
        // the next pass, which sets the character down on the step. Where no pass does, because
        // the step-up was the last or the passes after it were used up on other surfaces, the
        // character keeps what is left of the lift and walks on over the step on its next move
        // (how one in a press, its passes used up on its neighbours, gets onto a step); this
        // cast would take the lift back, by as much as the move asks to descend, and set the
        // character down on the step's rounded edge instead. No other move's cast descends by
        // more than the move asks for either. One pass alone is not used up between surfaces:
        // with `max_slides` 1 a move ends at the first surface it meets.
        let asked = (-desired.dot(up)).max(0.0);
        let fall = (-remaining.dot(up)).min(asked);
        if !stepped && s.max_slides > 1 && result.contacts == s.max_slides && fall > s.offset * 1e-3
        {
            let mut cast = -up * fall;
            let line = walls[0].cross(walls[1]);
            if line.length() > CREASE_SIN {
                let line = line.unit();
                let along = line * remaining.dot(line);
                let descent = -along.dot(up);
                if descent > s.offset * 1e-3 {
                    cast = along * (asked / descent).min(1.0);
                } else if descent >= -s.offset * 1e-3 && along.length() > s.offset * 1e-3 {
                    cast = V(along.0, along.1.min(0.0), along.2);
                }
            }
            let length = cast.length();
            let travel = match self.offset_hit(id, pose, cast, s.offset, hits)? {
                Some(hit) if hit.fraction * length <= s.offset * 1e-2 => 0.0,
                Some(hit) => hit.fraction.min(1.0),
                None => 1.0,
            };
            pose.position += cast * travel;
            path.push(pose.position);
            translation += cast * travel;
        }

        // Balanced on points with no walkable face (#603), the descent they block runs off
        // them, as a body balanced on a point falls off it: away from the points as their
        // contacts lean, along the ridge two of them make when exactly between them, or down the
        // touched face when exactly over one.
        if let Some((_, face)) = perch {
            let blocked = (desired - translation).dot(-up);
            let moved = V(translation.0, 0.0, translation.2).length();
            if blocked > s.offset * 1e-3 && moved <= blocked * 0.1 {
                let lean = V(lean.0, 0.0, lean.2);
                let direction = if lean.length() > PERCH_LEAN {
                    lean
                } else if ridge != V::ZERO {
                    if ridge.dot(face) < 0.0 { -ridge } else { ridge }
                } else {
                    V(face.0, 0.0, face.2)
                };
                if direction != V::ZERO {
                    let escape = direction.unit() * blocked;
                    let travel = match self.offset_hit(id, pose, escape, s.offset, hits)? {
                        Some(hit) if hit.fraction * blocked <= s.offset * 1e-2 => 0.0,
                        Some(hit) => hit.fraction.min(1.0),
                        None => 1.0,
                    };
                    pose.position += escape * travel;
                    path.push(pose.position);
                    translation += escape * travel;
                }
            }
        }

        // Grounded test and snapping: walkable static support within reach below. Ground
        // within the prediction counts as support without moving the character (as in Rapier).
        if planar {
            // The plane is the support.
        } else if let Some((hit, passed)) = self.support_hit(id, pose, reach, min_up, hits)? {
            let gap = hit.fraction * reach;
            let snap = gap - s.offset;
            // As Rapier: a move that started in ground contact (Rapier's grounded, a step's
            // rounded edge included) and has not risen (a step or a slide up an edge keeps its
            // height) snaps down to the offset from any gap beyond it.
            if !crossed_support
                && snap > s.offset * 1e-2
                && translation.dot(up) <= 0.0
                && s.snap_to_ground.is_some_and(|reach| snap <= reach)
                && self.ground_contact_at(id, start_pose, s, hits)?
            {
                // A surface too steep to stand on that is met first (a step's edge) still stops
                // the character, as it stops Rapier's snap (#650); the ground keeps it grounded.
                let snap = if passed {
                    self.free_drop(id, pose, snap, s.offset, hits, Wants::Static)?
                } else {
                    snap
                };
                if snap > s.offset * 1e-2 {
                    pose.position += -up * snap;
                    path.push(pose.position);
                    translation += -up * snap;
                }
                support = Some(hit.body);
            } else if gap * hit.normal.dot(up) <= predict {
                // Rapier measures the prediction along the contact normal, not vertically: on
                // a slope, ground a little beyond it straight down is still within it.
                support = Some(hit.body);
            }
        }

        // Accumulated, not a difference of positions, so a free move reports `desired` exactly.
        result.translation = translation;
        result.grounded = planar || support.is_some();
        result.support = support;
        // Walkable support is a contact facing up; only off it does the contact test run.
        result.ground_contact = result.grounded || self.ground_contact_at(id, pose, s, hits)?;
        // Kept only when it did not snap, so the pose it leaves is the one it is keyed by; a
        // move with motion only when it left the character there, pushed no one and its
        // surroundings can be told apart later (#635).
        let stayed = still.filter(|&key| StillMove::key(pose) == key);
        let beyond = match stayed {
            // What the outcome's tests saw beyond the character: the support cast's reach
            // below it, the ground-contact probe's prediction all round (#633).
            Some(_) if motionless => Some(reach.max(predict)),
            Some(_) if !pushing => {
                self.keep_blocked(id, (desired, autostep), result, hits.seen, blocked)
            }
            _ => None,
        };
        *kept = stayed.zip(beyond).map_or(Kept::Nothing, |(pose, beyond)| {
            let still = StillMove {
                pose,
                exclude,
                generation,
                revision,
                support,
                ground_contact: result.ground_contact,
                blocked: !motionless,
            };
            Kept::Outcome(still, beyond)
        });
        *clear = resolved;
        Ok(())
    }
}

#[cfg(test)]
mod recovery_tests {
    use super::*;
    use crate::approximate::{Config, HeightfieldDesc, Material};
    fn sample() -> (World, BodyId) {
        let mut world = World::new(Config {
            gravity: V::ZERO,
            length_unit: 100.0,
            ..Config::default()
        })
        .unwrap();
        world
            .add_heightfield(
                HeightfieldDesc {
                    origin: V(800.0, 0.0, -7600.0),
                    cell_size: (400.0, 400.0),
                    columns: 2,
                    rows: 2,
                    heights: vec![1100.0, 1100.0, 1287.0, 1150.0],
                    removed_cells: None,
                    material: Material::default(),
                },
                Some(1),
            )
            .unwrap();
        let mut body = Body::keyed(
            2,
            Shape::capsule(60.0, 30.0),
            V(1116.2186, 1247.0002, -7388.426),
            1.0,
        );
        body.external = true;
        let id = world.add_body(body).unwrap();
        world
            .add_character(
                id,
                CharacterSettings {
                    offset: 0.25,
                    ..world.character_settings()
                },
            )
            .unwrap();
        (world, id)
    }
    #[test]
    fn verified_clear_pose_matches_cold_queries_after_placement_exclusion_and_step() {
        let (mut world, id) = sample();
        world
            .set_kinematic_position(id, V(1100.0, 1400.0, -7400.0))
            .unwrap();
        let obstacle = world
            .add_body(Body::keyed(
                3,
                Shape::Box(V(10.0, 10.0, 10.0)),
                V::ZERO,
                0.0,
            ))
            .unwrap();
        let mut out = Vec::new();
        let mut movement = CharacterMove {
            body: id,
            desired: V::ZERO,
            exclude: None,
            autostep: None,
        };
        world.move_characters(&[movement], &mut out).unwrap();
        assert!(world.characters.verified_clear[id.slot() as usize].is_some());
        for change in 0..4 {
            match change {
                0 => world
                    .set_static_position(obstacle, V(1100.0, 1400.0, -7400.0))
                    .unwrap(),
                1 => movement.exclude = Some(obstacle),
                2 => movement.exclude = None,
                _ => {
                    world.step(1.0 / 60.0).unwrap();
                }
            }
            let mut cold = world.clone();
            cold.characters.verified_clear.fill(None);
            let mut expected = Vec::new();
            world.move_characters(&[movement], &mut out).unwrap();
            cold.move_characters(&[movement], &mut expected).unwrap();
            assert_eq!(out, expected, "change {change}");
            assert_eq!(
                world.body(id).unwrap().position,
                cold.body(id).unwrap().position
            );
        }
    }
    #[test]
    fn prior_clearance_hint_cannot_change_continuation_from_the_same_terrain_pose() {
        let (mut warm, id) = sample();
        warm.characters
            .set_clear(id, Some(warm.bookkeeping.generation));
        let (mut fresh, other) = sample();
        let mut left = Vec::new();
        let mut right = Vec::new();
        let desired = V(0.0, -0.2725, 3.0);
        warm.move_characters(
            &[CharacterMove {
                body: id,
                desired,
                exclude: None,
                autostep: None,
            }],
            &mut left,
        )
        .unwrap();
        fresh
            .move_characters(
                &[CharacterMove {
                    body: other,
                    desired,
                    exclude: None,
                    autostep: None,
                }],
                &mut right,
            )
            .unwrap();
        assert_eq!(left, right);
        assert_eq!(
            warm.body(id).unwrap().position,
            fresh.body(other).unwrap().position,
            "warm {left:?}, fresh {right:?}"
        );
    }
}

#[cfg(test)]
mod still_tests {
    use super::*;
    use crate::CollisionLayers3d;
    use crate::approximate::Config;

    const STAND: Real = 0.5 + 0.3 + 0.0025;

    std::thread_local! {
        /// Makes every step-up ask the world, never the blocking body first: the reference the
        /// shortcut is compared with.
        pub(super) static ASK_WORLD: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
        /// Makes every query of a move ask each body of the world for complete hits: the
        /// reference for the queries that share the bodies around the move.
        pub(super) static ASK_EVERY: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
    }

    fn capsule(at: V) -> Body {
        let mut body = Body::new(Shape::capsule(0.5, 0.3), at, 1.0);
        body.external = true;
        body
    }

    /// A character standing on a static floor box, and a kinematic box beside it.
    fn sample() -> (World, BodyId, BodyId, BodyId) {
        let mut world = World::new(Config {
            gravity: V::ZERO,
            ..Config::default()
        })
        .unwrap();
        let floor = world
            .add_body(Body::keyed(
                1,
                Shape::Box(V(5.0, 0.5, 5.0)),
                V(0.0, -0.5, 0.0),
                0.0,
            ))
            .unwrap();
        let mut platform = Body::keyed(2, Shape::Box(V(0.5, 0.1, 0.5)), V(3.0, 0.1, 0.0), 1.0);
        platform.external = true;
        let platform = world.add_body(platform).unwrap();
        let id = world.add_body(capsule(V(0.0, STAND, 0.0))).unwrap();
        world.add_character(id, world.character_settings()).unwrap();
        (world, id, floor, platform)
    }

    /// The same move on `world` and on a clone without any zero-motion outcome kept.
    fn compare(world: &mut World, movement: CharacterMove, what: &str) -> CharacterMoveResult {
        let mut cold = world.clone();
        cold.characters.still.fill(None);
        let (mut out, mut expected) = (Vec::new(), Vec::new());
        world.move_characters(&[movement], &mut out).unwrap();
        cold.move_characters(&[movement], &mut expected).unwrap();
        assert_eq!(out, expected, "{what}");
        let id = movement.body;
        assert_eq!(
            world.body(id).unwrap().position,
            cold.body(id).unwrap().position,
            "{what}"
        );
        out[0]
    }

    /// A static body moved in place costs only the characters within its reach their kept
    /// outcome (#633): one far off keeps it, one whose support it is finds its ground again.
    #[test]
    fn a_moved_static_body_drops_only_the_outcomes_in_its_reach() {
        let (mut world, id, floor, _) = sample();
        let far = world
            .add_body(Body::keyed(
                3,
                Shape::Box(V(0.5, 0.5, 0.5)),
                V(40.0, 0.5, 0.0),
                0.0,
            ))
            .unwrap();
        let still = CharacterMove {
            body: id,
            desired: V::ZERO,
            exclude: None,
            autostep: None,
        };
        let first = compare(&mut world, still, "first");
        assert!(first.grounded && first.support == Some(floor));
        let slot = id.slot() as usize;
        let kept = world.characters.still[slot].expect("kept");
        // A poisoned outcome shows whether the next move reused it.
        let poison = |world: &mut World| {
            world.characters.still[slot] = Some(StillMove {
                support: None,
                ..kept
            });
        };
        let mut out = Vec::new();

        // The far box moves: the public revision changes, the kept outcome stands.
        let revision = world.static_revision();
        poison(&mut world);
        world.set_static_position(far, V(40.0, 0.6, 0.0)).unwrap();
        assert!(world.static_revision() > revision);
        world.move_characters(&[still], &mut out).unwrap();
        assert_eq!(out[0].support, None, "reused across a far static move");
        world.characters.still[slot] = Some(kept);
        compare(&mut world, still, "after the far move");

        // The far box comes to stand against the character's side, then leaves again: both
        // its new and its old bounds drop the outcome.
        poison(&mut world);
        world.set_static_position(far, V(0.81, STAND, 0.0)).unwrap();
        assert!(world.characters.still[slot].is_none(), "moved into reach");
        let beside = compare(&mut world, still, "beside");
        assert!(beside.grounded && beside.support == Some(floor));
        poison(&mut world);
        world.set_static_position(far, V(40.0, 0.5, 0.0)).unwrap();
        assert!(world.characters.still[slot].is_none(), "moved out of reach");
        compare(&mut world, still, "left alone again");

        // Its own floor sinks from under it: the outcome is found again, without support.
        compare(&mut world, still, "kept again");
        poison(&mut world);
        world.set_static_position(floor, V(0.0, -0.8, 0.0)).unwrap();
        assert!(world.characters.still[slot].is_none(), "its floor moved");
        let fallen = compare(&mut world, still, "floor sunk");
        assert!(!fallen.grounded);
    }

    /// A character walked up against a static wall on the floor, a kinematic box and a second
    /// character away from it, and the walk it repeats.
    fn pressed() -> (World, CharacterMove, [BodyId; 4]) {
        let (mut world, id, _, platform) = sample();
        let wall = world
            .add_body(Body::keyed(
                3,
                Shape::Box(V(0.5, 2.0, 5.0)),
                V(1.5, 2.0, 0.0),
                0.0,
            ))
            .unwrap();
        let other = world.add_body(capsule(V(0.0, STAND, 3.0))).unwrap();
        world
            .add_character(other, world.character_settings())
            .unwrap();
        let walk = CharacterMove {
            body: id,
            desired: V(0.05, 0.0, 0.0),
            exclude: None,
            autostep: Some(Autostep {
                max_height: 0.3,
                min_width: 0.2,
            }),
        };
        let mut out = Vec::new();
        for _ in 0..40 {
            world.move_characters(&[walk], &mut out).unwrap();
        }
        assert_eq!(out[0].translation, V::ZERO, "against the wall");
        assert!(out[0].grounded && out[0].contacts > 0);
        (world, walk, [id, wall, platform, other])
    }

    /// Whether `movement` on `world` would be answered from the blocked move kept for it: a
    /// poisoned contact count shows through.
    fn reuses(world: &World, movement: CharacterMove) -> bool {
        let mut world = world.clone();
        let slot = movement.body.slot() as usize;
        world.characters.blocked[slot].contacts = 99;
        let mut out = Vec::new();
        world.move_characters(&[movement], &mut out).unwrap();
        out[0].contacts == 99
    }

    /// A move with motion that leaves the character where it stands is answered from the last
    /// one's outcome while its pose, request and surroundings are unchanged, and found again
    /// with a cold world's result after any of them changes (#635).
    #[test]
    fn a_blocked_move_is_kept_until_its_request_or_surroundings_change() {
        let (mut world, walk, [id, wall, platform, other]) = pressed();
        let slot = id.slot() as usize;
        assert!(world.characters.still[slot].is_some_and(|kept| kept.blocked));
        assert!(reuses(&world, walk), "an unchanged repeat");
        compare(&mut world, walk, "repeat");

        // Another request: found again, then kept in its turn.
        let mut turned = walk;
        turned.desired = V(0.05, 0.0, 0.001);
        assert!(!reuses(&world, turned), "another displacement");
        compare(&mut world, turned, "turned");
        assert!(
            !reuses(&world, walk),
            "the turned move's outcome is kept now"
        );
        compare(&mut world, walk, "back");
        let mut stepless = walk;
        stepless.autostep = None;
        assert!(!reuses(&world, stepless), "another step-up");
        compare(&mut world, stepless, "stepless");
        compare(&mut world, walk, "stepping again");
        // Standing still between two walks keeps the zero-motion outcome instead.
        let mut stand = walk;
        stand.desired = V::ZERO;
        compare(&mut world, stand, "standing");
        assert!(world.characters.still[slot].is_some_and(|kept| !kept.blocked));
        assert!(!reuses(&world, walk), "after standing");
        compare(&mut world, walk, "walking again");
        assert!(reuses(&world, walk));

        // Bodies far from the character move: its outcome stands.
        world
            .set_kinematic_position(platform, V(3.0, 0.2, 0.0))
            .unwrap();
        world
            .set_kinematic_position(other, V(0.0, STAND, 3.5))
            .unwrap();
        assert!(reuses(&world, walk), "far bodies moved");
        compare(&mut world, walk, "far bodies moved");

        // The kinematic box comes to hang over its head, in reach of the step-up, moves there,
        // then leaves.
        for (step, at) in [V(0.7, 1.85, 0.0), V(0.7, 1.8, 0.0), V(3.0, 0.1, 0.0)]
            .into_iter()
            .enumerate()
        {
            world.set_kinematic_position(platform, at).unwrap();
            assert!(!reuses(&world, walk), "box step {step}");
            compare(&mut world, walk, &format!("box step {step}"));
            assert!(reuses(&world, walk), "kept beside the box, step {step}");
        }

        // The other character comes to stand beside it, shifts, then leaves.
        for (step, at) in [
            V(0.25, STAND, 0.45),
            V(0.25, STAND, 0.46),
            V(0.0, STAND, 3.0),
        ]
        .into_iter()
        .enumerate()
        {
            world.set_kinematic_position(other, at).unwrap();
            assert!(!reuses(&world, walk), "character step {step}");
            compare(&mut world, walk, &format!("character step {step}"));
            let rest = CharacterMove {
                body: other,
                desired: V::ZERO,
                exclude: None,
                autostep: None,
            };
            let mut out = Vec::new();
            world.move_characters(&[rest], &mut out).unwrap();
            compare(
                &mut world,
                walk,
                &format!("beside the character, step {step}"),
            );
            assert!(reuses(&world, walk), "kept beside it, step {step}");
        }

        // A body beside it changes layers, a character joins or leaves the world, the wall
        // moves or the layout changes: each finds the move again. A step alone need not.
        for change in 0..7 {
            match change {
                0 => {
                    world
                        .set_kinematic_position(platform, V(0.7, 1.85, 0.0))
                        .unwrap();
                    compare(&mut world, walk, "box back");
                    assert!(reuses(&world, walk));
                    world
                        .set_layers(platform, CollisionLayers3d::new(0, 0))
                        .unwrap();
                }
                1 => {
                    world.remove_body(other).unwrap();
                }
                2 => {
                    let next = world.add_body(capsule(V(0.0, STAND, 3.0))).unwrap();
                    world
                        .add_character(next, world.character_settings())
                        .unwrap();
                }
                3 => world.set_static_position(wall, V(1.6, 2.0, 0.0)).unwrap(),
                4 => world.set_static_position(wall, V(1.5, 2.0, 0.0)).unwrap(),
                5 => {
                    world
                        .add_body(Body::keyed(
                            9,
                            Shape::Box(V(0.5, 0.5, 0.5)),
                            V(40.0, 0.5, 0.0),
                            0.0,
                        ))
                        .unwrap();
                }
                _ => {
                    world.step(1.0 / 60.0).unwrap();
                }
            }
            // A step moves none of the bodies here, so the outcome may stand across it (it does
            // unless the step sorted the storage, which changes the layout generation).
            if change != 6 {
                assert!(!reuses(&world, walk), "change {change}");
            }
            for _ in 0..40 {
                compare(&mut world, walk, &format!("change {change}"));
            }
            assert!(reuses(&world, walk), "kept after change {change}");
        }
    }

    /// The step-up asks the body the slide ran into before the world (#635): walks into a wall,
    /// a low ledge, a ledge under a low ceiling and another character, head-on and at angles,
    /// end where they do when every step-up asks the world.
    #[test]
    fn asking_the_blocker_first_never_changes_a_step_up() {
        let build = || {
            let (mut world, id, _, _) = sample();
            let mut add = |key, half: V, at: V| {
                world
                    .add_body(Body::keyed(key, Shape::Box(half), at, 0.0))
                    .unwrap()
            };
            // A wall to the east, a ledge it can step to the north, a ledge under a ceiling to
            // the west and a rise too high to step to the south.
            add(3, V(0.5, 2.0, 5.0), V(2.5, 2.0, 0.0));
            add(4, V(5.0, 0.1, 0.5), V(0.0, 0.1, 2.5));
            add(5, V(0.5, 0.1, 5.0), V(-2.5, 0.1, 0.0));
            add(6, V(0.5, 0.1, 5.0), V(-2.5, 1.75, 0.0));
            add(7, V(5.0, 0.25, 0.5), V(0.0, 0.25, -2.5));
            let other = world.add_body(capsule(V(1.0, STAND, 1.0))).unwrap();
            world
                .add_character(other, world.character_settings())
                .unwrap();
            (world, id)
        };
        let step = Some(Autostep {
            max_height: 0.3,
            min_width: 0.2,
        });
        let mut stepped = 0;
        for heading in 0..24 {
            let angle = heading as Real * core::f32::consts::TAU / 24.0;
            let desired = V(libm::cosf(angle), 0.0, libm::sinf(angle)) * 0.07;
            let (mut world, id) = build();
            let (mut plain, _) = build();
            let (mut out, mut expected) = (Vec::new(), Vec::new());
            for tick in 0..60 {
                let movement = CharacterMove {
                    body: id,
                    desired,
                    exclude: None,
                    autostep: step,
                };
                world.move_characters(&[movement], &mut out).unwrap();
                ASK_WORLD.with(|ask| ask.set(true));
                plain.move_characters(&[movement], &mut expected).unwrap();
                ASK_WORLD.with(|ask| ask.set(false));
                assert_eq!(out, expected, "heading {heading}, tick {tick}");
                assert_eq!(
                    world.body(id).unwrap().position,
                    plain.body(id).unwrap().position,
                    "heading {heading}, tick {tick}"
                );
                stepped += u32::from(out[0].translation.1 > 0.05);
            }
        }
        assert!(stepped > 0, "some walk stepped onto a ledge");
    }

    /// A move's queries share the bodies gathered around it and leave out what the move does
    /// not read: a pressing crowd of pushing characters on rolling terrain among boxes, steps
    /// and a moving platform ends every tick where it does when each query asks every body.
    #[test]
    fn sharing_the_bodies_around_a_move_never_changes_a_crowd() {
        use crate::approximate::{HeightfieldDesc, Material};
        let build = |halfspace: bool| {
            let mut world = World::new(Config::default()).unwrap();
            let n = 17;
            let height =
                |k: usize| 0.4 * libm::sinf(k as Real * 0.9) * libm::cosf(k as Real * 0.23);
            world
                .add_heightfield(
                    HeightfieldDesc {
                        origin: V(-8.0, 0.0, -8.0),
                        cell_size: (1.0, 1.0),
                        columns: n,
                        rows: n,
                        heights: (0..n * n).map(height).collect(),
                        removed_cells: None,
                        material: Material::default(),
                    },
                    Some(1),
                )
                .unwrap();
            if halfspace {
                world
                    .add_body(Body::keyed(2, Shape::HalfSpace, V(0.0, -0.2, 0.0), 0.0))
                    .unwrap();
            }
            for k in 0..12 {
                let at = V(
                    (k % 4) as Real * 3.5 - 5.0,
                    0.3,
                    (k / 4) as Real * 4.0 - 4.0,
                );
                let half = V(0.5, if k % 3 == 0 { 2.0 } else { 0.35 }, 0.4);
                world
                    .add_body(Body::keyed(10 + k, Shape::Box(half), at, 0.0))
                    .unwrap();
            }
            let mut platform = Body::keyed(40, Shape::Box(V(1.0, 0.1, 1.0)), V(0.0, 0.6, 0.0), 1.0);
            platform.external = true;
            let platform = world.add_body(platform).unwrap();
            let settings = CharacterSettings {
                max_push: Some(0.04),
                ..world.character_settings()
            };
            let ids: Vec<_> = (0..40)
                .map(|k| {
                    let at = V(
                        (k % 8) as Real * 1.7 - 6.0,
                        1.4,
                        (k / 8) as Real * 2.6 - 5.0,
                    );
                    let id = world.add_body(capsule(at)).unwrap();
                    world.add_character(id, settings).unwrap();
                    id
                })
                .collect();
            (world, ids, platform)
        };
        for halfspace in [false, true] {
            let (mut world, ids, platform) = build(halfspace);
            let (mut plain, _, _) = build(halfspace);
            let (mut out, mut expected) = (Vec::new(), Vec::new());
            let (mut pushed, mut stepped) = (0, 0);
            for tick in 0..240 {
                let moves: Vec<_> = ids
                    .iter()
                    .enumerate()
                    .map(|(k, &body)| {
                        let p = world.body(body).unwrap().position;
                        // Half of them crowd the middle, the others circle through it.
                        let to = if k % 2 == 0 {
                            -p
                        } else {
                            V(p.2, 0.0, -p.0) - p * 0.3
                        };
                        let to = V(to.0, 0.0, to.2);
                        let pace = 0.03 + 0.002 * (k % 9) as Real;
                        let flat = if to == V::ZERO { to } else { to.unit() * pace };
                        CharacterMove {
                            body,
                            desired: flat + V(0.0, if tick % 50 < 2 { 0.1 } else { -0.03 }, 0.0),
                            exclude: (k % 11 == 0).then_some(platform),
                            autostep: (k % 3 != 0).then_some(Autostep {
                                max_height: 0.4,
                                min_width: 0.2,
                            }),
                        }
                    })
                    .collect();
                world.move_characters(&moves, &mut out).unwrap();
                ASK_EVERY.with(|ask| ask.set(true));
                plain.move_characters(&moves, &mut expected).unwrap();
                ASK_EVERY.with(|ask| ask.set(false));
                for (a, b) in out.iter().zip(&expected) {
                    assert_eq!(a, b, "tick {tick}");
                }
                pushed += out.iter().filter(|r| r.pushed != V::ZERO).count();
                stepped += out.iter().filter(|r| r.translation.1 > 0.2).count();
                let at = V(libm::sinf(tick as Real * 0.05), 0.6, 0.0);
                for w in [&mut world, &mut plain] {
                    w.set_kinematic_position(platform, at).unwrap();
                }
                for &id in &ids {
                    assert_eq!(
                        world.body(id).unwrap().position,
                        plain.body(id).unwrap().position,
                        "tick {tick}"
                    );
                }
            }
            assert!(
                pushed > 0 && stepped > 0,
                "{pushed} pushes, {stepped} steps"
            );
        }
    }

    /// A move that tries to push another character is never kept: how far that one can be
    /// pushed depends on its own surroundings (#635).
    #[test]
    fn a_move_that_pushes_is_not_kept() {
        let (mut world, walk, [id, _, _, other]) = pressed();
        let pushing = CharacterSettings {
            max_push: Some(0.02),
            ..world.character_settings()
        };
        world.add_character(id, pushing).unwrap();
        world.add_character(other, pushing).unwrap();
        // The other character stands between it and the wall.
        world
            .set_kinematic_position(id, V(0.0, STAND, 0.0))
            .unwrap();
        world
            .set_kinematic_position(other, V(0.65, STAND, 0.0))
            .unwrap();
        let slot = id.slot() as usize;
        for step in 0..40 {
            compare(&mut world, walk, &format!("push {step}"));
            assert!(
                world.characters.still[slot].is_none_or(|kept| !kept.blocked),
                "push {step}"
            );
        }
    }

    #[test]
    fn reused_zero_motion_moves_match_a_cold_world() {
        let (mut world, mut id, floor, platform) = sample();
        let still = |body| CharacterMove {
            body,
            desired: V::ZERO,
            exclude: None,
            autostep: None,
        };
        let first = compare(&mut world, still(id), "first");
        assert!(first.grounded && first.support == Some(floor));
        // An unchanged repeat reuses the kept outcome: a poisoned one shows through.
        let slot = id.slot() as usize;
        let kept = world.characters.still[slot].expect("kept");
        world.characters.still[slot] = Some(StillMove {
            support: None,
            ..kept
        });
        let mut out = Vec::new();
        world.move_characters(&[still(id)], &mut out).unwrap();
        assert_eq!(out[0].support, None, "reused");
        world.characters.still[slot] = Some(kept);

        let mut movement = still(id);
        for change in 0..14 {
            let revision = world.static_revision();
            let static_change = match change {
                0 => false,
                1 => {
                    world.set_static_position(floor, V(0.0, -0.8, 0.0)).unwrap();
                    true
                }
                2 => {
                    world.set_static_position(floor, V(0.0, -0.5, 0.0)).unwrap();
                    true
                }
                3 => {
                    world
                        .set_layers(floor, CollisionLayers3d::new(0, 0))
                        .unwrap();
                    true
                }
                4 => {
                    world.set_layers(floor, CollisionLayers3d::ALL).unwrap();
                    true
                }
                5 => {
                    movement.exclude = Some(floor);
                    false
                }
                6 => {
                    movement.exclude = None;
                    false
                }
                7 => {
                    // Under the character's feet, inside the floor: never support.
                    world
                        .set_kinematic_position(platform, V(0.0, -0.2, 0.0))
                        .unwrap();
                    false
                }
                8 => {
                    world
                        .set_next_kinematic_pose(platform, V(3.0, 0.1, 0.0), Default::default())
                        .unwrap();
                    world.step(1.0 / 60.0).unwrap();
                    false
                }
                9 => {
                    world.step(1.0 / 60.0).unwrap();
                    false
                }
                10 => {
                    // A static slab level with the floor's top, earlier in body order: the
                    // support changes.
                    world
                        .add_body(Body::keyed(
                            0,
                            Shape::Box(V(1.0, 0.25, 1.0)),
                            V(0.0, -0.25, 0.0),
                            0.0,
                        ))
                        .unwrap();
                    true
                }
                11 => {
                    let slab = world.body_id(0).unwrap();
                    world.remove_body(slab).unwrap();
                    true
                }
                12 => {
                    // The slot's next character, at the same pose.
                    world.remove_body(id).unwrap();
                    let next = world.add_body(capsule(V(0.0, STAND, 0.0))).unwrap();
                    assert_eq!(next.slot(), id.slot());
                    world
                        .add_character(next, world.character_settings())
                        .unwrap();
                    id = next;
                    movement.body = id;
                    false
                }
                _ => {
                    #[cfg(feature = "checkpoints")]
                    {
                        let context = crate::approximate::CheckpointContext {
                            build: [0; 32],
                            content: [0; 32],
                        };
                        let restored = world.checkpoint(context).unwrap().restore(&[]).unwrap();
                        assert!(restored.characters.still.iter().all(Option::is_none));
                        world = restored;
                    }
                    false
                }
            };
            assert_eq!(
                world.static_revision() > revision,
                static_change,
                "revision after change {change}"
            );
            compare(&mut world, movement, &format!("change {change}"));
            // And once more from the outcome that move kept.
            let result = compare(&mut world, movement, &format!("repeat {change}"));
            match change {
                1 | 3 | 5 => assert!(!result.grounded, "change {change}"),
                10 => assert!(result.grounded && result.support == world.body_id(0)),
                _ => assert!(
                    result.grounded && result.support == Some(floor),
                    "change {change}"
                ),
            }
        }
    }
}
